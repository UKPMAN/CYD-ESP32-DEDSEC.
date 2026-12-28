#ifdef NMRF_HAT

// ═══════════════════════════════════════════════════════════════════════════
// IR REMOTE — raw signal capture & replay
//
// Works on ANY remote/IR device, not just recognized protocols — we never
// try to decode NEC/Sony/etc., we just store the raw mark/space pulse train
// exactly as IRremoteESP8266 reports it (resultToRawArray/getCorrectedRawLength
// are the library's own documented round-trip helpers for this).
//
// The hat's RX hardware (IRM-36381) is a fixed 38kHz demodulator, so every
// capture coming through it is already ~38kHz by definition — that's also
// what we transmit back on replay. This covers the large majority of real
// remotes (TVs, ACs, projectors, RGB strips, etc).
//
// Signals are stored in a single file, /ir/captures.ir, using the same plain
// -text layout Flipper Zero uses for its own .ir files (so the file is
// portable to/from a real Flipper if you ever want that), auto-named
// signal_0001, signal_0002, ... as they're captured.
// ═══════════════════════════════════════════════════════════════════════════

#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>
#include <SD.h>
#include "skull_bg.h"

#include "utils.h"
#include "shared.h"
#include "ir_remote.h"

static const char *IR_DIR  = "/ir";
static const char *IR_FILE = "/ir/captures.ir";
static const uint16_t IR_CARRIER_KHZ = 38;
static const uint32_t IR_CAPTURE_TIMEOUT_MS = 20000;  // give up listening after 20s
static const int IR_MAX_LISTED = 40;  // cap how many names we hold in RAM for the list screen

static IRrecv *irrecv = nullptr;
static IRsend *irsend = nullptr;
static bool sdReady = false;

// ═══════════════════════════════════════════════════════════════════════════
// SD / FILE HELPERS
// ═══════════════════════════════════════════════════════════════════════════

static bool irInitSD() {
    if (SD.begin(SD_CS)) {
        sdReady = true;
        if (!SD.exists(IR_DIR)) SD.mkdir(IR_DIR);
        return true;
    }
    sdReady = false;
    return false;
}

// Count existing "name: signal_NNNN" entries so new captures keep incrementing
// even after the device has been power-cycled.
static int irNextSignalNumber() {
    int highest = 0;
    if (!SD.exists(IR_FILE)) return 1;

    File f = SD.open(IR_FILE, FILE_READ);
    if (!f) return 1;

    while (f.available()) {
        String line = f.readStringUntil('\n');
        if (line.startsWith("name: signal_")) {
            int n = line.substring(13).toInt();
            if (n > highest) highest = n;
        }
    }
    f.close();
    return highest + 1;
}

// Appends one signal block to the file, creating the file + header if needed.
static bool irSaveSignal(const char *name, uint16_t *raw, uint16_t len) {
    if (!sdReady) return false;

    bool isNewFile = !SD.exists(IR_FILE);
    File f = SD.open(IR_FILE, FILE_APPEND);
    if (!f) return false;

    if (isNewFile) {
        f.println("Filetype: IR signals file");
        f.println("Version: 1");
    }
    f.println("#");
    f.printf("name: %s\n", name);
    f.println("type: raw");
    f.printf("frequency: %u\n", (unsigned)IR_CARRIER_KHZ * 1000);
    f.println("duty_cycle: 0.330000");
    f.print("data:");
    for (uint16_t i = 0; i < len; i++) {
        f.print(' ');
        f.print(raw[i]);
    }
    f.println();
    f.close();
    return true;
}

// Reads just the signal names into `names` (caller-provided buffer of
// `maxNames` rows, each `nameLen` bytes). Returns how many were found.
static int irListSignalNames(char names[][32], int maxNames) {
    int count = 0;
    if (!SD.exists(IR_FILE)) return 0;

    File f = SD.open(IR_FILE, FILE_READ);
    if (!f) return 0;

    while (f.available() && count < maxNames) {
        String line = f.readStringUntil('\n');
        if (line.startsWith("name: ")) {
            String n = line.substring(6);
            n.trim();
            n.toCharArray(names[count], 32);
            count++;
        }
    }
    f.close();
    return count;
}

// Finds the Nth signal's "data:" line (0-indexed, in file order) and parses
// it into `outBuf` (caller-provided, up to maxLen entries). Returns the
// number of values parsed, or 0 on failure/not found.
static uint16_t irLoadSignalData(int signalIndex, uint16_t *outBuf, uint16_t maxLen) {
    if (!SD.exists(IR_FILE)) return 0;

    File f = SD.open(IR_FILE, FILE_READ);
    if (!f) return 0;

    int seen = -1;
    uint16_t count = 0;
    while (f.available()) {
        String line = f.readStringUntil('\n');
        if (line.startsWith("name: ")) {
            seen++;
        } else if (line.startsWith("data:") && seen == signalIndex) {
            String rest = line.substring(5);
            rest.trim();
            int start = 0;
            while (start < (int)rest.length() && count < maxLen) {
                int sp = rest.indexOf(' ', start);
                if (sp < 0) sp = rest.length();
                String tok = rest.substring(start, sp);
                if (tok.length() > 0) {
                    outBuf[count++] = (uint16_t)tok.toInt();
                }
                start = sp + 1;
            }
            break;  // found the signal we wanted — no need to keep reading
        }
    }
    f.close();
    return count;
}

// Deletes one signal by index, by rewriting the file without its block.
static bool irDeleteSignal(int signalIndex) {
    if (!SD.exists(IR_FILE)) return false;

    File src = SD.open(IR_FILE, FILE_READ);
    if (!src) return false;

    const char *tmpPath = "/ir/captures.tmp";
    File dst = SD.open(tmpPath, FILE_WRITE);
    if (!dst) { src.close(); return false; }

    int seen = -1;
    bool skippingBlock = false;
    while (src.available()) {
        String line = src.readStringUntil('\n');
        bool isBlockStart = (line == "#");
        if (isBlockStart) {
            seen++;
            skippingBlock = (seen == signalIndex);
            if (skippingBlock) continue;  // drop the "#" separator too
        }
        if (!skippingBlock) {
            dst.println(line);
        }
    }
    src.close();
    dst.close();

    SD.remove(IR_FILE);
    SD.rename(tmpPath, IR_FILE);
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
// IR HARDWARE
// ═══════════════════════════════════════════════════════════════════════════

static void irHardwareInit() {
    if (!irrecv) irrecv = new IRrecv(IR_RX_PIN, 1024, 15, true);
    if (!irsend) irsend = new IRsend(IR_TX_PIN);
    irsend->begin();
}

// ═══════════════════════════════════════════════════════════════════════════
// SMALL UI HELPERS (kept local — matches the pattern other modules use)
// ═══════════════════════════════════════════════════════════════════════════

static void irDrawButton(int y, int h, const char *label, uint16_t color) {
    int x = 15;
    int w = SCREEN_WIDTH - 30;
    tft.fillRect(x, y, w, h, HALEHOUND_DARK);
    tft.drawRect(x, y, w, h, color);
    tft.setTextSize(2);
    int tw = tft.textWidth(label);
    tft.setTextColor(color, HALEHOUND_DARK);
    tft.setCursor(x + (w - tw) / 2, y + (h - 16) / 2);
    tft.print(label);
    tft.setTextSize(1);
}

static void irDrawHeader(const char *subtitle) {
    tft.fillScreen(TFT_BLACK);
    tft.drawBitmap(0, 0, skull_bg_bitmap, SKULL_BG_WIDTH, SKULL_BG_HEIGHT, HALEHOUND_WATERMARK_TINT);
    drawGlitchTitle(40, "IR REMOTE");
    drawCenteredText(68, subtitle, HALEHOUND_CYAN, 1);
}

// ═══════════════════════════════════════════════════════════════════════════
// CAPTURE SCREEN
// ═══════════════════════════════════════════════════════════════════════════

static void irCaptureFlow() {
    irHardwareInit();
    irrecv->enableIRIn();

    irDrawHeader("Point remote at RX, press a button");
    drawCenteredText(90, "Listening...", HALEHOUND_MAGENTA, 1);
    irDrawButton(SCREEN_HEIGHT - 60, 40, "CANCEL", HALEHOUND_HOTPINK);

    decode_results results;
    uint32_t startTime = millis();
    bool got = false;

    while (!got && (millis() - startTime < IR_CAPTURE_TIMEOUT_MS)) {
        touchButtonsUpdate();
        if (isBackButtonTapped() || isTouchInArea(15, SCREEN_HEIGHT - 60, SCREEN_WIDTH - 30, 40)) {
            irrecv->disableIRIn();
            return;
        }
        if (irrecv->decode(&results)) {
            got = true;
            break;
        }
        delay(20);
    }

    irrecv->disableIRIn();

    if (!got) {
        drawCenteredText(120, "Timed out — no signal seen", HALEHOUND_HOTPINK, 1);
        delay(1500);
        return;
    }

    uint16_t len = getCorrectedRawLength(&results);
    uint16_t *raw = resultToRawArray(&results);
    irrecv->resume();

    char name[24];
    int num = irNextSignalNumber();
    snprintf(name, sizeof(name), "signal_%04d", num);

    bool saved = irSaveSignal(name, raw, len);
    free(raw);

    drawCenteredText(110, saved ? "Captured!" : "SD save failed", saved ? HALEHOUND_GREEN : HALEHOUND_HOTPINK, 1);
    if (saved) {
        char msg[40];
        snprintf(msg, sizeof(msg), "Saved as %s", name);
        drawCenteredText(128, msg, HALEHOUND_CYAN, 1);
    }
    delay(1800);
}

// ═══════════════════════════════════════════════════════════════════════════
// LIST / REPLAY / DELETE SCREEN
// ═══════════════════════════════════════════════════════════════════════════

static void irListFlow() {
    static char names[IR_MAX_LISTED][32];
    bool deleteMode = false;

    while (true) {
        int count = irListSignalNames(names, IR_MAX_LISTED);

        irDrawHeader(deleteMode ? "Tap a signal to DELETE it" : "Tap a signal to replay it");

        const int rowH = 26;
        const int rowY0 = 85;
        int shown = count < 7 ? count : 7;  // keep the list on one screen — simple by design
        for (int i = 0; i < shown; i++) {
            int y = rowY0 + i * rowH;
            tft.drawRect(15, y, SCREEN_WIDTH - 30, rowH - 4, HALEHOUND_VIOLET);
            tft.setTextColor(HALEHOUND_BRIGHT, TFT_BLACK);
            tft.setCursor(22, y + 6);
            tft.print(names[i]);
        }
        if (count == 0) {
            drawCenteredText(rowY0 + 10, "No signals saved yet", HALEHOUND_GUNMETAL, 1);
        }
        if (count > IR_MAX_LISTED) {
            drawCenteredText(rowY0 + shown * rowH + 6, "(showing first entries only)", HALEHOUND_GUNMETAL, 1);
        }

        int toggleY = SCREEN_HEIGHT - 110;
        int backY = SCREEN_HEIGHT - 60;
        irDrawButton(toggleY, 40, deleteMode ? "DELETE MODE: ON" : "DELETE MODE: OFF",
                     deleteMode ? HALEHOUND_HOTPINK : HALEHOUND_GUNMETAL);
        irDrawButton(backY, 40, "BACK", HALEHOUND_MAGENTA);

        bool actionTaken = false;
        while (!actionTaken) {
            touchButtonsUpdate();

            if (isBackButtonTapped() || isTouchInArea(15, backY, SCREEN_WIDTH - 30, 40)) {
                return;
            }
            if (isTouchInArea(15, toggleY, SCREEN_WIDTH - 30, 40)) {
                deleteMode = !deleteMode;
                waitForTouchRelease();
                actionTaken = true;
                break;
            }
            for (int i = 0; i < shown; i++) {
                int y = rowY0 + i * rowH;
                if (isTouchInArea(15, y, SCREEN_WIDTH - 30, rowH - 4)) {
                    waitForTouchRelease();
                    if (deleteMode) {
                        irDeleteSignal(i);
                    } else {
                        uint16_t buf[400];
                        uint16_t len = irLoadSignalData(i, buf, 400);
                        if (len > 0) {
                            irHardwareInit();
                            drawCenteredText(SCREEN_HEIGHT - 150, "TRANSMITTING...", HALEHOUND_GREEN, 1);
                            irsend->sendRaw(buf, len, IR_CARRIER_KHZ);
                            delay(300);
                        }
                    }
                    actionTaken = true;
                    break;
                }
            }
            delay(20);
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// ENTRY POINT
// ═══════════════════════════════════════════════════════════════════════════

void irRemoteScreen() {
    irInitSD();

    bool exitRequested = false;
    while (!exitRequested) {
        irDrawHeader(sdReady ? "Raw capture & replay" : "SD CARD NOT FOUND");

        int btnY1 = 130, btnY2 = 185, btnYBack = SCREEN_HEIGHT - 60;
        irDrawButton(btnY1, 44, "CAPTURE NEW SIGNAL", HALEHOUND_MAGENTA);
        irDrawButton(btnY2, 44, "SAVED SIGNALS", HALEHOUND_CYAN);
        irDrawButton(btnYBack, 40, "BACK", HALEHOUND_HOTPINK);

        bool picked = false;
        while (!picked) {
            touchButtonsUpdate();
            if (isBackButtonTapped() || isTouchInArea(15, btnYBack, SCREEN_WIDTH - 30, 40)) {
                exitRequested = true;
                picked = true;
                break;
            }
            if (sdReady && isTouchInArea(15, btnY1, SCREEN_WIDTH - 30, 44)) {
                waitForTouchRelease();
                irCaptureFlow();
                picked = true;
                break;
            }
            if (sdReady && isTouchInArea(15, btnY2, SCREEN_WIDTH - 30, 44)) {
                waitForTouchRelease();
                irListFlow();
                picked = true;
                break;
            }
            delay(20);
        }
    }
}

#endif // NMRF_HAT

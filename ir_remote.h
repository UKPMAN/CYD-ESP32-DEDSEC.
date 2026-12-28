#ifndef IR_REMOTE_H
#define IR_REMOTE_H

// ═══════════════════════════════════════════════════════════════════════════
// IR REMOTE — raw capture & replay via the NM-RF-HAT's onboard IR LED +
// 38kHz demodulator (DIP switch position 4).
//
// Hardware (confirmed from NM-Tech's own NM-RF-HAT manual):
//   IR TX pin = GPIO 22   (same physical pin used by CC1101_GDO0 / NRF24_CE —
//                          the hat's DIP switch reroutes it in hardware)
//   IR RX pin = GPIO 27   (same physical pin used by CC1101_CS / NRF24_CSN)
//
// Only built for the esp32-cyd-hat environment — no other board variant has
// this hardware wired up.
// ═══════════════════════════════════════════════════════════════════════════

#ifdef NMRF_HAT
void irRemoteScreen();
#endif

#endif // IR_REMOTE_H

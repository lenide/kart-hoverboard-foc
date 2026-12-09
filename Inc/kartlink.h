/**
  * KartLink v2 - matched protocol between the ESP32 "Kart OS" (>= 5.0) and this board.
  *
  * Command  ESP -> board, 12 bytes, every 20 ms:
  *   start 0xABCE | steer | speed | seq | flags | vlimRpm | crc16
  *   seq     : incremented by the ESP control loop for every frame (a frozen loop repeats it)
  *   flags   : KLF_ARMED (ESP is armed, otherwise the board forces 0 input),
  *             KLF_ESTOP (ESP requests the emergency stop, e.g. kill switch)
  *   vlimRpm : speed limit in wheel rpm, 0 = off (applied through the controller's n_max)
  *   crc16   : CRC-16/CCITT-FALSE over the first 10 bytes
  *
  * Feedback board -> ESP, 20 bytes, every 10 ms:
  *   start 0xABCE | speedR | speedL | batV | temp | iBat | seqEcho | state | cause | anomalies | errL | errR | crc16
  *
  * Watchdog: an anomaly is a missing command (KL_GAP_MS), a broken frame (length, start, CRC) or a sequence error
  * (lost or repeated frame). The watchdog is active while the last valid command was ARMED (disarmed the board
  * gets 0 input anyway). KL_ESTOP_ANOMALIES anomalies in a row -> emergency stop (latched): full brake against
  * the motion through the regen limiter. Release: KL_RELEASE_FRAMES clean frames in a row, then the ESP reports
  * armed OFF and afterwards armed ON with throttle at zero.
  */
#ifndef KARTLINK_H
#define KARTLINK_H

#include <stdint.h>
#include "config.h"

#ifdef KARTLINK_ENABLE

#define KL_START_FRAME      0xABCE

// Command flags
#define KLF_ARMED           0x01
#define KLF_ESTOP           0x02

// Feedback state bits
#define KLS_ESTOP           0x01    // emergency stop latched
#define KLS_ESTOP_BRAKING   0x02    // ... and still braking (wheels turning)
#define KLS_VLIM            0x04    // speed limit active (n_max below N_MOT_MAX)
#define KLS_REGEN_LIM       0x08    // regen limiter cuts the brake
#define KLS_DISSIPATE       0x10    // dissipative braking active
#define KLS_RELEASE_READY   0x20    // link clean long enough, waiting for arm OFF -> ON with throttle 0
#define KLS_IN_SERVICE      0x40    // watchdog active (last valid command was ARMED)
#define KLS_MOTORS_ON       0x80    // motors enabled

// Emergency stop causes
#define KL_CAUSE_NONE       0
#define KL_CAUSE_GAP        1       // command missing
#define KL_CAUSE_BADFRAME   2       // wrong length / start / CRC
#define KL_CAUSE_SEQ        3       // sequence error (lost or repeated frame)
#define KL_CAUSE_ESP        4       // requested by the ESP (kill switch)

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  speedR;      // [rpm]
  int16_t  speedL;      // [rpm]
  int16_t  batV;        // [V*100]
  int16_t  temp;        // [degC*10]
  int16_t  iBat;        // [A*100], + discharge / - charge
  uint8_t  seqEcho;     // last valid sequence number
  uint8_t  state;       // KLS_*
  uint8_t  cause;       // KL_CAUSE_* of the latched emergency stop (0 = none)
  uint8_t  anomalies;   // current run of consecutive anomalies
  uint8_t  errL;        // motor error codes (z_errCode)
  uint8_t  errR;
  uint16_t crc;
} KartFeedback;         // 20 bytes

uint16_t kl_crc16(const uint8_t *data, uint16_t len);

// Called from the UART receive interrupt
void     kl_rxBad(void);                                          // chunk with wrong length
uint8_t  kl_rxFrame(const void *cmdIn, int16_t *steer, int16_t *speed);   // 1 = valid command (outputs set)

// Called from the main loop every 5 ms
void     kl_tick(void);
uint8_t  kl_estopActive(void);
uint8_t  kl_state(void);           // KLS_ESTOP | KLS_RELEASE_READY | KLS_IN_SERVICE (rest added by main.c)
uint8_t  kl_cause(void);
uint8_t  kl_anomalies(void);
uint8_t  kl_seqEcho(void);
uint16_t kl_vlimRpm(void);         // 0 = no limit requested

#endif // KARTLINK_ENABLE
#endif // KARTLINK_H

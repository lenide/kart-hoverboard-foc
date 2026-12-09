/**
  * KartLink v2: command reception, watchdog and emergency-stop latch. See Inc/kartlink.h.
  * The brake itself and the speed limit are applied in main.c (they need the control loop variables).
  */
#include <stdlib.h>
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "config.h"
#include "kartlink.h"

#ifdef KARTLINK_ENABLE

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  steer;
  int16_t  speed;
  uint8_t  seq;
  uint8_t  flags;
  uint16_t vlimRpm;
  uint16_t crc;
} KartCommand;          // 12 bytes, identical to SerialCommand in util.h

// ---- written in the UART interrupt ----
static volatile uint8_t  klSeqLast    = 0;
static volatile uint8_t  klSeqValid   = 0;      // a valid frame has been received since power-on
static volatile uint32_t klLastGoodMs = 0;      // HAL tick of the last valid frame (or of the last counted gap)
static volatile uint8_t  klAnomRun    = 0;      // consecutive anomalies
static volatile uint16_t klCleanRun   = 0;      // consecutive clean frames
static volatile uint8_t  klAnomEvent  = 0;      // an anomaly happened since the last kl_tick()
static volatile uint8_t  klLastCause  = KL_CAUSE_NONE;
static volatile uint8_t  klFlags      = 0;
static volatile int16_t  klSpeedRaw   = 0;      // throttle as sent by the ESP (before gating)
static volatile uint16_t klVlim       = 0;
static volatile uint8_t  klInService  = 0;      // the last valid command was ARMED -> watchdog active.
                                                // Disarmed, the board already gets 0 input (coasting); a short ESP
                                                // freeze then (e.g. a flash write) must not cause a full brake.

// ---- main loop ----
static volatile uint8_t  klLatched    = 0;
static uint8_t           klCause      = KL_CAUSE_NONE;
static uint8_t           klArmOffSeen = 0;

uint16_t kl_crc16(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFF;                         // CRC-16/CCITT-FALSE, poly 0x1021
  while (len--) {
    crc ^= (uint16_t)(*data++) << 8;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void kl_anomaly(uint8_t cause) {           // interrupts must be off or we are in the UART interrupt
  if (klAnomRun < 255) { klAnomRun++; }
  klCleanRun  = 0;
  klAnomEvent = 1;
  klLastCause = cause;
}

void kl_rxBad(void) {
  kl_anomaly(KL_CAUSE_BADFRAME);
}

uint8_t kl_rxFrame(const void *cmdIn, int16_t *steer, int16_t *speed) {
  const KartCommand *c = (const KartCommand *)cmdIn;
  if (c->start != KL_START_FRAME || kl_crc16((const uint8_t *)c, sizeof(KartCommand) - 2) != c->crc) {
    kl_anomaly(KL_CAUSE_BADFRAME);
    return 0;
  }

  uint8_t seqOk = !klSeqValid || (uint8_t)(c->seq - klSeqLast) == 1;   // exactly the next one
  klSeqLast    = c->seq;
  klSeqValid   = 1;
  klLastGoodMs = HAL_GetTick();
  klFlags      = c->flags;
  klSpeedRaw   = c->speed;
  klVlim       = c->vlimRpm;
  klInService  = (c->flags & KLF_ARMED) ? 1 : 0;

  if (seqOk) {
    klAnomRun = 0;
    if (klCleanRun < 0xFFFF) { klCleanRun++; }
  } else {
    kl_anomaly(KL_CAUSE_SEQ);                     // lost frames or a frozen ESP control loop
  }

  if ((c->flags & KLF_ARMED) && !(c->flags & KLF_ESTOP) && !klLatched) {
    *steer = c->steer;
    *speed = c->speed;
  } else {
    *steer = 0;                                   // not armed / emergency stop: no driver input
    *speed = 0;
  }
  return 1;                                       // fresh, intact command -> resets the serial timeout
}

void kl_tick(void) {
  uint32_t now = HAL_GetTick();

  __disable_irq();
  if (klSeqValid && (now - klLastGoodMs) >= KL_GAP_MS) {
    klLastGoodMs = now;                           // every further KL_GAP_MS without a command = one more anomaly
    kl_anomaly(KL_CAUSE_GAP);
  }
  uint8_t  anomRun  = klAnomRun;
  uint8_t  anomEvt  = klAnomEvent;
  uint8_t  cause    = klLastCause;
  uint16_t clean    = klCleanRun;
  uint8_t  flags    = klFlags;
  int16_t  thr      = klSpeedRaw;
  uint8_t  service  = klInService;
  klAnomEvent = 0;
  __enable_irq();

  if (!klLatched) {
    if (service && anomRun >= KL_ESTOP_ANOMALIES) {
      klCause = cause;  klLatched = 1;  klArmOffSeen = 0;
    } else if ((flags & KLF_ESTOP) && anomRun == 0) {   // explicit request (kill switch): always, armed or not
      klCause = KL_CAUSE_ESP;  klLatched = 1;  klArmOffSeen = 0;
    }
    return;
  }

  // Latched: release only after KL_RELEASE_FRAMES clean frames, then arm OFF -> ON with throttle at zero.
  if (anomEvt) { klArmOffSeen = 0; }              // any anomaly restarts the whole release sequence
  if (clean < KL_RELEASE_FRAMES) { return; }
  if (!(flags & KLF_ARMED)) {
    klArmOffSeen = 1;                             // step 1: arm switch OFF seen on a clean link
  } else if (klArmOffSeen && !(flags & KLF_ESTOP) && abs(thr) < 50) {   // step 2: ON again, throttle at zero
    klLatched    = 0;
    klCause      = KL_CAUSE_NONE;
    klArmOffSeen = 0;
  }
}

uint8_t kl_estopActive(void) { return klLatched; }

uint8_t kl_state(void) {
  uint8_t s = 0;
  if (klLatched)   { s |= KLS_ESTOP; }
  if (klLatched && klCleanRun >= KL_RELEASE_FRAMES) { s |= KLS_RELEASE_READY; }
  if (klInService) { s |= KLS_IN_SERVICE; }
  return s;
}

uint8_t  kl_cause(void)     { return klCause; }
uint8_t  kl_anomalies(void) { return klAnomRun; }
uint8_t  kl_seqEcho(void)   { return klSeqLast; }
uint16_t kl_vlimRpm(void)   { return klLatched ? 0 : klVlim; }

#endif // KARTLINK_ENABLE

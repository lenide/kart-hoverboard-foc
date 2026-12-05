#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WebSocketsServer.h>
#include <SoftwareSerial.h>
#include <LittleFS.h>

// ============================================================================
// BOOT-SICHERE PIN-DEFINITIONEN (ESP8266 NodeMCU v3 / Wemos D1 Mini)
// ============================================================================
// Hardware UART0 (nach Serial.swap()):
//   RX = GPIO13 (D7) <- RadioMaster ER6 TX (416666 Baud CRSF)
// Hardware UART1 (Serial1):
//   TX = GPIO2  (D4) -> RadioMaster ER6 RX (416666 Baud CRSF Telemetry)
// SoftwareSerial (STM32/GD32 UART_R):
//   RX = GPIO14 (D5) <- Board TX (blau)
//   TX = GPIO12 (D6) -> Board RX (gruen)
// HINWEIS: GPIO15 (D8) bleibt unbeschaltet (Boot-Strapping-Pin)!
#define PIN_STM_RX      14  // D5 (GPIO14) <- Board TX
#define PIN_STM_TX      12  // D6 (GPIO12) -> Board RX
#define PIN_LED         16  // D0 (GPIO16, rote NodeMCU-LED, Active LOW)

#define CRSF_BAUD           416666
#define WEB_TIMEOUT_MS      350    // Web-Heartbeat
#define RC_CHAN_TIMEOUT_MS  400    // CRSF-Kanaele muessen frischer sein
#define STM_TIMEOUT_MS      600    // Board-Antwort

SoftwareSerial stmSerial;
ESP8266WebServer server(80);
WebSocketsServer webSocket(81);

// ============================================================================
// PROTOKOLL-STRUKTUREN (ROBODURDEN GEN2 22B/9B & EFERU FOC 18B/8B)
// ============================================================================
#define START_FRAME 0xABCD

enum ProtocolMode : uint8_t {
  PROTO_ROBO  = 0,  // RoboDurden Gen2.x: 22B RX (0xABCD), 9B TX ('/'), CRC16-XMODEM
  PROTO_EFERU = 1   // EFeru FOC:         18B RX (0xABCD), 8B TX (0xABCD), XOR
};

typedef struct __attribute__((packed)) {
  uint8_t  cStart;       // '/' = 0x2F
  int16_t  iSpeed;
  int16_t  iSteer;
  uint8_t  wStateMaster; // 1 = aktiv, 64 = Disable
  uint8_t  wStateSlave;  // 0
  uint16_t checksum;
} RoboCommand;

typedef struct __attribute__((packed)) {
  uint16_t cStart;       // 0xABCD
  int16_t  iSpeedL;      // 100 * km/h
  int16_t  iSpeedR;      // 100 * km/h
  uint16_t iVolt;        // 100 * V
  int16_t  iAmpL;        // 100 * A
  int16_t  iAmpR;        // 100 * A
  int32_t  iOdomL;       // hall steps
  int32_t  iOdomR;       // hall steps
  uint16_t checksum;
} RoboFeedback;

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  steer;
  int16_t  speed;
  uint16_t checksum;
} EferuCommand;

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  cmd1;
  int16_t  cmd2;
  int16_t  speedR_meas;
  int16_t  speedL_meas;
  int16_t  batVoltage;
  int16_t  boardTemp;
  uint16_t cmdLed;
  uint16_t checksum;
} EferuFeedback;

// WICHTIG: Diese Typen muessen VOR der ersten Funktion stehen, weil die Arduino-IDE
// automatisch Funktions-Prototypen an den Dateianfang setzt (sonst "does not name a type").
struct ProfileConfig {
  char     name[16];
  int16_t  maxSpeed;
  int16_t  maxSteer;
  uint8_t  thrExpo;
  uint8_t  steerExpo;
  uint16_t rampStep;
};

// Ein Frame wird nur EINMAL dekodiert
struct DecodedFrame {
  uint16_t checksum;
  float    volt;
  int16_t  aux;     // ROBO: Strom L (x100), EFERU: Boardtemp
  int16_t  spdL;
  int16_t  spdR;
  float    amp;
  float    tempC;
};

#define MAX_RX_FRAME_LEN 22

uint8_t  rxBuf[MAX_RX_FRAME_LEN];
uint8_t  lastFrameBuf[MAX_RX_FRAME_LEN] = {0};
uint8_t  lastFrameLen   = 22;
uint8_t  rxIdx          = 0;
uint8_t  prevByte       = 0;
bool     receivingFrame = false;
uint8_t  rawTail[8]     = {0};
uint32_t lastStmTxMs    = 0;
uint32_t lastStmByteMs  = 0;

// ============================================================================
// MULTI-CRC16 & CHECKSUM ENGINE
// ============================================================================
const char* CRC_MODE_NAMES[] = {
  "AUTO-DETECT",
  "EFERU XOR",
  "CRC16-MODBUS (LE)",
  "CRC16-ARC/IBM (LE)",
  "CRC16-CCITT-F (LE)",
  "CRC16-XMODEM (ROBO)",
  "CRC16-KERMIT (LE)",
  "CRC16-X25 (LE)",
  "CRC16-GENIBUS (LE)",
  "CRC16-MODBUS (PAY LE)",
  "CRC16-CCITT-F (PAY LE)",
  "CRC16-XMODEM (PAY LE)",
  "CRC16-MODBUS (BE)",
  "CRC16-CCITT-F (BE)",
  "CRC16-XMODEM (BE)",
  "EFERU ~XOR (INV)",
  "WORD SUM16"
};
#define CRC_MODE_COUNT 17

uint16_t crc16Reflected(const uint8_t *data, uint8_t len, uint16_t init, uint16_t poly, uint16_t xorOut) {
  uint16_t crc = init;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 1) crc = (crc >> 1) ^ poly;
      else         crc >>= 1;
    }
  }
  return crc ^ xorOut;
}

uint16_t crc16Normal(const uint8_t *data, uint8_t len, uint16_t init, uint16_t poly, uint16_t xorOut) {
  uint16_t crc = init;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= ((uint16_t)data[i] << 8);
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (crc << 1) ^ poly;
      else              crc <<= 1;
    }
  }
  return crc ^ xorOut;
}

// XOR / Summe ueber 16-Bit-Woerter (Little Endian) der Daten ohne Checksumme
static uint16_t wordXor(const uint8_t *f, uint8_t dataLen) {
  uint16_t x = 0;
  for (uint8_t i = 0; i + 1 < dataLen; i += 2) {
    x ^= (uint16_t)(f[i] | ((uint16_t)f[i + 1] << 8));
  }
  return x;
}

static uint16_t wordSum(const uint8_t *f, uint8_t dataLen) {
  uint16_t s = 0;
  for (uint8_t i = 0; i + 1 < dataLen; i += 2) {
    s += (uint16_t)(f[i] | ((uint16_t)f[i + 1] << 8));
  }
  return s;
}

uint16_t computeFrameChecksum(uint8_t mode, const uint8_t *frameBytes, uint8_t totalLen) {
  uint8_t dataLen = totalLen - 2;
  uint8_t payLen  = (totalLen > 4) ? (totalLen - 4) : dataLen;
  const uint8_t *pay = frameBytes + 2;

  switch (mode) {
    case 1:  return wordXor(frameBytes, dataLen);
    case 2:  return crc16Reflected(frameBytes, dataLen, 0xFFFF, 0xA001, 0x0000);
    case 3:  return crc16Reflected(frameBytes, dataLen, 0x0000, 0xA001, 0x0000);
    case 4:  return crc16Normal(frameBytes, dataLen, 0xFFFF, 0x1021, 0x0000);
    case 5:  return crc16Normal(frameBytes, dataLen, 0x0000, 0x1021, 0x0000);
    case 6:  return crc16Reflected(frameBytes, dataLen, 0x0000, 0x8408, 0x0000);
    case 7:  return crc16Reflected(frameBytes, dataLen, 0xFFFF, 0x8408, 0xFFFF);
    case 8:  return crc16Normal(frameBytes, dataLen, 0xFFFF, 0x1021, 0xFFFF);
    case 9:  return crc16Reflected(pay, payLen, 0xFFFF, 0xA001, 0x0000);
    case 10: return crc16Normal(pay, payLen, 0xFFFF, 0x1021, 0x0000);
    case 11: return crc16Normal(pay, payLen, 0x0000, 0x1021, 0x0000);
    case 12: return __builtin_bswap16(crc16Reflected(frameBytes, dataLen, 0xFFFF, 0xA001, 0x0000));
    case 13: return __builtin_bswap16(crc16Normal(frameBytes, dataLen, 0xFFFF, 0x1021, 0x0000));
    case 14: return __builtin_bswap16(crc16Normal(frameBytes, dataLen, 0x0000, 0x1021, 0x0000));
    case 15: return (uint16_t)~wordXor(frameBytes, dataLen);
    case 16: return wordSum(frameBytes, dataLen);
    default: return 0;
  }
}

// ============================================================================
// CRSF PROTOKOLL DEFINITIONEN (RadioMaster ER6)
// ============================================================================
#define CRSF_SYNC_BYTE              0xC8
#define CRSF_FRAMETYPE_BATTERY      0x08
#define CRSF_FRAMETYPE_LINK_STATS   0x14
#define CRSF_FRAMETYPE_RC_CHANNELS  0x16

uint8_t  crsfBuf[64];
uint8_t  crsfIdx = 0;
uint16_t rcChannels[16] = {1500,1500,1000,1500,1000,1000,1000,1000,1500,1500,1500,1500,1500,1500,1500,1500};

struct LinkStats {
  uint8_t  rssi1 = 0;
  uint8_t  rssi2 = 0;
  uint8_t  lq = 0;
  int8_t   snr = 0;
  uint8_t  rfMode = 0;
  uint8_t  txPower = 0;
  uint32_t lastChanMs = 0;
  uint32_t lastStatsMs = 0;
  uint32_t chanFrames = 0;
  uint32_t statsFrames = 0;
  uint32_t crcErrors = 0;
} linkStats;

// ============================================================================
// SYSTEM KONFIGURATION & PROFILE (Persistiert in LittleFS)
// HINWEIS: Struktur unveraendert gelassen -> bereits gespeicherte /cfg.bin bleibt gueltig
// ============================================================================
#define CFG_MAGIC 0x4B525430

enum ControlSource : uint8_t {
  SRC_RC  = 0,
  SRC_WEB = 1
};

struct SystemConfig {
  uint32_t magic          = CFG_MAGIC;

  // WLAN
  char     apSsid[24]     = "KART-TELEMETRY-OS";
  char     apPass[24]     = "kart1234";
  char     staSsid[32]    = "";
  char     staPass[32]    = "";

  // Steuerung & Mapping (Kanal-Index 0..15, 255 = Deaktiviert)
  uint8_t  ctrlSource     = SRC_RC;
  bool     autoSwitchRc   = true;
  uint8_t  chThr          = 2;     // CH3
  uint8_t  chSteer        = 0;     // CH1
  uint8_t  chArm          = 4;     // CH5
  uint8_t  chProfile      = 5;     // CH6
  uint8_t  chBrake        = 255;
  uint8_t  chReverse      = 255;

  bool     invThr         = false;
  bool     invSteer       = false;
  bool     invArm         = false;
  bool     thrBidirectional = false;
  uint16_t deadzoneUs     = 25;

  // Fahrzeug & Sensorik
  uint16_t wheelDiameterMm  = 267;
  float    voltCalib        = 1.00f;
  uint8_t  activeProfile    = 1;
  uint8_t  speedSteerReduce = 35;

  // UART & Protokoll Einstellungen
  uint8_t  protoMode        = PROTO_ROBO;
  uint32_t stmBaud          = 19200;
  uint16_t txIntervalMs     = 25;
  uint8_t  crcMode          = 5;
  bool     ignoreChecksum   = false;
  bool     pauseTx          = false;
  bool     showErrManual    = false;

  ProfileConfig profiles[3] = {
    {"ECO / INDOOR", 320,  350, 35, 30, 18},
    {"STREET SPORT", 680,  550, 25, 25, 32},
    {"TRACK MAX",    1000, 750, 15, 20, 55}
  };
} cfg;

// ============================================================================
// RUNTIME ZUSTAND & TELEMETRIE
// ============================================================================
enum ErrorCode : uint8_t {
  ERR_NONE          = 0, // E00
  ERR_STM_TIMEOUT   = 1, // E01
  ERR_STM_CHECKSUM  = 2, // E02
  ERR_WEB_TIMEOUT   = 3, // E03
  ERR_RC_FAILSAFE   = 4, // E04
  ERR_ARM_INTERLOCK = 5, // E05
  ERR_BAT_LOW       = 6, // E06
  ERR_BOARD_TEMP    = 7, // E07
  ERR_LOOPBACK_FAIL = 8  // E08
};

struct RuntimeState {
  uint8_t  activeErr       = ERR_NONE;
  bool     rcConnected     = false;
  bool     prevRcConnected = false;
  bool     rcArmed         = false;
  bool     armSwitchWasLow = false; // ARM-Schalter wurde seit (Re-)Connect einmal LOW gesehen

  bool     webArmed        = false;
  bool     webTimedOut     = false; // Heartbeat-Abriss im Web-Modus (E03, bis Neu-Arm)
  int16_t  webThrRaw       = 0;
  int16_t  webSteerRaw     = 0;
  uint32_t lastWebCmdMs    = 0;
  uint8_t  uiActiveTab     = 0;     // 0=Drive, 1=RC-Map, 2=Tuning, 3=Debug

  int16_t  targetSpeed     = 0;
  int16_t  targetSteer     = 0;
  int16_t  outSpeed        = 0;
  int16_t  outSteer        = 0;

  // Telemetrie
  float    voltageV        = 0.0f;
  float    minVoltageV     = 99.9f;
  uint8_t  batPercent      = 0;
  float    boardTempC      = 0.0f;
  float    ampTotal        = 0.0f;
  int16_t  rpmL            = 0;
  int16_t  rpmR            = 0;
  float    speedKmh        = 0.0f;
  float    peakSpeedKmh    = 0.0f;
  float    tripKm          = 0.0f;

  // Erweiterte UART-Diagnose
  uint8_t  detectedCrcMode = 5;
  uint32_t lastStmRxMs     = 0;
  uint32_t stmRxFrames     = 0;
  uint32_t stmChecksumErrs = 0;
  uint32_t stmHeaderHits   = 0;
  uint32_t stmShortFrames  = 0;
  uint32_t stmBytesTotal   = 0;
  uint32_t stmBytesPerSec  = 0;
  uint16_t stmFrameDtMs    = 0;
  uint16_t lastRxCrc       = 0;
  uint16_t lastCalcCrc     = 0;
  float    rawPreviewV     = 0.0f;
  int16_t  rawPreviewTemp  = 0;
  int16_t  rawPreviewRpmL  = 0;
  int16_t  rawPreviewRpmR  = 0;
  int8_t   loopbackResult  = -1;
} state;

// Gibt true zurueck, wenn der Motor aktuell freigegeben ist
static bool isArmed() {
  return (cfg.ctrlSource == SRC_RC) ? state.rcArmed : state.webArmed;
}

static ProfileConfig &activeProf() {
  return cfg.profiles[cfg.activeProfile > 2 ? 1 : cfg.activeProfile];
}

static void resetUartStats() {
  state.stmRxFrames     = 0;
  state.stmChecksumErrs = 0;
  state.stmHeaderHits   = 0;
  state.stmShortFrames  = 0;
  rxIdx          = 0;
  receivingFrame = false;
  prevByte       = 0;
}

void initStmSerial(uint32_t baud) {
  stmSerial.end();
  stmSerial.begin(baud, SWSERIAL_8N1, PIN_STM_RX, PIN_STM_TX, false, 256, 512);
  // WICHTIG: enableIntTx(true) verhindert 4.7ms cli()-Freezes fuer CRSF & WiFi!
  stmSerial.enableIntTx(true);
  rxIdx          = 0;
  receivingFrame = false;
  prevByte       = 0;
}

// ============================================================================
// CRC8 DVB-S2 (0xD5) FÜR CRSF
// ============================================================================
uint8_t crsfCrc8(const uint8_t *ptr, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= ptr[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x80) crc = (crc << 1) ^ 0xD5;
      else crc <<= 1;
    }
  }
  return crc;
}

// ============================================================================
// CRSF EMPFANG & BATTERIE-TELEMETRIE SENDEN
// ============================================================================
void parseCrsfChannels(const uint8_t *p) {
  uint32_t bitBuf = 0;
  uint8_t  bitsInBuf = 0;
  uint8_t  byteIdx = 0;

  for (uint8_t ch = 0; ch < 16; ch++) {
    while (bitsInBuf < 11) {
      bitBuf |= ((uint32_t)p[byteIdx++]) << bitsInBuf;
      bitsInBuf += 8;
    }
    uint16_t ticks = bitBuf & 0x07FF;
    bitBuf >>= 11;
    bitsInBuf -= 11;

    int32_t us = (((int32_t)ticks - 992) * 5) / 8 + 1500;
    if (us < 850) us = 850;
    if (us > 2150) us = 2150;
    rcChannels[ch] = (uint16_t)us;
  }
  linkStats.lastChanMs = millis();
  linkStats.chanFrames++;
}

void parseCrsfLinkStats(const uint8_t *p) {
  linkStats.rssi1       = p[0];
  linkStats.rssi2       = p[1];
  linkStats.lq          = p[2];
  linkStats.snr         = (int8_t)p[3];
  linkStats.rfMode      = p[5];
  linkStats.txPower     = p[6];
  linkStats.lastStatsMs = millis();
  linkStats.statsFrames++;
}

static inline bool isCrsfSync(uint8_t b) {
  return b == CRSF_SYNC_BYTE || b == 0xEA || b == 0xEE;
}

static void crsfDrop(uint8_t n) {
  if (n >= crsfIdx) { crsfIdx = 0; return; }
  memmove(crsfBuf, crsfBuf + n, crsfIdx - n);
  crsfIdx -= n;
}

// Robuster Parser: bei Fehler wird nur 1 Byte verworfen und im Rest des Puffers
// nach dem naechsten gueltigen Frame gesucht (kein Frame-Verlust nach Stoerung)
static void crsfProcessBuffer() {
  while (crsfIdx > 0) {
    if (!isCrsfSync(crsfBuf[0])) { crsfDrop(1); continue; }
    if (crsfIdx < 2) return;

    uint8_t len = crsfBuf[1];
    if (len < 2 || len > 62) { crsfDrop(1); continue; }

    uint8_t total = len + 2;
    if (crsfIdx < total) return;

    if (crsfCrc8(&crsfBuf[2], len - 1) == crsfBuf[total - 1]) {
      uint8_t type = crsfBuf[2];
      if (type == CRSF_FRAMETYPE_RC_CHANNELS && len >= 24) {
        parseCrsfChannels(&crsfBuf[3]);
      } else if (type == CRSF_FRAMETYPE_LINK_STATS && len >= 12) {
        parseCrsfLinkStats(&crsfBuf[3]);
      }
      crsfDrop(total);
    } else {
      linkStats.crcErrors++;
      crsfDrop(1);
    }
  }
}

void pollCrsfUart() {
  uint8_t maxRead = 64;
  while (Serial.available() && maxRead--) {
    if (crsfIdx >= sizeof(crsfBuf)) crsfIdx = 0; // Sicherheitsnetz
    crsfBuf[crsfIdx++] = (uint8_t)Serial.read();
    crsfProcessBuffer();
  }
}

void sendCrsfBatteryTelemetry() {
  uint16_t volt100mV = (uint16_t)(state.voltageV * 10.0f + 0.5f);
  uint16_t curr100mA = (uint16_t)(max(0.0f, state.ampTotal) * 10.0f + 0.5f);
  uint32_t capMah    = 0;

  uint8_t pkt[12];
  pkt[0]  = CRSF_SYNC_BYTE;
  pkt[1]  = 10;
  pkt[2]  = CRSF_FRAMETYPE_BATTERY;
  pkt[3]  = (volt100mV >> 8) & 0xFF;
  pkt[4]  = volt100mV & 0xFF;
  pkt[5]  = (curr100mA >> 8) & 0xFF;
  pkt[6]  = curr100mA & 0xFF;
  pkt[7]  = (capMah >> 16) & 0xFF;
  pkt[8]  = (capMah >> 8) & 0xFF;
  pkt[9]  = capMah & 0xFF;
  pkt[10] = state.batPercent;
  pkt[11] = crsfCrc8(&pkt[2], 9);

  Serial1.write(pkt, sizeof(pkt));
}

// ============================================================================
// STM32 / GD32 UART KOMMUNIKATION & TELEMETRIE
// ============================================================================
void pushRawByte(uint8_t b) {
  memmove(rawTail, rawTail + 1, 7);
  rawTail[7] = b;
}

uint8_t getActiveTxCrcMode() {
  if (cfg.crcMode > 0 && cfg.crcMode < CRC_MODE_COUNT) return cfg.crcMode;
  if (state.detectedCrcMode > 0 && state.detectedCrcMode < CRC_MODE_COUNT) return state.detectedCrcMode;
  return (cfg.protoMode == PROTO_ROBO) ? 5 : 1;
}

void sendStmCommand(int16_t steer, int16_t speed) {
  if (cfg.pauseTx) return;
  uint8_t mode = getActiveTxCrcMode();

  if (cfg.protoMode == PROTO_ROBO) {
    RoboCommand cmd;
    cmd.cStart       = '/';
    cmd.iSpeed       = speed;
    cmd.iSteer       = steer;
    cmd.wStateMaster = isArmed() ? 1 : 64;
    cmd.wStateSlave  = 0;
    cmd.checksum     = computeFrameChecksum(mode, (uint8_t *)&cmd, sizeof(RoboCommand));
    stmSerial.write((uint8_t *)&cmd, sizeof(RoboCommand));
  } else {
    EferuCommand cmd;
    cmd.start    = START_FRAME;
    cmd.steer    = steer;
    cmd.speed    = speed;
    cmd.checksum = computeFrameChecksum(mode, (uint8_t *)&cmd, sizeof(EferuCommand));
    stmSerial.write((uint8_t *)&cmd, sizeof(EferuCommand));
  }
  lastStmTxMs = millis();
}

static void decodeFrame(const uint8_t *buf, DecodedFrame &o) {
  if (cfg.protoMode == PROTO_ROBO) {
    RoboFeedback f;
    memcpy(&f, buf, sizeof(RoboFeedback));
    o.checksum = f.checksum;
    o.volt     = (f.iVolt / 100.0f) * cfg.voltCalib;
    o.aux      = f.iAmpL;
    o.spdL     = f.iSpeedL;
    o.spdR     = f.iSpeedR;
    o.amp      = (f.iAmpL + f.iAmpR) / 100.0f;
    o.tempC    = 0.0f;
  } else {
    EferuFeedback f;
    memcpy(&f, buf, sizeof(EferuFeedback));
    o.checksum = f.checksum;
    o.volt     = (f.batVoltage / 100.0f) * cfg.voltCalib;
    o.aux      = f.boardTemp;
    o.spdL     = f.speedL_meas;
    o.spdR     = f.speedR_meas;
    o.amp      = 0.0f;
    o.tempC    = (f.boardTemp > 120) ? (f.boardTemp / 10.0f) : (float)f.boardTemp;
  }
}

static bool verifyStmChecksum(uint8_t len, uint16_t rxCrc) {
  uint8_t defaultMode = (cfg.protoMode == PROTO_ROBO) ? 5 : 1;

  if (cfg.crcMode != 0) {
    uint16_t c = computeFrameChecksum(cfg.crcMode, rxBuf, len);
    state.lastCalcCrc = c;
    return c == rxCrc;
  }

  // AUTO-DETECT: zuerst den zuletzt erkannten Modus, dann alle durchprobieren
  if (state.detectedCrcMode > 0) {
    uint16_t c = computeFrameChecksum(state.detectedCrcMode, rxBuf, len);
    state.lastCalcCrc = c;
    if (c == rxCrc) return true;
  }
  for (uint8_t m = 1; m < CRC_MODE_COUNT; m++) {
    uint16_t c = computeFrameChecksum(m, rxBuf, len);
    if (m == defaultMode) state.lastCalcCrc = c;
    if (c == rxCrc) {
      state.detectedCrcMode = m;
      state.lastCalcCrc     = c;
      return true;
    }
  }
  return false;
}

static void handleStmFrame(uint8_t len) {
  memcpy(lastFrameBuf, rxBuf, len);

  DecodedFrame d;
  decodeFrame(rxBuf, d);
  state.rawPreviewV    = d.volt;
  state.rawPreviewTemp = d.aux;
  state.rawPreviewRpmL = d.spdL;
  state.rawPreviewRpmR = d.spdR;
  state.lastRxCrc      = d.checksum;

  bool crcOk = verifyStmChecksum(len, d.checksum);

  uint32_t rxNow = millis();
  if (state.lastStmRxMs > 0) {
    state.stmFrameDtMs = (uint16_t)min((uint32_t)9999, rxNow - state.lastStmRxMs);
  }

  if (!(crcOk || cfg.ignoreChecksum)) {
    state.stmChecksumErrs++;
    return;
  }

  state.lastStmRxMs = rxNow;
  state.stmRxFrames++;

  state.voltageV = d.volt;
  if (state.voltageV > 15.0f && state.voltageV < state.minVoltageV) {
    state.minVoltageV = state.voltageV;
  }
  float pct = ((state.voltageV - 30.0f) / 12.0f) * 100.0f;
  state.batPercent = (uint8_t)constrain((int)pct, 0, 100);

  state.boardTempC = d.tempC;
  state.ampTotal   = d.amp;
  state.rpmL       = d.spdL;
  state.rpmR       = d.spdR;

  float avg = (abs(d.spdL) + abs(d.spdR)) * 0.5f;
  if (cfg.protoMode == PROTO_ROBO) {
    state.speedKmh = avg / 100.0f;
  } else {
    float circM    = (cfg.wheelDiameterMm / 1000.0f) * 3.14159f;
    state.speedKmh = (avg * circM * 60.0f) / 1000.0f;
  }

  if (state.speedKmh > state.peakSpeedKmh) {
    state.peakSpeedKmh = state.speedKmh;
  }

  if ((rxNow - lastStmTxMs) >= cfg.txIntervalMs) {
    sendStmCommand(state.outSteer, state.outSpeed);
  }
}

void pollStmUart() {
  uint32_t now = millis();
  const uint8_t expectedLen = (cfg.protoMode == PROTO_ROBO) ? sizeof(RoboFeedback) : sizeof(EferuFeedback);
  lastFrameLen = expectedLen;

  if (receivingFrame && (now - lastStmByteMs) > 35) {
    state.stmShortFrames++;
    receivingFrame = false;
    rxIdx          = 0;
    prevByte       = 0;
  }

  uint8_t maxRead = 48;
  while (stmSerial.available() && maxRead--) {
    uint8_t b = stmSerial.read();
    lastStmByteMs = millis();
    state.stmBytesTotal++;
    pushRawByte(b);

    if (!receivingFrame) {
      uint16_t startWord = ((uint16_t)b << 8) | prevByte;
      if (startWord == START_FRAME) {
        rxBuf[0]       = prevByte;
        rxBuf[1]       = b;
        rxIdx          = 2;
        receivingFrame = true;
        prevByte       = 0;
        state.stmHeaderHits++;
      } else {
        prevByte = b;
      }
      continue;
    }

    rxBuf[rxIdx++] = b;

    if (rxIdx >= expectedLen) {
      handleStmFrame(expectedLen);
      rxIdx          = 0;
      receivingFrame = false;
      prevByte       = 0;
    }
  }
}

void runUartLoopbackTest() {
  if (isArmed()) return; // Nie waehrend der Fahrt die TX-Leitung zum Board toggeln

  stmSerial.end();
  pinMode(PIN_STM_TX, OUTPUT);
  pinMode(PIN_STM_RX, INPUT);

  bool ok = true;
  digitalWrite(PIN_STM_TX, HIGH);
  delayMicroseconds(50);
  if (digitalRead(PIN_STM_RX) != HIGH) ok = false;

  digitalWrite(PIN_STM_TX, LOW);
  delayMicroseconds(50);
  if (digitalRead(PIN_STM_RX) != LOW) ok = false;

  initStmSerial(cfg.stmBaud);
  state.loopbackResult = ok ? 1 : 0;
}

// ============================================================================
// STEUERUNG, AUTO-SWITCH, EXPO, FAILSAFE & FEHLERLOGIK
// ============================================================================
float applyExpo(float normVal, uint8_t expoPct) {
  float e = constrain(expoPct, 0, 85) / 100.0f;
  return (1.0f - e) * normVal + e * normVal * normVal * normVal;
}

float mapChannelNorm(uint8_t chIdx, bool bidirectional, bool invert) {
  if (chIdx >= 16) return 0.0f;
  int32_t us = rcChannels[chIdx];
  float val = 0.0f;

  if (bidirectional) {
    int32_t diff = us - 1500;
    if (abs(diff) <= cfg.deadzoneUs) return 0.0f;
    if (diff > 0) val = (float)(diff - cfg.deadzoneUs) / (500.0f - cfg.deadzoneUs);
    else          val = (float)(diff + cfg.deadzoneUs) / (500.0f - cfg.deadzoneUs);
  } else {
    int32_t diff = us - 1000;
    if (diff <= cfg.deadzoneUs) return 0.0f;
    val = (float)(diff - cfg.deadzoneUs) / (1000.0f - cfg.deadzoneUs);
  }

  val = constrain(val, -1.0f, 1.0f);
  return invert ? -val : val;
}

void updateControlAndFailsafe(float dtSec) {
  uint32_t now = millis();

  if (state.speedKmh > 0.3f) {
    state.tripKm += (state.speedKmh * dtSec) / 3600.0f;
  }

  // ---------------- RC-Link-Bewertung ----------------
  bool chanAlive      = (linkStats.lastChanMs > 0) && ((now - linkStats.lastChanMs) < RC_CHAN_TIMEOUT_MS);
  bool statsFresh     = (linkStats.lastStatsMs > 0) && ((now - linkStats.lastStatsMs) < 1200);
  bool linkQualityOk  = !statsFresh || (linkStats.lq > 0);
  bool thrFailsafeLow = (cfg.chThr < 16) && (rcChannels[cfg.chThr] < 960);

  state.rcConnected = chanAlive && linkQualityOk && !thrFailsafeLow;

  // Bei JEDEM (Re-)Connect muss der ARM-Schalter erst wieder LOW gesehen werden
  // (vorher nur bei aktivem Auto-Switch -> Gefahr von Vollgas nach Link-Wiederkehr)
  if (state.rcConnected && !state.prevRcConnected) {
    state.armSwitchWasLow = false;
    if (cfg.autoSwitchRc) {
      cfg.ctrlSource    = SRC_RC;
      state.webArmed    = false;
      state.webTimedOut = false;
      state.webThrRaw   = 0;
      state.webSteerRaw = 0;
    }
  }
  state.prevRcConnected = state.rcConnected;

  if (cfg.ctrlSource == SRC_RC && state.rcConnected && cfg.chProfile < 16) {
    uint16_t pUs = rcChannels[cfg.chProfile];
    if (pUs < 1300)      cfg.activeProfile = 0;
    else if (pUs < 1700) cfg.activeProfile = 1;
    else                 cfg.activeProfile = 2;
  }

  // ---------------- ARM-Logik (RC) ----------------
  // Scharf schalten nur: verbunden + ARM-Schalter HIGH + vorher LOW gesehen + Gas = 0
  bool rawArmHigh = false;
  if (state.rcConnected && cfg.chArm < 16) {
    uint16_t aUs = rcChannels[cfg.chArm];
    rawArmHigh = cfg.invArm ? (aUs < 1300) : (aUs > 1700);
  }

  float rawThrCheck = state.rcConnected ? mapChannelNorm(cfg.chThr, cfg.thrBidirectional, cfg.invThr) : 0.0f;
  bool  thrIsZero   = (fabsf(rawThrCheck) < 0.04f);

  if (!state.rcConnected) {
    state.rcArmed = false;
  } else if (!rawArmHigh) {
    state.rcArmed         = false;
    state.armSwitchWasLow = true;
  } else if (!state.rcArmed && state.armSwitchWasLow && thrIsZero) {
    state.rcArmed = true;
  }

  // ---------------- Sollwerte ----------------
  ProfileConfig &prof = activeProf();
  float normThr = 0.0f;
  float normStr = 0.0f;
  bool  brakeActive = false;

  if (cfg.ctrlSource == SRC_RC) {
    if (state.rcConnected && state.rcArmed) {
      normThr = mapChannelNorm(cfg.chThr, cfg.thrBidirectional, cfg.invThr);
      normStr = mapChannelNorm(cfg.chSteer, true, cfg.invSteer);

      if (!cfg.thrBidirectional && cfg.chReverse < 16 && rcChannels[cfg.chReverse] > 1700) {
        normThr = -normThr;
      }
      if (cfg.chBrake < 16 && rcChannels[cfg.chBrake] > 1700) {
        brakeActive = true;
      }
    }
  } else {
    // Web-Heartbeat abgerissen -> sofort entschaerfen (auch das ROBO-Enable-Flag!)
    if (state.webArmed && (now - state.lastWebCmdMs) >= WEB_TIMEOUT_MS) {
      state.webArmed    = false;
      state.webTimedOut = true;
      state.webThrRaw   = 0;
      state.webSteerRaw = 0;
    }
    if (state.webArmed) {
      normThr = constrain(state.webThrRaw / 1000.0f, -1.0f, 1.0f);
      normStr = constrain(state.webSteerRaw / 1000.0f, -1.0f, 1.0f);
    }
  }

  if (brakeActive) normThr = 0.0f;

  normThr = applyExpo(normThr, prof.thrExpo);
  normStr = applyExpo(normStr, prof.steerExpo);

  float speedRatio = fabsf(normThr);
  float steerScale = 1.0f - (speedRatio * (cfg.speedSteerReduce / 100.0f));
  normStr *= steerScale;

  state.targetSpeed = (int16_t)(normThr * prof.maxSpeed);
  state.targetSteer = (int16_t)(normStr * prof.maxSteer);

  int16_t stepUp   = prof.rampStep;
  int16_t stepDown = prof.rampStep * 2;

  if (state.outSpeed < state.targetSpeed) {
    int16_t step = (state.outSpeed < 0) ? stepDown : stepUp;
    state.outSpeed = min((int16_t)(state.outSpeed + step), state.targetSpeed);
  } else if (state.outSpeed > state.targetSpeed) {
    int16_t step = (state.outSpeed > 0) ? stepDown : stepUp;
    state.outSpeed = max((int16_t)(state.outSpeed - step), state.targetSpeed);
  }

  state.outSteer = state.targetSteer;

  // ---------------- Fehlerlogik ----------------
  uint8_t err = ERR_NONE;
  if (state.loopbackResult == 0) {
    err = ERR_LOOPBACK_FAIL;
  } else if (state.voltageV > 10.0f && state.voltageV < 31.5f) {
    err = ERR_BAT_LOW;
  } else if (state.boardTempC > 65.0f) {
    err = ERR_BOARD_TEMP;
  } else if (cfg.ctrlSource == SRC_RC && !state.rcConnected && (linkStats.chanFrames > 0 || linkStats.statsFrames > 0)) {
    err = ERR_RC_FAILSAFE;
  } else if (cfg.ctrlSource == SRC_RC && rawArmHigh && !state.rcArmed) {
    err = ERR_ARM_INTERLOCK;
  } else if (cfg.ctrlSource == SRC_WEB && state.webTimedOut) {
    err = ERR_WEB_TIMEOUT;
  } else if (state.stmRxFrames > 0 && (now - state.lastStmRxMs) > STM_TIMEOUT_MS) {
    err = ERR_STM_TIMEOUT;
  } else if (state.stmChecksumErrs > 5 && state.stmRxFrames == 0) {
    err = ERR_STM_CHECKSUM;
  }
  state.activeErr = err;
}

// ============================================================================
// PERSISTENZ (LITTLEFS) - verzoegertes Speichern, nie waehrend ARMED
// ============================================================================
static bool     cfgDirty      = false;
static uint32_t cfgDirtyMs    = 0;
static uint32_t lastSavedHash = 0;

static uint32_t cfgHash() {
  const uint8_t *p = (const uint8_t *)&cfg;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < sizeof(cfg); i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

// Aenderungen werden gesammelt und ~1 s spaeter geschrieben (schont den Flash und
// blockiert die Loop nicht mitten in einer Eingabe). Waehrend ARMED wird gewartet.
static void markConfigDirty() {
  cfgDirty   = true;
  cfgDirtyMs = millis();
}

static void writeConfig() {
  cfg.magic = CFG_MAGIC;
  uint32_t h = cfgHash();
  if (h == lastSavedHash) return;       // nichts geaendert -> kein Flash-Write

  File f = LittleFS.open("/cfg.bin", "w");
  if (!f) return;
  size_t n = f.write((uint8_t *)&cfg, sizeof(SystemConfig));
  f.close();
  if (n == sizeof(SystemConfig)) lastSavedHash = h;
}

static void handleConfigSave(uint32_t now) {
  if (!cfgDirty) return;
  if ((now - cfgDirtyMs) < 1000) return;
  if (isArmed()) return;
  writeConfig();
  cfgDirty = false;
}

static uint8_t sanitizeCh(int v, bool allowOff, uint8_t fallback) {
  if (v >= 0 && v < 16) return (uint8_t)v;
  return allowOff ? 255 : fallback;
}

static void sanitizeConfig() {
  cfg.apSsid[sizeof(cfg.apSsid) - 1]   = '\0';
  cfg.apPass[sizeof(cfg.apPass) - 1]   = '\0';
  cfg.staSsid[sizeof(cfg.staSsid) - 1] = '\0';
  cfg.staPass[sizeof(cfg.staPass) - 1] = '\0';

  cfg.stmBaud      = constrain(cfg.stmBaud, 9600UL, 250000UL);
  cfg.txIntervalMs = constrain(cfg.txIntervalMs, (uint16_t)10, (uint16_t)200);
  if (cfg.crcMode >= CRC_MODE_COUNT)   cfg.crcMode = 5;
  if (cfg.protoMode > PROTO_EFERU)     cfg.protoMode = PROTO_ROBO;
  if (cfg.ctrlSource > SRC_WEB)        cfg.ctrlSource = SRC_RC;
  if (cfg.activeProfile > 2)           cfg.activeProfile = 1;

  cfg.chThr     = sanitizeCh(cfg.chThr,     false, 2);
  cfg.chSteer   = sanitizeCh(cfg.chSteer,   false, 0);
  cfg.chArm     = sanitizeCh(cfg.chArm,     false, 4);
  cfg.chProfile = sanitizeCh(cfg.chProfile, true,  255);
  cfg.chBrake   = sanitizeCh(cfg.chBrake,   true,  255);
  cfg.chReverse = sanitizeCh(cfg.chReverse, true,  255);

  cfg.deadzoneUs        = constrain(cfg.deadzoneUs, (uint16_t)0, (uint16_t)150);
  cfg.wheelDiameterMm   = constrain(cfg.wheelDiameterMm, (uint16_t)100, (uint16_t)600);
  cfg.speedSteerReduce  = constrain(cfg.speedSteerReduce, (uint8_t)0, (uint8_t)80);
  if (!(cfg.voltCalib >= 0.80f && cfg.voltCalib <= 1.20f)) cfg.voltCalib = 1.00f;

  for (uint8_t i = 0; i < 3; i++) {
    ProfileConfig &p = cfg.profiles[i];
    p.name[sizeof(p.name) - 1] = '\0';
    p.maxSpeed  = constrain(p.maxSpeed, (int16_t)50, (int16_t)1000);
    p.maxSteer  = constrain(p.maxSteer, (int16_t)50, (int16_t)1000);
    p.thrExpo   = constrain(p.thrExpo,   (uint8_t)0, (uint8_t)80);
    p.steerExpo = constrain(p.steerExpo, (uint8_t)0, (uint8_t)80);
    p.rampStep  = constrain(p.rampStep, (uint16_t)2, (uint16_t)500);
  }
}

void loadConfig() {
  if (LittleFS.exists("/cfg.bin")) {
    File f = LittleFS.open("/cfg.bin", "r");
    if (f && f.size() == sizeof(SystemConfig)) {
      SystemConfig tmp;
      size_t n = f.read((uint8_t *)&tmp, sizeof(SystemConfig));
      if (n == sizeof(SystemConfig) && tmp.magic == CFG_MAGIC) {
        cfg = tmp;
      }
    }
    if (f) f.close();
  }
  sanitizeConfig();
  lastSavedHash = cfgHash();
}

// ============================================================================
// INDUSTRIAL / MOTORSPORT WEB-INTERFACE (60 FPS GPU-INTERPOLATION)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>KART // TELEMETRY &amp; CONTROL</title>
<style>
  :root {
    --bg: #0d0f12;
    --surface: #15181e;
    --surface-2: #1c2028;
    --border: #2a303c;
    --text: #e6e9ef;
    --muted: #8690a2;
    --accent: #f59e0b;
    --ok: #10b981;
    --err: #ef4444;
    --info: #38bdf8;
    --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    --sans: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; }
  body {
    background: var(--bg);
    color: var(--text);
    font-family: var(--sans);
    font-size: 13px;
    line-height: 1.4;
    -webkit-user-select: none;
    user-select: none;
  }
  /* Eingabefelder muessen auswaehlbar bleiben (iOS-Safari blockiert sie sonst) */
  input, select { -webkit-user-select: text; user-select: text; }
  .mono { font-family: var(--mono); font-variant-numeric: tabular-nums; }

  header {
    background: var(--surface);
    border-bottom: 1px solid var(--border);
    padding: 8px 12px;
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    position: sticky;
    top: 0;
    z-index: 50;
  }
  .brand { font-weight: 700; letter-spacing: 0.08em; font-size: 12px; color: var(--muted); }
  .brand span { color: var(--text); }
  .badges { display: flex; gap: 6px; flex-wrap: wrap; }
  .badge {
    font-family: var(--mono);
    font-size: 11px;
    padding: 2px 6px;
    border: 1px solid var(--border);
    background: var(--bg);
    color: var(--muted);
  }
  .badge.ok { border-color: var(--ok); color: var(--ok); }
  .badge.warn { border-color: var(--accent); color: var(--accent); }
  .badge.err { border-color: var(--err); color: var(--err); background: rgba(239,68,68,0.12); }

  nav {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    background: var(--surface);
    border-bottom: 1px solid var(--border);
  }
  nav button {
    background: transparent;
    border: none;
    border-right: 1px solid var(--border);
    border-bottom: 2px solid transparent;
    color: var(--muted);
    padding: 10px 4px;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.06em;
    cursor: pointer;
  }
  nav button:last-child { border-right: none; }
  nav button.active {
    color: var(--text);
    background: var(--surface-2);
    border-bottom-color: var(--accent);
  }

  main { max-width: 720px; margin: 0 auto; padding: 10px; display: flex; flex-direction: column; gap: 10px; }
  .page { display: none; flex-direction: column; gap: 10px; }
  .page.active { display: flex; }

  .card {
    background: var(--surface);
    border: 1px solid var(--border);
    padding: 10px 12px;
  }
  .card-head {
    display: flex;
    justify-content: space-between;
    align-items: center;
    border-bottom: 1px solid var(--border);
    padding-bottom: 6px;
    margin-bottom: 10px;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.07em;
    color: var(--muted);
    text-transform: uppercase;
  }

  #errWindow {
    display: none;
    border: 1px solid var(--err);
    background: #1a1114;
  }
  #errWindow .card-head { border-bottom-color: rgba(239,68,68,0.35); color: var(--err); }
  .err-grid { display: grid; grid-template-columns: 1fr; gap: 4px; }
  .err-row {
    display: flex;
    justify-content: space-between;
    padding: 4px 6px;
    font-family: var(--mono);
    font-size: 11px;
    background: rgba(0,0,0,0.25);
    color: var(--muted);
  }
  .err-row.triggered {
    background: rgba(239,68,68,0.22);
    color: #fff;
    border-left: 3px solid var(--err);
    font-weight: 700;
  }

  .seg-group {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    border: 1px solid var(--border);
    background: var(--bg);
  }
  .seg-btn {
    background: transparent;
    border: none;
    border-right: 1px solid var(--border);
    color: var(--muted);
    padding: 12px 8px;
    font-size: 12px;
    font-weight: 700;
    letter-spacing: 0.05em;
    cursor: pointer;
  }
  .seg-btn:last-child { border-right: none; }
  .seg-btn.active { background: var(--accent); color: #000; }

  .kpi-grid {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 6px;
  }
  @media (max-width: 480px) { .kpi-grid { grid-template-columns: repeat(2, 1fr); } }
  .kpi {
    background: var(--bg);
    border: 1px solid var(--border);
    padding: 8px;
  }
  .kpi-label { font-size: 10px; color: var(--muted); letter-spacing: 0.05em; }
  .kpi-val { font-family: var(--mono); font-size: 20px; font-weight: 700; margin-top: 2px; }
  .kpi-sub { font-family: var(--mono); font-size: 10px; color: var(--muted); }

  .bar-wrap { margin-top: 6px; }
  .bar-meta { display: flex; justify-content: space-between; font-family: var(--mono); font-size: 11px; margin-bottom: 3px; }
  .bar-track {
    height: 12px;
    background: var(--bg);
    border: 1px solid var(--border);
    position: relative;
    overflow: hidden;
  }
  .bar-center { position: absolute; left: 50%; top: 0; bottom: 0; width: 1px; background: var(--muted); opacity: 0.6; z-index: 2; }
  .bar-fill {
    position: absolute;
    left: 50%;
    top: 0;
    bottom: 0;
    width: 50%;
    background: var(--info);
    transform-origin: left center;
    transform: scaleX(0);
    will-change: transform;
  }

  .pad-area {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
    margin-top: 8px;
  }
  .touch-box {
    height: 165px;
    background: var(--bg);
    border: 1px solid var(--border);
    position: relative;
    touch-action: none;
    display: flex;
    align-items: center;
    justify-content: center;
    color: var(--muted);
    font-family: var(--mono);
    font-size: 11px;
  }
  .touch-box.disabled { opacity: 0.35; pointer-events: none; }
  .knob {
    width: 28px; height: 28px;
    border: 2px solid var(--accent);
    background: rgba(245,158,11,0.2);
    position: absolute;
    left: 50%; top: 50%;
    margin: -14px 0 0 -14px;
    transform: translate(0, 0);
    pointer-events: none;
    will-change: transform;
  }

  .row {
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 7px 0;
    border-bottom: 1px solid var(--border);
    gap: 10px;
  }
  .row:last-child { border-bottom: none; }
  .hex-dump {
    background: var(--bg);
    border: 1px solid var(--border);
    padding: 6px 8px;
    font-family: var(--mono);
    font-size: 11px;
    color: var(--info);
    word-break: break-all;
    margin-top: 4px;
  }
  select, input[type="number"], input[type="text"], input[type="password"] {
    background: var(--bg);
    border: 1px solid var(--border);
    color: var(--text);
    padding: 5px 8px;
    font-family: var(--mono);
    font-size: 12px;
  }
  .btn {
    background: var(--surface-2);
    border: 1px solid var(--border);
    color: var(--text);
    padding: 8px 12px;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.05em;
    cursor: pointer;
  }
  .btn.primary { background: var(--accent); border-color: var(--accent); color: #000; }
  .btn.danger { border-color: var(--err); color: var(--err); }
  .btn.armed { background: var(--ok); border-color: var(--ok); color: #000; }

  .ch-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px; }
  .ch-item { background: var(--bg); border: 1px solid var(--border); padding: 5px 7px; }
  .ch-top { display: flex; justify-content: space-between; font-family: var(--mono); font-size: 11px; margin-bottom: 3px; }
  .ch-bar { height: 5px; background: var(--surface-2); position: relative; overflow: hidden; }
  .ch-bar div { height: 100%; width: 100%; background: var(--ok); transform-origin: left center; transform: scaleX(0.5); will-change: transform; }
</style>
</head>
<body>

<header>
  <div class="brand">KART<span>OS</span> // v3.1</div>
  <div class="badges">
    <span id="bWs" class="badge">WS: --</span>
    <span id="bRc" class="badge">ELRS: --</span>
    <span id="bStm" class="badge">BOARD: --</span>
    <span id="bArm" class="badge">SAFE</span>
  </div>
</header>

<nav>
  <button class="active" onclick="showTab('drive', 0, this)">DRIVE</button>
  <button onclick="showTab('rcmap', 1, this)">RC-MAP</button>
  <button onclick="showTab('tuning', 2, this)">TUNING</button>
  <button onclick="showTab('debug', 3, this)">DEBUG</button>
</nav>

<main>
  <!-- EXTRA ERROR WINDOW -->
  <section id="errWindow" class="card">
    <div class="card-head">
      <span>DIAGNOSE / ERROR CODES (E00-E08)</span>
      <span id="errWinTag" class="mono">STANDBY</span>
    </div>
    <div class="err-grid" id="errList"></div>
  </section>

  <!-- PAGE 1: DRIVE -->
  <div id="page-drive" class="page active">
    <div class="card">
      <div class="card-head">
        <span>STEUERQUELLE (AUTO-SWITCH BEI RC-CONNECT)</span>
        <span id="activeSrcLabel" class="mono" style="color:var(--accent)">MODUS: RC</span>
      </div>
      <div class="seg-group">
        <button id="src0" class="seg-btn" onclick="setSource(0)">FERNBEDIENUNG (ER6)</button>
        <button id="src1" class="seg-btn" onclick="setSource(1)">HANDY (WEB-UI)</button>
      </div>
    </div>

    <div class="kpi-grid">
      <div class="kpi">
        <div class="kpi-label">SPEED</div>
        <div class="kpi-val" id="kSpeed">0.0</div>
        <div class="kpi-sub">KM/H (MAX <span id="kPeak">0.0</span>)</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">BATTERY 10S</div>
        <div class="kpi-val" id="kVolt">0.0</div>
        <div class="kpi-sub"><span id="kPct">0</span>% (MIN <span id="kMinV">--</span>V)</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">CURRENT / TEMP</div>
        <div class="kpi-val" id="kTemp">0.0</div>
        <div class="kpi-sub" id="kTempSub">AMP (A)</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">ELRS LINK</div>
        <div class="kpi-val" id="kLq">0%</div>
        <div class="kpi-sub">RSSI -<span id="kRssi">0</span> DBM</div>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>MOTOR OUTPUT &amp; PROFIL</span>
        <div style="display:flex;gap:4px;">
          <button class="btn" id="prof0" onclick="setProfile(0)">P1 ECO</button>
          <button class="btn" id="prof1" onclick="setProfile(1)">P2 SPORT</button>
          <button class="btn" id="prof2" onclick="setProfile(2)">P3 MAX</button>
        </div>
      </div>
      <div class="bar-wrap">
        <div class="bar-meta"><span>THROTTLE OUT</span><span id="valSpeed">0</span></div>
        <div class="bar-track"><div class="bar-center"></div><div id="barSpeed" class="bar-fill"></div></div>
      </div>
      <div class="bar-wrap">
        <div class="bar-meta"><span>STEERING OUT</span><span id="valSteer">0</span></div>
        <div class="bar-track"><div class="bar-center"></div><div id="barSteer" class="bar-fill"></div></div>
      </div>
      <div class="row" style="margin-top:8px;padding-bottom:0;">
        <span class="mono" style="font-size:11px;color:var(--muted);">SPD/RPM L/R: <span id="kRpm">0 / 0</span> | TRIP: <span id="kTrip">0.00</span> KM</span>
        <button class="btn" onclick="sendAction('reset_trip')">RESET TRIP</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>HANDY DIREKTSTEUERUNG</span>
        <button id="btnWebArm" class="btn" onclick="toggleWebArm()">WEB ARM: OFF</button>
      </div>
      <div id="webPadContainer" class="pad-area">
        <div id="padThr" class="touch-box">GAS (Y)<div id="knobThr" class="knob"></div></div>
        <div id="padStr" class="touch-box">LENKUNG (X)<div id="knobStr" class="knob"></div></div>
      </div>
    </div>
  </div>

  <!-- PAGE 2: RC-MAP -->
  <div id="page-rcmap" class="page">
    <div class="card">
      <div class="card-head">
        <span>LIVE CRSF KANÄLE (ER6 UART)</span>
        <span id="rcFrameCnt" class="mono">0 PKTS</span>
      </div>
      <div class="ch-grid" id="chGrid"></div>
    </div>

    <div class="card">
      <div class="card-head"><span>FUNKTIONS-ZUWEISUNG</span></div>
      <div class="row"><span>Auto-Wechsel auf RC bei Connect</span><input type="checkbox" id="mAutoRc"></div>
      <div class="row"><span>Throttle (THR)</span><select id="mThr"></select></div>
      <div class="row"><span>Steering (STEER)</span><select id="mSteer"></select></div>
      <div class="row"><span>Motor ARM Switch</span><select id="mArm"></select></div>
      <div class="row"><span>Profil-Schalter (P1-P3)</span><select id="mProf"></select></div>
      <div class="row"><span>E-Brake / Hold (Optional)</span><select id="mBrake"></select></div>
      <div class="row"><span>Reverse Toggle (Optional)</span><select id="mRev"></select></div>
      <div class="row">
        <span>Gas-Modus</span>
        <select id="mBidir">
          <option value="0">Unidirektional (1000-2000us = 0..100%)</option>
          <option value="1">Bidirektional (1500us = Mitte / Rückwärts)</option>
        </select>
      </div>
      <div class="row">
        <span>Invertierung</span>
        <div style="display:flex;gap:12px;" class="mono">
          <label><input type="checkbox" id="invThr"> THR</label>
          <label><input type="checkbox" id="invSteer"> STEER</label>
          <label><input type="checkbox" id="invArm"> ARM</label>
        </div>
      </div>
      <div class="row">
        <span>Deadzone (us)</span>
        <input type="number" id="mDead" min="0" max="150" value="25" style="width:80px;">
      </div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveRcMap()">RC-MAPPING SPEICHERN</button>
      </div>
    </div>
  </div>

  <!-- PAGE 3: TUNING -->
  <div id="page-tuning" class="page">
    <div class="card">
      <div class="card-head"><span>FAHRZEUG-GEOMETRIE &amp; SENSORIK</span></div>
      <div class="row">
        <span>Raddurchmesser (mm) [267=10.5", 318=13"]</span>
        <input type="number" id="tWheel" min="100" max="600" style="width:90px;">
      </div>
      <div class="row">
        <span>Spannungs-Kalibrierfaktor</span>
        <input type="number" id="tVcal" step="0.01" min="0.80" max="1.20" style="width:90px;">
      </div>
      <div class="row">
        <span>Speed-Lenkreduktion bei Vollgas (%)</span>
        <input type="number" id="tStrRed" min="0" max="80" style="width:90px;">
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>AKTIVES LEISTUNGSPROFIL BEARBEITEN</span></div>
      <div class="row"><span>Max. Speed (50..1000)</span><input type="number" id="pMaxSpd" min="50" max="1000" style="width:95px;"></div>
      <div class="row"><span>Max. Steer (50..1000)</span><input type="number" id="pMaxStr" min="50" max="1000" style="width:95px;"></div>
      <div class="row"><span>Gas Expo (%)</span><input type="number" id="pThrExp" min="0" max="80" style="width:95px;"></div>
      <div class="row"><span>Lenk Expo (%)</span><input type="number" id="pStrExp" min="0" max="80" style="width:95px;"></div>
      <div class="row"><span>Beschleunigungs-Rampe (Step/Zyklus)</span><input type="number" id="pRamp" min="2" max="500" style="width:95px;"></div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveTuning()">TUNING SPEICHERN</button>
      </div>
    </div>
  </div>

  <!-- PAGE 4: DEBUG -->
  <div id="page-debug" class="page">
    <div class="card">
      <div class="card-head"><span>STM32 / GD32 UART EINSTELLUNGEN (D5=RX, D6=TX)</span></div>
      <div class="row">
        <span>Firmware-Protokoll</span>
        <select id="uProto" onchange="onProtoChange()">
          <option value="0" selected>0: ROBODURDEN GEN2 (22B RX / 9B TX '/')</option>
          <option value="1">1: EFERU FOC (18B RX / 8B TX 0xABCD)</option>
        </select>
      </div>
      <div class="row">
        <span>UART Baudrate</span>
        <select id="uBaud" onchange="sendUartCfg()">
          <option value="9600">9600 Baud</option>
          <option value="19200" selected>19200 Baud (RoboDurden)</option>
          <option value="38400">38400 Baud</option>
          <option value="57600">57600 Baud</option>
          <option value="115200">115200 Baud (EFeru FOC)</option>
          <option value="230400">230400 Baud</option>
        </select>
      </div>
      <div class="row">
        <span>Checksum-Algorithmus (RX &amp; TX)</span>
        <select id="uCrcMode" onchange="sendUartCfg()">
          <option value="0">0: AUTO-DETECT</option>
          <option value="1">1: EFERU XOR</option>
          <option value="2">2: CRC16-MODBUS (LE)</option>
          <option value="3">3: CRC16-ARC/IBM (LE)</option>
          <option value="4">4: CRC16-CCITT-FALSE (LE)</option>
          <option value="5" selected>5: CRC16-XMODEM (ROBO)</option>
          <option value="6">6: CRC16-KERMIT (LE)</option>
          <option value="7">7: CRC16-X25 (LE)</option>
          <option value="8">8: CRC16-GENIBUS (LE)</option>
          <option value="9">9: CRC16-MODBUS (Payload LE)</option>
          <option value="10">10: CRC16-CCITT-F (Payload LE)</option>
          <option value="11">11: CRC16-XMODEM (Payload LE)</option>
          <option value="12">12: CRC16-MODBUS (BE)</option>
          <option value="13">13: CRC16-CCITT-F (BE)</option>
          <option value="14">14: CRC16-XMODEM (BE)</option>
          <option value="15">15: EFERU ~XOR (Invertiert)</option>
          <option value="16">16: WORD SUM16</option>
        </select>
      </div>
      <div class="row">
        <span>TX-Zykluszeit an Board (ms)</span>
        <input type="number" id="uTxMs" min="10" max="100" value="25" style="width:85px;" onchange="sendUartCfg()">
      </div>
      <div class="row">
        <span>Checksummen ignorieren</span>
        <input type="checkbox" id="dIgnCrc" onchange="sendUartCfg()">
      </div>
      <div class="row">
        <span>TX-Stream zum Board pausieren</span>
        <input type="checkbox" id="dPauseTx" onchange="sendUartCfg()">
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>FRAME ANALYZER (LIVE)</span>
        <button class="btn" onclick="sendAction('reset_uart_stats')">ZÄHLER RESET</button>
      </div>
      <div class="row">
        <span>Aktiver CRC-Typ</span>
        <span class="mono" id="dCrcName" style="color:var(--ok)">CRC16-XMODEM (ROBO)</span>
      </div>
      <div class="row">
        <span>Frames OK / CRC-Fail / Short</span>
        <span class="mono" id="dStmStats">0 / 0 / 0</span>
      </div>
      <div class="row">
        <span>Header CD-AB Hits / Rate / Frame-dt</span>
        <span class="mono" id="dStmRate">0 / 0 B/s / -- ms</span>
      </div>
      <div class="row">
        <span>Letzte Checksumme (RX vs CALC)</span>
        <span class="mono" id="dCrcCmp">-- vs --</span>
      </div>
      <div class="row">
        <span>Roh-Decode (V / Amp|Temp / Spd L,R)</span>
        <span class="mono" id="dRawDec">--</span>
      </div>
      <div style="margin-top:6px;">
        <div style="font-size:10px;color:var(--muted);" id="dFrameLabel">LETZTES 22-BYTE FRAME (SOLL: CD AB ...):</div>
        <div class="hex-dump" id="dFullFrame">--</div>
      </div>
      <div style="margin-top:6px;">
        <div style="font-size:10px;color:var(--muted);">LETZTE 8 EMPFANGENE BYTES (TAIL):</div>
        <div class="hex-dump" id="dRawHex">--</div>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>DIAGNOSE &amp; SYSTEM</span></div>
      <div class="row">
        <span>Error-Code-Fenster manuell einblenden</span>
        <input type="checkbox" id="dShowErr" onchange="sendShowErr()">
      </div>
      <div class="row">
        <span>Pin-Loopback Test (nur mit Brücke D5-D6!)</span>
        <button class="btn" onclick="sendAction('loopback')">TEST STARTEN</button>
      </div>
      <div class="row">
        <span>CRSF Chan / Stats / CRC-Fehler</span>
        <span class="mono" id="dCrsfStats">0 / 0 / 0</span>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>WLAN KONFIGURATION (STA / AP)</span></div>
      <div class="row"><span>Router SSID (leer = nur AP)</span><input type="text" id="wSsid" maxlength="31"></div>
      <div class="row"><span>Router Passwort</span><input type="password" id="wPass" maxlength="31"></div>
      <div style="margin-top:10px;display:flex;justify-content:space-between;">
        <button class="btn danger" onclick="sendAction('reboot')">ESP NEUSTART</button>
        <button class="btn primary" onclick="saveWifi()">WLAN SPEICHERN</button>
      </div>
    </div>
  </div>
</main>

<script>
const ERR_DEFS = [
  "E00: SYSTEM NOMINAL",
  "E01: BOARD UART TIMEOUT (>600ms)",
  "E02: BOARD CHECKSUM ERROR",
  "E03: WEB HEARTBEAT TIMEOUT (>350ms)",
  "E04: ELRS RC FAILSAFE / LINK LOST",
  "E05: ARM INTERLOCK (ZERO THROTTLE / RE-ARM)",
  "E06: BATTERY UNDERVOLTAGE (<31.5V)",
  "E07: BOARD OVERTEMPERATURE (>65C)",
  "E08: UART PIN LOOPBACK FAILED"
];

const $ = id => document.getElementById(id);
const elCache = {};
const el = id => elCache[id] || (elCache[id] = $(id));

// DOM nur anfassen, wenn sich der Wert wirklich geaendert hat (spart CPU auf dem Handy)
function setText(id, v) {
  const e = el(id);
  v = String(v);
  if (e.textContent !== v) e.textContent = v;
}

let ws;
let webArmed = false;
let webThr = 0, webStr = 0;
let manualErrPin = false;

// 60 FPS GPU-Interpolations-State fuer Balken & KPIs
let targetOutSpd = 0, dispOutSpd = 0;
let targetOutStr = 0, dispOutStr = 0;
let targetSpdKmh = 0, dispSpdKmh = 0;
let lastRenderSpd = null, lastRenderStr = null, lastRenderKmh = null;

function send(msg) {
  if (ws && ws.readyState === 1) { ws.send(msg); return true; }
  return false;
}

function initUi() {
  const errList = $('errList');
  errList.innerHTML = ERR_DEFS.map((txt, i) =>
    `<div class="err-row" id="erow${i}"><span>${txt}</span><span id="estat${i}">OK</span></div>`).join('');

  let chHtml = '';
  for (let i = 0; i < 12; i++) {
    chHtml += `<div class="ch-item"><div class="ch-top"><span>CH${i+1}</span><span id="chv${i}">1500</span></div><div class="ch-bar"><div id="chb${i}"></div></div></div>`;
  }
  $('chGrid').innerHTML = chHtml;

  ['mThr','mSteer','mArm','mProf','mBrake','mRev'].forEach(id => {
    let h = (id === 'mBrake' || id === 'mRev' || id === 'mProf') ? '<option value="255">DEAKTIVIERT</option>' : '';
    for (let i = 0; i < 16; i++) h += `<option value="${i}">CH ${i+1}</option>`;
    $(id).innerHTML = h;
  });

  setupTouchPad('padThr', 'knobThr', true);
  setupTouchPad('padStr', 'knobStr', false);
  connectWs();
  setInterval(sendWebDriveTick, 40);
  requestAnimationFrame(renderLoop60Fps);

  // Tab im Hintergrund -> Heartbeat wuerde ohnehin abreissen: sauber entschaerfen
  document.addEventListener('visibilitychange', () => { if (document.hidden && webArmed) disarmWeb(); });
}

function renderLoop60Fps() {
  dispOutSpd += (targetOutSpd - dispOutSpd) * 0.45;
  dispOutStr += (targetOutStr - dispOutStr) * 0.45;
  dispSpdKmh += (targetSpdKmh - dispSpdKmh) * 0.35;

  if (Math.abs(targetOutSpd - dispOutSpd) < 0.5) dispOutSpd = targetOutSpd;
  if (Math.abs(targetOutStr - dispOutStr) < 0.5) dispOutStr = targetOutStr;
  if (Math.abs(targetSpdKmh - dispSpdKmh) < 0.05) dispSpdKmh = targetSpdKmh;

  if (dispOutSpd !== lastRenderSpd) {
    lastRenderSpd = dispOutSpd;
    el('barSpeed').style.transform = `scaleX(${Math.max(-1, Math.min(1, dispOutSpd / 1000))})`;
    setText('valSpeed', Math.round(dispOutSpd));
  }
  if (dispOutStr !== lastRenderStr) {
    lastRenderStr = dispOutStr;
    el('barSteer').style.transform = `scaleX(${Math.max(-1, Math.min(1, dispOutStr / 1000))})`;
    setText('valSteer', Math.round(dispOutStr));
  }
  if (dispSpdKmh !== lastRenderKmh) {
    lastRenderKmh = dispSpdKmh;
    setText('kSpeed', dispSpdKmh.toFixed(1));
  }

  requestAnimationFrame(renderLoop60Fps);
}

function showTab(name, idx, btn) {
  document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
  document.querySelectorAll('nav button').forEach(b => b.classList.remove('active'));
  $('page-' + name).classList.add('active');
  btn.classList.add('active');
  send(`TAB:${idx}`);
}

function connectWs() {
  ws = new WebSocket('ws://' + location.hostname + ':81/');
  ws.onopen = () => {
    setBadge('bWs', 'WS: OK', 'ok');
    ws.send('GET_CFG');
  };
  ws.onclose = () => {
    setBadge('bWs', 'WS: LOST', 'err');
    webArmed = false;
    webThr = 0; webStr = 0;
    updateWebArmBtn();
    setTimeout(connectWs, 1000);
  };
  ws.onmessage = (ev) => {
    let d;
    try { d = JSON.parse(ev.data); } catch (e) { return; } // abgeschnittene Pakete ignorieren
    if (d.type === 'cfg') applyConfigToUi(d);
    else if (d.type === 'fast') updateFastTelemetry(d);
    else if (d.type === 'dbg') updateDebugTelemetry(d);
  };
}

function setBadge(id, txt, cls) {
  const e = el(id);
  if (e.textContent !== txt) e.textContent = txt;
  const c = 'badge ' + (cls || '');
  if (e.className !== c) e.className = c;
}

function updateFastTelemetry(d) {
  setBadge('bRc', d.rcOk ? `ELRS: ${d.lq}%` : 'ELRS: LOST', d.rcOk ? 'ok' : 'warn');
  setBadge('bStm', d.stmOk ? 'BOARD: OK' : 'BOARD: WAIT', d.stmOk ? 'ok' : 'warn');
  setBadge('bArm', d.armed ? 'ARMED' : 'SAFE', d.armed ? 'err' : '');

  el('src0').classList.toggle('active', d.src === 0);
  el('src1').classList.toggle('active', d.src === 1);
  setText('activeSrcLabel', 'MODUS: ' + (d.src === 0 ? 'FERNBEDIENUNG' : 'HANDY'));

  const padBox = el('webPadContainer');
  if (d.src === 0) {
    padBox.classList.add('disabled');
    if (webArmed) disarmWeb();
  } else {
    padBox.classList.remove('disabled');
  }

  targetSpdKmh = d.spd;
  targetOutSpd = d.outSpd;
  targetOutStr = d.outStr;

  setText('kPeak', d.peak.toFixed(1));
  setText('kVolt', d.v.toFixed(2));
  setText('kPct', d.pct);
  setText('kMinV', d.minV < 90 ? d.minV.toFixed(1) : '--');
  if (d.proto === 0) {
    setText('kTemp', d.amp.toFixed(2));
    setText('kTempSub', 'TOTAL AMP (A)');
  } else {
    setText('kTemp', d.temp.toFixed(1));
    setText('kTempSub', 'BOARD DEG C');
  }
  setText('kLq', d.lq + '%');
  setText('kRssi', d.rssi);
  setText('kRpm', `${d.rpmL} / ${d.rpmR}`);
  setText('kTrip', d.trip.toFixed(2));

  for (let i = 0; i < 3; i++) el('prof' + i).classList.toggle('primary', d.prof === i);

  const errWin = el('errWindow');
  const hasFault = d.err > 0;
  const show = (hasFault || manualErrPin) ? 'block' : 'none';
  if (errWin.style.display !== show) errWin.style.display = show;
  if (show === 'block') {
    setText('errWinTag', hasFault ? `ACTIVE: E0${d.err}` : 'DEBUG VIEW');
    for (let i = 0; i < ERR_DEFS.length; i++) {
      const active = (i === d.err && i !== 0);
      el('erow' + i).classList.toggle('triggered', active);
      setText('estat' + i, active ? 'FAULT' : (i === 0 && d.err === 0 ? 'ACTIVE' : 'OK'));
    }
  }
}

function updateDebugTelemetry(d) {
  if (d.ch) {
    for (let i = 0; i < 12; i++) {
      setText('chv' + i, d.ch[i]);
      const scale = Math.max(0, Math.min(1, (d.ch[i] - 988) / 1024));
      el('chb' + i).style.transform = `scaleX(${scale})`;
    }
  }
  setText('rcFrameCnt', d.rcPkts + ' PKTS');
  setText('dCrcName', d.crcName || 'SUCHE...');
  setText('dRawHex', d.rawHex || '--');
  setText('dFullFrame', d.fullHex || '--');
  setText('dFrameLabel', `LETZTES ${d.fLen}-BYTE FRAME (SOLL: CD AB ...):`);
  setText('dStmStats', `${d.stmPkts} / ${d.stmCrc} / ${d.stmShort}`);
  setText('dStmRate', `${d.stmHdr} / ${d.stmBps} B/s / ${d.stmDt} ms`);
  setText('dCrcCmp', `0x${d.rxCrc} vs 0x${d.calcCrc}`);
  setText('dRawDec', `${d.rawV.toFixed(2)}V | ${d.rawT} | ${d.rawL}/${d.rawR}`);
  setText('dCrsfStats', `${d.rcPkts} / ${d.rcStats} / ${d.rcCrc}`);
}

function applyConfigToUi(c) {
  $('mAutoRc').checked = c.autoRc;
  $('mThr').value      = c.chThr;
  $('mSteer').value    = c.chSteer;
  $('mArm').value      = c.chArm;
  $('mProf').value     = c.chProf;
  $('mBrake').value    = c.chBrake;
  $('mRev').value      = c.chRev;
  $('mBidir').value    = c.bidir ? '1' : '0';
  $('invThr').checked   = c.invThr;
  $('invSteer').checked = c.invStr;
  $('invArm').checked   = c.invArm;
  $('mDead').value     = c.dead;

  $('tWheel').value  = c.wheel;
  $('tVcal').value   = c.vcal;
  $('tStrRed').value = c.strRed;

  $('pMaxSpd').value = c.pMaxSpd;
  $('pMaxStr').value = c.pMaxStr;
  $('pThrExp').value = c.pThrExp;
  $('pStrExp').value = c.pStrExp;
  $('pRamp').value   = c.pRamp;

  $('uProto').value   = c.proto;
  $('uBaud').value    = c.stmBaud;
  $('uCrcMode').value = c.crcMode;
  $('uTxMs').value    = c.txMs;
  $('dIgnCrc').checked  = c.ignCrc;
  $('dPauseTx').checked = c.pauseTx;

  manualErrPin = c.showErr;
  $('dShowErr').checked = c.showErr;
  $('wSsid').value      = c.wSsid;
}

function setSource(s) {
  disarmWeb();
  send(`SET_SRC:${s}`);
}

function setProfile(p) {
  if (send(`SET_PROF:${p}`)) {
    setTimeout(() => send('GET_CFG'), 100);
  }
}

// Web-Arm: beim Entschaerfen wird dem ESP aktiv "DRV:0,0,0" gemeldet,
// sonst haette der ESP nach 350 ms faelschlich E03 (Heartbeat-Timeout) gemeldet
function disarmWeb() {
  const wasArmed = webArmed;
  webArmed = false;
  webThr = 0; webStr = 0;
  updateWebArmBtn();
  if (wasArmed) send('DRV:0,0,0');
}

function toggleWebArm() {
  if (webArmed) {
    disarmWeb();
  } else {
    webArmed = true;
    webThr = 0; webStr = 0;
    updateWebArmBtn();
    sendWebDriveTick();
  }
}

function updateWebArmBtn() {
  const b = el('btnWebArm');
  const t = webArmed ? 'WEB ARM: ON' : 'WEB ARM: OFF';
  if (b.textContent !== t) b.textContent = t;
  b.className = webArmed ? 'btn armed' : 'btn';
}

function sendWebDriveTick() {
  if (webArmed) send(`DRV:1,${Math.round(webThr)},${Math.round(webStr)}`);
}

// Knob wird per transform bewegt (GPU) statt per left/top (Layout)
function setupTouchPad(boxId, knobId, isVertical) {
  const box = $(boxId);
  const knob = $(knobId);
  let active = false;

  const update = (clientX, clientY) => {
    const r = box.getBoundingClientRect();
    const nx = Math.max(-1, Math.min(1, ((clientX - r.left) / r.width) * 2 - 1));
    const ny = Math.max(-1, Math.min(1, ((clientY - r.top) / r.height) * 2 - 1));

    if (isVertical) {
      knob.style.transform = `translate(0px, ${ny * r.height / 2}px)`;
      webThr = -ny * 1000;
    } else {
      knob.style.transform = `translate(${nx * r.width / 2}px, 0px)`;
      webStr = nx * 1000;
    }
  };

  const reset = () => {
    active = false;
    knob.style.transform = 'translate(0px, 0px)';
    if (isVertical) webThr = 0; else webStr = 0;
  };

  box.addEventListener('pointerdown', e => { active = true; box.setPointerCapture(e.pointerId); update(e.clientX, e.clientY); });
  box.addEventListener('pointermove', e => { if (active) update(e.clientX, e.clientY); });
  box.addEventListener('pointerup', reset);
  box.addEventListener('pointercancel', reset);
}

function saveRcMap() {
  const v = id => $(id).value;
  const c = id => ($(id).checked ? 1 : 0);
  send(`SAVE_RC:${c('mAutoRc')},${v('mThr')},${v('mSteer')},${v('mArm')},${v('mProf')},${v('mBrake')},${v('mRev')},${v('mBidir')},${c('invThr')},${c('invSteer')},${c('invArm')},${v('mDead')}`);
}

function saveTuning() {
  const v = id => $(id).value;
  send(`SAVE_TUN:${v('tWheel')},${v('tVcal')},${v('tStrRed')},${v('pMaxSpd')},${v('pMaxStr')},${v('pThrExp')},${v('pStrExp')},${v('pRamp')}`);
}

function onProtoChange() {
  if ($('uProto').value === '0') {
    $('uBaud').value = '19200';
    $('uCrcMode').value = '5';
  } else {
    $('uBaud').value = '115200';
    $('uCrcMode').value = '1';
  }
  sendUartCfg();
}

function sendUartCfg() {
  send(`SAVE_UART:${$('uBaud').value},${$('uTxMs').value},${$('dIgnCrc').checked ? 1 : 0},${$('dPauseTx').checked ? 1 : 0},${$('uCrcMode').value},${$('uProto').value}`);
}

function sendShowErr() {
  manualErrPin = $('dShowErr').checked;
  send(`SET_ERRVIEW:${manualErrPin ? 1 : 0}`);
}

function saveWifi() {
  send(`SAVE_WIFI:${$('wSsid').value}|${$('wPass').value}`);
}

function sendAction(act) {
  send(`ACT:${act}`);
}

window.onload = initUi;
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// WEBSOCKET & HTTP HANDLER (ZERO-HEAP-ALLOCATION PARSER)
// ============================================================================
// Escaped " und \ fuer JSON-Strings (z.B. exotische Router-SSIDs)
static void jsonEscape(const char *src, char *dst, size_t dstLen) {
  size_t o = 0;
  for (; *src && (o + 3) < dstLen; src++) {
    unsigned char c = (unsigned char)*src;
    if (c == '"' || c == '\\') { dst[o++] = '\\'; dst[o++] = c; }
    else if (c >= 0x20)        { dst[o++] = c; }
  }
  dst[o] = '\0';
}

void sendConfigJson(uint8_t clientNum) {
  ProfileConfig &p = activeProf();
  char ssidEsc[72];
  jsonEscape(cfg.staSsid, ssidEsc, sizeof(ssidEsc));

  char buf[768];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"cfg\",\"autoRc\":%d,\"chThr\":%u,\"chSteer\":%u,\"chArm\":%u,\"chProf\":%u,\"chBrake\":%u,\"chRev\":%u,"
    "\"bidir\":%d,\"invThr\":%d,\"invStr\":%d,\"invArm\":%d,\"dead\":%u,"
    "\"wheel\":%u,\"vcal\":%.2f,\"strRed\":%u,"
    "\"pMaxSpd\":%d,\"pMaxStr\":%d,\"pThrExp\":%u,\"pStrExp\":%u,\"pRamp\":%u,"
    "\"proto\":%u,\"stmBaud\":%lu,\"crcMode\":%u,\"txMs\":%u,\"showErr\":%d,\"ignCrc\":%d,\"pauseTx\":%d,\"wSsid\":\"%s\"}",
    cfg.autoSwitchRc ? 1 : 0, cfg.chThr, cfg.chSteer, cfg.chArm, cfg.chProfile, cfg.chBrake, cfg.chReverse,
    cfg.thrBidirectional ? 1 : 0, cfg.invThr ? 1 : 0, cfg.invSteer ? 1 : 0, cfg.invArm ? 1 : 0, cfg.deadzoneUs,
    cfg.wheelDiameterMm, cfg.voltCalib, cfg.speedSteerReduce,
    p.maxSpeed, p.maxSteer, p.thrExpo, p.steerExpo, p.rampStep,
    cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, cfg.txIntervalMs, cfg.showErrManual ? 1 : 0,
    cfg.ignoreChecksum ? 1 : 0, cfg.pauseTx ? 1 : 0, ssidEsc
  );
  webSocket.sendTXT(clientNum, buf);
}

void broadcastFastTelemetry() {
  if (webSocket.connectedClients() == 0) return;
  if (ESP.getFreeHeap() < 12000) return; // Heap-Schutz bei schlechtem WLAN-Signal

  uint32_t now = millis();
  bool stmOk = (state.stmRxFrames > 0) && ((now - state.lastStmRxMs) < STM_TIMEOUT_MS);
  bool statsFresh = (linkStats.lastStatsMs > 0) && ((now - linkStats.lastStatsMs) < 1200);
  uint8_t lq = statsFresh ? linkStats.lq : 0;   // keine "Geister"-LQ nach Link-Verlust

  char buf[320];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"fast\",\"err\":%u,\"src\":%u,\"proto\":%u,\"rcOk\":%d,\"stmOk\":%d,\"armed\":%d,"
    "\"spd\":%.1f,\"peak\":%.1f,\"v\":%.2f,\"pct\":%u,\"minV\":%.1f,\"temp\":%.1f,\"amp\":%.2f,"
    "\"lq\":%u,\"rssi\":%u,\"rpmL\":%d,\"rpmR\":%d,\"trip\":%.2f,\"prof\":%u,\"outSpd\":%d,\"outStr\":%d}",
    state.activeErr, cfg.ctrlSource, cfg.protoMode, state.rcConnected ? 1 : 0, stmOk ? 1 : 0, isArmed() ? 1 : 0,
    state.speedKmh, state.peakSpeedKmh, state.voltageV, state.batPercent, state.minVoltageV, state.boardTempC, state.ampTotal,
    lq, linkStats.rssi1, state.rpmL, state.rpmR, state.tripKm, cfg.activeProfile,
    state.outSpeed, state.outSteer
  );
  webSocket.broadcastTXT(buf);
}

void broadcastDebugTelemetry() {
  if (webSocket.connectedClients() == 0) return;
  if (state.uiActiveTab != 1 && state.uiActiveTab != 3) return;
  if (ESP.getFreeHeap() < 14000) return;

  char hexStr[32];
  snprintf(hexStr, sizeof(hexStr), "%02X %02X %02X %02X %02X %02X %02X %02X",
           rawTail[0], rawTail[1], rawTail[2], rawTail[3],
           rawTail[4], rawTail[5], rawTail[6], rawTail[7]);

  char fullHex[80];
  int pos = 0;
  uint8_t fLen = constrain(lastFrameLen, (uint8_t)18, (uint8_t)MAX_RX_FRAME_LEN);
  for (uint8_t i = 0; i < fLen; i++) {
    pos += snprintf(fullHex + pos, sizeof(fullHex) - pos, "%02X%s", lastFrameBuf[i], (i < fLen - 1) ? " " : "");
  }

  uint8_t activeCrc = (cfg.crcMode > 0) ? cfg.crcMode : state.detectedCrcMode;
  const char *crcLabel = (activeCrc > 0 && activeCrc < CRC_MODE_COUNT) ? CRC_MODE_NAMES[activeCrc] : "SUCHE...";

  char buf[768];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"dbg\",\"fLen\":%u,\"rcPkts\":%lu,\"rcStats\":%lu,\"rcCrc\":%lu,"
    "\"stmPkts\":%lu,\"stmCrc\":%lu,\"stmShort\":%lu,\"stmHdr\":%lu,\"stmBps\":%lu,\"stmDt\":%u,"
    "\"crcName\":\"%s\",\"rxCrc\":\"%04X\",\"calcCrc\":\"%04X\",\"rawV\":%.2f,\"rawT\":%d,\"rawL\":%d,\"rawR\":%d,"
    "\"rawHex\":\"%s\",\"fullHex\":\"%s\",\"ch\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]}",
    fLen, (unsigned long)linkStats.chanFrames, (unsigned long)linkStats.statsFrames, (unsigned long)linkStats.crcErrors,
    (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs, (unsigned long)state.stmShortFrames,
    (unsigned long)state.stmHeaderHits, (unsigned long)state.stmBytesPerSec, state.stmFrameDtMs,
    crcLabel, (unsigned int)state.lastRxCrc, (unsigned int)state.lastCalcCrc,
    state.rawPreviewV, (int)state.rawPreviewTemp, (int)state.rawPreviewRpmL, (int)state.rawPreviewRpmR,
    hexStr, fullHex,
    rcChannels[0], rcChannels[1], rcChannels[2], rcChannels[3], rcChannels[4], rcChannels[5],
    rcChannels[6], rcChannels[7], rcChannels[8], rcChannels[9], rcChannels[10], rcChannels[11]
  );
  webSocket.broadcastTXT(buf);
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    state.uiActiveTab = 0;   // neuer Client startet immer auf dem Drive-Tab
    return;
  }
  if (type != WStype_TEXT || length == 0) return;
  const char *msg = (const char *)payload;

  if (strncmp(msg, "DRV:", 4) == 0) {
    int arm = 0, thr = 0, str = 0;
    // Nur im Web-Modus akzeptieren (sonst koennte ein Client im RC-Modus "heimlich" scharf schalten)
    if (cfg.ctrlSource == SRC_WEB && sscanf(msg + 4, "%d,%d,%d", &arm, &thr, &str) == 3) {
      thr = constrain(thr, -1000, 1000);
      str = constrain(str, -1000, 1000);
      if (arm == 1) {
        // (Wieder-)Scharfschalten nur bei Gas ~0 (nach Timeout kein Sprung auf Vollgas)
        if (state.webArmed || abs(thr) <= 60) {
          state.webArmed     = true;
          state.webTimedOut  = false;
          state.webThrRaw    = thr;
          state.webSteerRaw  = str;
          state.lastWebCmdMs = millis();
        }
      } else {
        state.webArmed    = false;   // aktives Entschaerfen -> kein E03
        state.webThrRaw   = 0;
        state.webSteerRaw = 0;
      }
    }
  } else if (strncmp(msg, "TAB:", 4) == 0) {
    state.uiActiveTab = (uint8_t)constrain(atoi(msg + 4), 0, 3);
  } else if (strcmp(msg, "GET_CFG") == 0) {
    sendConfigJson(num);
  } else if (strncmp(msg, "SET_SRC:", 8) == 0) {
    int s = atoi(msg + 8);
    if (s == 0 || s == 1) {
      cfg.ctrlSource        = (uint8_t)s;
      state.webArmed        = false;
      state.webTimedOut     = false;
      state.webThrRaw       = 0;
      state.webSteerRaw     = 0;
      state.rcArmed         = false;
      state.armSwitchWasLow = false;
      markConfigDirty();
    }
  } else if (strncmp(msg, "SET_PROF:", 9) == 0) {
    int p = atoi(msg + 9);
    if (p >= 0 && p <= 2) {
      cfg.activeProfile = (uint8_t)p;
      markConfigDirty();
    }
  } else if (strncmp(msg, "SAVE_RC:", 8) == 0) {
    int aRc, cT, cS, cA, cP, cB, cR, bi, iT, iS, iA, dz;
    if (sscanf(msg + 8, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
               &aRc, &cT, &cS, &cA, &cP, &cB, &cR, &bi, &iT, &iS, &iA, &dz) == 12) {
      cfg.autoSwitchRc = (aRc == 1);
      cfg.chThr     = sanitizeCh(cT, false, cfg.chThr);
      cfg.chSteer   = sanitizeCh(cS, false, cfg.chSteer);
      cfg.chArm     = sanitizeCh(cA, false, cfg.chArm);
      cfg.chProfile = sanitizeCh(cP, true, 255);
      cfg.chBrake   = sanitizeCh(cB, true, 255);
      cfg.chReverse = sanitizeCh(cR, true, 255);
      cfg.thrBidirectional = (bi == 1);
      cfg.invThr = (iT == 1); cfg.invSteer = (iS == 1); cfg.invArm = (iA == 1);
      cfg.deadzoneUs = (uint16_t)constrain(dz, 0, 150);
      state.rcArmed         = false;     // nach Mapping-Aenderung muss neu armiert werden
      state.armSwitchWasLow = false;
      markConfigDirty();
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_TUN:", 9) == 0) {
    int wh, sr, mSp, mSt, tEx, sEx, rmp;
    float vc;
    if (sscanf(msg + 9, "%d,%f,%d,%d,%d,%d,%d,%d",
               &wh, &vc, &sr, &mSp, &mSt, &tEx, &sEx, &rmp) == 8) {
      cfg.wheelDiameterMm  = (uint16_t)constrain(wh, 100, 600);
      cfg.voltCalib        = constrain(vc, 0.80f, 1.20f);
      cfg.speedSteerReduce = (uint8_t)constrain(sr, 0, 80);
      ProfileConfig &p     = activeProf();
      p.maxSpeed           = (int16_t)constrain(mSp, 50, 1000);
      p.maxSteer           = (int16_t)constrain(mSt, 50, 1000);
      p.thrExpo            = (uint8_t)constrain(tEx, 0, 80);
      p.steerExpo          = (uint8_t)constrain(sEx, 0, 80);
      p.rampStep           = (uint16_t)constrain(rmp, 2, 500);
      markConfigDirty();
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_UART:", 10) == 0) {
    unsigned long bd = cfg.stmBaud;
    unsigned int txMs = cfg.txIntervalMs;
    int ic = 0, pt = 0, cm = cfg.crcMode, pm = cfg.protoMode;
    if (sscanf(msg + 10, "%lu,%u,%d,%d,%d,%d", &bd, &txMs, &ic, &pt, &cm, &pm) >= 4) {
      if (pm >= 0 && pm <= 1 && pm != cfg.protoMode) {
        cfg.protoMode = (uint8_t)pm;
        state.detectedCrcMode = (pm == PROTO_ROBO) ? 5 : 1;
        resetUartStats();
      }
      uint32_t newBaud = constrain((uint32_t)bd, 9600UL, 250000UL);
      if (newBaud != cfg.stmBaud) {
        cfg.stmBaud = newBaud;
        initStmSerial(cfg.stmBaud);
        resetUartStats();
      }
      cfg.txIntervalMs   = constrain((uint16_t)txMs, (uint16_t)10, (uint16_t)200);
      cfg.ignoreChecksum = (ic == 1);
      cfg.pauseTx        = (pt == 1);
      if (cm >= 0 && cm < CRC_MODE_COUNT) {
        cfg.crcMode = (uint8_t)cm;
        if (cfg.crcMode == 0) state.detectedCrcMode = 0;
      }
      markConfigDirty();
    }
  } else if (strncmp(msg, "SET_ERRVIEW:", 12) == 0) {
    cfg.showErrManual = (atoi(msg + 12) == 1);
    markConfigDirty();
  } else if (strncmp(msg, "SAVE_WIFI:", 10) == 0) {
    const char *sep = strchr(msg + 10, '|');
    if (sep) {
      size_t sLen = min((size_t)(sep - (msg + 10)), sizeof(cfg.staSsid) - 1);
      memcpy(cfg.staSsid, msg + 10, sLen);
      cfg.staSsid[sLen] = '\0';
      strncpy(cfg.staPass, sep + 1, sizeof(cfg.staPass) - 1);
      cfg.staPass[sizeof(cfg.staPass) - 1] = '\0';
      markConfigDirty();
    }
  } else if (strncmp(msg, "ACT:", 4) == 0) {
    const char *act = msg + 4;
    if (strcmp(act, "loopback") == 0) runUartLoopbackTest();
    else if (strcmp(act, "reset_uart_stats") == 0) {
      resetUartStats();
      if (cfg.crcMode == 0) state.detectedCrcMode = 0;
    }
    else if (strcmp(act, "reset_trip") == 0) { state.tripKm = 0.0f; state.peakSpeedKmh = 0.0f; state.minVoltageV = 99.9f; }
    else if (strcmp(act, "reboot") == 0) {
      if (cfgDirty && !isArmed()) writeConfig();   // ausstehende Aenderungen vor dem Neustart sichern
      delay(100);
      ESP.restart();
    }
  }
}

// ============================================================================
// STATUS LED BLINKCODES (D0 / GPIO16)
// ============================================================================
static void setLed(bool on) {
  static int8_t last = -1;
  if (last == (int8_t)on) return;      // nur bei Aenderung schreiben
  last = (int8_t)on;
  digitalWrite(PIN_LED, on ? LOW : HIGH);   // Active LOW
}

void updateStatusLed() {
  static uint32_t lastLedMs = 0;
  static uint8_t  step = 0;
  uint32_t now = millis();

  if (state.activeErr == ERR_NONE) {
    setLed((now % 1000) < 80);
    return;
  }

  uint8_t maxSteps = (state.activeErr * 2) + 3;
  if (now - lastLedMs >= 220) {
    lastLedMs = now;
    step = (step + 1) % maxSteps;
    if (step < state.activeErr * 2) {
      setLed(step % 2 == 0);
    } else {
      setLed(false);
    }
  }
}

// ============================================================================
// SETUP & MAIN LOOP
// ============================================================================
bool staConnecting = false;

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  WiFi.persistent(false);              // keine WLAN-Daten bei jedem Start in den Flash schreiben
  WiFi.setSleepMode(WIFI_NONE_SLEEP);

  if (!LittleFS.begin()) {             // Dateisystem defekt/leer -> einmal formatieren
    LittleFS.format();
    LittleFS.begin();
  }
  loadConfig();
  state.detectedCrcMode = (cfg.protoMode == PROTO_ROBO) ? 5 : 1;

  // Hardware UART0 RX auf D7 (GPIO13) mit 512B FIFO gegen CRSF-Drops
  Serial.setRxBufferSize(512);
  Serial.begin(CRSF_BAUD);
  Serial.swap();
  pinMode(15, INPUT);

  // Hardware UART1 TX auf D4 (GPIO2) fuer CRSF Batterie-Telemetrie zum ER6
  Serial1.begin(CRSF_BAUD);

  // SoftwareSerial fuer Hoverboard-Mainboard starten
  initStmSerial(cfg.stmBaud);

  // Reines WIFI_AP verhindert Kanal-Hopping-Freezes, wenn kein Router genutzt wird
  if (strlen(cfg.staSsid) > 0) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(cfg.apSsid, cfg.apPass, 6);
    WiFi.begin(cfg.staSsid, cfg.staPass);
    staConnecting = true;
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(cfg.apSsid, cfg.apPass, 6);
  }

  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/favicon.ico", []() { server.send(204); });   // Browser-Anfrage still beantworten
  server.begin();

  webSocket.begin();
  webSocket.onEvent(onWsEvent);
}

void loop() {
  static uint32_t lastCtrlMs    = 0;
  static uint32_t lastFastTelMs = 0;
  static uint32_t lastDbgTelMs  = 0;
  static uint32_t lastCrsfTx    = 0;
  static uint32_t lastBpsMs     = 0;
  static uint32_t lastBytes     = 0;

  pollCrsfUart();
  pollStmUart();
  server.handleClient();
  webSocket.loop();

  uint32_t now = millis();

  // STA-Scan nach 10s abbrechen, falls Router ausser Reichweite -> SoftAP bleibt 100% stabil
  if (staConnecting && now > 10000) {
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect(false);
      WiFi.mode(WIFI_AP);
    }
    staConnecting = false;
  }

  if (now - lastBpsMs >= 1000) {
    state.stmBytesPerSec = state.stmBytesTotal - lastBytes;
    lastBytes = state.stmBytesTotal;
    lastBpsMs = now;
  }

  if (now - lastCtrlMs >= cfg.txIntervalMs) {
    float dt = (now - lastCtrlMs) / 1000.0f;
    lastCtrlMs = now;
    updateControlAndFailsafe(dt);
    if (!receivingFrame && (now - lastStmByteMs) >= 4 && (now - lastStmTxMs) >= cfg.txIntervalMs) {
      sendStmCommand(state.outSteer, state.outSpeed);
    }
  }

  if (now - lastCrsfTx >= 200) {
    lastCrsfTx = now;
    sendCrsfBatteryTelemetry();
  }

  // 33 Hz Fast-Telemetrie fuer fluessige 60-FPS-Balken
  if (now - lastFastTelMs >= 30) {
    lastFastTelMs = now;
    broadcastFastTelemetry();
  }

  // 5 Hz Debug/RC-Map Daten nur bei offenem Tab
  if (now - lastDbgTelMs >= 200) {
    lastDbgTelMs = now;
    broadcastDebugTelemetry();
  }

  handleConfigSave(now);
  updateStatusLed();
}
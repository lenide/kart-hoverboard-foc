#include <Arduino.h>
#include <stdarg.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPUpdateServer.h>
#include <WebSocketsServer.h>
#include <SoftwareSerial.h>
#include <LittleFS.h>

// ============================================================================
// KART OS v4.0
// ============================================================================
// BOOT-SICHERE PIN-DEFINITIONEN (ESP8266 NodeMCU v3 / Wemos D1 Mini)
// Hardware UART0 (nach Serial.swap()):
//   RX = GPIO13 (D7) <- RadioMaster ER6 TX (416666 Baud CRSF)
// Hardware UART1 (Serial1):
//   TX = GPIO2  (D4) -> RadioMaster ER6 RX (416666 Baud CRSF Telemetry)
// SoftwareSerial (STM32/GD32 UART_R):
//   RX = GPIO14 (D5) <- Board TX (blau)
//   TX = GPIO12 (D6) -> Board RX (gruen)
// NEU - Hilfsausgaenge (nur ueber MOSFET / Optokoppler / Relais-Modul schalten!):
//   AUX1 = GPIO5 (D1)  Licht
//   AUX2 = GPIO4 (D2)  Hupe / Zusatz (Taster-Funktion)
// HINWEIS: GPIO15 (D8) bleibt unbeschaltet (Boot-Strapping-Pin)!
#define PIN_STM_RX      14  // D5 (GPIO14) <- Board TX
#define PIN_STM_TX      12  // D6 (GPIO12) -> Board RX
#define PIN_AUX1         5  // D1 (GPIO5)  Licht
#define PIN_AUX2         4  // D2 (GPIO4)  Hupe / Zusatz
#define PIN_LED         16  // D0 (GPIO16, rote NodeMCU-LED, Active LOW)

#define CRSF_BAUD           416666
#define WEB_TIMEOUT_MS      350    // Web-Heartbeat
#define RC_CHAN_TIMEOUT_MS  400    // CRSF-Kanaele muessen frischer sein
#define STM_TIMEOUT_MS      600    // Board-Antwort

#define LOG_LINES  24
#define LOG_LEN    78
#define TERM_LEN   120
#define MAX_DRIVE_VAL 10000   // Obergrenze fuer Gas/Lenkung-Endwerte (int16-sicher)

SoftwareSerial stmSerial;
ESP8266WebServer server(80);
ESP8266HTTPUpdateServer httpUpdater;
WebSocketsServer webSocket(81);

// ============================================================================
// PROTOKOLL-STRUKTUREN (ROBODURDEN GEN2 22B/9B & EFERU FOC 18B/8B)
// ============================================================================
#define START_FRAME 0xABCD

enum ProtocolMode : uint8_t {
  PROTO_ROBO  = 0,  // RoboDurden Gen2.x: 22B RX (0xABCD), 9B TX ('/'), CRC16-XMODEM
  PROTO_EFERU = 1   // EFeru FOC:         18B RX (0xABCD), 8B TX (0xABCD), XOR
};

enum ParamType : uint8_t { PT_U8, PT_U16, PT_I16, PT_FLOAT100, PT_CV };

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

// WICHTIG: Typen, die in Funktionssignaturen vorkommen, muessen VOR der ersten Funktion stehen
// (die Arduino-IDE setzt automatisch Prototypen an den Dateianfang).
struct ProfileConfig {
  char     name[16];
  int16_t  maxSpeed;     // END-Wert Speed (0..1000)
  int16_t  maxSteer;     // END-Wert Lenkung
  uint8_t  thrExpo;
  uint8_t  steerExpo;
  uint16_t rampStep;     // Beschleunigungs-Rampe
};

// Erweiterung pro Profil (liegt in /ext.bin, damit die alte /cfg.bin gueltig bleibt)
struct ProfileExt {
  int16_t  startSpeed;   // START-Wert Speed: Mindest-Ausgabe sobald Gas aus der Deadzone ist
  int16_t  startSteer;   // START-Wert Lenkung
  uint16_t rampDown;     // Brems-Rampe
  uint8_t  revLimitPct;  // Rueckwaerts max. in % vom End-Wert
  uint8_t  pad;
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
// SYSTEM KONFIGURATION (/cfg.bin) - Struktur unveraendert -> alte Einstellungen bleiben gueltig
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
// ERWEITERTE KONFIGURATION (/ext.bin): Start-Werte, Zusatzkanaele, Akku-Schutz, Odometer
// ============================================================================
#define EXT_MAGIC 0x4B52E002

struct ExtConfig {
  uint32_t   magic = EXT_MAGIC;
  ProfileExt prof[3] = { {0, 0, 36, 100, 0}, {0, 0, 64, 100, 0}, {0, 0, 110, 100, 0} };

  // Zusatz-Funktionen auf RC-Kanaelen (0..15, 255 = aus)
  uint8_t  chKill       = 255;   // NOT-AUS (hold: sofort entschaerfen)
  uint8_t  chLimit      = 255;   // Poti: Speed-Limit
  uint8_t  chAux1       = 255;   // Licht
  uint8_t  chAux2       = 255;   // Hupe / Zusatz

  uint8_t  limitMinPct  = 20;    // Poti ganz unten = x % Speed
  uint8_t  batLimpPct   = 70;    // Schonmodus bei niedriger Akkuspannung
  uint8_t  idleDisarmMin = 0;    // Auto-Disarm bei Leerlauf (0 = aus)
  bool     aux1AutoArm  = false; // Licht automatisch an, solange ARMED
  bool     aux1Inv      = false; // true = aktiv LOW
  bool     aux2Inv      = false;
  uint8_t  pad0         = 0;
  uint8_t  pad1         = 0;

  uint16_t batWarnCv    = 3300;  // Centivolt: darunter Schonmodus
  uint16_t batCutCv     = 3150;  // Centivolt: darunter E06
  int16_t  steerTrimUs  = 0;     // Lenk-Mitte Korrektur
  uint16_t pad2         = 0;
  float    totalKm      = 0.0f;  // Gesamt-Kilometer
} ext;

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

static const char *const ERR_SHORT[9] = {
  "OK", "Board-Timeout", "Board-Checksum", "Web-Timeout", "RC-Failsafe",
  "Arm-Interlock", "Akku niedrig", "Board-Temp", "Loopback"
};

struct RuntimeState {
  uint8_t  activeErr       = ERR_NONE;
  bool     rcConnected     = false;
  bool     prevRcConnected = false;
  bool     rcArmed         = false;
  bool     armSwitchWasLow = false; // ARM-Schalter wurde seit (Re-)Connect einmal LOW gesehen
  bool     killActive      = false;
  uint8_t  preMask         = 0;     // Pre-Flight-Checks (Bit0 RC,1 Board,2 Akku,3 ARM unten,4 Gas 0,5 Kill frei)

  bool     webArmed        = false;
  bool     webTimedOut     = false; // Heartbeat-Abriss im Web-Modus (E03, bis Neu-Arm)
  bool     webLock         = false; // nach Kill/Auto-Disarm erst nach aktivem Entschaerfen wieder moeglich
  int16_t  webThrRaw       = 0;
  int16_t  webSteerRaw     = 0;
  uint32_t lastWebCmdMs    = 0;
  uint8_t  uiActiveTab     = 0;     // 0=Drive, 1=RC-Map, 2=Tuning, 3=Debug, 4=Terminal

  bool     webAux1         = false;
  bool     webAux2         = false;
  bool     webAux2Latch    = false;
  uint32_t webAux2Ms       = 0;
  bool     aux1On          = false;
  bool     aux2On          = false;

  uint8_t  limitPct        = 100;
  bool     limpActive      = false;
  uint32_t lastActivityMs  = 0;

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
  float    peakAmp         = 0.0f;
  float    powerW          = 0.0f;
  int16_t  rpmL            = 0;
  int16_t  rpmR            = 0;
  float    speedKmh        = 0.0f;
  float    peakSpeedKmh    = 0.0f;
  float    tripKm          = 0.0f;
  float    odoPendingKm    = 0.0f;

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

static bool isArmed() {
  return (cfg.ctrlSource == SRC_RC) ? state.rcArmed : state.webArmed;
}

static uint8_t profIdx() {
  return (cfg.activeProfile > 2) ? 1 : cfg.activeProfile;
}

static ProfileConfig &activeProf() {
  return cfg.profiles[profIdx()];
}

static ProfileExt &activeExt() {
  return ext.prof[profIdx()];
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
// EVENT-LOG & TERMINAL-AUSGABE (WebSocket)
// ============================================================================
static char    logBuf[LOG_LINES][LOG_LEN];
static uint8_t logHead  = 0;
static uint8_t logCount = 0;
static int8_t  termClient = -1;

// Escaped " und \ fuer JSON-Strings
static void jsonEscape(const char *src, char *dst, size_t dstLen) {
  size_t o = 0;
  for (; *src && (o + 3) < dstLen; src++) {
    unsigned char c = (unsigned char)*src;
    if (c == '"' || c == '\\') { dst[o++] = '\\'; dst[o++] = c; }
    else if (c >= 0x20)        { dst[o++] = c; }
  }
  dst[o] = '\0';
}

// client < 0 = an alle
static void wsSendLine(int8_t client, const char *type, const char *line) {
  char esc[TERM_LEN * 2 + 4];
  jsonEscape(line, esc, sizeof(esc));
  char buf[TERM_LEN * 2 + 40];
  snprintf(buf, sizeof(buf), "{\"type\":\"%s\",\"t\":\"%s\"}", type, esc);
  if (client < 0) {
    if (webSocket.connectedClients() > 0 && ESP.getFreeHeap() > 10000) webSocket.broadcastTXT(buf);
  } else {
    webSocket.sendTXT((uint8_t)client, buf);
  }
}

static void klog(const char *fmt, ...) {
  char tmp[LOG_LEN - 10];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  snprintf(logBuf[logHead], LOG_LEN, "[%lu] %s", (unsigned long)(millis() / 1000UL), tmp);
  wsSendLine(-1, "log", logBuf[logHead]);
  logHead = (logHead + 1) % LOG_LINES;
  if (logCount < LOG_LINES) logCount++;
}

static void tprintf(const char *fmt, ...) {
  if (termClient < 0) return;
  char line[TERM_LEN];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  wsSendLine(termClient, "term", line);
}

static void sendLogBacklog(uint8_t num) {
  uint8_t start = (logHead + LOG_LINES - logCount) % LOG_LINES;
  for (uint8_t i = 0; i < logCount; i++) {
    wsSendLine((int8_t)num, "log", logBuf[(start + i) % LOG_LINES]);
  }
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
// nach dem naechsten gueltigen Frame gesucht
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
      klog("CRC erkannt: %s", CRC_MODE_NAMES[m]);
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

  if (state.stmRxFrames == 0) klog("Board verbunden (%.1f V)", d.volt);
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
  state.powerW     = state.voltageV * fabsf(d.amp);
  if (fabsf(d.amp) > state.peakAmp) state.peakAmp = fabsf(d.amp);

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
  if (isArmed()) { klog("Schleifentest abgelehnt: Fahrzeug ist freigegeben"); return; }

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
  klog("Loopback-Test: %s", ok ? "OK" : "FEHLER");
}

// ============================================================================
// STEUERUNG, AUTO-SWITCH, START/END-WERTE, EXPO, FAILSAFE & FEHLERLOGIK
// ============================================================================
float applyExpo(float normVal, uint8_t expoPct) {
  float e = constrain(expoPct, 0, 85) / 100.0f;
  return (1.0f - e) * normVal + e * normVal * normVal * normVal;
}

// norm (-1..1) -> Ausgabe:  START + (END-START) * expo(|norm|), Vorzeichen bleibt erhalten
static int16_t shapeOutput(float norm, uint8_t expoPct, int16_t startV, int16_t endV, float scale) {
  float a = fabsf(norm);
  if (a < 0.001f) return 0;
  float endF   = endV * scale;
  float startF = ((float)startV < endF) ? (float)startV : endF;
  float v      = startF + (endF - startF) * applyExpo(a, expoPct);
  return (int16_t)((norm < 0.0f) ? -v : v);
}

float mapChannelNorm(uint8_t chIdx, bool bidirectional, bool invert, int16_t trimUs) {
  if (chIdx >= 16) return 0.0f;
  int32_t us = rcChannels[chIdx];
  float val = 0.0f;

  if (bidirectional) {
    int32_t diff = us - 1500 - trimUs;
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

static bool chHigh(uint8_t ch) {
  return state.rcConnected && ch < 16 && rcChannels[ch] > 1700;
}

void updateControlAndFailsafe(float dtSec) {
  static bool    prevArmed = false;
  static bool    prevKill  = false;
  static uint8_t prevErr   = 0;
  static uint8_t prevProf  = 255;

  uint32_t now = millis();

  if (state.speedKmh > 0.3f) {
    float d = (state.speedKmh * dtSec) / 3600.0f;
    state.tripKm       += d;
    state.odoPendingKm += d;
  }

  // ---------------- RC-Link-Bewertung ----------------
  bool chanAlive      = (linkStats.lastChanMs > 0) && ((now - linkStats.lastChanMs) < RC_CHAN_TIMEOUT_MS);
  bool statsFresh     = (linkStats.lastStatsMs > 0) && ((now - linkStats.lastStatsMs) < 1200);
  bool linkQualityOk  = !statsFresh || (linkStats.lq > 0);
  bool thrFailsafeLow = (cfg.chThr < 16) && (rcChannels[cfg.chThr] < 960);

  state.rcConnected = chanAlive && linkQualityOk && !thrFailsafeLow;

  if (state.rcConnected != state.prevRcConnected) {
    if (state.rcConnected) klog("RC-Link OK (LQ %u%%)", linkStats.lq);
    else                   klog("RC-Link verloren");
  }

  // Bei JEDEM (Re-)Connect muss der ARM-Schalter erst wieder LOW gesehen werden
  if (state.rcConnected && !state.prevRcConnected) {
    state.armSwitchWasLow = false;
    if (cfg.autoSwitchRc) {
      if (cfg.ctrlSource != SRC_RC) klog("Auto-Wechsel auf RC");
      cfg.ctrlSource    = SRC_RC;
      state.webArmed    = false;
      state.webTimedOut = false;
      state.webLock     = false;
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
  if (cfg.activeProfile != prevProf) {
    prevProf = cfg.activeProfile;
    klog("Profil P%u: %s", cfg.activeProfile + 1, activeProf().name);
  }

  // ---------------- NOT-AUS (Kill) - wirkt auch im Web-Modus ----------------
  bool killHigh = chHigh(ext.chKill);
  if (killHigh != prevKill) {
    prevKill = killHigh;
    klog(killHigh ? "NOT-AUS aktiv" : "NOT-AUS frei");
  }
  state.killActive = killHigh;
  if (killHigh) {
    state.rcArmed         = false;
    state.armSwitchWasLow = false;
    state.webArmed        = false;
    state.webLock         = true;
    state.outSpeed        = 0;
  }

  // ---------------- ARM-Logik (RC) ----------------
  // Scharf schalten nur: verbunden + ARM-Schalter HIGH + vorher LOW gesehen + Gas = 0 + kein Kill
  bool rawArmHigh = false;
  if (state.rcConnected && cfg.chArm < 16) {
    uint16_t aUs = rcChannels[cfg.chArm];
    rawArmHigh = cfg.invArm ? (aUs < 1300) : (aUs > 1700);
  }

  float rawThrCheck = state.rcConnected ? mapChannelNorm(cfg.chThr, cfg.thrBidirectional, cfg.invThr, 0) : 0.0f;
  bool  thrIsZero   = (fabsf(rawThrCheck) < 0.04f);

  if (!state.rcConnected) {
    state.rcArmed = false;
  } else if (!rawArmHigh) {
    state.rcArmed = false;
    if (!killHigh) state.armSwitchWasLow = true;
  } else if (!state.rcArmed && state.armSwitchWasLow && thrIsZero && !killHigh) {
    state.rcArmed       = true;
    state.lastActivityMs = now;
  }

  // ---------------- Auto-Disarm bei Leerlauf ----------------
  if (ext.idleDisarmMin > 0 && isArmed() &&
      (now - state.lastActivityMs) > (uint32_t)ext.idleDisarmMin * 60000UL) {
    state.rcArmed         = false;
    state.armSwitchWasLow = false;
    state.webArmed        = false;
    state.webLock         = true;
    klog("Auto-Disarm nach %u min Leerlauf", ext.idleDisarmMin);
  }

  // ---------------- Speed-Limit (Poti) & Akku-Schonmodus ----------------
  uint8_t lim = 100;
  if (ext.chLimit < 16 && state.rcConnected) {
    float t = constrain((rcChannels[ext.chLimit] - 1000) / 1000.0f, 0.0f, 1.0f);
    lim = ext.limitMinPct + (uint8_t)((100 - ext.limitMinPct) * t);
  }
  state.limitPct = lim;

  bool stmFresh = (state.stmRxFrames > 0) && ((now - state.lastStmRxMs) < STM_TIMEOUT_MS);
  float warnV = ext.batWarnCv / 100.0f;
  if (stmFresh && state.voltageV > 10.0f) {
    bool prevLimp = state.limpActive;
    if (state.voltageV < warnV)              state.limpActive = true;
    else if (state.voltageV > warnV + 0.5f)  state.limpActive = false;
    if (prevLimp != state.limpActive) {
      klog(state.limpActive ? "Akku-Schonmodus AN (%.1f V)" : "Akku-Schonmodus AUS (%.1f V)", state.voltageV);
    }
  }

  // ---------------- Sollwerte ----------------
  ProfileConfig &prof = activeProf();
  ProfileExt    &pe   = activeExt();
  float normThr = 0.0f;
  float normStr = 0.0f;
  bool  brakeActive = false;

  if (cfg.ctrlSource == SRC_RC) {
    if (state.rcConnected && state.rcArmed) {
      normThr = mapChannelNorm(cfg.chThr, cfg.thrBidirectional, cfg.invThr, 0);
      normStr = mapChannelNorm(cfg.chSteer, true, cfg.invSteer, ext.steerTrimUs);

      if (!cfg.thrBidirectional && chHigh(cfg.chReverse)) {
        normThr = -normThr;
      }
      if (chHigh(cfg.chBrake)) {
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
      klog("Handy-Verbindung abgerissen");
    }
    if (state.webArmed) {
      normThr = constrain(state.webThrRaw / 1000.0f, -1.0f, 1.0f);
      normStr = constrain(state.webSteerRaw / 1000.0f, -1.0f, 1.0f);
    }
  }

  if (brakeActive) normThr = 0.0f;

  float speedRatio = fabsf(applyExpo(fabsf(normThr), prof.thrExpo));
  normStr *= (1.0f - (speedRatio * (cfg.speedSteerReduce / 100.0f)));

  float factor   = (state.limitPct / 100.0f) * (state.limpActive ? (ext.batLimpPct / 100.0f) : 1.0f);
  float revScale = (normThr < 0.0f) ? (pe.revLimitPct / 100.0f) : 1.0f;

  state.targetSpeed = shapeOutput(normThr, prof.thrExpo,   pe.startSpeed, prof.maxSpeed, factor * revScale);
  state.targetSteer = shapeOutput(normStr, prof.steerExpo, pe.startSteer, prof.maxSteer, 1.0f);

  if (state.targetSpeed != 0 || state.targetSteer != 0 || state.outSpeed != 0) {
    state.lastActivityMs = now;
  }

  int16_t stepUp   = prof.rampStep;
  int16_t stepDown = pe.rampDown;

  if (state.outSpeed < state.targetSpeed) {
    int16_t step = (state.outSpeed < 0) ? stepDown : stepUp;
    state.outSpeed = min((int16_t)(state.outSpeed + step), state.targetSpeed);
  } else if (state.outSpeed > state.targetSpeed) {
    int16_t step = (state.outSpeed > 0) ? stepDown : stepUp;
    state.outSpeed = max((int16_t)(state.outSpeed - step), state.targetSpeed);
  }

  state.outSteer = state.targetSteer;

  // ---------------- ARM-Wechsel loggen, Odometer sichern ----------------
  bool armedNow = isArmed();
  if (armedNow != prevArmed) {
    prevArmed = armedNow;
    if (armedNow) {
      klog("FREIGEGEBEN (%s, P%u)", cfg.ctrlSource == SRC_RC ? "RC" : "WEB", cfg.activeProfile + 1);
    } else {
      klog("GESPERRT");
      if (state.odoPendingKm >= 0.1f) {
        ext.totalKm += state.odoPendingKm;
        state.odoPendingKm = 0.0f;
        markConfigDirty();
      }
    }
  }

  // ---------------- Hilfsausgaenge ----------------
  state.aux1On = chHigh(ext.chAux1) || state.webAux1 || (ext.aux1AutoArm && armedNow);
  bool webHorn = state.webAux2Latch || (state.webAux2 && (now - state.webAux2Ms) < 600);
  state.aux2On = chHigh(ext.chAux2) || webHorn;

  // ---------------- Fehlerlogik ----------------
  float cutV = ext.batCutCv / 100.0f;
  uint8_t err = ERR_NONE;
  if (state.loopbackResult == 0) {
    err = ERR_LOOPBACK_FAIL;
  } else if (state.voltageV > 10.0f && state.voltageV < cutV) {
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
  if (err != prevErr) {
    prevErr = err;
    if (err == ERR_NONE) klog("Fehler behoben");
    else                 klog("E0%u %s", err, ERR_SHORT[err]);
  }
  state.activeErr = err;

  // ---------------- Pre-Flight-Checks ----------------
  bool batOk = !(state.voltageV > 10.0f && state.voltageV < cutV);
  uint8_t m = 0;
  if (state.rcConnected)                   m |= 0x01;
  if (stmFresh)                            m |= 0x02;
  if (batOk)                               m |= 0x04;
  if (state.armSwitchWasLow)               m |= 0x08;
  if (thrIsZero)                           m |= 0x10;
  if (!killHigh)                           m |= 0x20;
  state.preMask = m;
}

// ============================================================================
// PERSISTENZ (LITTLEFS) - verzoegertes Speichern, nie waehrend ARMED
// ============================================================================
static bool     cfgDirty      = false;
static uint32_t cfgDirtyMs    = 0;
static uint32_t lastSavedHash = 0;
static uint32_t lastExtHash   = 0;

static uint32_t fnv1a(const void *data, size_t n) {
  const uint8_t *p = (const uint8_t *)data;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < n; i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

// Aenderungen werden gesammelt und ~1 s spaeter geschrieben (schont den Flash).
void markConfigDirty() {
  cfgDirty   = true;
  cfgDirtyMs = millis();
}

static bool writeBlob(const char *path, const void *data, size_t n) {
  File f = LittleFS.open(path, "w");
  if (!f) return false;
  size_t w = f.write((const uint8_t *)data, n);
  f.close();
  return w == n;
}

static void writeConfig() {
  cfg.magic = CFG_MAGIC;
  ext.magic = EXT_MAGIC;
  uint32_t h1 = fnv1a(&cfg, sizeof(cfg));
  uint32_t h2 = fnv1a(&ext, sizeof(ext));
  bool wrote = false;
  if (h1 != lastSavedHash && writeBlob("/cfg.bin", &cfg, sizeof(cfg))) { lastSavedHash = h1; wrote = true; }
  if (h2 != lastExtHash   && writeBlob("/ext.bin", &ext, sizeof(ext))) { lastExtHash   = h2; wrote = true; }
  if (wrote) klog("Konfiguration gespeichert");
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
    p.maxSpeed  = constrain(p.maxSpeed, (int16_t)50, (int16_t)MAX_DRIVE_VAL);
    p.maxSteer  = constrain(p.maxSteer, (int16_t)50, (int16_t)MAX_DRIVE_VAL);
    p.thrExpo   = constrain(p.thrExpo,   (uint8_t)0, (uint8_t)80);
    p.steerExpo = constrain(p.steerExpo, (uint8_t)0, (uint8_t)80);
    p.rampStep  = constrain(p.rampStep, (uint16_t)2, (uint16_t)2000);
  }
}

static void sanitizeExt() {
  for (uint8_t i = 0; i < 3; i++) {
    ProfileExt &e = ext.prof[i];
    e.startSpeed  = constrain(e.startSpeed, (int16_t)0, (int16_t)MAX_DRIVE_VAL);
    e.startSteer  = constrain(e.startSteer, (int16_t)0, (int16_t)MAX_DRIVE_VAL);
    if (e.startSpeed > cfg.profiles[i].maxSpeed) e.startSpeed = cfg.profiles[i].maxSpeed;
    if (e.startSteer > cfg.profiles[i].maxSteer) e.startSteer = cfg.profiles[i].maxSteer;
    e.rampDown    = constrain(e.rampDown, (uint16_t)2, (uint16_t)4000);
    e.revLimitPct = constrain(e.revLimitPct, (uint8_t)10, (uint8_t)100);
  }
  ext.chKill  = sanitizeCh(ext.chKill,  true, 255);
  ext.chLimit = sanitizeCh(ext.chLimit, true, 255);
  ext.chAux1  = sanitizeCh(ext.chAux1,  true, 255);
  ext.chAux2  = sanitizeCh(ext.chAux2,  true, 255);
  ext.limitMinPct   = constrain(ext.limitMinPct, (uint8_t)5, (uint8_t)100);
  ext.batLimpPct    = constrain(ext.batLimpPct, (uint8_t)20, (uint8_t)100);
  ext.idleDisarmMin = constrain(ext.idleDisarmMin, (uint8_t)0, (uint8_t)60);
  ext.batWarnCv     = constrain(ext.batWarnCv, (uint16_t)2500, (uint16_t)4300);
  ext.batCutCv      = constrain(ext.batCutCv,  (uint16_t)2500, (uint16_t)4300);
  ext.steerTrimUs   = constrain(ext.steerTrimUs, (int16_t)-150, (int16_t)150);
  if (!(ext.totalKm >= 0.0f && ext.totalKm < 1000000.0f)) ext.totalKm = 0.0f;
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
  if (LittleFS.exists("/ext.bin")) {
    File f = LittleFS.open("/ext.bin", "r");
    if (f && f.size() == sizeof(ExtConfig)) {
      ExtConfig tmp;
      size_t n = f.read((uint8_t *)&tmp, sizeof(ExtConfig));
      if (n == sizeof(ExtConfig) && tmp.magic == EXT_MAGIC) {
        ext = tmp;
      }
    }
    if (f) f.close();
  }
  sanitizeConfig();
  sanitizeExt();
  lastSavedHash = fnv1a(&cfg, sizeof(cfg));
  lastExtHash   = fnv1a(&ext, sizeof(ext));
}

// ============================================================================
// GEMEINSAME AKTIONEN (WebSocket + Terminal)
// ============================================================================
static void setControlSource(uint8_t s) {
  if (s > 1) return;
  cfg.ctrlSource        = s;
  state.webArmed        = false;
  state.webTimedOut     = false;
  state.webLock         = false;
  state.webThrRaw       = 0;
  state.webSteerRaw     = 0;
  state.rcArmed         = false;
  state.armSwitchWasLow = false;
  markConfigDirty();
  klog("Steuerquelle: %s", s == SRC_RC ? "RC" : "WEB");
}

static void applyProtocol(int pm) {
  if (pm < 0 || pm > 1 || pm == cfg.protoMode) return;
  cfg.protoMode         = (uint8_t)pm;
  state.detectedCrcMode = (pm == PROTO_ROBO) ? 5 : 1;
  resetUartStats();
  markConfigDirty();
  klog("Protokoll: %s", pm == PROTO_ROBO ? "RoboDurden" : "EFeru");
}

static void applyBaud(uint32_t b) {
  b = constrain(b, 9600UL, 250000UL);
  if (b == cfg.stmBaud) return;
  cfg.stmBaud = b;
  initStmSerial(cfg.stmBaud);
  resetUartStats();
  markConfigDirty();
  klog("Board-Baudrate: %lu", (unsigned long)b);
}

static void doReboot() {
  if (cfgDirty && !isArmed()) writeConfig();
  delay(150);
  ESP.restart();
}

// ============================================================================
// TERMINAL
// ============================================================================
struct ParamDef {
  const char *key;
  void       *ptr;
  uint8_t     type;
  long        mn;
  long        mx;
};

static const ParamDef PARAMS[] = {
  {"wheel",    &cfg.wheelDiameterMm,  PT_U16,      100, 600},
  {"dead",     &cfg.deadzoneUs,       PT_U16,      0,   150},
  {"steerred", &cfg.speedSteerReduce, PT_U8,       0,   80},
  {"tx",       &cfg.txIntervalMs,     PT_U16,      10,  200},
  {"crc",      &cfg.crcMode,          PT_U8,       0,   16},
  {"vcal",     &cfg.voltCalib,        PT_FLOAT100, 80,  120},
  {"trim",     &ext.steerTrimUs,      PT_I16,      -150, 150},
  {"limitmin", &ext.limitMinPct,      PT_U8,       5,   100},
  {"batwarn",  &ext.batWarnCv,        PT_CV,       2500, 4300},
  {"batcut",   &ext.batCutCv,         PT_CV,       2500, 4300},
  {"batlimp",  &ext.batLimpPct,       PT_U8,       20,  100},
  {"idle",     &ext.idleDisarmMin,    PT_U8,       0,   60},
  {"aux1auto", &ext.aux1AutoArm,      PT_U8,       0,   1},
  {"aux1inv",  &ext.aux1Inv,          PT_U8,       0,   1},
  {"aux2inv",  &ext.aux2Inv,          PT_U8,       0,   1}
};

static void paramAccess(void *ptr, uint8_t t, long mn, long mx, const char *key, const char *val) {
  float sc = (t == PT_FLOAT100 || t == PT_CV) ? 100.0f : 1.0f;
  if (val && *val) {
    long v = (sc > 1.0f) ? lroundf((float)atof(val) * 100.0f) : atol(val);
    if (v < mn || v > mx) {
      if (sc > 1.0f) tprintf("Fehler: %s nur %.2f..%.2f", key, mn / sc, mx / sc);
      else           tprintf("Fehler: %s nur %ld..%ld", key, mn, mx);
      return;
    }
    switch (t) {
      case PT_U8:       *(uint8_t  *)ptr = (uint8_t)v;  break;
      case PT_U16:      *(uint16_t *)ptr = (uint16_t)v; break;
      case PT_I16:      *(int16_t  *)ptr = (int16_t)v;  break;
      case PT_FLOAT100: *(float    *)ptr = v / 100.0f;  break;
      case PT_CV:       *(uint16_t *)ptr = (uint16_t)v; break;
    }
    sanitizeConfig();
    sanitizeExt();
    markConfigDirty();
  }
  float cur = 0.0f;
  switch (t) {
    case PT_U8:       cur = *(uint8_t  *)ptr; break;
    case PT_U16:      cur = *(uint16_t *)ptr; break;
    case PT_I16:      cur = *(int16_t  *)ptr; break;
    case PT_FLOAT100: cur = *(float    *)ptr; break;
    case PT_CV:       cur = *(uint16_t *)ptr / 100.0f; break;
  }
  if (sc > 1.0f) tprintf("%s = %.2f", key, cur);
  else           tprintf("%s = %ld", key, (long)cur);
}

static bool handleParam(const char *key, const char *val) {
  for (size_t i = 0; i < sizeof(PARAMS) / sizeof(PARAMS[0]); i++) {
    if (strcmp(key, PARAMS[i].key) == 0) {
      paramAccess(PARAMS[i].ptr, PARAMS[i].type, PARAMS[i].mn, PARAMS[i].mx, key, val);
      return true;
    }
  }
  return false;
}

// Keys: p1.spd p1.str p1.spd0 p1.str0 p1.expo p1.sexpo p1.ramp p1.rampd p1.rev (p1..p3)
static bool handleProfileKey(const char *key, const char *val) {
  if (key[0] != 'p' || key[1] < '1' || key[1] > '3' || key[2] != '.') return false;
  uint8_t i = key[1] - '1';
  const char *f = key + 3;
  ProfileConfig &p = cfg.profiles[i];
  ProfileExt    &e = ext.prof[i];

  void *ptr = NULL; uint8_t t = PT_U8; long mn = 0, mx = 0;
  if      (!strcmp(f, "spd"))   { ptr = &p.maxSpeed;    t = PT_I16; mn = 50; mx = MAX_DRIVE_VAL; }
  else if (!strcmp(f, "str"))   { ptr = &p.maxSteer;    t = PT_I16; mn = 50; mx = MAX_DRIVE_VAL; }
  else if (!strcmp(f, "spd0"))  { ptr = &e.startSpeed;  t = PT_I16; mn = 0;  mx = MAX_DRIVE_VAL; }
  else if (!strcmp(f, "str0"))  { ptr = &e.startSteer;  t = PT_I16; mn = 0;  mx = MAX_DRIVE_VAL; }
  else if (!strcmp(f, "expo"))  { ptr = &p.thrExpo;     t = PT_U8;  mn = 0;  mx = 80; }
  else if (!strcmp(f, "sexpo")) { ptr = &p.steerExpo;   t = PT_U8;  mn = 0;  mx = 80; }
  else if (!strcmp(f, "ramp"))  { ptr = &p.rampStep;    t = PT_U16; mn = 2;  mx = 2000; }
  else if (!strcmp(f, "rampd")) { ptr = &e.rampDown;    t = PT_U16; mn = 2;  mx = 4000; }
  else if (!strcmp(f, "rev"))   { ptr = &e.revLimitPct; t = PT_U8;  mn = 10; mx = 100; }
  else return false;

  paramAccess(ptr, t, mn, mx, key, val);
  return true;
}

static const char *chStr(uint8_t c, char *b) {
  if (c < 16) snprintf(b, 6, "CH%u", c + 1);
  else        strcpy(b, "--");
  return b;
}

static void toLowerStr(char *s) {
  for (; *s; s++) if (*s >= 'A' && *s <= 'Z') *s = *s + 32;
}

static void termHelp() {
  tprintf("Befehle:");
  tprintf("  status | ch | wifi | uart | dump | clear");
  tprintf("  profile <1-3> | src rc|web | disarm | trip reset");
  tprintf("  aux1 on|off | aux2 on|off");
  tprintf("  get [key] | set <key> <wert> | save");
  tprintf("  factory confirm | reboot");
  tprintf("Keys: wheel vcal dead steerred trim tx crc baud proto");
  tprintf("  limitmin batwarn batcut batlimp idle aux1auto aux1inv aux2inv");
  tprintf("  ssid pass apssid appass (Neustart noetig)");
  tprintf("  p1..p3 .spd .str .spd0 .str0 .expo .sexpo .ramp .rampd .rev");
}

static void termDump() {
  char a[6], b[6], c[6], d[6], e[6], f[6];
  tprintf("proto=%u baud=%lu crc=%u tx=%ums wheel=%umm vcal=%.2f",
          cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, cfg.txIntervalMs,
          cfg.wheelDiameterMm, cfg.voltCalib);
  tprintf("thr=%s steer=%s arm=%s prof=%s brake=%s rev=%s",
          chStr(cfg.chThr, a), chStr(cfg.chSteer, b), chStr(cfg.chArm, c),
          chStr(cfg.chProfile, d), chStr(cfg.chBrake, e), chStr(cfg.chReverse, f));
  tprintf("kill=%s limit=%s aux1=%s aux2=%s dead=%uus trim=%dus",
          chStr(ext.chKill, a), chStr(ext.chLimit, b), chStr(ext.chAux1, c),
          chStr(ext.chAux2, d), cfg.deadzoneUs, ext.steerTrimUs);
  tprintf("limitmin=%u%% batwarn=%.2fV batcut=%.2fV batlimp=%u%% idle=%umin",
          ext.limitMinPct, ext.batWarnCv / 100.0f, ext.batCutCv / 100.0f,
          ext.batLimpPct, ext.idleDisarmMin);
  for (uint8_t i = 0; i < 3; i++) {
    ProfileConfig &p = cfg.profiles[i];
    ProfileExt    &x = ext.prof[i];
    tprintf("p%u: spd=%d..%d str=%d..%d expo=%u/%u ramp=%u/%u rev=%u%%",
            i + 1, x.startSpeed, p.maxSpeed, x.startSteer, p.maxSteer,
            p.thrExpo, p.steerExpo, p.rampStep, x.rampDown, x.revLimitPct);
  }
}

static bool termGet(const char *key) {
  if (!strcmp(key, "baud"))   { tprintf("baud = %lu", (unsigned long)cfg.stmBaud); return true; }
  if (!strcmp(key, "proto"))  { tprintf("proto = %u", cfg.protoMode); return true; }
  if (!strcmp(key, "ssid"))   { tprintf("ssid = %s", cfg.staSsid); return true; }
  if (!strcmp(key, "apssid")) { tprintf("apssid = %s", cfg.apSsid); return true; }
  if (handleProfileKey(key, NULL)) return true;
  return handleParam(key, NULL);
}

static void termSet(const char *key, const char *val) {
  if (!strcmp(key, "baud"))  { applyBaud((uint32_t)atol(val)); tprintf("baud = %lu", (unsigned long)cfg.stmBaud); return; }
  if (!strcmp(key, "proto")) { applyProtocol(atoi(val)); tprintf("proto = %u", cfg.protoMode); return; }
  if (!strcmp(key, "ssid"))  { strlcpy(cfg.staSsid, val, sizeof(cfg.staSsid)); markConfigDirty(); tprintf("ssid gesetzt - Neustart noetig"); return; }
  if (!strcmp(key, "pass"))  { strlcpy(cfg.staPass, val, sizeof(cfg.staPass)); markConfigDirty(); tprintf("pass gesetzt - Neustart noetig"); return; }
  if (!strcmp(key, "apssid")) {
    if (strlen(val) < 1) { tprintf("Fehler: leer"); return; }
    strlcpy(cfg.apSsid, val, sizeof(cfg.apSsid)); markConfigDirty(); tprintf("apssid gesetzt - Neustart noetig"); return;
  }
  if (!strcmp(key, "appass")) {
    if (strlen(val) < 8) { tprintf("Fehler: mind. 8 Zeichen"); return; }
    strlcpy(cfg.apPass, val, sizeof(cfg.apPass)); markConfigDirty(); tprintf("appass gesetzt - Neustart noetig"); return;
  }
  if (handleProfileKey(key, val)) return;
  if (handleParam(key, val)) return;
  tprintf("Unbekannter Key: %s (help)", key);
}

static void execCommand(uint8_t num, const char *line) {
  termClient = (int8_t)num;

  char buf[TERM_LEN];
  strlcpy(buf, line, sizeof(buf));
  char *p = buf;
  while (*p == ' ') p++;
  if (!*p) { termClient = -1; return; }
  char *cmd = p;
  while (*p && *p != ' ') p++;
  if (*p) *p++ = '\0';
  while (*p == ' ') p++;
  char *a1 = p;
  while (*p && *p != ' ') p++;
  if (*p) *p++ = '\0';
  while (*p == ' ') p++;
  char *a2 = p;                 // Rest der Zeile (z.B. SSID mit Leerzeichen)
  toLowerStr(cmd);
  toLowerStr(a1);

  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
    termHelp();
  } else if (!strcmp(cmd, "status")) {
    tprintf("ARM:%s  SRC:%s  P%u  ERR:E0%u (%s)", isArmed() ? "JA" : "nein",
            cfg.ctrlSource == SRC_RC ? "RC" : "WEB", cfg.activeProfile + 1, state.activeErr, ERR_SHORT[state.activeErr]);
    tprintf("Akku %.2fV  Strom %.2fA  %.0fW  Speed %.1f km/h", state.voltageV, state.ampTotal, state.powerW, state.speedKmh);
    tprintf("Trip %.2f km  Total %.1f km  Limit %u%%  Schonmodus %s", state.tripKm,
            ext.totalKm + state.odoPendingKm, state.limitPct, state.limpActive ? "AN" : "aus");
    tprintf("RC: %s LQ %u%% RSSI -%u  Board: %lu OK / %lu CRC",
            state.rcConnected ? "OK" : "LOST", linkStats.lq, linkStats.rssi1,
            (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs);
    tprintf("Heap %u  Uptime %lus  Reset: %s", ESP.getFreeHeap(), (unsigned long)(millis() / 1000UL),
            ESP.getResetReason().c_str());
  } else if (!strcmp(cmd, "ch")) {
    tprintf("CH1-8 : %u %u %u %u %u %u %u %u", rcChannels[0], rcChannels[1], rcChannels[2], rcChannels[3],
            rcChannels[4], rcChannels[5], rcChannels[6], rcChannels[7]);
    tprintf("CH9-16: %u %u %u %u %u %u %u %u", rcChannels[8], rcChannels[9], rcChannels[10], rcChannels[11],
            rcChannels[12], rcChannels[13], rcChannels[14], rcChannels[15]);
  } else if (!strcmp(cmd, "wifi")) {
    IPAddress ap = WiFi.softAPIP();
    tprintf("AP: %s  IP %u.%u.%u.%u  Clients %u", cfg.apSsid, ap[0], ap[1], ap[2], ap[3], WiFi.softAPgetStationNum());
    if (WiFi.status() == WL_CONNECTED) {
      IPAddress st = WiFi.localIP();
      tprintf("STA: %s  IP %u.%u.%u.%u", cfg.staSsid, st[0], st[1], st[2], st[3]);
    } else {
      tprintf("STA: nicht verbunden (%s)", strlen(cfg.staSsid) ? cfg.staSsid : "keine SSID");
    }
  } else if (!strcmp(cmd, "uart")) {
    tprintf("Proto %u  Baud %lu  CRC %u (erkannt %u)", cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, state.detectedCrcMode);
    tprintf("Frames %lu  CRC-Fehler %lu  Short %lu  Header %lu  %lu B/s",
            (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs, (unsigned long)state.stmShortFrames,
            (unsigned long)state.stmHeaderHits, (unsigned long)state.stmBytesPerSec);
    tprintf("CRSF: Chan %lu  Stats %lu  CRC-Fehler %lu", (unsigned long)linkStats.chanFrames,
            (unsigned long)linkStats.statsFrames, (unsigned long)linkStats.crcErrors);
  } else if (!strcmp(cmd, "dump")) {
    termDump();
  } else if (!strcmp(cmd, "get")) {
    if (!*a1) termDump();
    else if (!termGet(a1)) tprintf("Unbekannter Key: %s", a1);
  } else if (!strcmp(cmd, "set")) {
    if (!*a1 || !*a2) tprintf("Nutzung: set <key> <wert>");
    else termSet(a1, a2);
  } else if (!strcmp(cmd, "profile")) {
    int pn = atoi(a1);
    if (pn < 1 || pn > 3) tprintf("Nutzung: profile <1-3>");
    else { cfg.activeProfile = (uint8_t)(pn - 1); markConfigDirty(); tprintf("Profil P%d aktiv", pn); }
  } else if (!strcmp(cmd, "src")) {
    if (!strcmp(a1, "rc"))       { setControlSource(SRC_RC);  tprintf("Quelle: RC"); }
    else if (!strcmp(a1, "web")) { setControlSource(SRC_WEB); tprintf("Quelle: WEB"); }
    else tprintf("Nutzung: src rc|web");
  } else if (!strcmp(cmd, "disarm")) {
    state.rcArmed = false; state.armSwitchWasLow = false;
    state.webArmed = false; state.webLock = true;
    tprintf("DISARMED (ARM-Schalter muss erst wieder unten gewesen sein)");
  } else if (!strcmp(cmd, "trip")) {
    state.tripKm = 0.0f; state.peakSpeedKmh = 0.0f; state.minVoltageV = 99.9f; state.peakAmp = 0.0f;
    tprintf("Trip, Peak-Werte und Min-Spannung zurueckgesetzt");
  } else if (!strcmp(cmd, "aux1") || !strcmp(cmd, "aux2")) {
    bool on = !strcmp(a1, "on");
    if (!on && strcmp(a1, "off")) { tprintf("Nutzung: %s on|off", cmd); }
    else {
      if (cmd[3] == '1') state.webAux1 = on; else state.webAux2Latch = on;
      tprintf("%s %s", cmd, on ? "an" : "aus");
    }
  } else if (!strcmp(cmd, "save")) {
    if (isArmed()) tprintf("Fehler: ARMED - Speichern erst nach Disarm");
    else { writeConfig(); cfgDirty = false; tprintf("gespeichert"); }
  } else if (!strcmp(cmd, "factory")) {
    if (strcmp(a1, "confirm")) tprintf("ACHTUNG: loescht alle Einstellungen. Bestaetigen: factory confirm");
    else if (isArmed()) tprintf("Fehler: ARMED");
    else { LittleFS.remove("/cfg.bin"); LittleFS.remove("/ext.bin"); tprintf("Werkseinstellungen - Neustart..."); delay(200); ESP.restart(); }
  } else if (!strcmp(cmd, "reboot")) {
    if (isArmed()) tprintf("Fehler: ARMED");
    else { tprintf("Neustart..."); doReboot(); }
  } else if (!strcmp(cmd, "clear")) {
    // wird im Browser lokal ausgefuehrt
  } else {
    tprintf("Unbekannt: %s  (help)", cmd);
  }
  termClient = -1;
}

// ============================================================================
// LIQUID-GLASS WEB-INTERFACE (60 FPS GPU-INTERPOLATION)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#07090d">
<title>KART // TELEMETRY &amp; CONTROL</title>
<style>
  :root {
    --bg: #07090d;
    --text: #e9edf5;
    --muted: #8e98ab;
    --accent: #ffb02e;
    --ok: #34d399;
    --err: #fb5a5a;
    --info: #5cc8ff;
    --edge: rgba(255,255,255,0.17);
    --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    --sans: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;

    /* Kratzer: kurze, duenne Linien - bewusst sparsam */
    --scr1: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 300 120' preserveAspectRatio='none'%3E%3Cg fill='none' stroke='rgba(255,255,255,.26)' stroke-width='.8'%3E%3Cpath vector-effect='non-scaling-stroke' d='M212 18 L289 6'/%3E%3Cpath vector-effect='non-scaling-stroke' stroke='rgba(255,255,255,.14)' d='M226 30 L276 22'/%3E%3Cpath vector-effect='non-scaling-stroke' d='M14 101 L81 83'/%3E%3Cpath vector-effect='non-scaling-stroke' stroke='rgba(255,255,255,.12)' d='M30 111 L92 96'/%3E%3C/g%3E%3C/svg%3E");
    --scr2: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 300 120' preserveAspectRatio='none'%3E%3Cg fill='none' stroke='rgba(255,255,255,.24)' stroke-width='.8'%3E%3Cpath vector-effect='non-scaling-stroke' d='M40 14 L121 40'/%3E%3Cpath vector-effect='non-scaling-stroke' stroke='rgba(255,255,255,.13)' d='M58 10 L96 22'/%3E%3Cpath vector-effect='non-scaling-stroke' d='M231 96 L291 71'/%3E%3Cpath vector-effect='non-scaling-stroke' stroke='rgba(255,255,255,.11)' d='M247 108 L283 93'/%3E%3C/g%3E%3C/svg%3E");
    --scr3: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 300 120' preserveAspectRatio='none'%3E%3Cg fill='none' stroke='rgba(255,255,255,.22)' stroke-width='.8'%3E%3Cpath vector-effect='non-scaling-stroke' d='M150 6 L236 31'/%3E%3Cpath vector-effect='non-scaling-stroke' stroke='rgba(255,255,255,.12)' d='M170 4 L207 15'/%3E%3Cpath vector-effect='non-scaling-stroke' d='M6 72 L63 96'/%3E%3C/g%3E%3C/svg%3E");

    /* Haarrisse */
    --crackA: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 100 78'%3E%3Cg fill='none' stroke-linejoin='round'%3E%3Cpath d='M0 0 L19 13 L15 27 L33 39 L29 54 L46 78' stroke='rgba(0,0,0,.5)' stroke-width='1.6'/%3E%3Cpath d='M0 0 L19 13 L15 27 L33 39 L29 54 L46 78' stroke='rgba(255,255,255,.5)' stroke-width='.7'/%3E%3Cpath d='M19 13 L40 9 L58 15' stroke='rgba(255,255,255,.32)' stroke-width='.6'/%3E%3Cpath d='M33 39 L55 36 L68 47' stroke='rgba(255,255,255,.26)' stroke-width='.6'/%3E%3C/g%3E%3C/svg%3E");
    --crackB: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 110 70'%3E%3Cg fill='none' stroke-linejoin='round'%3E%3Cpath d='M110 70 L89 58 L93 44 L73 34 L78 19 L59 0' stroke='rgba(0,0,0,.5)' stroke-width='1.6'/%3E%3Cpath d='M110 70 L89 58 L93 44 L73 34 L78 19 L59 0' stroke='rgba(255,255,255,.48)' stroke-width='.7'/%3E%3Cpath d='M93 44 L108 38' stroke='rgba(255,255,255,.3)' stroke-width='.6'/%3E%3Cpath d='M73 34 L52 38 L40 52' stroke='rgba(255,255,255,.24)' stroke-width='.6'/%3E%3C/g%3E%3C/svg%3E");
    --chipEdge: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 28 28'%3E%3Cpath d='M2 0 L5 6 L13 8 L15 15 L23 18 L28 28' fill='none' stroke='rgba(255,255,255,.55)' stroke-width='.9'/%3E%3C/svg%3E");
  }
  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; }
  html { background: var(--bg); }
  body {
    color: var(--text);
    font-family: var(--sans);
    font-size: 13px;
    line-height: 1.4;
    -webkit-user-select: none;
    user-select: none;
    min-height: 100vh;
  }
  /* Farbwolken hinter dem Glas */
  body::before {
    content: "";
    position: fixed; inset: 0; z-index: -1;
    background:
      radial-gradient(60vmax 40vmax at 8% -6%, rgba(255,176,46,0.22), transparent 62%),
      radial-gradient(55vmax 45vmax at 98% 8%, rgba(92,200,255,0.17), transparent 62%),
      radial-gradient(70vmax 50vmax at 38% 112%, rgba(150,110,255,0.13), transparent 62%),
      #07090d;
  }
  input, select { -webkit-user-select: text; user-select: text; }
  .mono { font-family: var(--mono); font-variant-numeric: tabular-nums; }

  /* ---------- Glas-Grundelemente ---------- */
  header, .card, .kpi, .btn, nav, .badge, .chipx {
    -webkit-backdrop-filter: blur(16px) saturate(150%);
    backdrop-filter: blur(16px) saturate(150%);
  }
  header {
    position: sticky; top: 0; z-index: 50;
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
    padding: 9px 12px;
    background: linear-gradient(180deg, rgba(255,255,255,0.10), rgba(255,255,255,0.04));
    border-bottom: 1px solid var(--edge);
    box-shadow: inset 0 1px 0 rgba(255,255,255,0.2), 0 6px 20px rgba(0,0,0,0.35);
  }
  .brand { font-weight: 700; letter-spacing: 0.1em; font-size: 12px; color: var(--muted); }
  .brand span { color: var(--text); }
  .badges { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
  .badge {
    font-family: var(--mono); font-size: 11px; padding: 2px 8px; border-radius: 99px;
    border: 1px solid rgba(255,255,255,0.14); background: rgba(255,255,255,0.05); color: var(--muted);
  }
  .badge.ok   { border-color: rgba(52,211,153,0.6); color: var(--ok); }
  .badge.warn { border-color: rgba(255,176,46,0.6); color: var(--accent); }
  .badge.err  { border-color: rgba(251,90,90,0.7); color: var(--err); background: rgba(251,90,90,0.14); }
  .fxbtn {
    font: 700 10px var(--mono); letter-spacing: 0.08em; color: var(--muted);
    background: rgba(255,255,255,0.05); border: 1px solid rgba(255,255,255,0.14);
    border-radius: 99px; padding: 2px 8px; cursor: pointer;
  }
  .fxbtn.on { color: var(--info); border-color: rgba(92,200,255,0.5); }

  nav {
    display: grid; grid-template-columns: repeat(5, 1fr);
    background: rgba(255,255,255,0.045);
    border-bottom: 1px solid rgba(255,255,255,0.1);
  }
  nav button {
    background: transparent; border: none; border-bottom: 2px solid transparent;
    color: var(--muted); padding: 11px 2px; font-size: 10.5px; font-weight: 700;
    letter-spacing: 0.06em; cursor: pointer;
  }
  nav button.active {
    color: var(--text);
    background: linear-gradient(180deg, rgba(255,255,255,0.10), rgba(255,255,255,0.02));
    border-bottom-color: var(--accent);
  }

  main { max-width: 720px; margin: 0 auto; padding: 12px 10px 40px; display: flex; flex-direction: column; gap: 12px; }
  .page { display: none; flex-direction: column; gap: 12px; }
  .page.active { display: flex; }

  .card {
    position: relative; overflow: hidden;
    border-radius: 16px; padding: 12px 14px;
    background: linear-gradient(135deg, rgba(255,255,255,0.11), rgba(255,255,255,0.035) 42%, rgba(255,255,255,0.065));
    border: 1px solid var(--edge);
    box-shadow: inset 0 1px 0 rgba(255,255,255,0.24), inset 0 -1px 0 rgba(0,0,0,0.4), 0 10px 28px rgba(0,0,0,0.38);
  }
  /* Glanz + Kratzer */
  .card::before, .kpi::before {
    content: ""; position: absolute; inset: 0; pointer-events: none; border-radius: inherit;
    background-image: radial-gradient(130% 70% at 0% 0%, rgba(255,255,255,0.12), transparent 52%), var(--scr1);
    background-size: 100% 100%, 100% 100%;
  }
  .page > .card:nth-child(3n+2)::before { background-image: radial-gradient(130% 70% at 100% 0%, rgba(255,255,255,0.10), transparent 52%), var(--scr2); }
  .page > .card:nth-child(3n)::before   { background-image: radial-gradient(130% 70% at 0% 0%, rgba(255,255,255,0.10), transparent 52%), var(--scr3); }
  .kpi::before { background-image: radial-gradient(120% 80% at 0% 0%, rgba(255,255,255,0.10), transparent 55%); }
  .kpi:nth-child(5n+2)::before { background-image: radial-gradient(120% 80% at 0% 0%, rgba(255,255,255,0.10), transparent 55%), var(--scr3); }

  /* Haarrisse */
  .crack-a::after, .crack-b::after, .chip::after {
    content: ""; position: absolute; pointer-events: none; background-repeat: no-repeat; background-size: 100% 100%;
  }
  .crack-a::after { left: 0; top: 0; width: 100px; height: 78px; background-image: var(--crackA); opacity: 0.85; }
  .crack-b::after { right: 0; bottom: 0; width: 110px; height: 70px; background-image: var(--crackB); opacity: 0.8; }
  /* Abgebrochene Ecke (unregelmaessige Bruchkante) */
  .chip {
    clip-path: polygon(0 0, calc(100% - 26px) 0, calc(100% - 23px) 6px, calc(100% - 15px) 8px, calc(100% - 13px) 15px, calc(100% - 5px) 18px, 100% 28px, 100% 100%, 0 100%);
  }
  .chip::after { right: 0; top: 0; width: 28px; height: 28px; background-image: var(--chipEdge); }

  .card-head {
    position: relative;
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
    border-bottom: 1px solid rgba(255,255,255,0.1);
    padding-bottom: 7px; margin-bottom: 10px;
    font-size: 11px; font-weight: 700; letter-spacing: 0.07em; color: var(--muted); text-transform: uppercase;
  }
  .card > * { position: relative; }

  #errWindow { display: none; border-color: rgba(251,90,90,0.55); background: linear-gradient(135deg, rgba(251,90,90,0.16), rgba(251,90,90,0.05)); }
  #errWindow .card-head { color: var(--err); border-bottom-color: rgba(251,90,90,0.3); }
  .err-grid { display: grid; grid-template-columns: 1fr; gap: 4px; }
  .err-row { display: flex; justify-content: space-between; padding: 4px 8px; border-radius: 6px; font-family: var(--mono); font-size: 11px; background: rgba(0,0,0,0.25); color: var(--muted); }
  .err-row.triggered { background: rgba(251,90,90,0.25); color: #fff; font-weight: 700; box-shadow: inset 3px 0 0 var(--err); }

  .seg-group { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px; }
  .seg-btn, .btn {
    background: linear-gradient(180deg, rgba(255,255,255,0.12), rgba(255,255,255,0.04));
    border: 1px solid rgba(255,255,255,0.18);
    box-shadow: inset 0 1px 0 rgba(255,255,255,0.25), 0 2px 8px rgba(0,0,0,0.3);
    color: var(--text); border-radius: 11px; cursor: pointer;
    font-weight: 700; letter-spacing: 0.05em;
    transition: transform 0.08s ease, background 0.15s ease;
  }
  .seg-btn { padding: 12px 8px; font-size: 12px; color: var(--muted); }
  .btn { padding: 8px 12px; font-size: 11px; }
  .btn:active, .seg-btn:active { transform: scale(0.97); }
  .seg-btn.active { color: #1a1204; background: linear-gradient(180deg, #ffc85a, #ff9d14); border-color: rgba(255,214,120,0.8); box-shadow: inset 0 1px 0 rgba(255,255,255,0.5), 0 0 18px rgba(255,176,46,0.35); }
  .btn.primary { color: #1a1204; background: linear-gradient(180deg, #ffc85a, #ff9d14); border-color: rgba(255,214,120,0.8); box-shadow: inset 0 1px 0 rgba(255,255,255,0.5), 0 0 16px rgba(255,176,46,0.28); }
  .btn.danger  { color: var(--err); border-color: rgba(251,90,90,0.55); }
  .btn.armed   { color: #04140d; background: linear-gradient(180deg, #5ee8b0, #20b784); border-color: rgba(120,240,190,0.8); box-shadow: inset 0 1px 0 rgba(255,255,255,0.45), 0 0 16px rgba(52,211,153,0.35); }
  .btn.lit     { color: #04141d; background: linear-gradient(180deg, #8fdcff, #3aaee8); border-color: rgba(150,225,255,0.8); box-shadow: inset 0 1px 0 rgba(255,255,255,0.45), 0 0 16px rgba(92,200,255,0.35); }

  .chips { display: flex; flex-wrap: wrap; gap: 6px; }
  .chipx {
    font-family: var(--mono); font-size: 11px; padding: 4px 9px; border-radius: 99px;
    border: 1px solid rgba(251,90,90,0.5); color: var(--err); background: rgba(251,90,90,0.1);
  }
  .chipx.ok { border-color: rgba(52,211,153,0.55); color: var(--ok); background: rgba(52,211,153,0.1); }

  .kpi-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
  @media (max-width: 480px) { .kpi-grid { grid-template-columns: repeat(2, 1fr); } }
  .kpi {
    position: relative; overflow: hidden; border-radius: 13px; padding: 9px 10px;
    background: linear-gradient(145deg, rgba(255,255,255,0.09), rgba(255,255,255,0.03));
    border: 1px solid rgba(255,255,255,0.14);
    box-shadow: inset 0 1px 0 rgba(255,255,255,0.2), 0 6px 16px rgba(0,0,0,0.3);
  }
  .kpi > * { position: relative; }
  .kpi-label { font-size: 10px; color: var(--muted); letter-spacing: 0.06em; }
  .kpi-val { font-family: var(--mono); font-size: 21px; font-weight: 700; margin-top: 2px; }
  .kpi-sub { font-family: var(--mono); font-size: 10px; color: var(--muted); }

  .bar-wrap { margin-top: 7px; }
  .bar-meta { display: flex; justify-content: space-between; font-family: var(--mono); font-size: 11px; margin-bottom: 3px; }
  .bar-track { height: 12px; border-radius: 99px; background: rgba(0,0,0,0.35); border: 1px solid rgba(255,255,255,0.12); position: relative; overflow: hidden; box-shadow: inset 0 2px 4px rgba(0,0,0,0.4); }
  .bar-center { position: absolute; left: 50%; top: 0; bottom: 0; width: 1px; background: rgba(255,255,255,0.4); z-index: 2; }
  .bar-fill { position: absolute; left: 50%; top: 0; bottom: 0; width: 50%; background: linear-gradient(90deg, #5cc8ff, #9fe3ff); transform-origin: left center; transform: scaleX(0); will-change: transform; }

  .pad-area { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 8px; }
  .touch-box {
    height: 165px; position: relative; touch-action: none; border-radius: 14px;
    background: rgba(0,0,0,0.3); border: 1px solid rgba(255,255,255,0.14);
    box-shadow: inset 0 2px 10px rgba(0,0,0,0.45);
    display: flex; align-items: center; justify-content: center; color: var(--muted); font: 11px var(--mono);
  }
  .touch-box.disabled { opacity: 0.35; pointer-events: none; }
  .knob {
    width: 30px; height: 30px; border-radius: 50%;
    border: 2px solid rgba(255,214,120,0.9);
    background: radial-gradient(circle at 30% 30%, rgba(255,255,255,0.55), rgba(255,176,46,0.25));
    box-shadow: 0 0 16px rgba(255,176,46,0.4);
    position: absolute; left: 50%; top: 50%; margin: -15px 0 0 -15px;
    transform: translate(0, 0); pointer-events: none; will-change: transform;
  }
  .aux-row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 10px; }
  .aux-row .btn { padding: 13px 8px; font-size: 12px; }

  .row { display: flex; justify-content: space-between; align-items: center; padding: 7px 0; border-bottom: 1px solid rgba(255,255,255,0.08); gap: 10px; }
  .row:last-child { border-bottom: none; }
  .hint { font-size: 10.5px; color: var(--muted); padding: 2px 0 6px; }
  .hex-dump { background: rgba(0,0,0,0.35); border: 1px solid rgba(255,255,255,0.1); border-radius: 8px; padding: 6px 8px; font: 11px var(--mono); color: var(--info); word-break: break-all; margin-top: 4px; }
  select, input[type="number"], input[type="text"], input[type="password"] {
    background: rgba(0,0,0,0.35); border: 1px solid rgba(255,255,255,0.16); border-radius: 8px;
    color: var(--text); padding: 5px 8px; font: 12px var(--mono);
  }
  select option { background: #151a22; color: var(--text); }
  input[type="checkbox"] { accent-color: var(--accent); width: 16px; height: 16px; }

  .ch-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px; }
  .ch-item { background: rgba(0,0,0,0.3); border: 1px solid rgba(255,255,255,0.1); border-radius: 8px; padding: 5px 7px; }
  .ch-top { display: flex; justify-content: space-between; font: 11px var(--mono); margin-bottom: 3px; }
  .ch-bar { height: 5px; border-radius: 99px; background: rgba(255,255,255,0.1); overflow: hidden; }
  .ch-bar div { height: 100%; width: 100%; background: var(--ok); transform-origin: left center; transform: scaleX(0.5); will-change: transform; }

  canvas.plot { width: 100%; height: 96px; display: block; border-radius: 10px; background: rgba(0,0,0,0.3); border: 1px solid rgba(255,255,255,0.1); }
  canvas.plot.tall { height: 130px; }
  .legend { display: flex; gap: 12px; font: 10px var(--mono); color: var(--muted); margin-top: 6px; }
  .legend i { display: inline-block; width: 10px; height: 3px; border-radius: 2px; margin-right: 4px; vertical-align: middle; }

  /* Terminal */
  .term {
    height: 52vh; min-height: 260px; overflow-y: auto; border-radius: 10px; padding: 8px 10px;
    background: rgba(0,0,0,0.45); border: 1px solid rgba(255,255,255,0.12);
    font: 11.5px/1.5 var(--mono); -webkit-user-select: text; user-select: text;
    box-shadow: inset 0 2px 12px rgba(0,0,0,0.5);
  }
  .term div { white-space: pre-wrap; word-break: break-word; }
  .term .tl { color: var(--muted); }
  .term .to { color: var(--text); }
  .term .ti { color: var(--accent); }
  .term .te { color: var(--err); }
  .term-in { display: flex; gap: 8px; align-items: center; margin-top: 8px; }
  .term-in .prompt { font: 700 13px var(--mono); color: var(--accent); }
  .term-in input { flex: 1; min-width: 0; font-size: 13px; padding: 8px 10px; }
  .tbtns { display: flex; gap: 4px; flex-wrap: wrap; }
  .tbtns .btn { padding: 5px 8px; font-size: 10px; }

  /* Fallbacks / Low-FX */
  @supports not ((backdrop-filter: blur(1px)) or (-webkit-backdrop-filter: blur(1px))) {
    .card, .kpi { background: rgba(26,31,40,0.92); }
    header, nav { background: rgba(20,24,31,0.96); }
  }
  body.lowfx header, body.lowfx .card, body.lowfx .kpi, body.lowfx .btn, body.lowfx nav, body.lowfx .badge, body.lowfx .chipx {
    -webkit-backdrop-filter: none; backdrop-filter: none;
  }
  body.lowfx .card, body.lowfx .kpi { background: #171c25; }
  body.lowfx header, body.lowfx nav { background: #141820; }
  body.lowfx .card::before, body.lowfx .card::after, body.lowfx .kpi::before { display: none; }
  body.lowfx .chip { clip-path: none; }
</style>
</head>
<body>

<header>
  <div class="brand">KART<span>OS</span> // v4.0</div>
  <div class="badges">
    <span id="bWs" class="badge">WS: --</span>
    <span id="bRc" class="badge">ELRS: --</span>
    <span id="bStm" class="badge">BOARD: --</span>
    <span id="bArm" class="badge">GESPERRT</span>
    <button id="fxBtn" class="fxbtn on" onclick="toggleFx()">FX</button>
  </div>
</header>

<nav>
  <button class="active" onclick="showTab('drive', 0, this)">DRIVE</button>
  <button onclick="showTab('rcmap', 1, this)">KANÄLE</button>
  <button onclick="showTab('tuning', 2, this)">TUNING</button>
  <button onclick="showTab('debug', 3, this)">DEBUG</button>
  <button onclick="showTab('term', 4, this)">TERMINAL</button>
</nav>

<main>
  <section id="errWindow" class="card">
    <div class="card-head">
      <span>DIAGNOSE / FEHLERCODES (E00–E08)</span>
      <span id="errWinTag" class="mono">STANDBY</span>
    </div>
    <div class="err-grid" id="errList"></div>
  </section>

  <!-- ===================== DRIVE ===================== -->
  <div id="page-drive" class="page active">
    <div class="card chip">
      <div class="card-head">
        <span>STEUERQUELLE</span>
        <span id="activeSrcLabel" class="mono" style="color:var(--accent)">MODUS: RC</span>
      </div>
      <div class="seg-group">
        <button id="src0" class="seg-btn" onclick="setSource(0)">FERNBEDIENUNG (ER6)</button>
        <button id="src1" class="seg-btn" onclick="setSource(1)">HANDY (WEB-UI)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>START-CHECK</span><span class="mono" id="preTxt">--</span></div>
      <div class="chips">
        <span class="chipx" id="pc0">FUNK-LINK</span>
        <span class="chipx" id="pc1">BOARD</span>
        <span class="chipx" id="pc2">AKKU</span>
        <span class="chipx" id="pc3">ARM-SCHALTER AUS</span>
        <span class="chipx" id="pc4">GAS AUF NULL</span>
        <span class="chipx" id="pc5">NOT-AUS FREI</span>
      </div>
    </div>

    <div class="kpi-grid">
      <div class="kpi">
        <div class="kpi-label">TEMPO</div>
        <div class="kpi-val" id="kSpeed">0.0</div>
        <div class="kpi-sub">KM/H (MAX <span id="kPeak">0.0</span>)</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">AKKU 10S</div>
        <div class="kpi-val" id="kVolt">0.0</div>
        <div class="kpi-sub"><span id="kPct">0</span>% (MIN <span id="kMinV">--</span>V)</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">STROM / TEMPERATUR</div>
        <div class="kpi-val" id="kTemp">0.0</div>
        <div class="kpi-sub" id="kTempSub">AMP (A)</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">ELRS LINK</div>
        <div class="kpi-val" id="kLq">0%</div>
        <div class="kpi-sub">RSSI -<span id="kRssi">0</span> DBM</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">LEISTUNG</div>
        <div class="kpi-val"><span id="kPow">0</span><span style="font-size:12px"> W</span></div>
        <div class="kpi-sub">SPITZE <span id="kPA">0.0</span> A</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">TEMPOLIMIT</div>
        <div class="kpi-val" id="kLim">100%</div>
        <div class="kpi-sub" id="kLimSub">POTI / AUS</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">TAGESSTRECKE</div>
        <div class="kpi-val" id="kTrip">0.00</div>
        <div class="kpi-sub">KM</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">GESAMTSTRECKE</div>
        <div class="kpi-val" id="kOdo">0.0</div>
        <div class="kpi-sub">KM INSGESAMT</div>
      </div>
    </div>

    <div class="card crack-a">
      <div class="card-head">
        <span>MOTORAUSGABE &amp; PROFIL</span>
        <div style="display:flex;gap:4px;">
          <button class="btn" id="prof0" onclick="setProfile(0)">P1 ECO</button>
          <button class="btn" id="prof1" onclick="setProfile(1)">P2 NORMAL</button>
          <button class="btn" id="prof2" onclick="setProfile(2)">P3 MAX</button>
        </div>
      </div>
      <div class="bar-wrap">
        <div class="bar-meta"><span>GAS (AUSGABE)</span><span id="valSpeed">0</span></div>
        <div class="bar-track"><div class="bar-center"></div><div id="barSpeed" class="bar-fill"></div></div>
      </div>
      <div class="bar-wrap">
        <div class="bar-meta"><span>LENKUNG (AUSGABE)</span><span id="valSteer">0</span></div>
        <div class="bar-track"><div class="bar-center"></div><div id="barSteer" class="bar-fill"></div></div>
      </div>
      <div class="row" style="margin-top:8px;padding-bottom:0;">
        <span class="mono" style="font-size:11px;color:var(--muted);">RAD L / R: <span id="kRpm">0 / 0</span></span>
        <button class="btn" onclick="sendAction('reset_trip')">STRECKE ZURÜCKSETZEN</button>
      </div>
    </div>

    <div class="card crack-b">
      <div class="card-head">
        <span>HANDY DIREKTSTEUERUNG</span>
        <button id="btnWebArm" class="btn" onclick="toggleWebArm()">FREIGABE: AUS</button>
      </div>
      <div id="webPadContainer" class="pad-area">
        <div id="padThr" class="touch-box">GAS (Y)<div id="knobThr" class="knob"></div></div>
        <div id="padStr" class="touch-box">LENKUNG (X)<div id="knobStr" class="knob"></div></div>
      </div>
      <div class="aux-row">
        <button id="btnAux1" class="btn">LICHT</button>
        <button id="btnAux2" class="btn">HUPE (HALTEN)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>LIVE VERLAUF (60 S)</span><span class="mono" id="chartNow">--</span></div>
      <canvas id="chart" class="plot"></canvas>
      <div class="legend"><span><i style="background:#5cc8ff"></i>TEMPO</span><span><i style="background:#ffb02e"></i>LEISTUNG</span></div>
    </div>
  </div>

  <!-- ===================== RC-MAP ===================== -->
  <div id="page-rcmap" class="page">
    <div class="card chip">
      <div class="card-head">
        <span>LIVE CRSF KANÄLE (ER6 UART)</span>
        <span id="rcFrameCnt" class="mono">0 PKTS</span>
      </div>
      <div class="ch-grid" id="chGrid"></div>
    </div>

    <div class="card">
      <div class="card-head"><span>FAHR-FUNKTIONEN</span></div>
      <div class="row"><span>Automatisch auf Fernbedienung wechseln, sobald verbunden</span><input type="checkbox" id="mAutoRc"></div>
      <div class="row"><span>Gas</span><select id="mThr"></select></div>
      <div class="row"><span>Lenkung</span><select id="mSteer"></select></div>
      <div class="row"><span>Motorfreigabe (ARM-Schalter)</span><select id="mArm"></select></div>
      <div class="row"><span>Profilschalter (3 Stufen)</span><select id="mProf"></select></div>
      <div class="row"><span>Bremse / Halten</span><select id="mBrake"></select></div>
      <div class="row"><span>Rückwärts-Schalter</span><select id="mRev"></select></div>
      <div class="row">
        <span>Gas-Modus</span>
        <select id="mBidir">
          <option value="0">Nur vorwärts (1000–2000 µs)</option>
          <option value="1">Vor und zurück (1500 µs = Mitte)</option>
        </select>
      </div>
      <div class="row">
        <span>Richtung umkehren</span>
        <div style="display:flex;gap:12px;" class="mono">
          <label><input type="checkbox" id="invThr"> GAS</label>
          <label><input type="checkbox" id="invSteer"> LENKUNG</label>
          <label><input type="checkbox" id="invArm"> ARM</label>
        </div>
      </div>
      <div class="row">
        <span>Totzone (µs)</span>
        <input type="number" id="mDead" min="0" max="150" value="25" style="width:80px;">
      </div>
    </div>

    <div class="card crack-b">
      <div class="card-head"><span>SICHERHEIT &amp; ZUSATZ</span></div>
      <div class="row"><span>Not-Aus (solange aktiv: sofort sperren)</span><select id="mKill"></select></div>
      <div class="row"><span>Tempolimit (Poti)</span><select id="mLim"></select></div>
      <div class="row"><span>Zusatz 1: Licht (Schalter)</span><select id="mAux1"></select></div>
      <div class="row"><span>Zusatz 2: Hupe (Taster)</span><select id="mAux2"></select></div>
      <div class="row"><span>Licht automatisch an, wenn freigegeben</span><input type="checkbox" id="aux1Auto"></div>
      <div class="row"><span>Zusatz 1 invertiert (aktiv bei LOW)</span><input type="checkbox" id="aux1Inv"></div>
      <div class="row"><span>Zusatz 2 invertiert (aktiv bei LOW)</span><input type="checkbox" id="aux2Inv"></div>
      <div class="hint">Zusatz 1 = D1 (GPIO5), Zusatz 2 = D2 (GPIO4). Nur über MOSFET, Optokoppler oder Relais schalten.</div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveRcMap()">BELEGUNG SPEICHERN</button>
      </div>
    </div>
  </div>

  <!-- ===================== TUNING ===================== -->
  <div id="page-tuning" class="page">
    <div class="card crack-a">
      <div class="card-head"><span>PROFIL BEARBEITEN</span><span class="mono" id="ptActive">AKTIV: --</span></div>
      <div class="seg-group" style="grid-template-columns:repeat(3,1fr);margin-bottom:8px;">
        <button id="pt0" class="seg-btn" onclick="selectProfEdit(0)">P1 ECO</button>
        <button id="pt1" class="seg-btn" onclick="selectProfEdit(1)">P2 NORMAL</button>
        <button id="pt2" class="seg-btn" onclick="selectProfEdit(2)">P3 MAX</button>
      </div>
      <div class="row"><span>Gas: Startwert (Anfahrwert)</span><input type="number" id="pSpd0" min="0" max="10000" style="width:90px;" oninput="drawCurve()"></div>
      <div class="row"><span>Gas: Endwert (Maximum)</span><input type="number" id="pSpd" min="50" max="10000" style="width:90px;" oninput="drawCurve()"></div>
      <div class="row"><span>Lenkung: Startwert</span><input type="number" id="pStr0" min="0" max="10000" style="width:90px;"></div>
      <div class="row"><span>Lenkung: Endwert</span><input type="number" id="pStr" min="50" max="10000" style="width:90px;"></div>
      <div class="row"><span>Gas-Expo (%)</span><input type="number" id="pTe" min="0" max="80" style="width:90px;" oninput="drawCurve()"></div>
      <div class="row"><span>Lenkungs-Expo (%)</span><input type="number" id="pSe" min="0" max="80" style="width:90px;"></div>
      <div class="row"><span>Beschleunigung (Schritt pro Zyklus)</span><input type="number" id="pRu" min="2" max="2000" style="width:90px;"></div>
      <div class="row"><span>Verzögerung (Schritt pro Zyklus)</span><input type="number" id="pRd" min="2" max="4000" style="width:90px;"></div>
      <div class="row"><span>Rückwärts max. (% vom Endwert)</span><input type="number" id="pRv" min="10" max="100" style="width:90px;" oninput="drawCurve()"></div>
      <div class="hint">Der Startwert ist die Mindestausgabe, sobald das Gas die Totzone verlässt. Das hilft, wenn der Motor erst ab einem bestimmten Wert anläuft. Die Kurve zeigt: Gasstellung → Ausgabe. Werte über 1000 sind möglich, aber nur sinnvoll, wenn dein Board sie auch annimmt.</div>
      <canvas id="curve" class="plot tall"></canvas>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveProf()">PROFIL SPEICHERN</button>
      </div>
    </div>

    <div class="card chip">
      <div class="card-head"><span>FAHRZEUG &amp; SENSORIK</span></div>
      <div class="row"><span>Raddurchmesser (mm) [267=10.5", 318=13"]</span><input type="number" id="tWheel" min="100" max="600" style="width:90px;"></div>
      <div class="row"><span>Spannungskorrektur (Faktor)</span><input type="number" id="tVcal" step="0.01" min="0.80" max="1.20" style="width:90px;"></div>
      <div class="row"><span>Lenkung bei Vollgas verringern (%)</span><input type="number" id="tStrRed" min="0" max="80" style="width:90px;"></div>
      <div class="row"><span>Lenk-Trimmung Fernbedienung (µs)</span><input type="number" id="tTrim" min="-150" max="150" style="width:90px;"></div>
    </div>

    <div class="card">
      <div class="card-head"><span>AKKU-SCHUTZ &amp; KOMFORT</span></div>
      <div class="row"><span>Schonmodus unterhalb (V)</span><input type="number" id="tBatWarn" step="0.1" min="25" max="43" style="width:90px;"></div>
      <div class="row"><span>Schonmodus-Leistung (%)</span><input type="number" id="tBatLimp" min="20" max="100" style="width:90px;"></div>
      <div class="row"><span>Fehler E06 unterhalb (V)</span><input type="number" id="tBatCut" step="0.1" min="25" max="43" style="width:90px;"></div>
      <div class="row"><span>Tempolimit-Minimum am Poti (%)</span><input type="number" id="tLimMin" min="5" max="100" style="width:90px;"></div>
      <div class="row"><span>Automatisch sperren bei Leerlauf (Min., 0 = aus)</span><input type="number" id="tIdle" min="0" max="60" style="width:90px;"></div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveTuning()">SPEICHERN</button>
      </div>
    </div>
  </div>

  <!-- ===================== DEBUG ===================== -->
  <div id="page-debug" class="page">
    <div class="card">
      <div class="card-head"><span>STM32 / GD32 UART (D5=RX, D6=TX)</span></div>
      <div class="row">
        <span>Firmware-Protokoll</span>
        <select id="uProto" onchange="onProtoChange()">
          <option value="0" selected>0: ROBODURDEN GEN2</option>
          <option value="1">1: EFERU FOC</option>
        </select>
      </div>
      <div class="row">
        <span>UART Baudrate</span>
        <select id="uBaud" onchange="sendUartCfg()">
          <option value="9600">9600</option>
          <option value="19200" selected>19200 (RoboDurden)</option>
          <option value="38400">38400</option>
          <option value="57600">57600</option>
          <option value="115200">115200 (EFeru FOC)</option>
          <option value="230400">230400</option>
        </select>
      </div>
      <div class="row">
        <span>Checksum-Algorithmus</span>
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
        <span>Sendeintervall zum Board (ms)</span>
        <input type="number" id="uTxMs" min="10" max="100" value="25" style="width:85px;" onchange="sendUartCfg()">
      </div>
      <div class="row"><span>Checksummen ignorieren</span><input type="checkbox" id="dIgnCrc" onchange="sendUartCfg()"></div>
      <div class="row"><span>Senden zum Board pausieren</span><input type="checkbox" id="dPauseTx" onchange="sendUartCfg()"></div>
    </div>

    <div class="card crack-b">
      <div class="card-head">
        <span>FRAME ANALYZER (LIVE)</span>
        <button class="btn" onclick="sendAction('reset_uart_stats')">ZÄHLER ZURÜCKSETZEN</button>
      </div>
      <div class="row"><span>Aktiver CRC-Typ</span><span class="mono" id="dCrcName" style="color:var(--ok)">--</span></div>
      <div class="row"><span>Frames OK / CRC-Fail / Short</span><span class="mono" id="dStmStats">0 / 0 / 0</span></div>
      <div class="row"><span>Header Hits / Rate / dt</span><span class="mono" id="dStmRate">0 / 0 B/s / -- ms</span></div>
      <div class="row"><span>Letzte Checksumme (RX vs CALC)</span><span class="mono" id="dCrcCmp">-- vs --</span></div>
      <div class="row"><span>Roh-Decode (V / Amp|Temp / L,R)</span><span class="mono" id="dRawDec">--</span></div>
      <div style="margin-top:6px;">
        <div style="font-size:10px;color:var(--muted);" id="dFrameLabel">LETZTES FRAME:</div>
        <div class="hex-dump" id="dFullFrame">--</div>
      </div>
      <div style="margin-top:6px;">
        <div style="font-size:10px;color:var(--muted);">LETZTE 8 BYTES (TAIL):</div>
        <div class="hex-dump" id="dRawHex">--</div>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>DIAGNOSE &amp; SYSTEM</span></div>
      <div class="row"><span>Fehlerfenster immer anzeigen</span><input type="checkbox" id="dShowErr" onchange="sendShowErr()"></div>
      <div class="row"><span>Pin-Schleifentest (Brücke D5–D6 nötig!)</span><button class="btn" onclick="sendAction('loopback')">TEST</button></div>
      <div class="row"><span>CRSF Chan / Stats / CRC-Fehler</span><span class="mono" id="dCrsfStats">0 / 0 / 0</span></div>
      <div class="row"><span>Freier Speicher / Laufzeit</span><span class="mono" id="dSys">-- / --</span></div>
      <div class="row"><span>Firmware per Browser aktualisieren (.bin)</span><button class="btn" onclick="location.href='/update'">UPDATE</button></div>
      <div class="hint">Anmeldung: admin + AP-Passwort. In der Arduino IDE: Sketch → Kompilierte Binärdatei exportieren.</div>
    </div>

    <div class="card chip">
      <div class="card-head"><span>WLAN</span><span class="mono" id="wIp">STA: --</span></div>
      <div class="row"><span>Router-Name (leer = nur eigenes Netz)</span><input type="text" id="wSsid" maxlength="31"></div>
      <div class="row"><span>Router-Passwort</span><input type="password" id="wPass" maxlength="31"></div>
      <div class="row"><span>Eigenes Netz: Name</span><input type="text" id="aSsid" maxlength="23"></div>
      <div class="row"><span>Eigenes Netz: Passwort (min. 8 Zeichen, leer = unverändert)</span><input type="password" id="aPass" maxlength="23"></div>
      <div style="margin-top:10px;display:flex;justify-content:space-between;gap:8px;">
        <button class="btn danger" onclick="sendAction('reboot')">ESP NEUSTART</button>
        <div style="display:flex;gap:8px;">
          <button class="btn" onclick="saveAp()">EIGENES NETZ SPEICHERN</button>
          <button class="btn primary" onclick="saveWifi()">ROUTER SPEICHERN</button>
        </div>
      </div>
      <div class="hint">WLAN-Änderungen gelten nach dem Neustart.</div>
    </div>
  </div>

  <!-- ===================== TERMINAL ===================== -->
  <div id="page-term" class="page">
    <div class="card crack-a">
      <div class="card-head">
        <span>TERMINAL / EREIGNISPROTOKOLL</span>
        <div class="tbtns">
          <button class="btn" onclick="termQuick('status')">STATUS</button>
          <button class="btn" onclick="termQuick('ch')">CH</button>
          <button class="btn" onclick="termQuick('dump')">DUMP</button>
          <button class="btn" onclick="termQuick('help')">HILFE</button>
          <button class="btn" onclick="termClear()">LEEREN</button>
        </div>
      </div>
      <div id="termOut" class="term"></div>
      <div class="term-in">
        <span class="prompt">&gt;</span>
        <input type="text" id="termIn" maxlength="100" autocomplete="off" autocapitalize="off" autocorrect="off" spellcheck="false" placeholder="help = Befehlsliste">
        <button class="btn primary" onclick="termSend()">SENDEN</button>
      </div>
    </div>
  </div>
</main>

<script>
const ERR_DEFS = [
  "E00: ALLES IN ORDNUNG",
  "E01: BOARD ANTWORTET NICHT (>600 ms)",
  "E02: BOARD-PRÜFSUMME FEHLERHAFT",
  "E03: HANDY-VERBINDUNG ABGERISSEN (>350 ms)",
  "E04: FUNKVERBINDUNG VERLOREN (FAILSAFE)",
  "E05: FREIGABE GESPERRT (ARM AUS / GAS NULL / NOT-AUS)",
  "E06: AKKUSPANNUNG ZU NIEDRIG",
  "E07: BOARD ÜBERHITZT (>65 °C)",
  "E08: PIN-SCHLEIFENTEST FEHLGESCHLAGEN"
];

const $ = id => document.getElementById(id);
const elCache = {};
const el = id => elCache[id] || (elCache[id] = $(id));

function setText(id, v) {
  const e = el(id);
  v = String(v);
  if (e.textContent !== v) e.textContent = v;
}

let ws;
let webArmed = false;
let webThr = 0, webStr = 0;
let manualErrPin = false;
let armMismatchSince = 0;

let targetOutSpd = 0, dispOutSpd = 0;
let targetOutStr = 0, dispOutStr = 0;
let targetSpdKmh = 0, dispSpdKmh = 0;
let lastRenderSpd = null, lastRenderStr = null, lastRenderKmh = null;
let barScaleSpd = 1000, barScaleStr = 1000;

let lastSpd = 0, lastPow = 0, lastAux1 = 0;
const chS = [], chW = [];
const CH_N = 240;

let profData = [[320,350,0,0,35,30,18,36,100],[680,550,0,0,25,25,32,64,100],[1000,750,0,0,15,20,55,110,100]];
let editIdx = 1, profInit = false, activeProfNow = 1;
const cmdHist = []; let histPos = 0;

function send(msg) {
  if (ws && ws.readyState === 1) { ws.send(msg); return true; }
  return false;
}

/* ---------------- Init ---------------- */
function initUi() {
  $('errList').innerHTML = ERR_DEFS.map((txt, i) =>
    `<div class="err-row" id="erow${i}"><span>${txt}</span><span id="estat${i}">OK</span></div>`).join('');

  let chHtml = '';
  for (let i = 0; i < 16; i++) {
    chHtml += `<div class="ch-item"><div class="ch-top"><span>CH${i+1}</span><span id="chv${i}">1500</span></div><div class="ch-bar"><div id="chb${i}"></div></div></div>`;
  }
  $('chGrid').innerHTML = chHtml;

  const optional = ['mProf','mBrake','mRev','mKill','mLim','mAux1','mAux2'];
  ['mThr','mSteer','mArm'].concat(optional).forEach(id => {
    let h = optional.indexOf(id) >= 0 ? '<option value="255">DEAKTIVIERT</option>' : '';
    for (let i = 0; i < 16; i++) h += `<option value="${i}">CH ${i+1}</option>`;
    $(id).innerHTML = h;
  });

  setupTouchPad('padThr', 'knobThr', true);
  setupTouchPad('padStr', 'knobStr', false);
  setupAuxButtons();

  try { if (localStorage.getItem('fx') === '0') setFx(false); } catch (e) {}

  $('termIn').addEventListener('keydown', e => {
    if (e.key === 'Enter') termSend();
    else if (e.key === 'ArrowUp' && cmdHist.length) { histPos = Math.max(0, histPos - 1); $('termIn').value = cmdHist[histPos] || ''; e.preventDefault(); }
    else if (e.key === 'ArrowDown' && cmdHist.length) { histPos = Math.min(cmdHist.length, histPos + 1); $('termIn').value = cmdHist[histPos] || ''; e.preventDefault(); }
  });

  connectWs();
  setInterval(sendWebDriveTick, 40);
  setInterval(sampleChart, 250);
  requestAnimationFrame(renderLoop60Fps);

  document.addEventListener('visibilitychange', () => { if (document.hidden && webArmed) disarmWeb(); });
  window.addEventListener('resize', () => { drawChart(); drawCurve(); });
}

function setFx(on) {
  document.body.classList.toggle('lowfx', !on);
  el('fxBtn').classList.toggle('on', on);
}
function toggleFx() {
  const on = document.body.classList.contains('lowfx');
  setFx(on);
  try { localStorage.setItem('fx', on ? '1' : '0'); } catch (e) {}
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
    el('barSpeed').style.transform = `scaleX(${Math.max(-1, Math.min(1, dispOutSpd / barScaleSpd))})`;
    setText('valSpeed', Math.round(dispOutSpd));
  }
  if (dispOutStr !== lastRenderStr) {
    lastRenderStr = dispOutStr;
    el('barSteer').style.transform = `scaleX(${Math.max(-1, Math.min(1, dispOutStr / barScaleStr))})`;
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
  if (name === 'tuning') drawCurve();
  if (name === 'drive') drawChart();
  if (name === 'term') { const t = $('termOut'); t.scrollTop = t.scrollHeight; }
}

/* ---------------- WebSocket ---------------- */
function connectWs() {
  ws = new WebSocket('ws://' + location.hostname + ':81/');
  ws.onopen = () => {
    setBadge('bWs', 'WS: OK', 'ok');
    $('termOut').innerHTML = '';
    ws.send('GET_CFG');
    ws.send('LOG_GET');
  };
  ws.onclose = () => {
    setBadge('bWs', 'WS: LOST', 'err');
    webArmed = false; webThr = 0; webStr = 0;
    updateWebArmBtn();
    setTimeout(connectWs, 1000);
  };
  ws.onmessage = (ev) => {
    let d;
    try { d = JSON.parse(ev.data); } catch (e) { return; }
    switch (d.type) {
      case 'fast': updateFastTelemetry(d); break;
      case 'dbg':  updateDebugTelemetry(d); break;
      case 'cfg':  applyConfigToUi(d); break;
      case 'prof': applyProfiles(d); break;
      case 'log':  termAdd(d.t, 'tl'); break;
      case 'term': termAdd(d.t, /fehler|unbekannt|error/i.test(d.t) ? 'te' : 'to'); break;
    }
  };
}

function setBadge(id, txt, cls) {
  const e = el(id);
  if (e.textContent !== txt) e.textContent = txt;
  const c = 'badge ' + (cls || '');
  if (e.className !== c) e.className = c;
}

function updateFastTelemetry(d) {
  setBadge('bRc', d.rcOk ? `ELRS: ${d.lq}%` : 'ELRS: AUS', d.rcOk ? 'ok' : 'warn');
  setBadge('bStm', d.stmOk ? 'BOARD: OK' : 'BOARD: WARTET', d.stmOk ? 'ok' : 'warn');
  setBadge('bArm', d.kill ? 'NOT-AUS' : (d.armed ? 'FREIGEGEBEN' : 'GESPERRT'), d.kill ? 'err' : (d.armed ? 'err' : ''));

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

  // Web-ARM-UI mit dem ESP synchron halten (Kill / Auto-Disarm / Timeout)
  if (webArmed && d.src === 1 && !d.armed) {
    const t = Date.now();
    if (!armMismatchSince) armMismatchSince = t;
    else if (t - armMismatchSince > 800) { armMismatchSince = 0; disarmWeb(); }
  } else {
    armMismatchSince = 0;
  }

  targetSpdKmh = d.spd;
  targetOutSpd = d.outSpd;
  targetOutStr = d.outStr;
  lastSpd = d.spd; lastPow = d.w;

  setText('kPeak', d.peak.toFixed(1));
  setText('kVolt', d.v.toFixed(2));
  setText('kPct', d.pct);
  setText('kMinV', d.minV < 90 ? d.minV.toFixed(1) : '--');
  if (d.proto === 0) {
    setText('kTemp', d.amp.toFixed(2));
    setText('kTempSub', 'GESAMTSTROM (A)');
  } else {
    setText('kTemp', d.temp.toFixed(1));
    setText('kTempSub', 'BOARD-TEMP. (°C)');
  }
  setText('kLq', d.lq + '%');
  setText('kRssi', d.rssi);
  setText('kRpm', `${d.rpmL} / ${d.rpmR}`);
  setText('kTrip', d.trip.toFixed(2));
  setText('kOdo', d.odo.toFixed(1));
  setText('kPow', Math.round(d.w));
  setText('kPA', d.pA.toFixed(1));
  setText('kLim', d.lim + '%');
  setText('kLimSub', d.limp ? 'AKKU-SCHONMODUS' : (d.lim < 100 ? 'POTI AKTIV' : 'VOLL'));

  for (let i = 0; i < 3; i++) el('prof' + i).classList.toggle('primary', d.prof === i);
  activeProfNow = d.prof;
  const nsS = Math.max(1000, profData[d.prof][0]), nsT = Math.max(1000, profData[d.prof][1]);
  if (nsS !== barScaleSpd || nsT !== barScaleStr) { barScaleSpd = nsS; barScaleStr = nsT; lastRenderSpd = null; lastRenderStr = null; }
  setText('ptActive', 'AKTIV: P' + (d.prof + 1));

  el('btnAux1').classList.toggle('lit', !!d.a1);
  el('btnAux2').classList.toggle('lit', !!d.a2);
  lastAux1 = d.a1;

  let ok = 0;
  for (let i = 0; i < 6; i++) {
    const good = (d.pre >> i) & 1;
    ok += good;
    el('pc' + i).classList.toggle('ok', !!good);
  }
  setText('preTxt', ok + ' / 6');

  const errWin = el('errWindow');
  const hasFault = d.err > 0;
  const show = (hasFault || manualErrPin) ? 'block' : 'none';
  if (errWin.style.display !== show) errWin.style.display = show;
  if (show === 'block') {
    setText('errWinTag', hasFault ? `AKTIV: E0${d.err}` : 'MANUELL');
    for (let i = 0; i < ERR_DEFS.length; i++) {
      const active = (i === d.err && i !== 0);
      el('erow' + i).classList.toggle('triggered', active);
      setText('estat' + i, active ? 'FEHLER' : (i === 0 && d.err === 0 ? 'AKTIV' : 'OK'));
    }
  }
}

function updateDebugTelemetry(d) {
  if (d.ch) {
    for (let i = 0; i < 16; i++) {
      setText('chv' + i, d.ch[i]);
      const scale = Math.max(0, Math.min(1, (d.ch[i] - 988) / 1024));
      el('chb' + i).style.transform = `scaleX(${scale})`;
    }
  }
  setText('rcFrameCnt', d.rcPkts + ' PKTS');
  setText('dCrcName', d.crcName || 'SUCHE...');
  setText('dRawHex', d.rawHex || '--');
  setText('dFullFrame', d.fullHex || '--');
  setText('dFrameLabel', `LETZTES ${d.fLen}-BYTE FRAME:`);
  setText('dStmStats', `${d.stmPkts} / ${d.stmCrc} / ${d.stmShort}`);
  setText('dStmRate', `${d.stmHdr} / ${d.stmBps} B/s / ${d.stmDt} ms`);
  setText('dCrcCmp', `0x${d.rxCrc} vs 0x${d.calcCrc}`);
  setText('dRawDec', `${d.rawV.toFixed(2)}V | ${d.rawT} | ${d.rawL}/${d.rawR}`);
  setText('dCrsfStats', `${d.rcPkts} / ${d.rcStats} / ${d.rcCrc}`);
  const up = d.up, h = Math.floor(up / 3600), m = Math.floor((up % 3600) / 60), s = up % 60;
  setText('dSys', `${(d.heap / 1024).toFixed(1)} KB / ${h}h ${m}m ${s}s`);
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

  $('mKill').value = c.chKill;
  $('mLim').value  = c.chLim;
  $('mAux1').value = c.chAux1;
  $('mAux2').value = c.chAux2;
  $('aux1Auto').checked = c.a1Auto;
  $('aux1Inv').checked  = c.a1Inv;
  $('aux2Inv').checked  = c.a2Inv;

  $('tWheel').value   = c.wheel;
  $('tVcal').value    = c.vcal;
  $('tStrRed').value  = c.strRed;
  $('tTrim').value    = c.trim;
  $('tBatWarn').value = (c.bWarn / 100).toFixed(1);
  $('tBatCut').value  = (c.bCut / 100).toFixed(1);
  $('tBatLimp').value = c.bLimp;
  $('tLimMin').value  = c.limMin;
  $('tIdle').value    = c.idle;

  $('uProto').value   = c.proto;
  $('uBaud').value    = c.stmBaud;
  $('uCrcMode').value = c.crcMode;
  $('uTxMs').value    = c.txMs;
  $('dIgnCrc').checked  = c.ignCrc;
  $('dPauseTx').checked = c.pauseTx;

  manualErrPin = c.showErr;
  $('dShowErr').checked = c.showErr;
  $('wSsid').value = c.wSsid;
  $('aSsid').value = c.apSsid;
  setText('wIp', c.staIp ? 'STA: ' + c.staIp : 'STA: --');
}

/* ---------------- Profile (Start/Ende/Expo) ---------------- */
function applyProfiles(d) {
  profData = d.p;
  if (!profInit) { editIdx = d.act; profInit = true; }
  fillProf();
}

function selectProfEdit(i) { editIdx = i; fillProf(); }

function fillProf() {
  const p = profData[editIdx];
  $('pSpd').value = p[0];  $('pStr').value = p[1];
  $('pSpd0').value = p[2]; $('pStr0').value = p[3];
  $('pTe').value = p[4];   $('pSe').value = p[5];
  $('pRu').value = p[6];   $('pRd').value = p[7];
  $('pRv').value = p[8];
  for (let i = 0; i < 3; i++) $('pt' + i).classList.toggle('active', i === editIdx);
  drawCurve();
}

function readProf() {
  const n = id => parseInt($(id).value) || 0;
  return { spd: n('pSpd'), str: n('pStr'), spd0: n('pSpd0'), str0: n('pStr0'), te: n('pTe'), se: n('pSe'), ru: n('pRu'), rd: n('pRd'), rv: n('pRv') };
}

function saveProf() {
  const p = readProf();
  send(`SAVE_PROF:${editIdx},${p.spd},${p.str},${p.spd0},${p.str0},${p.te},${p.se},${p.ru},${p.rd},${p.rv}`);
}

/* ---------------- Canvas ---------------- */
function sizeCanvas(c) {
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (!w || !h) return null;
  if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
    c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
  }
  const g = c.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  return { g, w, h };
}

function sampleChart() {
  chS.push(lastSpd); chW.push(lastPow);
  if (chS.length > CH_N) { chS.shift(); chW.shift(); }
  if ($('page-drive').classList.contains('active')) drawChart();
}

function plotLine(g, arr, color, maxV, w, h) {
  if (arr.length < 2) return;
  g.beginPath();
  for (let i = 0; i < arr.length; i++) {
    const x = (i / (CH_N - 1)) * w;
    const y = h - 4 - (Math.min(arr[i], maxV) / maxV) * (h - 8);
    if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
  }
  g.strokeStyle = color; g.lineWidth = 1.6; g.lineJoin = 'round'; g.stroke();
}

function drawChart() {
  const c = sizeCanvas($('chart'));
  if (!c) return;
  const { g, w, h } = c;
  g.strokeStyle = 'rgba(255,255,255,0.07)'; g.lineWidth = 1;
  for (let i = 1; i < 4; i++) { g.beginPath(); g.moveTo(0, (h / 4) * i); g.lineTo(w, (h / 4) * i); g.stroke(); }
  const mS = Math.max(10, Math.max.apply(null, chS.concat([0])));
  const mW = Math.max(200, Math.max.apply(null, chW.concat([0])));
  plotLine(g, chW, '#ffb02e', mW, w, h);
  plotLine(g, chS, '#5cc8ff', mS, w, h);
  setText('chartNow', `${lastSpd.toFixed(1)} km/h  ${Math.round(lastPow)} W`);
}

const expoF = (x, e) => (1 - e) * x + e * x * x * x;

function drawCurve() {
  const c = sizeCanvas($('curve'));
  if (!c) return;
  const { g, w, h } = c;
  const p = readProf();
  const rev = Math.max(10, Math.min(100, p.rv)) / 100;
  const maxY = Math.max(50, p.spd);
  const mid = h / 2;

  g.strokeStyle = 'rgba(255,255,255,0.12)'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, mid); g.lineTo(w, mid); g.moveTo(w / 2, 0); g.lineTo(w / 2, h); g.stroke();

  g.beginPath();
  let first = true;
  for (let i = -100; i <= 100; i++) {
    const x = i / 100, a = Math.abs(x);
    let y = 0;
    if (a > 0.001) {
      const end = x < 0 ? p.spd * rev : p.spd;
      const st = Math.min(p.spd0, end);
      y = st + (end - st) * expoF(a, Math.min(85, p.te) / 100);
      if (x < 0) y = -y;
    }
    const px = (x + 1) / 2 * w;
    const py = mid - (y / maxY) * (mid - 6);
    if (first) { g.moveTo(px, py); first = false; } else g.lineTo(px, py);
  }
  g.strokeStyle = '#ffb02e'; g.lineWidth = 2; g.lineJoin = 'round'; g.stroke();

  g.fillStyle = 'rgba(255,255,255,0.45)'; g.font = '10px ui-monospace, monospace';
  g.fillText('+' + p.spd, w - 44, 12);
  g.fillText('-' + Math.round(p.spd * rev), 6, h - 6);
  g.fillText('START ' + p.spd0, w / 2 + 6, mid - 6);
}

/* ---------------- Steuerung ---------------- */
function setSource(s) { disarmWeb(); send(`SET_SRC:${s}`); }
function setProfile(p) { send(`SET_PROF:${p}`); }

function disarmWeb() {
  const wasArmed = webArmed;
  webArmed = false; webThr = 0; webStr = 0;
  updateWebArmBtn();
  if (wasArmed) send('DRV:0,0,0');
}

function toggleWebArm() {
  if (webArmed) disarmWeb();
  else { webArmed = true; webThr = 0; webStr = 0; updateWebArmBtn(); sendWebDriveTick(); }
}

function updateWebArmBtn() {
  const b = el('btnWebArm');
  const t = webArmed ? 'FREIGABE: AN' : 'FREIGABE: AUS';
  if (b.textContent !== t) b.textContent = t;
  b.className = webArmed ? 'btn armed' : 'btn';
}

function sendWebDriveTick() {
  if (webArmed) send(`DRV:1,${Math.round(webThr)},${Math.round(webStr)}`);
}

function setupTouchPad(boxId, knobId, isVertical) {
  const box = $(boxId), knob = $(knobId);
  let active = false;

  const update = (cx, cy) => {
    const r = box.getBoundingClientRect();
    const nx = Math.max(-1, Math.min(1, ((cx - r.left) / r.width) * 2 - 1));
    const ny = Math.max(-1, Math.min(1, ((cy - r.top) / r.height) * 2 - 1));
    if (isVertical) { knob.style.transform = `translate(0px, ${ny * r.height / 2}px)`; webThr = -ny * 1000; }
    else            { knob.style.transform = `translate(${nx * r.width / 2}px, 0px)`;  webStr = nx * 1000; }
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

function setupAuxButtons() {
  $('btnAux1').addEventListener('click', () => send('AUX:1,2'));
  const horn = $('btnAux2');
  let t = null;
  const stop = () => { if (t) { clearInterval(t); t = null; send('AUX:2,0'); } };
  horn.addEventListener('pointerdown', e => { horn.setPointerCapture(e.pointerId); send('AUX:2,1'); if (!t) t = setInterval(() => send('AUX:2,1'), 200); });
  horn.addEventListener('pointerup', stop);
  horn.addEventListener('pointercancel', stop);
}

/* ---------------- Speichern ---------------- */
function saveRcMap() {
  const v = id => $(id).value;
  const c = id => ($(id).checked ? 1 : 0);
  send(`SAVE_RC:${c('mAutoRc')},${v('mThr')},${v('mSteer')},${v('mArm')},${v('mProf')},${v('mBrake')},${v('mRev')},${v('mBidir')},${c('invThr')},${c('invSteer')},${c('invArm')},${v('mDead')}`);
  send(`SAVE_EXT:${v('mKill')},${v('mLim')},${v('mAux1')},${v('mAux2')},${c('aux1Auto')},${c('aux1Inv')},${c('aux2Inv')}`);
}

function saveTuning() {
  const v = id => $(id).value;
  const cv = id => Math.round(parseFloat($(id).value) * 100) || 0;
  send(`SAVE_TUN:${v('tWheel')},${v('tVcal')},${v('tStrRed')},${v('tTrim')},${cv('tBatWarn')},${cv('tBatCut')},${v('tBatLimp')},${v('tLimMin')},${v('tIdle')}`);
}

function onProtoChange() {
  if ($('uProto').value === '0') { $('uBaud').value = '19200'; $('uCrcMode').value = '5'; }
  else { $('uBaud').value = '115200'; $('uCrcMode').value = '1'; }
  sendUartCfg();
}

function sendUartCfg() {
  send(`SAVE_UART:${$('uBaud').value},${$('uTxMs').value},${$('dIgnCrc').checked ? 1 : 0},${$('dPauseTx').checked ? 1 : 0},${$('uCrcMode').value},${$('uProto').value}`);
}

function sendShowErr() {
  manualErrPin = $('dShowErr').checked;
  send(`SET_ERRVIEW:${manualErrPin ? 1 : 0}`);
}

function saveWifi() { send(`SAVE_WIFI:${$('wSsid').value}|${$('wPass').value}`); }
function saveAp()   { send(`SAVE_AP:${$('aSsid').value}|${$('aPass').value}`); }
function sendAction(act) { send(`ACT:${act}`); }

/* ---------------- Terminal ---------------- */
function termAdd(text, cls) {
  const box = $('termOut');
  const near = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
  const d = document.createElement('div');
  d.className = (/E0[1-8]|fehler|NOT-AUS aktiv|verloren|abgerissen/i.test(text) && cls === 'tl') ? 'te' : cls;
  d.textContent = text;
  box.appendChild(d);
  while (box.childNodes.length > 400) box.removeChild(box.firstChild);
  if (near) box.scrollTop = box.scrollHeight;
}

function termSend() {
  const inp = $('termIn');
  const v = inp.value.trim();
  if (!v) return;
  inp.value = '';
  if (cmdHist[cmdHist.length - 1] !== v) cmdHist.push(v);
  if (cmdHist.length > 30) cmdHist.shift();
  histPos = cmdHist.length;
  termAdd('> ' + v, 'ti');
  if (v.toLowerCase() === 'clear') { termClear(); return; }
  if (!send('CMD:' + v)) termAdd('Fehler: keine WebSocket-Verbindung', 'te');
}

function termQuick(c) { $('termIn').value = c; termSend(); }
function termClear() { $('termOut').innerHTML = ''; }

window.onload = initUi;
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// WEBSOCKET & HTTP HANDLER
// ============================================================================
static void ipToStr(IPAddress a, char *out, size_t n) {
  snprintf(out, n, "%u.%u.%u.%u", a[0], a[1], a[2], a[3]);
}

void sendConfigJson(uint8_t clientNum) {
  char ssidEsc[72], apEsc[56], ip[20];
  jsonEscape(cfg.staSsid, ssidEsc, sizeof(ssidEsc));
  jsonEscape(cfg.apSsid, apEsc, sizeof(apEsc));
  ip[0] = '\0';
  if (WiFi.status() == WL_CONNECTED) ipToStr(WiFi.localIP(), ip, sizeof(ip));

  char buf[1024];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"cfg\",\"autoRc\":%d,\"chThr\":%u,\"chSteer\":%u,\"chArm\":%u,\"chProf\":%u,\"chBrake\":%u,\"chRev\":%u,"
    "\"bidir\":%d,\"invThr\":%d,\"invStr\":%d,\"invArm\":%d,\"dead\":%u,"
    "\"chKill\":%u,\"chLim\":%u,\"chAux1\":%u,\"chAux2\":%u,\"a1Auto\":%d,\"a1Inv\":%d,\"a2Inv\":%d,"
    "\"wheel\":%u,\"vcal\":%.2f,\"strRed\":%u,\"trim\":%d,\"bWarn\":%u,\"bCut\":%u,\"bLimp\":%u,\"limMin\":%u,\"idle\":%u,"
    "\"proto\":%u,\"stmBaud\":%lu,\"crcMode\":%u,\"txMs\":%u,\"showErr\":%d,\"ignCrc\":%d,\"pauseTx\":%d,"
    "\"wSsid\":\"%s\",\"apSsid\":\"%s\",\"staIp\":\"%s\"}",
    cfg.autoSwitchRc ? 1 : 0, cfg.chThr, cfg.chSteer, cfg.chArm, cfg.chProfile, cfg.chBrake, cfg.chReverse,
    cfg.thrBidirectional ? 1 : 0, cfg.invThr ? 1 : 0, cfg.invSteer ? 1 : 0, cfg.invArm ? 1 : 0, cfg.deadzoneUs,
    ext.chKill, ext.chLimit, ext.chAux1, ext.chAux2, ext.aux1AutoArm ? 1 : 0, ext.aux1Inv ? 1 : 0, ext.aux2Inv ? 1 : 0,
    cfg.wheelDiameterMm, cfg.voltCalib, cfg.speedSteerReduce, ext.steerTrimUs, ext.batWarnCv, ext.batCutCv,
    ext.batLimpPct, ext.limitMinPct, ext.idleDisarmMin,
    cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, cfg.txIntervalMs, cfg.showErrManual ? 1 : 0,
    cfg.ignoreChecksum ? 1 : 0, cfg.pauseTx ? 1 : 0,
    ssidEsc, apEsc, ip
  );
  webSocket.sendTXT(clientNum, buf);
}

void sendProfilesJson(uint8_t clientNum) {
  char buf[320];
  int n = snprintf(buf, sizeof(buf), "{\"type\":\"prof\",\"act\":%u,\"p\":[", profIdx());
  for (uint8_t i = 0; i < 3; i++) {
    ProfileConfig &p = cfg.profiles[i];
    ProfileExt    &e = ext.prof[i];
    n += snprintf(buf + n, sizeof(buf) - n, "%s[%d,%d,%d,%d,%u,%u,%u,%u,%u]", i ? "," : "",
                  p.maxSpeed, p.maxSteer, e.startSpeed, e.startSteer, p.thrExpo, p.steerExpo,
                  p.rampStep, e.rampDown, e.revLimitPct);
  }
  snprintf(buf + n, sizeof(buf) - n, "]}");
  webSocket.sendTXT(clientNum, buf);
}

void broadcastFastTelemetry() {
  if (webSocket.connectedClients() == 0) return;
  if (ESP.getFreeHeap() < 12000) return; // Heap-Schutz bei schlechtem WLAN-Signal

  uint32_t now = millis();
  bool stmOk = (state.stmRxFrames > 0) && ((now - state.lastStmRxMs) < STM_TIMEOUT_MS);
  bool statsFresh = (linkStats.lastStatsMs > 0) && ((now - linkStats.lastStatsMs) < 1200);
  uint8_t lq = statsFresh ? linkStats.lq : 0;   // keine "Geister"-LQ nach Link-Verlust

  char buf[480];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"fast\",\"err\":%u,\"src\":%u,\"proto\":%u,\"rcOk\":%d,\"stmOk\":%d,\"armed\":%d,"
    "\"spd\":%.1f,\"peak\":%.1f,\"v\":%.2f,\"pct\":%u,\"minV\":%.1f,\"temp\":%.1f,\"amp\":%.2f,\"pA\":%.1f,\"w\":%.0f,"
    "\"lq\":%u,\"rssi\":%u,\"rpmL\":%d,\"rpmR\":%d,\"trip\":%.2f,\"odo\":%.1f,\"prof\":%u,\"outSpd\":%d,\"outStr\":%d,"
    "\"lim\":%u,\"limp\":%d,\"kill\":%d,\"a1\":%d,\"a2\":%d,\"pre\":%u}",
    state.activeErr, cfg.ctrlSource, cfg.protoMode, state.rcConnected ? 1 : 0, stmOk ? 1 : 0, isArmed() ? 1 : 0,
    state.speedKmh, state.peakSpeedKmh, state.voltageV, state.batPercent, state.minVoltageV, state.boardTempC,
    state.ampTotal, state.peakAmp, state.powerW,
    lq, linkStats.rssi1, state.rpmL, state.rpmR, state.tripKm, ext.totalKm + state.odoPendingKm, profIdx(),
    state.outSpeed, state.outSteer,
    state.limitPct, state.limpActive ? 1 : 0, state.killActive ? 1 : 0, state.aux1On ? 1 : 0, state.aux2On ? 1 : 0,
    state.preMask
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

  char buf[820];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"dbg\",\"fLen\":%u,\"rcPkts\":%lu,\"rcStats\":%lu,\"rcCrc\":%lu,"
    "\"stmPkts\":%lu,\"stmCrc\":%lu,\"stmShort\":%lu,\"stmHdr\":%lu,\"stmBps\":%lu,\"stmDt\":%u,"
    "\"crcName\":\"%s\",\"rxCrc\":\"%04X\",\"calcCrc\":\"%04X\",\"rawV\":%.2f,\"rawT\":%d,\"rawL\":%d,\"rawR\":%d,"
    "\"heap\":%u,\"up\":%lu,"
    "\"rawHex\":\"%s\",\"fullHex\":\"%s\",\"ch\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]}",
    fLen, (unsigned long)linkStats.chanFrames, (unsigned long)linkStats.statsFrames, (unsigned long)linkStats.crcErrors,
    (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs, (unsigned long)state.stmShortFrames,
    (unsigned long)state.stmHeaderHits, (unsigned long)state.stmBytesPerSec, state.stmFrameDtMs,
    crcLabel, (unsigned int)state.lastRxCrc, (unsigned int)state.lastCalcCrc,
    state.rawPreviewV, (int)state.rawPreviewTemp, (int)state.rawPreviewRpmL, (int)state.rawPreviewRpmR,
    ESP.getFreeHeap(), (unsigned long)(millis() / 1000UL),
    hexStr, fullHex,
    rcChannels[0], rcChannels[1], rcChannels[2], rcChannels[3], rcChannels[4], rcChannels[5],
    rcChannels[6], rcChannels[7], rcChannels[8], rcChannels[9], rcChannels[10], rcChannels[11],
    rcChannels[12], rcChannels[13], rcChannels[14], rcChannels[15]
  );
  webSocket.broadcastTXT(buf);
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    state.uiActiveTab = 0;   // neuer Client startet immer auf dem Drive-Tab
    IPAddress rip = webSocket.remoteIP(num);
    klog("WS-Client %u verbunden (%u.%u.%u.%u)", num, rip[0], rip[1], rip[2], rip[3]);
    return;
  }
  if (type == WStype_DISCONNECTED) {
    if (termClient == (int8_t)num) termClient = -1;
    klog("WS-Client %u getrennt", num);
    return;
  }
  if (type != WStype_TEXT || length == 0) return;
  const char *msg = (const char *)payload;

  if (strncmp(msg, "DRV:", 4) == 0) {
    int arm = 0, thr = 0, str = 0;
    // Nur im Web-Modus akzeptieren
    if (cfg.ctrlSource == SRC_WEB && sscanf(msg + 4, "%d,%d,%d", &arm, &thr, &str) == 3) {
      thr = constrain(thr, -1000, 1000);
      str = constrain(str, -1000, 1000);
      if (arm == 1) {
        if (state.webLock || state.killActive) {
          // nach Kill / Auto-Disarm erst nach aktivem Entschaerfen wieder moeglich
        } else if (state.webArmed || abs(thr) <= 60) {
          if (!state.webArmed) state.lastActivityMs = millis();
          state.webArmed     = true;
          state.webTimedOut  = false;
          state.webThrRaw    = thr;
          state.webSteerRaw  = str;
          state.lastWebCmdMs = millis();
        }
      } else {
        state.webArmed    = false;   // aktives Entschaerfen -> kein E03
        state.webLock     = false;
        state.webThrRaw   = 0;
        state.webSteerRaw = 0;
      }
    }
  } else if (strncmp(msg, "AUX:", 4) == 0) {
    int n = 0, v = 0;
    if (sscanf(msg + 4, "%d,%d", &n, &v) == 2) {
      if (n == 1) {
        if (v == 2) state.webAux1 = !state.webAux1;
        else        state.webAux1 = (v == 1);
      } else if (n == 2) {
        state.webAux2   = (v == 1);
        state.webAux2Ms = millis();
      }
    }
  } else if (strncmp(msg, "TAB:", 4) == 0) {
    state.uiActiveTab = (uint8_t)constrain(atoi(msg + 4), 0, 4);
  } else if (strcmp(msg, "GET_CFG") == 0) {
    sendConfigJson(num);
    sendProfilesJson(num);
  } else if (strcmp(msg, "LOG_GET") == 0) {
    sendLogBacklog(num);
  } else if (strncmp(msg, "CMD:", 4) == 0) {
    execCommand(num, msg + 4);
  } else if (strncmp(msg, "SET_SRC:", 8) == 0) {
    setControlSource((uint8_t)atoi(msg + 8));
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
      klog("RC-Mapping gespeichert");
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_EXT:", 9) == 0) {
    int k, l, a1, a2, aa, i1, i2;
    if (sscanf(msg + 9, "%d,%d,%d,%d,%d,%d,%d", &k, &l, &a1, &a2, &aa, &i1, &i2) == 7) {
      ext.chKill  = sanitizeCh(k,  true, 255);
      ext.chLimit = sanitizeCh(l,  true, 255);
      ext.chAux1  = sanitizeCh(a1, true, 255);
      ext.chAux2  = sanitizeCh(a2, true, 255);
      ext.aux1AutoArm = (aa == 1);
      ext.aux1Inv     = (i1 == 1);
      ext.aux2Inv     = (i2 == 1);
      markConfigDirty();
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_PROF:", 10) == 0) {
    int idx, spd, str, spd0, str0, te, se, ru, rd, rv;
    if (sscanf(msg + 10, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
               &idx, &spd, &str, &spd0, &str0, &te, &se, &ru, &rd, &rv) == 10 && idx >= 0 && idx <= 2) {
      ProfileConfig &p = cfg.profiles[idx];
      ProfileExt    &e = ext.prof[idx];
      p.maxSpeed    = (int16_t)constrain(spd, 50, MAX_DRIVE_VAL);
      p.maxSteer    = (int16_t)constrain(str, 50, MAX_DRIVE_VAL);
      e.startSpeed  = (int16_t)constrain(spd0, 0, MAX_DRIVE_VAL);
      e.startSteer  = (int16_t)constrain(str0, 0, MAX_DRIVE_VAL);
      p.thrExpo     = (uint8_t)constrain(te, 0, 80);
      p.steerExpo   = (uint8_t)constrain(se, 0, 80);
      p.rampStep    = (uint16_t)constrain(ru, 2, 2000);
      e.rampDown    = (uint16_t)constrain(rd, 2, 4000);
      e.revLimitPct = (uint8_t)constrain(rv, 10, 100);
      sanitizeExt();
      markConfigDirty();
      klog("Profil P%d gespeichert", idx + 1);
      sendProfilesJson(num);
    }
  } else if (strncmp(msg, "SAVE_TUN:", 9) == 0) {
    int wh, sr, trim, bw, bc, bl, lm, idle;
    float vc;
    if (sscanf(msg + 9, "%d,%f,%d,%d,%d,%d,%d,%d,%d",
               &wh, &vc, &sr, &trim, &bw, &bc, &bl, &lm, &idle) == 9) {
      cfg.wheelDiameterMm  = (uint16_t)constrain(wh, 100, 600);
      cfg.voltCalib        = constrain(vc, 0.80f, 1.20f);
      cfg.speedSteerReduce = (uint8_t)constrain(sr, 0, 80);
      ext.steerTrimUs      = (int16_t)constrain(trim, -150, 150);
      ext.batWarnCv        = (uint16_t)constrain(bw, 2500, 4300);
      ext.batCutCv         = (uint16_t)constrain(bc, 2500, 4300);
      ext.batLimpPct       = (uint8_t)constrain(bl, 20, 100);
      ext.limitMinPct      = (uint8_t)constrain(lm, 5, 100);
      ext.idleDisarmMin    = (uint8_t)constrain(idle, 0, 60);
      markConfigDirty();
      klog("Tuning gespeichert");
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_UART:", 10) == 0) {
    unsigned long bd = cfg.stmBaud;
    unsigned int txMs = cfg.txIntervalMs;
    int ic = 0, pt = 0, cm = cfg.crcMode, pm = cfg.protoMode;
    if (sscanf(msg + 10, "%lu,%u,%d,%d,%d,%d", &bd, &txMs, &ic, &pt, &cm, &pm) >= 4) {
      applyProtocol(pm);
      applyBaud((uint32_t)bd);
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
      size_t sLen = (size_t)(sep - (msg + 10));
      if (sLen > sizeof(cfg.staSsid) - 1) sLen = sizeof(cfg.staSsid) - 1;
      memcpy(cfg.staSsid, msg + 10, sLen);
      cfg.staSsid[sLen] = '\0';
      strncpy(cfg.staPass, sep + 1, sizeof(cfg.staPass) - 1);
      cfg.staPass[sizeof(cfg.staPass) - 1] = '\0';
      markConfigDirty();
      klog("Router-WLAN gespeichert (Neustart noetig)");
    }
  } else if (strncmp(msg, "SAVE_AP:", 8) == 0) {
    const char *sep = strchr(msg + 8, '|');
    if (sep) {
      size_t sLen = (size_t)(sep - (msg + 8));
      const char *pw = sep + 1;
      if (sLen >= 1 && sLen <= sizeof(cfg.apSsid) - 1 && (strlen(pw) == 0 || strlen(pw) >= 8)) {
        memcpy(cfg.apSsid, msg + 8, sLen);
        cfg.apSsid[sLen] = '\0';
        if (strlen(pw) >= 8) strlcpy(cfg.apPass, pw, sizeof(cfg.apPass));
        markConfigDirty();
        klog("AP gespeichert (Neustart noetig)");
      } else {
        klog("AP-Fehler: Name 1-23 Zeichen, Passwort min. 8");
      }
    }
  } else if (strncmp(msg, "ACT:", 4) == 0) {
    const char *act = msg + 4;
    if (strcmp(act, "loopback") == 0) runUartLoopbackTest();
    else if (strcmp(act, "reset_uart_stats") == 0) {
      resetUartStats();
      if (cfg.crcMode == 0) state.detectedCrcMode = 0;
    }
    else if (strcmp(act, "reset_trip") == 0) {
      state.tripKm = 0.0f; state.peakSpeedKmh = 0.0f; state.minVoltageV = 99.9f; state.peakAmp = 0.0f;
    }
    else if (strcmp(act, "reboot") == 0) {
      if (isArmed()) klog("Reboot abgelehnt: ARMED");
      else doReboot();
    }
  }
}

// ============================================================================
// STATUS LED BLINKCODES (D0 / GPIO16) & HILFSAUSGAENGE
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

static void applyAuxOutputs() {
  static int8_t l1 = -1, l2 = -1;
  bool lv1 = (state.aux1On != ext.aux1Inv);   // Inv = aktiv LOW
  bool lv2 = (state.aux2On != ext.aux2Inv);
  if (l1 != (int8_t)lv1) { l1 = (int8_t)lv1; digitalWrite(PIN_AUX1, lv1 ? HIGH : LOW); }
  if (l2 != (int8_t)lv2) { l2 = (int8_t)lv2; digitalWrite(PIN_AUX2, lv2 ? HIGH : LOW); }
}

// ============================================================================
// SETUP & MAIN LOOP
// ============================================================================
bool staConnecting = false;

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  // Hilfsausgaenge sofort in sicheren (inaktiven) Zustand, Inversion wird nach loadConfig() beachtet
  pinMode(PIN_AUX1, OUTPUT);
  pinMode(PIN_AUX2, OUTPUT);
  digitalWrite(PIN_AUX1, LOW);
  digitalWrite(PIN_AUX2, LOW);

  WiFi.persistent(false);              // keine WLAN-Daten bei jedem Start in den Flash schreiben
  WiFi.setSleepMode(WIFI_NONE_SLEEP);

  if (!LittleFS.begin()) {             // Dateisystem defekt/leer -> einmal formatieren
    LittleFS.format();
    LittleFS.begin();
  }
  loadConfig();
  state.detectedCrcMode = (cfg.protoMode == PROTO_ROBO) ? 5 : 1;
  digitalWrite(PIN_AUX1, ext.aux1Inv ? HIGH : LOW);
  digitalWrite(PIN_AUX2, ext.aux2Inv ? HIGH : LOW);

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
  httpUpdater.setup(&server, "/update", "admin", cfg.apPass);   // OTA-Update per Browser
  server.begin();

  webSocket.begin();
  webSocket.onEvent(onWsEvent);

  klog("Boot OK  Reset: %s", ESP.getResetReason().c_str());
  klog("Heap %u  Gesamt %.1f km", ESP.getFreeHeap(), ext.totalKm);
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
      klog("Router nicht erreichbar - nur AP");
    } else {
      klog("Router verbunden");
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

  applyAuxOutputs();
  handleConfigSave(now);
  updateStatusLed();
}
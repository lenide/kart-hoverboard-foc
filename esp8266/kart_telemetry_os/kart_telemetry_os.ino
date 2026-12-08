#include <Arduino.h>

// ---- Feature switches (set to 0 to rule a feature out when hunting a problem) ----
#define ENABLE_OTA        1   // browser firmware update at /update
#define ENABLE_AUX        1   // AUX outputs GPIO5 / GPIO4 (pins are only touched when used)
#define ENABLE_CRSF_SPEED 1   // send speed to the radio as CRSF GPS frame (sensor "GSpd", km/h)

#include <stdarg.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#if ENABLE_OTA
#include <ESP8266HTTPUpdateServer.h>
#endif
#include <WebSocketsServer.h>
#include <SoftwareSerial.h>
#include <LittleFS.h>

// ============================================================================
// KART OS v4.4
// ============================================================================
// v4.4:
//  - Echtes Geschwindigkeits-Limit pro Profil (km/h, 0 = aus), z.B. ein Kinder-Profil.
//    Umschalten wie bisher per Profil-Schalter an der Fernbedienung, einstellen im Web-UI (Profile).
// v4.3 (Sicherheit / Stabilitaet):
//  - WebSocket- und HTTP-Senden blockieren die Steuerschleife nie mehr
//    (vorher bis zu 5 s Haenger bei schlechtem Handy-WLAN -> Board fuhr mit altem Wert weiter)
//  - CRSF: strenge Frame-Laengen + Glitch-Filter (Kanalsprung muss von 2. Frame bestaetigt werden)
//  - Board-TX bei hoher Baudrate ohne Interrupts (keine verfaelschten Bits durch WLAN-Interrupts)
//  - Entschaerfen = sofort Ausgabe 0 (keine Bremsrampe mit Restgas)
//  - Web-Steuerung nur vom Client, der scharf geschaltet hat; Trennung = sofort aus
//  - UART-/OTA-Aenderungen im ARMED-Zustand gesperrt
//  - WLAN: Sendeleistung einstellbar (weniger Brownouts), Kanal waehlbar, tote
//    WebSocket-Verbindungen werden per Ping erkannt, Router-Verlust -> reiner AP (kein Kanal-Hopping)
//  - EFeru-Boardtemperatur korrekt (immer x10), CRC-Autodetect erst nach 3 Treffern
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
#define REV_SWITCH_MAX_KMH  2.0f   // Rueckwaerts-Schalter wird nur unter dieser Geschwindigkeit uebernommen

// Geschwindigkeits-Limit (pro Profil "vlim", 0 = aus). Werte simuliert mit 110 kg Kart, EFeru TRQ_MODE:
// Vollgas aus dem Stand -> ca. 1.5 km/h Ueberschwingen, danach genau auf dem Limit.
#define VLIM_KP        400.0f   // [Gas pro km/h]
#define VLIM_KI        160.0f   // [Gas pro km/h und s]
#define VLIM_FREE_KMH  3.0f     // mehr als 3 km/h unter dem Limit: Regler greift nicht ein
#define VLIM_CAP_MAX   1000.0f  // Integrator-Obergrenze (= volles Gas beim EFeru-Board)
#define VLIM_DROP_KMHS 3.0f     // [km/h pro s] wird das Limit waehrend der Fahrt aktiv, sinkt es so schnell auf den Zielwert
#define VLIM_TAU_S     0.08f    // Tiefpass auf die Geschwindigkeit nur fuer den Regler (Messrauschen)
#define VLIM_COAST_CMD 100      // = ELECTRIC_BRAKE_THRES des Boards: 0 Drehmoment (rollen)
#define VLIM_BRAKE_KMH 1.5f     // erst so weit UEBER dem Limit darf der Regler in die Bremszone (bergab);
                                // darunter rollt er nur -> kein Flattern zwischen Gas und Bremse
#define VLIM_LEAD_S    0.3f     // Vorhalt: beim Beschleunigen wird die Geschwindigkeit in 0.3 s vorhergesagt
#define VLIM_UP_RATE   250.0f   // [Gas/s] weit unter dem Limit oeffnet der Regler nur so schnell wieder (kein Sprung auf Vollgas)
#define VLIM_KB        60.0f    // [Gas pro km/h] Bremsstaerke ueber VLIM_BRAKE_KMH (volle Bremszone bei ~3 km/h zu schnell)

#define LOG_LINES  24
#define LOG_LEN    78
#define TERM_LEN   120
#define MAX_DRIVE_VAL 10000   // Obergrenze fuer Gas/Lenkung-Endwerte (int16-sicher)

#define CH_GLITCH_US   250    // CRSF-Kanalsprung groesser als das ...
#define CH_CONFIRM_US  120    // ... wird erst uebernommen, wenn der naechste Frame ihn bestaetigt
#define WS_RESERVE     48     // TCP-Puffer, der fuer Ping/Pong/Close frei bleiben muss

SoftwareSerial stmSerial;
ESP8266WebServer server(80);
#if ENABLE_OTA
ESP8266HTTPUpdateServer httpUpdater;
#endif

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
  uint8_t  vLimKmh;      // Geschwindigkeits-Limit [km/h], 0 = aus (war frueher "pad" -> alte /ext.bin bleibt gueltig, Limit aus)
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

// ============================================================================
// WEBSOCKET-SERVER (nicht blockierend)
// Steht absichtlich HINTER den Typen oben: die Arduino-IDE setzt ihre automatisch
// erzeugten Prototypen vor die erste Funktion der Datei.
// ============================================================================
// WebSocket-Server, der vor dem Senden prueft, ob der TCP-Puffer des Clients Platz hat.
// Die Bibliothek wartet sonst bis zu 5 s (WEBSOCKETS_TCP_TIMEOUT), wenn ein Handy nicht
// schnell genug quittiert - in der Zeit lief frueher weder die Steuerung noch der Not-Aus.
class KartWsServer : public WebSocketsServer {
 public:
  explicit KartWsServer(uint16_t port) : WebSocketsServer(port) {}
  // 0 = kein Client in diesem Slot, 1 = verbunden aber Puffer voll, 2 = bereit
  uint8_t sendState(uint8_t num, size_t len) {
    if (num >= WEBSOCKETS_SERVER_CLIENT_MAX) return 0;
    WSclient_t &c = _clients[num];
    if (c.status != WSC_CONNECTED || c.tcp == nullptr || !c.tcp->connected()) return 0;
    int room = c.tcp->availableForWrite();
    return (room >= (int)(len + WS_RESERVE)) ? 2 : 1;
  }
};
KartWsServer webSocket(81);

static uint32_t wsDrops = 0;   // verworfene Telemetrie-Frames (Handy zu langsam)

// Sendet an einen Client (num >= 0) oder an alle (num < 0) - aber nur dorthin, wo Platz ist.
// Rueckgabe: true, wenn mindestens ein verbundener Client nicht bedient werden konnte.
static bool wsSend(int8_t num, const char *buf, size_t len) {
  bool dropped = false;
  for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++) {
    if (num >= 0 && i != (uint8_t)num) continue;
    uint8_t s = webSocket.sendState(i, len);
    if (s == 2)      webSocket.sendTXT(i, (const uint8_t *)buf, len);
    else if (s == 1) { dropped = true; wsDrops++; }
  }
  return dropped;
}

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
#define CRSF_FRAMETYPE_GPS          0x02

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
  uint8_t  wifiTxDbm    = 15;    // WLAN-Sendeleistung (dBm). Weniger = kleinere Stromspitzen (Brownout!)
  uint8_t  apChannel    = 6;     // Kanal des eigenen Netzes (1..13)

  uint16_t batWarnCv    = 3300;  // Centivolt: darunter Schonmodus
  uint16_t batCutCv     = 3150;  // Centivolt: darunter E06
  int16_t  steerTrimUs  = 0;     // Lenk-Mitte Korrektur
  uint8_t  vlimOff      = 0;     // Tempolimit global: 0 = AN (Standard), 1 = AUS   (war frueher pad2 -> alte /ext.bin bleibt gueltig)
  uint8_t  chVlimP1     = 0;     // RC-Schalter fuer das Tempolimit: Kanal + 1 (0 = keiner). Schalter HIGH = Limit an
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
  "OK", "Board timeout", "Board checksum", "Phone timeout", "RC failsafe",
  "Arm interlock", "Battery low", "Board temp", "Loopback"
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
  int8_t   webOwner        = -1;    // WS-Client, der scharf geschaltet hat (nur der darf fahren)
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
  bool     vlimGlobalOn    = true;   // Tempolimit global an (Web + RC-Schalter)
  bool     vlimActive      = false;  // Tempolimit wirkt gerade (global an + aktives Profil hat ein Limit)
  bool     limpActive      = false;
  uint32_t lastActivityMs  = 0;

  // Rueckwaerts-Sperre: Fahrtrichtung wird nur nahe Stillstand gewechselt
  bool     revEngaged      = false; // aktuell gueltige Richtung (true = rueckwaerts)
  bool     revPending      = false; // Schalter steht anders als revEngaged -> es wird gebremst

  int16_t  targetSpeed     = 0;
  int16_t  targetSteer     = 0;
  int16_t  outSpeed        = 0;
  int16_t  outSteer        = 0;
  int16_t  stickThr        = 0;   // Stick-Vorschau -1000..1000 (auch unscharf, nur Anzeige)
  int16_t  stickStr        = 0;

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
  // Bei 115200 Baud ist ein Bit nur 8.7 us lang - ein WLAN-Interrupt mitten im Byte
  // verfaelscht es. Ein 8-Byte-Frame dauert ohne Interrupts nur ~0.7 ms -> unkritisch.
  // Bei langsamen Baudraten (RoboDurden 19200: ~4.7 ms) bleiben Interrupts an.
  stmSerial.enableIntTx(baud < 57600);
  rxIdx          = 0;
  receivingFrame = false;
  prevByte       = 0;
}

// ============================================================================
// EVENT-LOG & TERMINAL-AUSGABE (WebSocket)
// ============================================================================
static char     logBuf[LOG_LINES][LOG_LEN];
static uint8_t  logCount   = 0;
static uint32_t logSeq     = 0;     // number of log lines written so far
static uint32_t logSentSeq = 0;     // lines already broadcast to clients
static int8_t   termClient = -1;

// Terminal replies are queued and sent one per tick (never in a burst inside the WS callback)
#define TERMQ_N 12
static char     termQ[TERMQ_N][TERM_LEN];
static int8_t   termQClient[TERMQ_N];
static uint8_t  termQHead = 0, termQTail = 0;

// Log backlog for a newly connected client (also sent line by line)
static int8_t   backlogClient = -1;
static uint32_t backlogSeq = 0, backlogEnd = 0;

// Main-loop stall statistics (see runControlTasks)
static uint32_t stallCount = 0, maxStallMs = 0;
// WebSocket send timing (a blocking send freezes the whole loop)
static uint32_t minHeap = 0xFFFFFFFFUL;
#define FAST_TEL_MS 60
static uint32_t fastIntervalMs = FAST_TEL_MS;

// Escape " and \ for JSON strings
static void jsonEscape(const char *src, char *dst, size_t dstLen) {
  size_t o = 0;
  for (; *src && (o + 3) < dstLen; src++) {
    unsigned char c = (unsigned char)*src;
    if (c == '"' || c == '\\') { dst[o++] = '\\'; dst[o++] = c; }
    else if (c >= 0x20)        { dst[o++] = c; }
  }
  dst[o] = '\0';
}

// client < 0 = broadcast. Buffers are static: the ESP8266 only has ~4 KB of stack.
// Returns false only if a single target client is connected but its TCP buffer is full
// (the caller then retries later). Broadcast lines are skipped for busy clients.
static bool wsSendLine(int8_t client, const char *type, const char *line) {
  static char esc[TERM_LEN * 2 + 4];
  static char buf[TERM_LEN * 2 + 40];
  jsonEscape(line, esc, sizeof(esc));
  int n = snprintf(buf, sizeof(buf), "{\"type\":\"%s\",\"t\":\"%s\"}", type, esc);
  if (n < 0) return true;
  if ((size_t)n >= sizeof(buf)) n = sizeof(buf) - 1;
  if (client >= 0 && webSocket.sendState((uint8_t)client, n) == 1) return false;
  wsSend(client, buf, n);
  return true;
}

// klog only writes into the ring buffer - sending happens later in flushOutput()
static void klog(const char *fmt, ...) {
  char tmp[LOG_LEN - 10];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  snprintf(logBuf[logSeq % LOG_LINES], LOG_LEN, "[%lu] %s", (unsigned long)(millis() / 1000UL), tmp);
  logSeq++;
  if (logCount < LOG_LINES) logCount++;
}

static void tprintf(const char *fmt, ...) {
  if (termClient < 0) return;
  uint8_t next = (uint8_t)((termQHead + 1) % TERMQ_N);
  if (next == termQTail) return;            // queue full -> drop line
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(termQ[termQHead], TERM_LEN, fmt, ap);
  va_end(ap);
  termQClient[termQHead] = termClient;
  termQHead = next;
}

static void sendLogBacklog(uint8_t num) {
  backlogClient = (int8_t)num;
  backlogEnd    = logSentSeq;               // everything newer is broadcast live anyway
  backlogSeq    = logSeq - logCount;
}

// Sends at most one queued line per call (every >= 12 ms). force = drain everything (before reboot).
static void flushOutput(bool force) {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (webSocket.connectedClients() == 0) {
    termQTail = termQHead;
    backlogClient = -1;
    logSentSeq = logSeq;
    return;
  }
  if (!force) {
    if ((now - lastMs) < 12) return;
    if (ESP.getFreeHeap() < 8000) return;
  }
  lastMs = now;
  uint8_t budget = force ? 60 : 1;
  while (budget--) {
    if (termQTail != termQHead) {
      if (!wsSendLine(termQClient[termQTail], "term", termQ[termQTail])) break;   // client busy -> later
      termQTail = (uint8_t)((termQTail + 1) % TERMQ_N);
    } else if (backlogClient >= 0 && backlogSeq < backlogEnd) {
      if (backlogSeq + LOG_LINES >= logSeq &&
          !wsSendLine(backlogClient, "log", logBuf[backlogSeq % LOG_LINES])) break;
      backlogSeq++;
      if (backlogSeq >= backlogEnd) backlogClient = -1;
    } else if (logSentSeq < logSeq) {
      if (logSeq - logSentSeq > LOG_LINES) logSentSeq = logSeq - LOG_LINES;
      wsSendLine(-1, "log", logBuf[logSentSeq % LOG_LINES]);
      logSentSeq++;
    } else {
      break;
    }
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
static uint16_t rcRawPrev[16];   // letzter Roh-Frame (fuer den Glitch-Filter)

void parseCrsfChannels(const uint8_t *p) {
  uint32_t bitBuf = 0;
  uint8_t  bitsInBuf = 0;
  uint8_t  byteIdx = 0;
  // Nach einer Pause (Link neu) werden die Werte direkt uebernommen, sonst gefiltert.
  // Ein einzelner kaputter Frame, der zufaellig die CRC8 besteht, kann so keinen
  // Gas-Sprung ausloesen: ein grosser Sprung muss vom naechsten Frame bestaetigt werden.
  bool fresh = (linkStats.lastChanMs == 0) || ((millis() - linkStats.lastChanMs) > RC_CHAN_TIMEOUT_MS);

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
    int32_t dAcc  = us - (int32_t)rcChannels[ch];
    int32_t dPrev = us - (int32_t)rcRawPrev[ch];
    if (fresh || abs(dAcc) <= CH_GLITCH_US || abs(dPrev) <= CH_CONFIRM_US) {
      rcChannels[ch] = (uint16_t)us;
    }
    rcRawPrev[ch] = (uint16_t)us;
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
      // Exakte Laengen: RC = 1 Typ + 22 Daten + 1 CRC = 24, Link-Stats = 1 + 10 + 1 = 12
      if (type == CRSF_FRAMETYPE_RC_CHANNELS && len == 24) {
        parseCrsfChannels(&crsfBuf[3]);
      } else if (type == CRSF_FRAMETYPE_LINK_STATS && len == 12) {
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
  uint16_t maxRead = 256;   // ELRS 500 Hz = ~13 kB/s: alles abholen, sonst laeuft der Puffer voll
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

#if ENABLE_CRSF_SPEED
// Standard CRSF GPS frame: lat/lon = 0, ground speed in km/h * 10 (shows up as sensor "GSpd")
void sendCrsfSpeedTelemetry() {
  int gs = (int)(state.speedKmh * 10.0f + 0.5f);
  if (gs < 0) gs = 0;
  if (gs > 65535) gs = 65535;
  uint8_t pkt[19];
  memset(pkt, 0, sizeof(pkt));
  pkt[0]  = CRSF_SYNC_BYTE;
  pkt[1]  = 17;
  pkt[2]  = CRSF_FRAMETYPE_GPS;
  pkt[11] = (gs >> 8) & 0xFF;
  pkt[12] = gs & 0xFF;
  pkt[15] = (1000 >> 8) & 0xFF;      // altitude 0 m (offset +1000)
  pkt[16] = 1000 & 0xFF;
  pkt[18] = crsfCrc8(&pkt[2], 16);
  Serial1.write(pkt, sizeof(pkt));
}
#endif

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
    // Eigene Board-Firmware (FEEDBACK_CMDLED_IS_CURRENT): cmdLed = Akkustrom [A*100], + Entladen / - Laden.
    // Originale EFeru-Firmware schickt hier Sideboard-LEDs (meist 0) -> dann eben 0 A wie bisher.
    o.amp      = (int16_t)f.cmdLed / 100.0f;
    // EFeru sendet die Boardtemperatur immer in 0.1 degC. Die alte Heuristik (">120 -> /10")
    // machte aus 11.5 degC (=115) im Winter 115 degC -> falscher Fehler E07.
    o.tempC    = f.boardTemp / 10.0f;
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
  // Ein neuer Modus wird erst nach 3 aufeinanderfolgenden Treffern uebernommen - sonst
  // koennte ein einzelner kaputter Frame zufaellig zu einem schwachen Verfahren (XOR/SUM)
  // passen, und danach wuerden alle Befehle mit falscher Pruefsumme gesendet.
  static uint8_t candMode = 0, candHits = 0;
  for (uint8_t m = 1; m < CRC_MODE_COUNT; m++) {
    uint16_t c = computeFrameChecksum(m, rxBuf, len);
    if (m == defaultMode) state.lastCalcCrc = c;
    if (c == rxCrc) {
      state.lastCalcCrc = c;
      if (m != candMode) { candMode = m; candHits = 0; }
      if (++candHits < 3) return false;
      candHits = 0;
      state.detectedCrcMode = m;
      klog("CRC detected: %s", CRC_MODE_NAMES[m]);
      return true;
    }
  }
  candHits = 0;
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

  if (state.stmRxFrames == 0) klog("Board connected (%.1f V)", d.volt);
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

  uint8_t maxRead = 96;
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
  if (isArmed()) { klog("Loopback test rejected: vehicle is armed"); return; }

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
  klog("Loopback test: %s", ok ? "OK" : "FAILED");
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
    if (state.rcConnected) klog("RC link OK (LQ %u%%)", linkStats.lq);
    else                   klog("RC link lost");
  }

  // Bei JEDEM (Re-)Connect muss der ARM-Schalter erst wieder LOW gesehen werden
  if (state.rcConnected && !state.prevRcConnected) {
    state.armSwitchWasLow = false;
    if (cfg.autoSwitchRc) {
      if (cfg.ctrlSource != SRC_RC) klog("Auto-switch to RC");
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
    klog("Profile P%u: %s", cfg.activeProfile + 1, activeProf().name);
  }

  // ---------------- NOT-AUS (Kill) - wirkt auch im Web-Modus ----------------
  bool killHigh = chHigh(ext.chKill);
  if (killHigh != prevKill) {
    prevKill = killHigh;
    klog(killHigh ? "Kill active" : "Kill released");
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
    klog("Auto-disarm after %u min idle", ext.idleDisarmMin);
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
      klog(state.limpActive ? "Battery limp mode ON (%.1f V)" : "Battery limp mode OFF (%.1f V)", state.voltageV);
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

      if (!cfg.thrBidirectional) {
        // Rueckwaerts-Sperre: Richtungswechsel nur unter REV_SWITCH_MAX_KMH.
        // Wird der Schalter bei Fahrt umgelegt, gibt es kein Gas (Board bremst
        // ueber ELECTRIC_BRAKE), bis das Kart langsam genug ist.
        bool revReq = chHigh(cfg.chReverse);
        if (revReq != state.revEngaged) {
          if (stmFresh && state.speedKmh < REV_SWITCH_MAX_KMH) {
            state.revEngaged = revReq;
            if (state.revPending) klog("Direction change done: %s", revReq ? "REVERSE" : "FORWARD");
            state.revPending = false;
          } else {
            if (!state.revPending) klog("Direction change blocked at %.1f km/h - braking", state.speedKmh);
            state.revPending = true;
          }
        } else if (state.revPending) {
          state.revPending = false;
          klog("Direction change cancelled");
        }

        if (state.revPending) {
          normThr = 0.0f;                    // kein Gas -> Bremszone
        } else if (state.revEngaged) {
          normThr = -normThr;
        }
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
      klog("Phone link dropped");
    }
    if (state.webArmed) {
      normThr = constrain(state.webThrRaw / 1000.0f, -1.0f, 1.0f);
      normStr = constrain(state.webSteerRaw / 1000.0f, -1.0f, 1.0f);
    }
  }

  // Stick-Vorschau fuer die Tuning-Kurven: rohe Stickposition, auch wenn nicht scharf.
  // Nur Anzeige - wirkt nicht auf die Ansteuerung.
  {
    float pvThr = 0.0f, pvStr = 0.0f;
    if (cfg.ctrlSource == SRC_RC) {
      if (state.rcConnected) {
        pvThr = mapChannelNorm(cfg.chThr, cfg.thrBidirectional, cfg.invThr, 0);
        pvStr = mapChannelNorm(cfg.chSteer, true, cfg.invSteer, ext.steerTrimUs);
        if (!cfg.thrBidirectional && chHigh(cfg.chReverse)) pvThr = -pvThr;
      }
    } else {
      pvThr = constrain(state.webThrRaw / 1000.0f, -1.0f, 1.0f);
      pvStr = constrain(state.webSteerRaw / 1000.0f, -1.0f, 1.0f);
    }
    state.stickThr = (int16_t)lroundf(constrain(pvThr, -1.0f, 1.0f) * 1000.0f);
    state.stickStr = (int16_t)lroundf(constrain(pvStr, -1.0f, 1.0f) * 1000.0f);
  }

  if (brakeActive) normThr = 0.0f;

  float speedRatio = fabsf(applyExpo(fabsf(normThr), prof.thrExpo));
  normStr *= (1.0f - (speedRatio * (cfg.speedSteerReduce / 100.0f)));

  float factor   = (state.limitPct / 100.0f) * (state.limpActive ? (ext.batLimpPct / 100.0f) : 1.0f);
  float revScale = (normThr < 0.0f) ? (pe.revLimitPct / 100.0f) : 1.0f;

  state.targetSpeed = shapeOutput(normThr, prof.thrExpo,   pe.startSpeed, prof.maxSpeed, factor * revScale);
  state.targetSteer = shapeOutput(normStr, prof.steerExpo, pe.startSteer, prof.maxSteer, 1.0f);

  // ---------------- Geschwindigkeits-Limit (pro Profil, km/h) ----------------
  // Echtes Tempolimit: begrenzt das Gas per PI-Regler auf die gemessene Geschwindigkeit.
  // Faellt die Grenze unter 100, landet sie in der Bremszone des Boards -> sanfte E-Bremse (z.B. bergab).
  // Loslassen/Bremsen bleibt unveraendert (Gas 0 wird nie angehoben).
  // Global an/aus: Web-UI/Terminal (ext.vlimOff) UND optional RC-Schalter (HIGH = an).
  // Ohne RC-Verbindung zaehlt nur die Web-Einstellung (sicherer Zustand = an).
  // Wird das Limit waehrend der Fahrt aktiv (Schalter, Profilwechsel), sinkt es sanft von der
  // aktuellen Geschwindigkeit auf den Zielwert (VLIM_DROP_KMHS) statt hart zu bremsen.
  {
    static float  vlimCapI  = VLIM_CAP_MAX;
    static float  vlimEff   = 0.0f;
    static bool   vlimWas   = false;
    static int8_t motionDir = 0;    // +1 vorwaerts / -1 rueckwaerts / 0 unbekannt (aus dem Gas, das die Fahrt begonnen hat)
    static float  vlimSpd   = 0.0f; // gefilterte Geschwindigkeit fuer den Regler
    static float  vlimAcc   = 0.0f; // gefilterte Beschleunigung [km/h pro s]

    if (dtSec > 0.0f) {
      float prevSpd = vlimSpd;
      vlimSpd += (state.speedKmh - vlimSpd) * (dtSec / (VLIM_TAU_S + dtSec));
      vlimAcc += ((vlimSpd - prevSpd) / dtSec - vlimAcc) * (dtSec / (0.1f + dtSec));
    }

    // Fahrtrichtung merken: das Kart kann die Richtung nicht wechseln, ohne fast stillzustehen.
    if (state.speedKmh < 1.0f) motionDir = 0;
    else if (motionDir == 0 && abs(state.outSpeed) > 100) motionDir = (state.outSpeed > 0) ? 1 : -1;

    bool globalOn = (ext.vlimOff == 0);
    if (ext.chVlimP1 >= 1 && ext.chVlimP1 <= 16 && state.rcConnected) {
      globalOn = globalOn && chHigh(ext.chVlimP1 - 1);
    }
    if (globalOn != state.vlimGlobalOn) {
      state.vlimGlobalOn = globalOn;
      klog(globalOn ? "Speed limit ON" : "Speed limit OFF (all profiles)");
    }

    bool active = globalOn && pe.vLimKmh > 0;
    state.vlimActive = active;
    if (active) {
      float target = (float)pe.vLimKmh;
      if (!vlimWas) vlimEff = max(target, state.speedKmh);       // gerade aktiv geworden: bei aktueller Geschwindigkeit starten
      if (vlimEff > target) vlimEff = max(target, vlimEff - VLIM_DROP_KMHS * dtSec);
      else                  vlimEff = target;                    // Limit erhoeht: sofort
      // Nur Gas IN Fahrtrichtung wird begrenzt. Ein Kommando gegen die Fahrtrichtung ist eine Bremsung
      // (z.B. Stick zurueck bei bidirektionalem Gas) und geht immer unveraendert durch.
      bool againstMotion = (motionDir > 0 && state.targetSpeed < 0) || (motionDir < 0 && state.targetSpeed > 0);
      if (state.targetSpeed != 0 && !againstMotion) {
        if (!stmFresh) {
          state.targetSpeed = 0;                                  // keine Geschwindigkeit vom Board -> kein Gas
        } else {
          // Vorhersage: beim Beschleunigen greift der Regler frueher (weniger Ueberschwingen)
          float pred = vlimSpd + VLIM_LEAD_S * max(0.0f, vlimAcc);
          float err  = vlimEff - pred;                            // [km/h] > 0: unter dem Limit
          if (err > VLIM_FREE_KMH) vlimCapI += VLIM_UP_RATE * dtSec;   // weit darunter: langsam wieder oeffnen
          else                     vlimCapI += VLIM_KI * err * dtSec;
          vlimCapI = constrain(vlimCapI, (float)VLIM_COAST_CMD, VLIM_CAP_MAX);   // Integrator bremst nie
          float cap = constrain(vlimCapI + VLIM_KP * err, (float)VLIM_COAST_CMD, (float)MAX_DRIVE_VAL);
          // Bremsen nur bei echter (gemessener) Ueberschreitung, sanft ansteigend (z.B. bergab)
          float over = vlimSpd - vlimEff;
          if (over > VLIM_BRAKE_KMH) cap = max(0.0f, (float)VLIM_COAST_CMD - VLIM_KB * (over - VLIM_BRAKE_KMH));
          int16_t capI16 = (int16_t)cap;
          if (state.targetSpeed >  capI16) state.targetSpeed =  capI16;
          if (state.targetSpeed < -capI16) state.targetSpeed = -capI16;
        }
      } else {
        vlimCapI = VLIM_CAP_MAX;                                  // kein Gas: bereit fuer den naechsten Start
      }
    } else {
      vlimCapI = VLIM_CAP_MAX;
    }
    vlimWas = active;
  }

  if (state.targetSpeed != 0 || state.targetSteer != 0 || state.outSpeed != 0) {
    state.lastActivityMs = now;
  }

  int16_t stepUp   = prof.rampStep;
  int16_t stepDown = pe.rampDown;

  if (!isArmed()) {
    // Entschaerft (Schalter, Link-Verlust, Timeout, Kill, Auto-Disarm): sofort 0.
    // Frueher lief hier die Brems-Rampe weiter -> im TRQ_MODE noch ~0.2 s Restdrehmoment.
    state.outSpeed = 0;
  } else if (state.outSpeed < state.targetSpeed) {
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
      klog("ARMED (%s, P%u)", cfg.ctrlSource == SRC_RC ? "RC" : "WEB", cfg.activeProfile + 1);
    } else {
      klog("LOCKED");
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
    if (err == ERR_NONE) klog("Error cleared");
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
  if (wrote) klog("Configuration saved");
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
    e.vLimKmh     = constrain(e.vLimKmh, (uint8_t)0, (uint8_t)60);
  }
  ext.chKill  = sanitizeCh(ext.chKill,  true, 255);
  ext.chLimit = sanitizeCh(ext.chLimit, true, 255);
  ext.vlimOff  = ext.vlimOff ? 1 : 0;
  if (ext.chVlimP1 > 16) ext.chVlimP1 = 0;
  ext.chAux1  = sanitizeCh(ext.chAux1,  true, 255);
  ext.chAux2  = sanitizeCh(ext.chAux2,  true, 255);
  ext.limitMinPct   = constrain(ext.limitMinPct, (uint8_t)5, (uint8_t)100);
  ext.batLimpPct    = constrain(ext.batLimpPct, (uint8_t)20, (uint8_t)100);
  ext.idleDisarmMin = constrain(ext.idleDisarmMin, (uint8_t)0, (uint8_t)60);
  ext.batWarnCv     = constrain(ext.batWarnCv, (uint16_t)2500, (uint16_t)4300);
  ext.batCutCv      = constrain(ext.batCutCv,  (uint16_t)2500, (uint16_t)4300);
  ext.steerTrimUs   = constrain(ext.steerTrimUs, (int16_t)-150, (int16_t)150);
  if (!(ext.totalKm >= 0.0f && ext.totalKm < 1000000.0f)) ext.totalKm = 0.0f;
  // alte /ext.bin hat hier 0 (frueher Fuellbytes) -> Standardwerte
  if (ext.wifiTxDbm == 0) ext.wifiTxDbm = 15;
  ext.wifiTxDbm = constrain(ext.wifiTxDbm, (uint8_t)5, (uint8_t)20);
  if (ext.apChannel < 1 || ext.apChannel > 13) ext.apChannel = 6;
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
  klog("Control source: %s", s == SRC_RC ? "RC" : "WEB");
}

static void applyProtocol(int pm) {
  if (pm < 0 || pm > 1 || pm == cfg.protoMode) return;
  if (isArmed()) { klog("Protocol change rejected: ARMED"); return; }
  cfg.protoMode         = (uint8_t)pm;
  state.detectedCrcMode = (pm == PROTO_ROBO) ? 5 : 1;
  resetUartStats();
  markConfigDirty();
  klog("Protocol: %s", pm == PROTO_ROBO ? "RoboDurden" : "EFeru");
}

static void applyBaud(uint32_t b) {
  b = constrain(b, 9600UL, 250000UL);
  if (b == cfg.stmBaud) return;
  if (isArmed()) { klog("Baud change rejected: ARMED"); return; }
  cfg.stmBaud = b;
  initStmSerial(cfg.stmBaud);
  resetUartStats();
  markConfigDirty();
  klog("Board baud rate: %lu", (unsigned long)b);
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
  {"vlimoff",  &ext.vlimOff,          PT_U8,       0,   1},
  {"vlimch",   &ext.chVlimP1,         PT_U8,       0,   16},
  {"aux1auto", &ext.aux1AutoArm,      PT_U8,       0,   1},
  {"aux1inv",  &ext.aux1Inv,          PT_U8,       0,   1},
  {"aux2inv",  &ext.aux2Inv,          PT_U8,       0,   1},
  {"txpow",    &ext.wifiTxDbm,        PT_U8,       5,   20},
  {"apch",     &ext.apChannel,        PT_U8,       1,   13}
};

static void paramAccess(void *ptr, uint8_t t, long mn, long mx, const char *key, const char *val) {
  float sc = (t == PT_FLOAT100 || t == PT_CV) ? 100.0f : 1.0f;
  if (val && *val) {
    long v = (sc > 1.0f) ? lroundf((float)atof(val) * 100.0f) : atol(val);
    if (v < mn || v > mx) {
      if (sc > 1.0f) tprintf("Error: %s only %.2f..%.2f", key, mn / sc, mx / sc);
      else           tprintf("Error: %s only %ld..%ld", key, mn, mx);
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

// Keys: p1.spd p1.str p1.spd0 p1.str0 p1.expo p1.sexpo p1.ramp p1.rampd p1.rev p1.vlim (p1..p3)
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
  else if (!strcmp(f, "vlim"))  { ptr = &e.vLimKmh;     t = PT_U8;  mn = 0;  mx = 60; }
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
  tprintf("Commands:");
  tprintf("  status | ch | wifi | uart | dump | clear");
  tprintf("  profile <1-3> | src rc|web | disarm | trip reset");
  tprintf("  aux1 on|off | aux2 on|off");
  tprintf("  get [key] | set <key> <value> | save");
  tprintf("  factory confirm | reboot");
  tprintf("  crashlog [clear]");
  tprintf("Keys: wheel vcal dead steerred trim tx crc baud proto");
  tprintf("  limitmin batwarn batcut batlimp idle aux1auto aux1inv aux2inv");
  tprintf("  vlimoff (1 = all speed limits off)  vlimch (RC switch CH 1-16, 0 = none)");
  tprintf("  txpow (Wi-Fi dBm 5-20, live)  apch (1-13, reboot)");
  tprintf("  ssid pass apssid appass (reboot needed)");
  tprintf("  p1..p3 .spd .str .spd0 .str0 .expo .sexpo .ramp .rampd .rev .vlim(km/h, 0=off)");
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
  tprintf("speed limit: %s, RC switch %s, now %s",
          ext.vlimOff ? "OFF (web)" : "on (web)",
          (ext.chVlimP1 >= 1 && ext.chVlimP1 <= 16) ? chStr(ext.chVlimP1 - 1, a) : "--",
          state.vlimActive ? "ACTIVE" : "inactive");
  tprintf("limitmin=%u%% batwarn=%.2fV batcut=%.2fV batlimp=%u%% idle=%umin",
          ext.limitMinPct, ext.batWarnCv / 100.0f, ext.batCutCv / 100.0f,
          ext.batLimpPct, ext.idleDisarmMin);
  for (uint8_t i = 0; i < 3; i++) {
    ProfileConfig &p = cfg.profiles[i];
    ProfileExt    &x = ext.prof[i];
    tprintf("p%u: spd=%d..%d str=%d..%d expo=%u/%u ramp=%u/%u rev=%u%% vlim=%ukm/h",
            i + 1, x.startSpeed, p.maxSpeed, x.startSteer, p.maxSteer,
            p.thrExpo, p.steerExpo, p.rampStep, x.rampDown, x.revLimitPct, x.vLimKmh);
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
  if (!strcmp(key, "ssid"))  { strlcpy(cfg.staSsid, val, sizeof(cfg.staSsid)); markConfigDirty(); tprintf("ssid set - reboot needed"); return; }
  if (!strcmp(key, "pass"))  { strlcpy(cfg.staPass, val, sizeof(cfg.staPass)); markConfigDirty(); tprintf("pass set - reboot needed"); return; }
  if (!strcmp(key, "apssid")) {
    if (strlen(val) < 1) { tprintf("Error: empty"); return; }
    strlcpy(cfg.apSsid, val, sizeof(cfg.apSsid)); markConfigDirty(); tprintf("apssid set - reboot needed"); return;
  }
  if (!strcmp(key, "appass")) {
    if (strlen(val) < 8) { tprintf("Error: min. 8 characters"); return; }
    strlcpy(cfg.apPass, val, sizeof(cfg.apPass)); markConfigDirty(); tprintf("appass set - reboot needed"); return;
  }
  if (!strcmp(key, "crc") && isArmed()) { tprintf("Error: ARMED - disarm first"); return; }
  if (handleProfileKey(key, val)) return;
  if (handleParam(key, val)) {
    if (!strcmp(key, "txpow")) WiFi.setOutputPower((float)ext.wifiTxDbm);
    return;
  }
  tprintf("Unknown key: %s (help)", key);
}

// ---- persistent crash / reset log (/crash.log, survives reboots) ----
static const char *resetReasonName(uint32_t r) {
  switch (r) {
    case 0: return "POWER-ON/BROWNOUT";
    case 1: return "HW-WDT";
    case 2: return "EXCEPTION";
    case 3: return "SOFT-WDT";
    case 4: return "SOFT-RESTART";
    case 5: return "DEEP-SLEEP";
    case 6: return "EXT-RESET";
    default: return "?";
  }
}

// ---- Crash stack capture ----
// On an exception / soft watchdog / abort the core calls custom_crash_callback() before the
// reboot. We copy the code addresses found on the stack into RTC memory (survives a reset,
// not a power-off); at the next boot they go into /crash.log as an "  st ..." line.
// Decode on the PC with xtensa-lx106-elf-addr2line -pfiaC -e <sketch>.ino.elf <addresses>.
// A hardware watchdog (HW-WDT) or brownout reboots without this callback -> no stack there.
#define CRASH_RTC_OFS   32                // RTC user memory in words; the first 128 bytes belong to OTA (eboot)
#define CRASH_RTC_MAGIC 0x4B435253UL
#define CRASH_ADDRS     8
struct CrashRtc {
  uint32_t magic, reason, epc1, n;
  uint32_t addr[CRASH_ADDRS];
};

static inline bool isCodeAddr(uint32_t v) {
  return (v >= 0x40200000UL && v < 0x40300000UL)     // flash code (irom0)
      || (v >= 0x40100000UL && v < 0x40108000UL);    // IRAM
}

void custom_crash_callback(struct rst_info *ri, uint32_t stack, uint32_t stack_end) {
  CrashRtc c;
  c.magic  = CRASH_RTC_MAGIC;
  c.reason = ri ? ri->reason : 0;
  c.epc1   = ri ? ri->epc1 : 0;
  c.n      = 0;
  for (uint32_t p = stack; p + 4 <= stack_end && c.n < CRASH_ADDRS; p += 4) {
    uint32_t v = *(const uint32_t *)p;
    if (isCodeAddr(v) && v != c.epc1) c.addr[c.n++] = v;
  }
  ESP.rtcUserMemoryWrite(CRASH_RTC_OFS, (uint32_t *)&c, sizeof(c));
}

static void appendCrashLog(const rst_info *ri) {
  // Saved stack from the crash callback (only valid right after that crash)
  CrashRtc c;
  bool haveStack = ESP.rtcUserMemoryRead(CRASH_RTC_OFS, (uint32_t *)&c, sizeof(c))
                   && c.magic == CRASH_RTC_MAGIC && c.n <= CRASH_ADDRS;
  if (haveStack) {                                      // consume it, never log it twice
    uint32_t zero = 0;
    ESP.rtcUserMemoryWrite(CRASH_RTC_OFS, &zero, sizeof(zero));
  }
  if (!ri) return;
  if (ri->reason == 4 || ri->reason == 6) return;       // our own reboots / reset button: not interesting
  // cleared at every boot -> a valid record can only come from the reset that just happened
  haveStack = haveStack && c.n > 0;

  char line[100];
  snprintf(line, sizeof(line), "%s exc=%u epc1=0x%08X vaddr=0x%08X\n", resetReasonName(ri->reason),
           (unsigned)ri->exccause, (unsigned)ri->epc1, (unsigned)ri->excvaddr);
  File f = LittleFS.open("/crash.log", "a");
  if (!f) return;
  if (f.size() > 1400) {                                // keep the file small
    f.close();
    LittleFS.remove("/crash.log");
    f = LittleFS.open("/crash.log", "a");
    if (!f) return;
  }
  f.print(line);
  if (haveStack) {
    int k = snprintf(line, sizeof(line), "  st");
    for (uint32_t i = 0; i < c.n && k < (int)sizeof(line) - 11; i++) {
      k += snprintf(line + k, sizeof(line) - k, " %08X", (unsigned)c.addr[i]);
    }
    snprintf(line + k, sizeof(line) - k, "\n");
    f.print(line);
  }
  f.close();
}

static void termCrashLog(bool clearIt) {
  if (clearIt) { LittleFS.remove("/crash.log"); tprintf("crash log cleared"); return; }
  File f = LittleFS.open("/crash.log", "r");
  if (!f) { tprintf("no crash log (no resets recorded)"); return; }
  char b[100];
  uint8_t n = 0;
  while (f.available() && n < 30) {
    size_t k = f.readBytesUntil('\n', b, sizeof(b) - 1);
    b[k] = '\0';
    if (k) { tprintf("%s", b); n++; }
  }
  f.close();
  if (!n) tprintf("crash log is empty");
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
    tprintf("ARM:%s  SRC:%s  P%u  ERR:E0%u (%s)", isArmed() ? "YES" : "no",
            cfg.ctrlSource == SRC_RC ? "RC" : "WEB", cfg.activeProfile + 1, state.activeErr, ERR_SHORT[state.activeErr]);
    tprintf("Battery %.2fV  Current %.2fA  %.0fW  Speed %.1f km/h", state.voltageV, state.ampTotal, state.powerW, state.speedKmh);
    tprintf("Trip %.2f km  Total %.1f km  Limit %u%%  Limp %s", state.tripKm,
            ext.totalKm + state.odoPendingKm, state.limitPct, state.limpActive ? "ON" : "off");
    tprintf("RC: %s LQ %u%% RSSI -%u  Board: %lu OK / %lu CRC",
            state.rcConnected ? "OK" : "LOST", linkStats.lq, linkStats.rssi1,
            (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs);
    tprintf("Heap %u (max block %u)  Uptime %lus", ESP.getFreeHeap(), ESP.getMaxFreeBlockSize(),
            (unsigned long)(millis() / 1000UL));
    tprintf("Reset: %s  Loop stalls: %lu (max %lu ms)", ESP.getResetReason().c_str(),
            (unsigned long)stallCount, (unsigned long)maxStallMs);
    tprintf("WS dropped frames: %lu (interval %lu ms)  Min heap %u  Min stack %u",
            (unsigned long)wsDrops, (unsigned long)fastIntervalMs,
            (unsigned)minHeap, (unsigned)ESP.getFreeContStack());
    tprintf("Wi-Fi: %u dBm, channel %u, %u client(s)", ext.wifiTxDbm, WiFi.channel(), WiFi.softAPgetStationNum());
    {
      const rst_info *ri = ESP.getResetInfoPtr();
      if (ri && ri->reason >= 1 && ri->reason <= 3) {
        tprintf("Crash info: exccause=%u epc1=0x%08X vaddr=0x%08X", (unsigned)ri->exccause,
                (unsigned)ri->epc1, (unsigned)ri->excvaddr);
      }
    }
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
      tprintf("STA: not connected (%s)", strlen(cfg.staSsid) ? cfg.staSsid : "no SSID");
    }
  } else if (!strcmp(cmd, "uart")) {
    tprintf("Proto %u  Baud %lu  CRC %u (detected %u)", cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, state.detectedCrcMode);
    tprintf("Frames %lu  CRC errors %lu  Short %lu  Header %lu  %lu B/s",
            (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs, (unsigned long)state.stmShortFrames,
            (unsigned long)state.stmHeaderHits, (unsigned long)state.stmBytesPerSec);
    tprintf("CRSF: Chan %lu  Stats %lu  CRC errors %lu", (unsigned long)linkStats.chanFrames,
            (unsigned long)linkStats.statsFrames, (unsigned long)linkStats.crcErrors);
  } else if (!strcmp(cmd, "dump")) {
    termDump();
  } else if (!strcmp(cmd, "get")) {
    if (!*a1) termDump();
    else if (!termGet(a1)) tprintf("Unknown key: %s", a1);
  } else if (!strcmp(cmd, "set")) {
    if (!*a1 || !*a2) tprintf("Usage: set <key> <value>");
    else termSet(a1, a2);
  } else if (!strcmp(cmd, "profile")) {
    int pn = atoi(a1);
    if (pn < 1 || pn > 3) tprintf("Usage: profile <1-3>");
    else { cfg.activeProfile = (uint8_t)(pn - 1); markConfigDirty(); tprintf("Profile P%d active", pn); }
  } else if (!strcmp(cmd, "src")) {
    if (!strcmp(a1, "rc"))       { setControlSource(SRC_RC);  tprintf("Source: RC"); }
    else if (!strcmp(a1, "web")) { setControlSource(SRC_WEB); tprintf("Source: WEB"); }
    else tprintf("Usage: src rc|web");
  } else if (!strcmp(cmd, "disarm")) {
    state.rcArmed = false; state.armSwitchWasLow = false;
    state.webArmed = false; state.webLock = true;
    tprintf("DISARMED (ARM switch must be seen LOW again first)");
  } else if (!strcmp(cmd, "trip")) {
    state.tripKm = 0.0f; state.peakSpeedKmh = 0.0f; state.minVoltageV = 99.9f; state.peakAmp = 0.0f;
    tprintf("Trip, peak values and min voltage reset");
  } else if (!strcmp(cmd, "aux1") || !strcmp(cmd, "aux2")) {
    bool on = !strcmp(a1, "on");
    if (!on && strcmp(a1, "off")) { tprintf("Usage: %s on|off", cmd); }
    else {
      if (cmd[3] == '1') state.webAux1 = on; else state.webAux2Latch = on;
      tprintf("%s %s", cmd, on ? "on" : "off");
    }
  } else if (!strcmp(cmd, "save")) {
    if (isArmed()) tprintf("Error: ARMED - save only after disarm");
    else { writeConfig(); cfgDirty = false; tprintf("saved"); }
  } else if (!strcmp(cmd, "factory")) {
    if (strcmp(a1, "confirm")) tprintf("WARNING: erases all settings. Confirm with: factory confirm");
    else if (isArmed()) tprintf("Error: ARMED");
    else { LittleFS.remove("/cfg.bin"); LittleFS.remove("/ext.bin"); tprintf("Factory reset - rebooting..."); flushOutput(true); delay(200); ESP.restart(); }
  } else if (!strcmp(cmd, "reboot")) {
    if (isArmed()) tprintf("Error: ARMED");
    else { tprintf("Rebooting..."); flushOutput(true); doReboot(); }
  } else if (!strcmp(cmd, "crashlog")) {
    termCrashLog(!strcmp(a1, "clear"));
  } else if (!strcmp(cmd, "clear")) {
    // wird im Browser lokal ausgefuehrt
  } else {
    tprintf("Unknown command: %s  (help)", cmd);
  }
  termClient = -1;
}

// ============================================================================
// WEB INTERFACE (60 FPS GPU INTERPOLATION)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#0d0f12">
<title>KART // TELEMETRY &amp; CONTROL</title>
<style>
  :root {
    --bg: #0d0f12;
    --surface: #15181e;
    --surface2: #1b2028;
    --border: #2a303c;
    --text: #e6e9ef;
    --muted: #8a93a3;
    --accent: #f59e0b;
    --ok: #22c55e;
    --err: #ef4444;
    --info: #38bdf8;
    --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    --sans: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; }
  html { background: var(--bg); }
  body {
    background: var(--bg); color: var(--text);
    font-family: var(--sans); font-size: 13px; line-height: 1.4;
    -webkit-user-select: none; user-select: none; min-height: 100vh;
  }
  input, select { -webkit-user-select: text; user-select: text; }
  .mono { font-family: var(--mono); font-variant-numeric: tabular-nums; }

  header {
    position: sticky; top: 0; z-index: 50;
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
    padding: 9px 12px; background: var(--surface); border-bottom: 1px solid var(--border);
  }
  .brand { font-weight: 700; letter-spacing: 0.1em; font-size: 12px; color: var(--muted); }
  .brand span { color: var(--accent); }
  .badges { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
  .badge {
    font-family: var(--mono); font-size: 11px; padding: 2px 8px; border-radius: 3px;
    border: 1px solid var(--border); background: var(--surface2); color: var(--muted);
  }
  .badge.ok   { border-color: var(--ok); color: var(--ok); }
  .badge.warn { border-color: var(--accent); color: var(--accent); }
  .badge.err  { border-color: var(--err); color: var(--err); background: rgba(239,68,68,0.12); }

  nav { display: grid; grid-template-columns: repeat(5, 1fr); background: var(--surface); border-bottom: 1px solid var(--border); }
  nav button {
    background: transparent; border: none; border-bottom: 2px solid transparent;
    color: var(--muted); padding: 11px 2px; font-size: 10.5px; font-weight: 700;
    letter-spacing: 0.06em; cursor: pointer;
  }
  nav button.active { color: var(--text); background: var(--surface2); border-bottom-color: var(--accent); }

  main { max-width: 720px; margin: 0 auto; padding: 12px 10px 40px; display: flex; flex-direction: column; gap: 12px; }
  .page { display: none; flex-direction: column; gap: 12px; }
  .page.active { display: flex; }

  .card { background: var(--surface); border: 1px solid var(--border); border-radius: 4px; padding: 12px 14px; }
  .card-head {
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
    border-bottom: 1px solid var(--border); padding-bottom: 7px; margin-bottom: 10px;
    font-size: 11px; font-weight: 700; letter-spacing: 0.07em; color: var(--muted); text-transform: uppercase;
  }

  #errWindow { display: none; border-color: var(--err); background: rgba(239,68,68,0.07); }
  #errWindow .card-head { color: var(--err); border-bottom-color: rgba(239,68,68,0.3); }
  .err-grid { display: grid; grid-template-columns: 1fr; gap: 4px; }
  .err-row { display: flex; justify-content: space-between; padding: 4px 8px; border-radius: 3px; font-family: var(--mono); font-size: 11px; background: var(--bg); color: var(--muted); }
  .err-row.triggered { background: rgba(239,68,68,0.25); color: #fff; font-weight: 700; box-shadow: inset 3px 0 0 var(--err); }

  .seg-group { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px; }
  .seg-btn, .btn {
    background: var(--surface2); border: 1px solid var(--border); color: var(--text);
    border-radius: 3px; cursor: pointer; font-weight: 700; letter-spacing: 0.05em;
  }
  .seg-btn { padding: 12px 8px; font-size: 12px; color: var(--muted); }
  .btn { padding: 8px 12px; font-size: 11px; }
  .btn:active, .seg-btn:active { background: var(--border); }
  .seg-btn.active { color: #111; background: var(--accent); border-color: var(--accent); }
  .btn.primary { color: #111; background: var(--accent); border-color: var(--accent); }
  .btn.danger  { color: var(--err); border-color: var(--err); }
  .btn.armed   { color: #04140d; background: var(--ok); border-color: var(--ok); }
  .btn.lit     { color: #04141d; background: var(--info); border-color: var(--info); }

  .chips { display: flex; flex-wrap: wrap; gap: 6px; }
  .chipx { font-family: var(--mono); font-size: 11px; padding: 4px 9px; border-radius: 3px; border: 1px solid var(--err); color: var(--err); background: rgba(239,68,68,0.08); }
  .chipx.ok { border-color: var(--ok); color: var(--ok); background: rgba(34,197,94,0.08); }

  .kpi-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
  @media (max-width: 480px) { .kpi-grid { grid-template-columns: repeat(2, 1fr); } }
  .kpi { background: var(--surface); border: 1px solid var(--border); border-radius: 4px; padding: 9px 10px; }
  .kpi-label { font-size: 10px; color: var(--muted); letter-spacing: 0.06em; }
  .kpi-val { font-family: var(--mono); font-size: 21px; font-weight: 700; margin-top: 2px; }
  .kpi-sub { font-family: var(--mono); font-size: 10px; color: var(--muted); }

  .bar-wrap { margin-top: 7px; }
  .bar-meta { display: flex; justify-content: space-between; font-family: var(--mono); font-size: 11px; margin-bottom: 3px; }
  .bar-track { height: 12px; border-radius: 2px; background: var(--bg); border: 1px solid var(--border); position: relative; overflow: hidden; }
  .bar-center { position: absolute; left: 50%; top: 0; bottom: 0; width: 1px; background: var(--muted); z-index: 2; }
  .bar-fill { position: absolute; left: 50%; top: 0; bottom: 0; width: 50%; background: var(--info); transform-origin: left center; transform: scaleX(0); will-change: transform; }

  .pad-area { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 8px; }
  .touch-box {
    height: 165px; position: relative; touch-action: none; border-radius: 4px;
    background: var(--bg); border: 1px solid var(--border);
    display: flex; align-items: center; justify-content: center; color: var(--muted); font: 11px var(--mono);
  }
  .touch-box.disabled { opacity: 0.35; pointer-events: none; }
  .knob {
    width: 30px; height: 30px; border-radius: 50%; border: 2px solid var(--accent); background: rgba(245,158,11,0.25);
    position: absolute; left: 50%; top: 50%; margin: -15px 0 0 -15px;
    transform: translate(0, 0); pointer-events: none; will-change: transform;
  }
  .aux-row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 10px; }
  .aux-row .btn { padding: 13px 8px; font-size: 12px; }

  .row { display: flex; justify-content: space-between; align-items: center; padding: 7px 0; border-bottom: 1px solid var(--border); gap: 10px; }
  .row:last-child { border-bottom: none; }
  .hint { font-size: 10.5px; color: var(--muted); padding: 2px 0 6px; }
  .hex-dump { background: var(--bg); border: 1px solid var(--border); border-radius: 3px; padding: 6px 8px; font: 11px var(--mono); color: var(--info); word-break: break-all; margin-top: 4px; }
  select, input[type="number"], input[type="text"], input[type="password"] {
    background: var(--bg); border: 1px solid var(--border); border-radius: 3px;
    color: var(--text); padding: 5px 8px; font: 12px var(--mono);
  }
  select option { background: var(--surface); color: var(--text); }
  input[type="checkbox"] { accent-color: var(--accent); width: 16px; height: 16px; }

  .ch-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px; }
  .ch-item { background: var(--bg); border: 1px solid var(--border); border-radius: 3px; padding: 5px 7px; }
  .ch-top { display: flex; justify-content: space-between; font: 11px var(--mono); margin-bottom: 3px; }
  .ch-bar { height: 5px; border-radius: 2px; background: var(--border); overflow: hidden; }
  .ch-bar div { height: 100%; width: 100%; background: var(--ok); transform-origin: left center; transform: scaleX(0.5); }

  canvas.plot { width: 100%; height: 96px; display: block; border-radius: 3px; background: var(--bg); border: 1px solid var(--border); }
  canvas.plot.tall { height: 130px; }
  .graph-label { display: flex; justify-content: space-between; font: 700 10px var(--mono); letter-spacing: 0.06em; color: var(--muted); margin: 10px 0 4px; }
  .legend { display: flex; gap: 12px; font: 10px var(--mono); color: var(--muted); margin-top: 6px; }
  .legend i { display: inline-block; width: 10px; height: 3px; margin-right: 4px; vertical-align: middle; }

  .term {
    height: 52vh; min-height: 260px; overflow-y: auto; border-radius: 3px; padding: 8px 10px;
    background: var(--bg); border: 1px solid var(--border);
    font: 11.5px/1.5 var(--mono); -webkit-user-select: text; user-select: text;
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
</style>
</head>
<body>

<header>
  <div class="brand">KART<span>OS</span> // v4.4</div>
  <div class="badges">
    <span id="bWs" class="badge">WS: --</span>
    <span id="bRc" class="badge">ELRS: --</span>
    <span id="bStm" class="badge">BOARD: --</span>
    <span id="bArm" class="badge">LOCKED</span>
  </div>
</header>

<nav>
  <button class="active" onclick="showTab('drive', 0, this)">DRIVE</button>
  <button onclick="showTab('rcmap', 1, this)">CHANNELS</button>
  <button onclick="showTab('tuning', 2, this)">TUNING</button>
  <button onclick="showTab('debug', 3, this)">DEBUG</button>
  <button onclick="showTab('term', 4, this)">TERMINAL</button>
</nav>

<main>
  <section id="errWindow" class="card">
    <div class="card-head">
      <span>DIAGNOSTICS / ERROR CODES (E00–E08)</span>
      <span id="errWinTag" class="mono">STANDBY</span>
    </div>
    <div class="err-grid" id="errList"></div>
  </section>

  <!-- ===================== DRIVE ===================== -->
  <div id="page-drive" class="page active">
    <div class="card">
      <div class="card-head">
        <span>CONTROL SOURCE</span>
        <span id="activeSrcLabel" class="mono" style="color:var(--accent)">MODE: RC</span>
      </div>
      <div class="seg-group">
        <button id="src0" class="seg-btn" onclick="setSource(0)">REMOTE (ER6)</button>
        <button id="src1" class="seg-btn" onclick="setSource(1)">PHONE (WEB UI)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>PRE-FLIGHT</span><span class="mono" id="preTxt">--</span></div>
      <div class="chips">
        <span class="chipx" id="pc0">RADIO LINK</span>
        <span class="chipx" id="pc1">BOARD</span>
        <span class="chipx" id="pc2">BATTERY</span>
        <span class="chipx" id="pc3">ARM SWITCH OFF</span>
        <span class="chipx" id="pc4">THROTTLE AT ZERO</span>
        <span class="chipx" id="pc5">KILL RELEASED</span>
      </div>
    </div>

    <div class="kpi-grid">
      <div class="kpi">
        <div class="kpi-label">SPEED</div>
        <div class="kpi-val" id="kSpeed">0.0</div>
        <div class="kpi-sub">KM/H (PEAK <span id="kPeak">0.0</span>)</div>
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
      <div class="kpi">
        <div class="kpi-label">POWER</div>
        <div class="kpi-val"><span id="kPow">0</span><span style="font-size:12px"> W</span></div>
        <div class="kpi-sub">PEAK <span id="kPA">0.0</span> A</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">SPEED LIMIT</div>
        <div class="kpi-val" id="kLim">100%</div>
        <div class="kpi-sub" id="kLimSub">POT / OFF</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">TRIP</div>
        <div class="kpi-val" id="kTrip">0.00</div>
        <div class="kpi-sub">KM</div>
      </div>
      <div class="kpi">
        <div class="kpi-label">ODOMETER</div>
        <div class="kpi-val" id="kOdo">0.0</div>
        <div class="kpi-sub">KM TOTAL</div>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>MOTOR OUTPUT &amp; PROFILE</span>
        <div style="display:flex;gap:4px;">
          <button class="btn" id="prof0" onclick="setProfile(0)">P1 ECO</button>
          <button class="btn" id="prof1" onclick="setProfile(1)">P2 NORMAL</button>
          <button class="btn" id="prof2" onclick="setProfile(2)">P3 MAX</button>
        </div>
      </div>
      <div class="bar-wrap">
        <div class="bar-meta"><span>THROTTLE (OUTPUT)</span><span id="valSpeed">0</span></div>
        <div class="bar-track"><div class="bar-center"></div><div id="barSpeed" class="bar-fill"></div></div>
      </div>
      <div class="bar-wrap">
        <div class="bar-meta"><span>STEERING (OUTPUT)</span><span id="valSteer">0</span></div>
        <div class="bar-track"><div class="bar-center"></div><div id="barSteer" class="bar-fill"></div></div>
      </div>
      <div class="row" style="margin-top:8px;padding-bottom:0;">
        <span class="mono" style="font-size:11px;color:var(--muted);">WHEEL L / R: <span id="kRpm">0 / 0</span></span>
        <button class="btn" onclick="sendAction('reset_trip')">RESET TRIP</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>PHONE DIRECT CONTROL</span>
        <button id="btnWebArm" class="btn" onclick="toggleWebArm()">ENABLE: OFF</button>
      </div>
      <div id="webPadContainer" class="pad-area">
        <div id="padThr" class="touch-box">THROTTLE (Y)<div id="knobThr" class="knob"></div></div>
        <div id="padStr" class="touch-box">STEERING (X)<div id="knobStr" class="knob"></div></div>
      </div>
      <div class="aux-row">
        <button id="btnAux1" class="btn">LIGHT</button>
        <button id="btnAux2" class="btn">HORN (HOLD)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>LIVE HISTORY (60 S)</span><span class="mono" id="chartNow">--</span></div>
      <canvas id="chart" class="plot"></canvas>
      <div class="legend"><span><i style="background:#38bdf8"></i>SPEED</span><span><i style="background:#f59e0b"></i>POWER</span></div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>SPEED LIMIT</span>
        <span id="vlimTxt" class="mono" style="color:var(--accent)">--</span>
      </div>
      <div class="seg-group">
        <button id="vlOn" class="seg-btn" onclick="setVlim(1)">LIMIT ON</button>
        <button id="vlOff" class="seg-btn" onclick="setVlim(0)">LIMIT OFF</button>
      </div>
      <div class="hint">Switches the km/h limits of all profiles on or off (saved). The limit per profile is set under TUNING &rarr; EDIT PROFILE, an optional remote switch under CHANNELS &rarr; SAFETY.</div>
    </div>
  </div>

  <!-- ===================== RC-MAP ===================== -->
  <div id="page-rcmap" class="page">
    <div class="card">
      <div class="card-head">
        <span>LIVE CRSF CHANNELS (ER6 UART)</span>
        <span id="rcFrameCnt" class="mono">0 PKTS</span>
      </div>
      <div class="ch-grid" id="chGrid"></div>
    </div>

    <div class="card">
      <div class="card-head"><span>DRIVING FUNCTIONS</span></div>
      <div class="row"><span>Auto-switch to remote when connected</span><input type="checkbox" id="mAutoRc"></div>
      <div class="row"><span>Throttle</span><select id="mThr"></select></div>
      <div class="row"><span>Steering</span><select id="mSteer"></select></div>
      <div class="row"><span>Motor enable (ARM switch)</span><select id="mArm"></select></div>
      <div class="row"><span>Profile switch (3-position)</span><select id="mProf"></select></div>
      <div class="row"><span>Brake / hold</span><select id="mBrake"></select></div>
      <div class="row"><span>Reverse switch</span><select id="mRev"></select></div>
      <div class="row">
        <span>Throttle mode</span>
        <select id="mBidir">
          <option value="0">Forward only (1000–2000 µs)</option>
          <option value="1">Forward and reverse (1500 µs = center)</option>
        </select>
      </div>
      <div class="row">
        <span>Invert direction</span>
        <div style="display:flex;gap:12px;" class="mono">
          <label><input type="checkbox" id="invThr"> THROTTLE</label>
          <label><input type="checkbox" id="invSteer"> STEERING</label>
          <label><input type="checkbox" id="invArm"> ARM</label>
        </div>
      </div>
      <div class="row">
        <span>Deadzone (µs)</span>
        <input type="number" id="mDead" min="0" max="150" value="25" style="width:80px;">
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>SAFETY &amp; AUXILIARY</span></div>
      <div class="row"><span>Kill switch (locks instantly while active)</span><select id="mKill"></select></div>
      <div class="row"><span>Speed limit (pot)</span><select id="mLim"></select></div>
      <div class="row"><span>km/h speed limit on/off (switch, HIGH = on)</span><select id="mVlim"></select></div>
      <div class="row"><span>Aux 1: Light (switch)</span><select id="mAux1"></select></div>
      <div class="row"><span>Aux 2: Horn (button)</span><select id="mAux2"></select></div>
      <div class="row"><span>Light on automatically when armed</span><input type="checkbox" id="aux1Auto"></div>
      <div class="row"><span>Aux 1 inverted (active LOW)</span><input type="checkbox" id="aux1Inv"></div>
      <div class="row"><span>Aux 2 inverted (active LOW)</span><input type="checkbox" id="aux2Inv"></div>
      <div class="hint">Aux 1 = D1 (GPIO5), Aux 2 = D2 (GPIO4). Switch loads only via MOSFET, optocoupler or relay. GPIO4/5 are the I2C pins on many boards.</div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveRcMap()">SAVE MAPPING</button>
      </div>
    </div>
  </div>

  <!-- ===================== TUNING ===================== -->
  <div id="page-tuning" class="page">
    <div class="card">
      <div class="card-head"><span>EDIT PROFILE</span><span class="mono" id="ptActive">ACTIVE: --</span></div>
      <div class="seg-group" style="grid-template-columns:repeat(3,1fr);margin-bottom:8px;">
        <button id="pt0" class="seg-btn" onclick="selectProfEdit(0)">P1 ECO</button>
        <button id="pt1" class="seg-btn" onclick="selectProfEdit(1)">P2 NORMAL</button>
        <button id="pt2" class="seg-btn" onclick="selectProfEdit(2)">P3 MAX</button>
      </div>
      <div class="row"><span>Throttle: start value</span><input type="number" id="pSpd0" min="0" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Throttle: end value (maximum)</span><input type="number" id="pSpd" min="50" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering: start value</span><input type="number" id="pStr0" min="0" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering: end value</span><input type="number" id="pStr" min="50" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Throttle expo (%)</span><input type="number" id="pTe" min="0" max="80" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering expo (%)</span><input type="number" id="pSe" min="0" max="80" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Acceleration (step per cycle)</span><input type="number" id="pRu" min="2" max="2000" style="width:90px;"></div>
      <div class="row"><span>Deceleration (step per cycle)</span><input type="number" id="pRd" min="2" max="4000" style="width:90px;"></div>
      <div class="row"><span>Reverse max (% of end value)</span><input type="number" id="pRv" min="10" max="100" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Speed limit (km/h, 0 = off)</span><input type="number" id="pVl" min="0" max="60" style="width:90px;"></div>      <div class="hint">The start value is the minimum output as soon as the stick leaves the deadzone. It helps when the motor only spins up from a certain value. The curves show stick position &rarr; output; the white line is the live output (only when the edited profile is active). Values above 1000 are possible, but only useful if your board accepts them.</div>
      <div class="graph-label"><span>THROTTLE</span><span id="liveThr">--</span></div>
      <canvas id="curve" class="plot tall"></canvas>
      <div class="graph-label"><span>STEERING</span><span id="liveStr">--</span></div>
      <canvas id="curveStr" class="plot tall"></canvas>
      <div class="legend">
        <span><i style="background:#38bdf8"></i>STANDSTILL</span>
        <span><i style="background:#38bdf8;opacity:.4"></i>FULL THROTTLE (<span id="lgRed">-0</span>%)</span>
        <span><i style="background:#fff;opacity:.6"></i>LIVE</span>
      </div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveProf()">SAVE PROFILE</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>VEHICLE &amp; SENSORS</span></div>
      <div class="row"><span>Wheel diameter (mm) [267=10.5", 318=13"]</span><input type="number" id="tWheel" min="100" max="600" style="width:90px;"></div>
      <div class="row"><span>Voltage calibration (factor)</span><input type="number" id="tVcal" step="0.01" min="0.80" max="1.20" style="width:90px;"></div>
      <div class="row"><span>Reduce steering at full throttle (%)</span><input type="number" id="tStrRed" min="0" max="80" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering trim, remote (µs)</span><input type="number" id="tTrim" min="-150" max="150" style="width:90px;"></div>
    </div>

    <div class="card">
      <div class="card-head"><span>BATTERY PROTECTION &amp; COMFORT</span></div>
      <div class="row"><span>Limp mode below (V)</span><input type="number" id="tBatWarn" step="0.1" min="25" max="43" style="width:90px;"></div>
      <div class="row"><span>Limp mode power (%)</span><input type="number" id="tBatLimp" min="20" max="100" style="width:90px;"></div>
      <div class="row"><span>Error E06 below (V)</span><input type="number" id="tBatCut" step="0.1" min="25" max="43" style="width:90px;"></div>
      <div class="row"><span>Speed limit minimum at pot (%)</span><input type="number" id="tLimMin" min="5" max="100" style="width:90px;"></div>
      <div class="row"><span>Auto-lock when idle (min, 0 = off)</span><input type="number" id="tIdle" min="0" max="60" style="width:90px;"></div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveTuning()">SAVE</button>
      </div>
    </div>
  </div>

  <!-- ===================== DEBUG ===================== -->
  <div id="page-debug" class="page">
    <div class="card">
      <div class="card-head"><span>STM32 / GD32 UART (D5=RX, D6=TX)</span></div>
      <div class="row">
        <span>Firmware protocol</span>
        <select id="uProto" onchange="onProtoChange()">
          <option value="0" selected>0: ROBODURDEN GEN2</option>
          <option value="1">1: EFERU FOC</option>
        </select>
      </div>
      <div class="row">
        <span>UART baud rate</span>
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
        <span>Checksum algorithm</span>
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
          <option value="15">15: EFERU ~XOR (inverted)</option>
          <option value="16">16: WORD SUM16</option>
        </select>
      </div>
      <div class="row">
        <span>Send interval to board (ms)</span>
        <input type="number" id="uTxMs" min="10" max="100" value="25" style="width:85px;" onchange="sendUartCfg()">
      </div>
      <div class="row"><span>Ignore checksums</span><input type="checkbox" id="dIgnCrc" onchange="sendUartCfg()"></div>
      <div class="row"><span>Pause sending to board</span><input type="checkbox" id="dPauseTx" onchange="sendUartCfg()"></div>
    </div>

    <div class="card">
      <div class="card-head">
        <span>FRAME ANALYZER (LIVE)</span>
        <button class="btn" onclick="sendAction('reset_uart_stats')">RESET COUNTERS</button>
      </div>
      <div class="row"><span>Active CRC type</span><span class="mono" id="dCrcName" style="color:var(--ok)">--</span></div>
      <div class="row"><span>Frames OK / CRC-Fail / Short</span><span class="mono" id="dStmStats">0 / 0 / 0</span></div>
      <div class="row"><span>Header Hits / Rate / dt</span><span class="mono" id="dStmRate">0 / 0 B/s / -- ms</span></div>
      <div class="row"><span>Last checksum (RX vs CALC)</span><span class="mono" id="dCrcCmp">-- vs --</span></div>
      <div class="row"><span>Raw decode (V / Amp|Temp / L,R)</span><span class="mono" id="dRawDec">--</span></div>
      <div style="margin-top:6px;">
        <div style="font-size:10px;color:var(--muted);" id="dFrameLabel">LAST FRAME:</div>
        <div class="hex-dump" id="dFullFrame">--</div>
      </div>
      <div style="margin-top:6px;">
        <div style="font-size:10px;color:var(--muted);">LAST 8 BYTES (TAIL):</div>
        <div class="hex-dump" id="dRawHex">--</div>
      </div>
    </div>

    <div class="card">
      <div class="card-head"><span>DIAGNOSTICS &amp; SYSTEM</span></div>
      <div class="row"><span>Always show error window</span><input type="checkbox" id="dShowErr" onchange="sendShowErr()"></div>
      <div class="row"><span>Pin loopback test (bridge D5–D6 required!)</span><button class="btn" onclick="sendAction('loopback')">TEST</button></div>
      <div class="row"><span>CRSF Chan / Stats / CRC errors</span><span class="mono" id="dCrsfStats">0 / 0 / 0</span></div>
      <div class="row"><span>Free heap / uptime</span><span class="mono" id="dSys">-- / --</span></div>
      <div class="row"><span>Update firmware via browser (.bin)</span><button class="btn" onclick="location.href='/update'">UPDATE</button></div>
      <div class="hint">Login: admin + AP password. In the Arduino IDE: Sketch &rarr; Export compiled binary.</div>
    </div>

    <div class="card">
      <div class="card-head"><span>WI-FI</span><span class="mono" id="wIp">STA: --</span></div>
      <div class="row"><span>Router name (empty = own network only)</span><input type="text" id="wSsid" maxlength="31"></div>
      <div class="row"><span>Router password</span><input type="password" id="wPass" maxlength="31"></div>
      <div class="row"><span>Own network: name</span><input type="text" id="aSsid" maxlength="23"></div>
      <div class="row"><span>Own network: password (min. 8 chars, empty = unchanged)</span><input type="password" id="aPass" maxlength="23"></div>
      <div class="row"><span>Own network: channel (1–13, reboot)</span><input type="number" id="aCh" min="1" max="13" style="width:80px;"></div>
      <div class="row"><span>Transmit power dBm (5–20, lower = fewer brownouts)</span><input type="number" id="aDbm" min="5" max="20" style="width:80px;"></div>
      <div style="margin-top:10px;display:flex;justify-content:space-between;gap:8px;">
        <button class="btn danger" onclick="sendAction('reboot')">REBOOT ESP</button>
        <div style="display:flex;gap:8px;">
          <button class="btn" onclick="saveAp()">SAVE OWN NETWORK</button>
          <button class="btn primary" onclick="saveWifi()">SAVE ROUTER</button>
        </div>
      </div>
      <div class="hint">Wi-Fi changes apply after a reboot.</div>
    </div>
  </div>

  <!-- ===================== TERMINAL ===================== -->
  <div id="page-term" class="page">
    <div class="card">
      <div class="card-head">
        <span>TERMINAL / EVENT LOG</span>
        <div class="tbtns">
          <button class="btn" onclick="termQuick('status')">STATUS</button>
          <button class="btn" onclick="termQuick('ch')">CH</button>
          <button class="btn" onclick="termQuick('dump')">DUMP</button>
          <button class="btn" onclick="termQuick('help')">HELP</button>
          <button class="btn" onclick="termClear()">CLEAR</button>
        </div>
      </div>
      <div id="termOut" class="term"></div>
      <div class="term-in">
        <span class="prompt">&gt;</span>
        <input type="text" id="termIn" maxlength="100" autocomplete="off" autocapitalize="off" autocorrect="off" spellcheck="false" placeholder="help = list commands">
        <button class="btn primary" onclick="termSend()">SEND</button>
      </div>
    </div>
  </div>
</main>

<script>
const ERR_DEFS = [
  "E00: ALL OK",
  "E01: BOARD NOT RESPONDING (>600 ms)",
  "E02: BOARD CHECKSUM ERROR",
  "E03: PHONE LINK LOST (>350 ms)",
  "E04: RADIO LINK LOST (FAILSAFE)",
  "E05: ARM INTERLOCK (ARM OFF / THROTTLE NOT ZERO / KILL)",
  "E06: BATTERY VOLTAGE TOO LOW",
  "E07: BOARD OVERTEMP (>65 °C)",
  "E08: PIN LOOPBACK TEST FAILED"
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

let lastSpd = 0, lastPow = 0;
let lastFastAt = 0;
let proto = -1, curTab = 'drive';
const chS = [], chW = [];
const CH_N = 240;

let profData = [[320,350,0,0,35,30,18,36,100],[680,550,0,0,25,25,32,64,100],[1000,750,0,0,15,20,55,110,100]];
let editIdx = 1, profInit = false, activeProfNow = 1;
let liveSpd = 0, liveStr = 0, stickThr = 0, stickStr = 0, liveArmed = 0;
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

  const optional = ['mProf','mBrake','mRev','mKill','mLim','mVlim','mAux1','mAux2'];
  ['mThr','mSteer','mArm'].concat(optional).forEach(id => {
    let h = optional.indexOf(id) >= 0 ? '<option value="255">DISABLED</option>' : '';
    for (let i = 0; i < 16; i++) h += `<option value="${i}">CH ${i+1}</option>`;
    $(id).innerHTML = h;
  });

  setupTouchPad('padThr', 'knobThr', true);
  setupTouchPad('padStr', 'knobStr', false);
  setupAuxButtons();

  $('termIn').addEventListener('keydown', e => {
    if (e.key === 'Enter') termSend();
    else if (e.key === 'ArrowUp' && cmdHist.length) { histPos = Math.max(0, histPos - 1); $('termIn').value = cmdHist[histPos] || ''; e.preventDefault(); }
    else if (e.key === 'ArrowDown' && cmdHist.length) { histPos = Math.min(cmdHist.length, histPos + 1); $('termIn').value = cmdHist[histPos] || ''; e.preventDefault(); }
  });

  connectWs();
  setInterval(sendWebDriveTick, 40);
  setInterval(sampleChart, 250);
  setInterval(() => {
    if (ws && ws.readyState === 1 && lastFastAt && Date.now() - lastFastAt > 1500) setBadge('bWs', 'WS: NO DATA', 'warn');
  }, 500);
  kick();

  // Safety: tab hidden or window loses focus (call, notification, app switch) -> disarm
  document.addEventListener('visibilitychange', () => { if (document.hidden && webArmed) disarmWeb(); });
  window.addEventListener('blur', () => { if (webArmed) disarmWeb(); });
  window.addEventListener('resize', () => { drawChart(); drawCurves(); });
}

// The animation loop only runs while something is still moving (saves CPU/battery;
// before it ran 60x per second all the time).
let rafOn = false;
function kick() { if (!rafOn) { rafOn = true; requestAnimationFrame(renderLoop60Fps); } }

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
  if (dispOutSpd === targetOutSpd && dispOutStr === targetOutStr && dispSpdKmh === targetSpdKmh) {
    rafOn = false;   // settled -> sleep until the next telemetry frame
    return;
  }
  requestAnimationFrame(renderLoop60Fps);
}

function showTab(name, idx, btn) {
  document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
  document.querySelectorAll('nav button').forEach(b => b.classList.remove('active'));
  $('page-' + name).classList.add('active');
  btn.classList.add('active');
  curTab = name;
  send(`TAB:${idx}`);
  if (name === 'tuning') drawCurves();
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
      case 'f':    updateFastTelemetry(d); break;
      case 's':    updateSlowTelemetry(d); break;
      case 'dbg':  updateDebugTelemetry(d); break;
      case 'cfg':  applyConfigToUi(d); break;
      case 'prof': applyProfiles(d); break;
      case 'log':  termAdd(d.t, 'tl'); break;
      case 'term': termAdd(d.t, /error|unknown/i.test(d.t) ? 'te' : 'to'); break;
    }
  };
}

function setBadge(id, txt, cls) {
  const e = el(id);
  if (e.textContent !== txt) e.textContent = txt;
  const c = 'badge ' + (cls || '');
  if (e.className !== c) e.className = c;
}

// Fast frame (~14/s): e=err s=src a=armed k=kill r=rcOk b=boardOk sp=km/h v=volt
// x=current (RoboDurden) or board temp (EFeru) w=watt o/t=output speed/steer p=profile
let lastPre = -1, lastErrShown = -1, lastSrc = -1, lastProf = -1;
function updateFastTelemetry(d) {
  lastFastAt = Date.now();
  setBadge('bWs', 'WS: OK', 'ok');
  setBadge('bRc', d.r ? `ELRS: ${d.lq}%` : 'ELRS: OFF', d.r ? 'ok' : 'warn');
  setBadge('bStm', d.b ? 'BOARD: OK' : 'BOARD: WAIT', d.b ? 'ok' : 'warn');
  setBadge('bArm', d.k ? 'KILL' : (d.a ? 'ARMED' : 'LOCKED'), d.k ? 'err' : (d.a ? 'err' : ''));

  if (d.s !== lastSrc) {
    lastSrc = d.s;
    el('src0').classList.toggle('active', d.s === 0);
    el('src1').classList.toggle('active', d.s === 1);
    setText('activeSrcLabel', 'MODE: ' + (d.s === 0 ? 'REMOTE' : 'PHONE'));
    el('webPadContainer').classList.toggle('disabled', d.s === 0);
  }
  if (d.s === 0 && webArmed) disarmWeb();

  // Web-ARM-UI mit dem ESP synchron halten (Kill / Auto-Disarm / Timeout)
  if (webArmed && d.s === 1 && !d.a) {
    const t = Date.now();
    if (!armMismatchSince) armMismatchSince = t;
    else if (t - armMismatchSince > 800) { armMismatchSince = 0; disarmWeb(); }
  } else {
    armMismatchSince = 0;
  }

  targetSpdKmh = d.sp;
  targetOutSpd = d.o;
  targetOutStr = d.t;
  lastSpd = d.sp; lastPow = d.w;

  setText('kVolt', d.v.toFixed(2));
  setText('kTemp', proto === 0 ? d.x.toFixed(2) : d.x.toFixed(1));
  setText('kLq', d.lq + '%');
  setText('kPow', Math.round(d.w));

  if (d.p !== lastProf && d.p >= 0 && d.p < 3) {
    lastProf = d.p;
    for (let i = 0; i < 3; i++) el('prof' + i).classList.toggle('primary', d.p === i);
    setText('ptActive', 'ACTIVE: P' + (d.p + 1));
  }
  activeProfNow = d.p;
  const pd = profData[d.p] || profData[1];
  const nsS = Math.max(1000, pd[0]), nsT = Math.max(1000, pd[1]);
  if (nsS !== barScaleSpd || nsT !== barScaleStr) { barScaleSpd = nsS; barScaleStr = nsT; lastRenderSpd = null; lastRenderStr = null; }

  el('btnAux1').classList.toggle('lit', !!d.a1);
  el('btnAux2').classList.toggle('lit', !!d.a2);

  if (d.pre !== lastPre) {
    lastPre = d.pre;
    let ok = 0;
    for (let i = 0; i < 6; i++) {
      const good = (d.pre >> i) & 1;
      ok += good;
      el('pc' + i).classList.toggle('ok', !!good);
    }
    setText('preTxt', ok + ' / 6');
  }

  const errWin = el('errWindow');
  const hasFault = d.e > 0;
  const show = (hasFault || manualErrPin) ? 'block' : 'none';
  if (errWin.style.display !== show) { errWin.style.display = show; lastErrShown = -1; }
  if (show === 'block' && d.e !== lastErrShown) {
    lastErrShown = d.e;
    setText('errWinTag', hasFault ? `ACTIVE: E0${d.e}` : 'MANUAL');
    for (let i = 0; i < ERR_DEFS.length; i++) {
      const active = (i === d.e && i !== 0);
      el('erow' + i).classList.toggle('triggered', active);
      setText('estat' + i, active ? 'FAULT' : (i === 0 && d.e === 0 ? 'ACTIVE' : 'OK'));
    }
  }

  // live marker in the tuning curves
  const si = d.si || 0, ss = d.ss || 0, la = d.a ? 1 : 0;
  const chg = d.o !== liveSpd || d.t !== liveStr || si !== stickThr || ss !== stickStr || la !== liveArmed;
  liveSpd = d.o; liveStr = d.t; stickThr = si; stickStr = ss; liveArmed = la;
  if (curTab === 'tuning' && chg) scheduleCurves();
  kick();
}

// Slow frame (~4/s): values that change rarely
function setVlim(on) { send('VLIM_ON:' + on); }

function updateSlowTelemetry(d) {
  if (d.vg !== undefined) {
    setText('vlimTxt', !d.vg ? 'OFF' : (d.vl ? `ACTIVE: ${d.vl} KM/H` : 'ON (NO LIMIT IN THIS PROFILE)'));
  }
  if (d.proto !== proto) { proto = d.proto; setText('kTempSub', proto === 0 ? 'TOTAL CURRENT (A)' : 'BOARD TEMP (°C)'); }
  setText('kPeak', d.peak.toFixed(1));
  setText('kPct', d.pct);
  setText('kMinV', d.minV < 90 ? d.minV.toFixed(1) : '--');
  setText('kRssi', d.rssi);
  setText('kRpm', `${d.rpmL} / ${d.rpmR}`);
  setText('kTrip', d.trip.toFixed(2));
  setText('kOdo', d.odo.toFixed(1));
  setText('kPA', d.pA.toFixed(1));
  setText('kLim', d.lim + '%');
  setText('kLimSub', d.limp ? 'BATTERY LIMP' : (d.lim < 100 ? 'POT ACTIVE' : 'FULL'));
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
  setText('dCrcName', d.crcName || 'SCANNING...');
  setText('dRawHex', d.rawHex || '--');
  setText('dFullFrame', d.fullHex || '--');
  setText('dFrameLabel', `LAST ${d.fLen}-BYTE FRAME:`);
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
  if (c.chVlim !== undefined) $('mVlim').value = c.chVlim;
  if (c.vlimOn !== undefined) { $('vlOn').classList.toggle('active', !!c.vlimOn); $('vlOff').classList.toggle('active', !c.vlimOn); }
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
  $('aCh').value   = c.apCh;
  $('aDbm').value  = c.txDbm;
  setText('wIp', c.staIp ? 'STA: ' + c.staIp : 'STA: --');
  if (curTab === 'tuning') drawCurves();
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
  $('pVl').value = (p.length > 9) ? p[9] : 0;
  for (let i = 0; i < 3; i++) $('pt' + i).classList.toggle('active', i === editIdx);
  drawCurves();
}

function readProf() {
  const n = id => parseInt($(id).value) || 0;
  return { spd: n('pSpd'), str: n('pStr'), spd0: n('pSpd0'), str0: n('pStr0'), te: n('pTe'), se: n('pSe'), ru: n('pRu'), rd: n('pRd'), rv: n('pRv'), vl: Math.max(0, Math.min(60, n('pVl'))) };
}

function saveProf() {
  const p = readProf();
  send(`SAVE_PROF:${editIdx},${p.spd},${p.str},${p.spd0},${p.str0},${p.te},${p.se},${p.ru},${p.rd},${p.rv},${p.vl}`);
}

/* ---------------- Canvas ---------------- */
function sizeCanvas(c) {
  const dpr = Math.min(2, window.devicePixelRatio || 1);   // 3x phones: 2x is sharp enough, half the pixels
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
  if (curTab === 'drive' && !document.hidden) drawChart();
}

function arrMax(a, floor) { let m = floor; for (let i = 0; i < a.length; i++) if (a[i] > m) m = a[i]; return m; }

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
  const mS = arrMax(chS, 10);
  const mW = arrMax(chW, 200);
  plotLine(g, chW, '#f59e0b', mW, w, h);
  plotLine(g, chS, '#38bdf8', mS, w, h);
  setText('chartNow', `${lastSpd.toFixed(1)} km/h  ${Math.round(lastPow)} W`);
}

const expoF = (x, e) => (1 - e) * x + e * x * x * x;

// Same formula as shapeOutput() on the ESP: START + (END - START) * expo(|x|)
function shapeVal(a, st, end, expoPct) {
  if (a < 0.001) return 0;
  const s = Math.min(st, end);
  return s + (end - s) * expoF(Math.min(1, a), Math.min(85, expoPct) / 100);
}

let curvesPending = false;
function scheduleCurves() {
  if (curvesPending) return;
  curvesPending = true;
  requestAnimationFrame(() => { curvesPending = false; drawCurves(); });
}

function curveFrame(g, w, h) {
  g.strokeStyle = 'rgba(255,255,255,0.12)'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.moveTo(w / 2, 0); g.lineTo(w / 2, h); g.stroke();
}

// fn(x) for stick x = -1..1 -> output value
function curvePath(g, w, h, maxY, fn, color, alpha) {
  const mid = h / 2;
  g.beginPath();
  for (let i = -100; i <= 100; i++) {
    const x = i / 100;
    const px = (x + 1) / 2 * w;
    const py = mid - (fn(x) / maxY) * (mid - 6);
    if (i === -100) g.moveTo(px, py); else g.lineTo(px, py);
  }
  g.globalAlpha = alpha; g.strokeStyle = color; g.lineWidth = 2; g.lineJoin = 'round'; g.stroke();
  g.globalAlpha = 1;
}

function liveLine(g, w, h, maxY, v) {
  const mid = h / 2;
  const py = mid - (Math.max(-maxY, Math.min(maxY, v)) / maxY) * (mid - 6);
  g.setLineDash([4, 4]);
  g.strokeStyle = 'rgba(255,255,255,0.6)'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, py); g.lineTo(w, py); g.stroke();
  g.setLineDash([]);
}

// stick position: vertical dashed line + dot on the curve (also when disarmed)
function stickMark(g, w, h, maxY, x, y, color) {
  const mid = h / 2;
  const px = (Math.max(-1, Math.min(1, x)) + 1) / 2 * w;
  const py = mid - (Math.max(-maxY, Math.min(maxY, y)) / maxY) * (mid - 6);
  g.setLineDash([3, 3]);
  g.strokeStyle = 'rgba(255,255,255,0.35)'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(px, 0); g.lineTo(px, h); g.stroke();
  g.setLineDash([]);
  g.fillStyle = color; g.strokeStyle = '#fff'; g.lineWidth = 1.5;
  g.beginPath(); g.arc(px, py, 4.5, 0, Math.PI * 2); g.fill(); g.stroke();
}

function curveLabels(g, w, h, top, bottom, start) {
  g.fillStyle = 'rgba(255,255,255,0.45)'; g.font = '10px ui-monospace, monospace';
  g.fillText(top, w - 44, 12);
  g.fillText(bottom, 6, h - 6);
  g.fillText(start, w / 2 + 6, h / 2 - 6);
}

function drawCurves() {
  const p = readProf();
  const live = (editIdx === activeProfNow);
  const outOn = live && liveArmed;           // real board output only means something when armed
  const red = Math.max(0, Math.min(80, parseInt($('tStrRed').value) || 0)) / 100;
  setText('lgRed', '-' + Math.round(red * 100));

  // stick preview through the edited curve (works disarmed and for inactive profiles)
  const sx = stickThr / 1000, rx = stickStr / 1000;
  const thrFn = x => {
    const y = shapeVal(Math.abs(x), p.spd0, x < 0 ? p.spd * Math.max(10, Math.min(100, p.rv)) / 100 : p.spd, p.te);
    return x < 0 ? -y : y;
  };
  const kNow = 1 - expoF(Math.min(1, Math.abs(sx)), Math.min(85, p.te) / 100) * red;
  const strFn = k => x => { const y = shapeVal(Math.abs(x) * k, p.str0, p.str, p.se); return x < 0 ? -y : y; };
  const ty = Math.round(thrFn(sx)), ry = Math.round(strFn(kNow)(rx));
  const tag = live ? '' : ' (P' + (editIdx + 1) + ' INACTIVE)';
  setText('liveThr', `STICK ${Math.round(sx * 100)}% \u2192 ${ty}` + (outOn ? ` \u00b7 OUT ${liveSpd}` : tag));
  setText('liveStr', `STICK ${Math.round(rx * 100)}% \u2192 ${ry}` + (outOn ? ` \u00b7 OUT ${liveStr}` : tag));

  // ---- throttle: stick -> output, reverse scaled by "Reverse max" ----
  let c = sizeCanvas($('curve'));
  if (c) {
    const { g, w, h } = c;
    const rev = Math.max(10, Math.min(100, p.rv)) / 100;
    const maxY = Math.max(50, p.spd);
    curveFrame(g, w, h);
    curvePath(g, w, h, maxY, thrFn, '#f59e0b', 1);
    if (outOn) liveLine(g, w, h, maxY, liveSpd);
    stickMark(g, w, h, maxY, sx, ty, '#f59e0b');
    curveLabels(g, w, h, '+' + p.spd, '-' + Math.round(p.spd * rev), 'START ' + p.spd0);
  }

  // ---- steering: at standstill and at full throttle ("Reduce steering at full throttle") ----
  c = sizeCanvas($('curveStr'));
  if (c) {
    const { g, w, h } = c;
    const maxY = Math.max(50, p.str);
    const fn = strFn;
    curveFrame(g, w, h);
    if (red > 0) curvePath(g, w, h, maxY, fn(1 - red), '#38bdf8', 0.4);
    curvePath(g, w, h, maxY, fn(1), '#38bdf8', 1);
    if (outOn) liveLine(g, w, h, maxY, liveStr);
    stickMark(g, w, h, maxY, rx, ry, '#38bdf8');
    curveLabels(g, w, h, '+' + p.str, '-' + p.str, 'START ' + p.str0);
    if (red > 0) {
      g.fillStyle = 'rgba(56,189,248,0.7)';
      g.fillText('FULL THR MAX ' + Math.round(shapeVal(1 - red, p.str0, p.str, p.se)), 6, 12);
    }
  }
}

/* ---------------- Control ---------------- */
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
  const t = webArmed ? 'ENABLE: ON' : 'ENABLE: OFF';
  if (b.textContent !== t) b.textContent = t;
  b.className = webArmed ? 'btn armed' : 'btn';
}

function sendWebDriveTick() {
  if (webArmed) send(`DRV:1,${Math.round(webThr)},${Math.round(webStr)}`);
}

function setupTouchPad(boxId, knobId, isVertical) {
  const box = $(boxId), knob = $(knobId);
  let active = false, r = null;

  const update = (cx, cy) => {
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
  box.addEventListener('pointerdown', e => {
    active = true;
    r = box.getBoundingClientRect();          // once per touch, not on every move (avoids layout work)
    box.setPointerCapture(e.pointerId);
    update(e.clientX, e.clientY);
  });
  box.addEventListener('pointermove', e => { if (active) update(e.clientX, e.clientY); });
  box.addEventListener('pointerup', reset);
  box.addEventListener('pointercancel', reset);
  box.addEventListener('lostpointercapture', reset);   // finger "lost" by the browser -> back to 0
}

function setupAuxButtons() {
  $('btnAux1').addEventListener('click', () => send('AUX:1,2'));
  const horn = $('btnAux2');
  let t = null;
  const stop = () => { if (t) { clearInterval(t); t = null; send('AUX:2,0'); } };
  horn.addEventListener('pointerdown', e => { horn.setPointerCapture(e.pointerId); send('AUX:2,1'); if (!t) t = setInterval(() => send('AUX:2,1'), 200); });
  horn.addEventListener('pointerup', stop);
  horn.addEventListener('pointercancel', stop);
  horn.addEventListener('lostpointercapture', stop);
}

/* ---------------- Save ---------------- */
function saveRcMap() {
  const v = id => $(id).value;
  const c = id => ($(id).checked ? 1 : 0);
  send(`SAVE_RC:${c('mAutoRc')},${v('mThr')},${v('mSteer')},${v('mArm')},${v('mProf')},${v('mBrake')},${v('mRev')},${v('mBidir')},${c('invThr')},${c('invSteer')},${c('invArm')},${v('mDead')}`);
  send(`SAVE_EXT:${v('mKill')},${v('mLim')},${v('mAux1')},${v('mAux2')},${c('aux1Auto')},${c('aux1Inv')},${c('aux2Inv')},${v('mVlim')}`);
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
function saveAp() {
  send(`SAVE_AP:${$('aSsid').value}|${$('aPass').value}`);
  send(`SAVE_RADIO:${parseInt($('aCh').value) || 6},${parseInt($('aDbm').value) || 15}`);
}
function sendAction(act) { send(`ACT:${act}`); }

/* ---------------- Terminal ---------------- */
function termAdd(text, cls) {
  const box = $('termOut');
  const near = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
  const d = document.createElement('div');
  d.className = (/E0[1-8]|error|kill active|lost|dropped|rejected/i.test(text) && cls === 'tl') ? 'te' : cls;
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
  if (!send('CMD:' + v)) termAdd('Error: no WebSocket connection', 'te');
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

// cfg/prof replies are only queued here and sent from the main loop as soon as the
// client's TCP buffer has room (never blocking inside the WebSocket callback).
static uint8_t cfgReqMask = 0, profReqMask = 0;

void sendConfigJson(uint8_t clientNum)   { if (clientNum < 8) cfgReqMask  |= (uint8_t)(1u << clientNum); }
void sendProfilesJson(uint8_t clientNum) { if (clientNum < 8) profReqMask |= (uint8_t)(1u << clientNum); }

static size_t clampLen(int n, size_t sz) {
  if (n < 0) return 0;
  return ((size_t)n >= sz) ? sz - 1 : (size_t)n;
}

static size_t buildConfigJson(char *buf, size_t sz) {
  static char ssidEsc[72], apEsc[56], ip[20];
  jsonEscape(cfg.staSsid, ssidEsc, sizeof(ssidEsc));
  jsonEscape(cfg.apSsid, apEsc, sizeof(apEsc));
  ip[0] = '\0';
  if (WiFi.status() == WL_CONNECTED) ipToStr(WiFi.localIP(), ip, sizeof(ip));

  int n = snprintf(buf, sz,
    "{\"type\":\"cfg\",\"autoRc\":%d,\"chThr\":%u,\"chSteer\":%u,\"chArm\":%u,\"chProf\":%u,\"chBrake\":%u,\"chRev\":%u,"
    "\"bidir\":%d,\"invThr\":%d,\"invStr\":%d,\"invArm\":%d,\"dead\":%u,"
    "\"chKill\":%u,\"chLim\":%u,\"chAux1\":%u,\"chAux2\":%u,\"a1Auto\":%d,\"a1Inv\":%d,\"a2Inv\":%d,"
    "\"wheel\":%u,\"vcal\":%.2f,\"strRed\":%u,\"trim\":%d,\"bWarn\":%u,\"bCut\":%u,\"bLimp\":%u,\"limMin\":%u,\"idle\":%u,"
    "\"proto\":%u,\"stmBaud\":%lu,\"crcMode\":%u,\"txMs\":%u,\"showErr\":%d,\"ignCrc\":%d,\"pauseTx\":%d,"
    "\"wSsid\":\"%s\",\"apSsid\":\"%s\",\"staIp\":\"%s\",\"txDbm\":%u,\"apCh\":%u,\"vlimOn\":%d,\"chVlim\":%u}",
    cfg.autoSwitchRc ? 1 : 0, cfg.chThr, cfg.chSteer, cfg.chArm, cfg.chProfile, cfg.chBrake, cfg.chReverse,
    cfg.thrBidirectional ? 1 : 0, cfg.invThr ? 1 : 0, cfg.invSteer ? 1 : 0, cfg.invArm ? 1 : 0, cfg.deadzoneUs,
    ext.chKill, ext.chLimit, ext.chAux1, ext.chAux2, ext.aux1AutoArm ? 1 : 0, ext.aux1Inv ? 1 : 0, ext.aux2Inv ? 1 : 0,
    cfg.wheelDiameterMm, cfg.voltCalib, cfg.speedSteerReduce, ext.steerTrimUs, ext.batWarnCv, ext.batCutCv,
    ext.batLimpPct, ext.limitMinPct, ext.idleDisarmMin,
    cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, cfg.txIntervalMs, cfg.showErrManual ? 1 : 0,
    cfg.ignoreChecksum ? 1 : 0, cfg.pauseTx ? 1 : 0,
    ssidEsc, apEsc, ip, ext.wifiTxDbm, ext.apChannel,
    ext.vlimOff ? 0 : 1, (ext.chVlimP1 >= 1 && ext.chVlimP1 <= 16) ? (unsigned)(ext.chVlimP1 - 1) : 255U
  );
  return clampLen(n, sz);
}

static size_t buildProfilesJson(char *buf, size_t sz) {
  int n = snprintf(buf, sz, "{\"type\":\"prof\",\"act\":%u,\"p\":[", profIdx());
  for (uint8_t i = 0; i < 3 && n > 0 && (size_t)n < sz; i++) {
    ProfileConfig &p = cfg.profiles[i];
    ProfileExt    &e = ext.prof[i];
    n += snprintf(buf + n, sz - n, "%s[%d,%d,%d,%d,%u,%u,%u,%u,%u,%u]", i ? "," : "",
                  p.maxSpeed, p.maxSteer, e.startSpeed, e.startSteer, p.thrExpo, p.steerExpo,
                  p.rampStep, e.rampDown, e.revLimitPct, e.vLimKmh);
  }
  if (n > 0 && (size_t)n < sz) n += snprintf(buf + n, sz - n, "]}");
  return clampLen(n, sz);
}

// At most one queued cfg/prof reply per call, only to a client with room in its TCP buffer.
static void servicePendingReplies() {
  if (!cfgReqMask && !profReqMask) return;
  static char buf[1024];
  for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++) {
    uint8_t bit = (uint8_t)(1u << i);
    bool wantCfg = cfgReqMask & bit, wantProf = profReqMask & bit;
    if (!wantCfg && !wantProf) continue;
    size_t n = wantCfg ? buildConfigJson(buf, sizeof(buf)) : buildProfilesJson(buf, sizeof(buf));
    uint8_t s = webSocket.sendState(i, n);
    if (s == 1) continue;                                   // busy -> try again next loop
    if (s == 2) webSocket.sendTXT(i, (const uint8_t *)buf, n);
    if (wantCfg) cfgReqMask &= (uint8_t)~bit; else profReqMask &= (uint8_t)~bit;
    return;
  }
}

// Fast telemetry: only what changes quickly (~180 bytes). Rarely changing values go into
// the slow message. Small frames fit into the ESP's small TCP buffer (1 KB with lwIP
// "Lower Memory") - the old 450-byte frame filled it after two messages.
// Returns true if a connected client had to be skipped (buffer full).
bool broadcastFastTelemetry() {
  if (webSocket.connectedClients() == 0) return false;
  if (ESP.getFreeHeap() < 6000) return false;   // heap protection

  uint32_t now = millis();
  bool stmOk = (state.stmRxFrames > 0) && ((now - state.lastStmRxMs) < STM_TIMEOUT_MS);
  bool statsFresh = (linkStats.lastStatsMs > 0) && ((now - linkStats.lastStatsMs) < 1200);
  uint8_t lq = statsFresh ? linkStats.lq : 0;   // keine "Geister"-LQ nach Link-Verlust
  float x = (cfg.protoMode == PROTO_ROBO) ? state.ampTotal : state.boardTempC;

  static char buf[256];
  int n = snprintf(buf, sizeof(buf),
    "{\"type\":\"f\",\"e\":%u,\"s\":%u,\"a\":%d,\"k\":%d,\"r\":%d,\"b\":%d,\"sp\":%.1f,\"v\":%.2f,\"x\":%.2f,"
    "\"w\":%.0f,\"o\":%d,\"t\":%d,\"lq\":%u,\"a1\":%d,\"a2\":%d,\"pre\":%u,\"p\":%u,\"si\":%d,\"ss\":%d}",
    state.activeErr, cfg.ctrlSource, isArmed() ? 1 : 0, state.killActive ? 1 : 0,
    state.rcConnected ? 1 : 0, stmOk ? 1 : 0, state.speedKmh, state.voltageV, x,
    state.powerW, state.outSpeed, state.outSteer, lq, state.aux1On ? 1 : 0, state.aux2On ? 1 : 0,
    state.preMask, profIdx(), state.stickThr, state.stickStr
  );
  return wsSend(-1, buf, clampLen(n, sizeof(buf)));
}

bool broadcastSlowTelemetry() {
  if (webSocket.connectedClients() == 0) return false;
  if (ESP.getFreeHeap() < 6000) return false;
  static char buf[256];
  int n = snprintf(buf, sizeof(buf),
    "{\"type\":\"s\",\"proto\":%u,\"peak\":%.1f,\"pct\":%u,\"minV\":%.1f,\"pA\":%.1f,\"rssi\":%u,"
    "\"rpmL\":%d,\"rpmR\":%d,\"trip\":%.2f,\"odo\":%.1f,\"lim\":%u,\"limp\":%d,\"vg\":%d,\"vl\":%u}",
    cfg.protoMode, state.peakSpeedKmh, state.batPercent, state.minVoltageV, state.peakAmp, linkStats.rssi1,
    state.rpmL, state.rpmR, state.tripKm, ext.totalKm + state.odoPendingKm,
    state.limitPct, state.limpActive ? 1 : 0,
    state.vlimGlobalOn ? 1 : 0, state.vlimActive ? (unsigned)activeExt().vLimKmh : 0U
  );
  return wsSend(-1, buf, clampLen(n, sizeof(buf)));
}

bool broadcastDebugTelemetry() {
  if (webSocket.connectedClients() == 0) return false;
  if (state.uiActiveTab != 1 && state.uiActiveTab != 3) return false;
  if (ESP.getFreeHeap() < 8000) return false;

  static char hexStr[32];
  snprintf(hexStr, sizeof(hexStr), "%02X %02X %02X %02X %02X %02X %02X %02X",
           rawTail[0], rawTail[1], rawTail[2], rawTail[3],
           rawTail[4], rawTail[5], rawTail[6], rawTail[7]);

  static char fullHex[80];
  int pos = 0;
  uint8_t fLen = constrain(lastFrameLen, (uint8_t)18, (uint8_t)MAX_RX_FRAME_LEN);
  for (uint8_t i = 0; i < fLen; i++) {
    pos += snprintf(fullHex + pos, sizeof(fullHex) - pos, "%02X%s", lastFrameBuf[i], (i < fLen - 1) ? " " : "");
  }

  uint8_t activeCrc = (cfg.crcMode > 0) ? cfg.crcMode : state.detectedCrcMode;
  const char *crcLabel = (activeCrc > 0 && activeCrc < CRC_MODE_COUNT) ? CRC_MODE_NAMES[activeCrc] : "SCANNING...";

  static char buf[820];
  int n = snprintf(buf, sizeof(buf),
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
  return wsSend(-1, buf, clampLen(n, sizeof(buf)));
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    state.uiActiveTab = 0;   // neuer Client startet immer auf dem Drive-Tab
    IPAddress rip = webSocket.remoteIP(num);
    klog("WS client %u connected (%u.%u.%u.%u)", num, rip[0], rip[1], rip[2], rip[3]);
    return;
  }
  if (type == WStype_DISCONNECTED) {
    if (termClient == (int8_t)num) termClient = -1;
    if (num < 8) {
      cfgReqMask  &= (uint8_t)~(1u << num);
      profReqMask &= (uint8_t)~(1u << num);
    }
    if (state.webArmed && state.webOwner == (int8_t)num) {
      // Steuerndes Handy weg -> sofort aus, nicht erst nach dem 350-ms-Timeout
      state.webArmed    = false;
      state.webTimedOut = true;
      state.webThrRaw   = 0;
      state.webSteerRaw = 0;
      klog("Driving phone disconnected - disarmed");
    }
    if (state.webOwner == (int8_t)num) state.webOwner = -1;
    klog("WS client %u disconnected", num);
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
        } else if (state.webArmed && state.webOwner != (int8_t)num) {
          // ein anderes Geraet faehrt gerade - ignorieren (zweiter Tab / zweites Handy)
        } else if (state.webArmed || abs(thr) <= 60) {
          if (!state.webArmed) {
            state.lastActivityMs = millis();
            state.webOwner       = (int8_t)num;
          }
          state.webArmed     = true;
          state.webTimedOut  = false;
          state.webThrRaw    = thr;
          state.webSteerRaw  = str;
          state.lastWebCmdMs = millis();
        }
      } else {
        state.webArmed    = false;   // aktives Entschaerfen -> kein E03 (von jedem Client erlaubt)
        state.webLock     = false;
        state.webOwner    = -1;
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
      klog("RC mapping saved");
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_EXT:", 9) == 0) {
    int k, l, a1, a2, aa, i1, i2, vc = -1;
    int got = sscanf(msg + 9, "%d,%d,%d,%d,%d,%d,%d,%d", &k, &l, &a1, &a2, &aa, &i1, &i2, &vc);
    if (got >= 7) {
      if (got >= 8) ext.chVlimP1 = (vc >= 0 && vc < 16) ? (uint8_t)(vc + 1) : 0;   // 255 = kein Schalter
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
  } else if (strncmp(msg, "VLIM_ON:", 8) == 0) {
    ext.vlimOff = (atoi(msg + 8) == 1) ? 0 : 1;
    markConfigDirty();
    klog(ext.vlimOff ? "Speed limit switched OFF (web)" : "Speed limit switched ON (web)");
    sendConfigJson(num);
  } else if (strncmp(msg, "SAVE_PROF:", 10) == 0) {
    int idx, spd, str, spd0, str0, te, se, ru, rd, rv, vl = -1;
    int got = sscanf(msg + 10, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
                     &idx, &spd, &str, &spd0, &str0, &te, &se, &ru, &rd, &rv, &vl);
    if (got >= 10 && idx >= 0 && idx <= 2) {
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
      if (got >= 11) e.vLimKmh = (uint8_t)constrain(vl, 0, 60);   // aeltere Seiten ohne Feld lassen das Limit unveraendert
      sanitizeExt();
      markConfigDirty();
      klog("Profile P%d saved", idx + 1);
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
      klog("Tuning saved");
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "SAVE_UART:", 10) == 0) {
    unsigned long bd = cfg.stmBaud;
    unsigned int txMs = cfg.txIntervalMs;
    int ic = 0, pt = 0, cm = cfg.crcMode, pm = cfg.protoMode;
    if (isArmed()) {
      // Protokoll/Baud/CRC/TX-Pause waehrend der Fahrt = Board verliert die Befehle
      klog("UART settings rejected: ARMED - disarm first");
      sendConfigJson(num);    // UI auf die gueltigen Werte zuruecksetzen
    } else if (sscanf(msg + 10, "%lu,%u,%d,%d,%d,%d", &bd, &txMs, &ic, &pt, &cm, &pm) >= 4) {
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
      klog("Router Wi-Fi saved (reboot needed)");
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
        klog("AP saved (reboot needed)");
      } else {
        klog("AP error: name 1-23 chars, password min. 8");
      }
    }
  } else if (strncmp(msg, "SAVE_RADIO:", 11) == 0) {
    int ch = 0, dbm = 0;
    if (sscanf(msg + 11, "%d,%d", &ch, &dbm) == 2) {
      ext.apChannel = (uint8_t)constrain(ch, 1, 13);
      ext.wifiTxDbm = (uint8_t)constrain(dbm, 5, 20);
      WiFi.setOutputPower((float)ext.wifiTxDbm);   // Sendeleistung sofort, Kanal nach Neustart
      markConfigDirty();
      klog("Wi-Fi: %u dBm, channel %u (channel after reboot)", ext.wifiTxDbm, ext.apChannel);
      sendConfigJson(num);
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
      if (isArmed()) klog("Reboot rejected: ARMED");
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
#if ENABLE_AUX
  static bool    ready1 = false, ready2 = false;
  static int8_t  l1 = -1, l2 = -1;
  bool lv1 = (state.aux1On != ext.aux1Inv);   // Inv = active LOW
  bool lv2 = (state.aux2On != ext.aux2Inv);
  // A pin is only configured as output once it is really needed (keeps GPIO5/GPIO4 free for other uses)
  if (!ready1 && (state.aux1On || ext.aux1Inv)) { pinMode(PIN_AUX1, OUTPUT); ready1 = true; l1 = -1; }
  if (!ready2 && (state.aux2On || ext.aux2Inv)) { pinMode(PIN_AUX2, OUTPUT); ready2 = true; l2 = -1; }
  if (ready1 && l1 != (int8_t)lv1) { l1 = (int8_t)lv1; digitalWrite(PIN_AUX1, lv1 ? HIGH : LOW); }
  if (ready2 && l2 != (int8_t)lv2) { l2 = (int8_t)lv2; digitalWrite(PIN_AUX2, lv2 ? HIGH : LOW); }
#endif
}

// ============================================================================
// CONTROL TASKS, PAGE SERVING, SETUP & MAIN LOOP
// ============================================================================
bool staConnecting = false;

// Everything that must keep running at a steady rate, also while a big page is being sent.
static void runControlTasks() {
  static uint32_t lastCtrlMs = 0;
  static uint32_t lastCrsfTx = 0;
  static uint32_t lastBpsMs  = 0;
  static uint32_t lastBytes  = 0;

  uint32_t now = millis();

  if (now - lastBpsMs >= 1000) {
    state.stmBytesPerSec = state.stmBytesTotal - lastBytes;
    lastBytes = state.stmBytesTotal;
    lastBpsMs = now;
    uint32_t h = ESP.getFreeHeap();
    if (h < minHeap) minHeap = h;
  }

  if (now - lastCtrlMs >= cfg.txIntervalMs) {
    uint32_t gap = now - lastCtrlMs;
    bool stalled = (lastCtrlMs != 0) && (gap > (uint32_t)(cfg.txIntervalMs * 3U + 100U));
    float dt = (gap > 200) ? 0.2f : (gap / 1000.0f);
    lastCtrlMs = now;
    if (stalled) {
      // The loop was blocked (WiFi, flash, ...): never continue with an old ramp value.
      state.outSpeed    = 0;
      state.targetSpeed = 0;
      stallCount++;
      if (gap > maxStallMs) maxStallMs = gap;
      klog("Loop stall %lu ms - output reset", (unsigned long)gap);
      if (gap > 400 && isArmed()) {
        // The board has already braked by itself. Do not let it "wake up" and accelerate:
        // the driver has to arm again on purpose.
        state.rcArmed         = false;
        state.armSwitchWasLow = false;
        state.webArmed        = false;
        state.webLock         = true;
        klog("Disarmed after loop stall - arm again");
      }
    }
    updateControlAndFailsafe(dt);
    // Normally send in a quiet gap of the board's feedback stream. If the RX line never goes
    // quiet (noise, wrong baud rate), send anyway after two intervals instead of never.
    uint32_t sinceTx = now - lastStmTxMs;
    bool rxQuiet = !receivingFrame && (now - lastStmByteMs) >= 4;
    if ((rxQuiet && sinceTx >= cfg.txIntervalMs) || sinceTx >= 2U * cfg.txIntervalMs) {
      sendStmCommand(state.outSteer, state.outSpeed);
    }
  }

  if (now - lastCrsfTx >= 200) {
    lastCrsfTx = now;
    sendCrsfBatteryTelemetry();
#if ENABLE_CRSF_SPEED
    sendCrsfSpeedTelemetry();
#endif
  }

  applyAuxOutputs();
  updateStatusLed();
}

// Telemetry rate adapts to the phone: when its TCP buffer is full, frames are dropped
// (never waited for) and the rate halves; after 4 s without drops it speeds up again.
static void noteWsResult(bool dropped) {
  static uint32_t lastDropMs = 0, lastLogMs = 0;
  uint32_t now = millis();
  if (dropped) {
    lastDropMs = now;
    if (fastIntervalMs < 480) fastIntervalMs *= 2;
    if (now - lastLogMs > 10000) { lastLogMs = now; klog("Phone Wi-Fi slow - telemetry rate reduced"); }
  } else if (fastIntervalMs > FAST_TEL_MS && (now - lastDropMs) > 4000) {
    fastIntervalMs = (fastIntervalMs / 2 > FAST_TEL_MS) ? fastIntervalMs / 2 : FAST_TEL_MS;
    lastDropMs = now;
  }
}

static char pageEtag[16] = "";

// Keeps the control loop and both UARTs alive while the web page is being sent.
static void keepAliveWhileBusy() {
  pollCrsfUart();
  pollStmUart();
  webSocket.loop();
  runControlTasks();
  yield();
}

// Sends the web page without ever blocking: a chunk is only written when the TCP buffer
// has room for it (a blocking write could stall the loop for seconds on bad Wi-Fi).
// Reloads are answered with "304 Not Modified" (ETag) - the page then appears instantly.
static void servePage() {
  if (pageEtag[0] && server.header("If-None-Match") == pageEtag) {
    server.sendHeader("ETag", pageEtag);
    server.send(304);
    return;
  }
  const size_t total = sizeof(INDEX_HTML) - 1;
  server.sendHeader("ETag", pageEtag);
  server.sendHeader("Cache-Control", "no-cache");
  server.setContentLength(total);
  server.send(200, "text/html", "");
  WiFiClient &cl = server.client();
  const uint32_t startMs = millis();
  size_t pos = 0;
  while (pos < total) {
    if (!cl.connected() || (millis() - startMs) > 15000UL) break;
    int room = cl.availableForWrite();
    if (room < 256) { keepAliveWhileBusy(); continue; }
    size_t n = total - pos;
    if (n > (size_t)room) n = (size_t)room;
    if (n > 1024) n = 1024;
    server.sendContent_P(INDEX_HTML + pos, n);
    pos += n;
    keepAliveWhileBusy();
  }
}

// Router (STA) watchdog. While the ESP searches for an unreachable router it hops over all
// channels - the own network hops along and phones hang in "connecting...". So the STA part
// is switched off 10 s after boot (or 5 s after losing the router, e.g. driving away).
static void handleStaWatchdog(uint32_t now) {
  static uint32_t lastCheckMs = 0, badSinceMs = 0;
  if (now - lastCheckMs < 500) return;
  lastCheckMs = now;
  if (!(WiFi.getMode() & WIFI_STA)) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (staConnecting) klog("Router connected (channel %u)", WiFi.channel());
    staConnecting = false;
    badSinceMs = 0;
    return;
  }
  if (badSinceMs == 0) badSinceMs = now;
  if (now - badSinceMs >= (staConnecting ? 10000UL : 5000UL)) {
    WiFi.disconnect(false);
    WiFi.mode(WIFI_AP);
    klog(staConnecting ? "Router not reachable - AP only" : "Router lost - AP only (reboot to retry)");
    staConnecting = false;
    badSinceMs = 0;
  }
}

void setup() {
  // Hold the line to the hoverboard in UART idle (HIGH) as early as possible
  pinMode(PIN_STM_TX, OUTPUT);
  digitalWrite(PIN_STM_TX, HIGH);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  WiFi.persistent(false);              // do not write WiFi data to flash on every boot
  WiFi.setSleepMode(WIFI_NONE_SLEEP);

  if (!LittleFS.begin()) {             // damaged/empty file system -> format once
    LittleFS.format();
    LittleFS.begin();
  }
  loadConfig();
  state.detectedCrcMode = (cfg.protoMode == PROTO_ROBO) ? 5 : 1;

  const rst_info *ri = ESP.getResetInfoPtr();
  appendCrashLog(ri);

  // Hardware UART0 RX on D7 (GPIO13) with 512 B FIFO against CRSF drops
  Serial.setRxBufferSize(512);
  Serial.begin(CRSF_BAUD);
  Serial.swap();
  pinMode(15, INPUT);

  // Hardware UART1 TX on D4 (GPIO2) for CRSF battery telemetry to the ER6
  Serial1.begin(CRSF_BAUD);

  // SoftwareSerial for the hoverboard mainboard
  initStmSerial(cfg.stmBaud);
  sendStmCommand(0, 0);                // immediately a valid "stop" frame after a (brownout) reset

  // Pure WIFI_AP avoids channel-hopping freezes when no router is used.
  // Reduced TX power = smaller current peaks on the 3.3 V rail (brownouts) - 15 dBm is
  // plenty for a phone next to the kart.
  bool useSta = strlen(cfg.staSsid) > 0;
  WiFi.mode(useSta ? WIFI_AP_STA : WIFI_AP);
  WiFi.setOutputPower((float)ext.wifiTxDbm);
  WiFi.softAP(cfg.apSsid, cfg.apPass, ext.apChannel, 0, 4);
  if (useSta) {
    WiFi.setAutoReconnect(false);      // no endless channel scanning; the watchdog decides
    WiFi.begin(cfg.staSsid, cfg.staPass);
    staConnecting = true;
  }

  snprintf(pageEtag, sizeof(pageEtag), "\"%08lx\"",
           (unsigned long)fnv1a(__DATE__ __TIME__, sizeof(__DATE__ __TIME__)));
  server.collectHeaders("If-None-Match");
  server.on("/", servePage);
  server.on("/favicon.ico", []() { server.send(204); });   // answer the browser request quietly
#if ENABLE_OTA
  // A firmware upload blocks the ESP for seconds - never while the kart is armed.
  server.addHook([](const String &method, const String &url, WiFiClient *client,
                    ESP8266WebServer::ContentTypeFunction) {
    if (method == "POST" && url.startsWith("/update") && isArmed()) {
      client->print(F("HTTP/1.1 423 Locked\r\nContent-Type: text/plain\r\nConnection: close\r\n"
                      "Content-Length: 30\r\n\r\nARMED - disarm before updating"));
      return ESP8266WebServer::CLIENT_MUST_STOP;
    }
    return ESP8266WebServer::CLIENT_REQUEST_CAN_CONTINUE;
  });
  httpUpdater.setup(&server, "/update", "admin", cfg.apPass);   // OTA update via browser
#endif
  server.begin();

  webSocket.begin();
  webSocket.onEvent(onWsEvent);
  // Ping every 3 s; a client that does not answer twice is dropped. Otherwise dead phone
  // connections stay forever, occupy the 5 client slots and block new connections.
  webSocket.enableHeartbeat(3000, 2500, 2);

  klog("Boot OK  Reset: %s", ESP.getResetReason().c_str());
  if (ri && ri->reason >= 1 && ri->reason <= 3) {
    klog("CRASH: %s exc=%u epc1=0x%08X vaddr=0x%08X", resetReasonName(ri->reason),
         (unsigned)ri->exccause, (unsigned)ri->epc1, (unsigned)ri->excvaddr);
  }
  klog("Heap %u  Odometer %.1f km", ESP.getFreeHeap(), ext.totalKm);
}

void loop() {
  static uint32_t lastFastTelMs = 0;
  static uint32_t lastSlowTelMs = 0;
  static uint32_t lastDbgTelMs  = 0;

  pollCrsfUart();
  pollStmUart();
  server.handleClient();
  webSocket.loop();

  uint32_t now = millis();
  handleStaWatchdog(now);
  runControlTasks();

  // At most one telemetry message per loop pass (spreads the network work).
  // None of these sends can block: a busy phone simply misses a frame.
  uint32_t slowEvery = (fastIntervalMs * 3 > 250) ? fastIntervalMs * 3 : 250;
  if (now - lastFastTelMs >= fastIntervalMs) {
    lastFastTelMs = now;
    noteWsResult(broadcastFastTelemetry());
  } else if (now - lastSlowTelMs >= slowEvery) {
    lastSlowTelMs = now;
    broadcastSlowTelemetry();
  } else if (now - lastDbgTelMs >= 300) {
    // Debug / channel data, only while the matching tab is open. Big frame: if it did not
    // fit, try again in 50 ms instead of waiting a full period.
    lastDbgTelMs = broadcastDebugTelemetry() ? now - 250 : now;
  }

  servicePendingReplies();
  flushOutput(false);
  handleConfigSave(now);
}

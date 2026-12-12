#include <Arduino.h>

// ---- Feature switches (set to 0 to rule a feature out when hunting a problem) ----
#define ENABLE_OTA        1   // browser firmware update at /update
#define ENABLE_AUX        1   // AUX outputs GPIO25 / GPIO26 (pins are only touched when used)
#define ENABLE_CRSF_SPEED 1   // send speed to the radio as CRSF GPS frame (sensor "GSpd", km/h)

#define FW_NAME    "LeTelemetryOS"
#define FW_VERSION "5.2.0"

#if !defined(ARDUINO_ARCH_ESP32)
#error "LeTelemetryOS 5.x is for the ESP32 (board: ESP32 Dev Module / DOIT ESP32 DEVKIT V1). Use V4.4 for the ESP8266."
#endif

#include <stdarg.h>
#include <time.h>
#include <sys/time.h>
#include <WiFi.h>
#include <WebServer.h>
#if ENABLE_OTA
#include <Update.h>
#endif
#include <WebSocketsServer.h>
#include <LittleFS.h>
#include <ArduinoJson.h>       // library manager: ArduinoJson (Benoit Blanchon) 7.x - settings import
#include "esp_system.h"
#include "esp_attr.h"

// ============================================================================
// LeTelemetryOS v5.2 (formerly "Kart Telemetry OS")
// ============================================================================
// Arduino IDE: board "ESP32 Dev Module", Partition Scheme "Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)".
// Libraries (library manager): WebSockets (Markus Sattler), ArduinoJson (Benoit Blanchon), NimBLE-Arduino (h2zero).
// Partition table: partitions.csv in this folder (2 x 1.75 MB app for OTA + 384 KB LittleFS) is used
// automatically - the app no longer fits the default table with Bluetooth. Switching from 5.0: flash ONCE over
// USB; the file system is formatted, all settings are reset (export them from now on: DEBUG -> SETTINGS BACKUP).
// v5.2:
//  - Rides: always start with ARM; how they end is a setting (DISARM / END RIDE button in app or web / a switch on
//    the remote / board switched off). Running rides are checkpointed at every disarm, so switching off keeps them.
//  - Rides can be renamed (web page and app) and exported as a file; the Android app adds the phone's GPS route,
//    a speed heat map, section statistics and a replay.
// v5.1:
//  - Rebranding: LeTelemetryOS (Wi-Fi name / Bluetooth name "LeTelemetryOS").
//  - Bluetooth LE (Nordic UART Service) for the Android app: same commands and telemetry as the web page.
//    Settings and telemetry only - driving by phone stays web-only.
//  - Profile library: up to 12 profiles; the 3 positions of the profile switch get any profile assigned.
//  - Settings and profiles: export / import as JSON file (web page and app).
//  - Options that cannot work right now are greyed out, a line below always says why.
//  - Speed limit only with KartLink v2 (board limiter). The old ESP-side limiter for the original
//    EFeru / RoboDurden protocols is removed (it could not brake through the board's regen limiter).
//  - Ride logger (tab RIDES): every ride (arm -> disarm) with speed graph, average, top speed, distance.
// v5.0 (ESP32 + KartLink v2 - matched to the board firmware "kart-hoverboard-foc"):
//  - ESP32 DevKit V1: the control loop runs in its own task on core 1 every 5 ms (board frame every 20 ms),
//    Wi-Fi / web page / WebSocket run beside it. A slow phone or a page download can no longer delay it.
//  - Hardware UARTs only: Serial1 = ELRS receiver (RX + TX), Serial2 = board. No SoftwareSerial any more.
//  - New protocol 2 "KartLink v2" (default): 12-byte command with sequence number, ARMED / E-STOP flags,
//    speed limit (rpm) and CRC16; 20-byte feedback with current, temperature, board state and E-stop cause.
//  - Board watchdog: 3 anomalies in a row (missing / broken / out-of-sequence frame) while armed -> the board
//    brakes fully by itself (E-stop). Release: 100 clean frames, then ARM off -> on with throttle 0.
//  - The kill switch now requests this E-stop (full brake) instead of only disarming.
//  - The km/h limit is applied by the board (torque limiter on its measured speed, no UART delay, downhill
//    braking goes through the board's regen limiter -> battery protected); the ESP only sends it.
//  - Log files /logs/NNNNN.log (events + ride data), view/download at http://<ESP-IP>/logs. Oldest files are
//    deleted at the size limit or after x days. Written only while disarmed (RAM buffer while driving).
//  - Crash log: reset reason of the ESP32 (panic, watchdog, brownout) + uptime before the crash.
//    The full backtrace of a panic is printed on the USB port (115200 baud, ESP Exception Decoder).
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
// PIN-BELEGUNG ESP32 DevKit V1 (ESP-WROOM-32, 30/38 Pins). Alle Signale 3.3 V.
//   ESP8266 (V4.x)          -> ESP32 (V5.x)
//   D7 GPIO13 CRSF RX       -> GPIO18  <- ER6 TX           (Serial1 RX, 416666 Baud)
//   D4 GPIO2  CRSF TX       -> GPIO19  -> ER6 RX           (Serial1 TX, Telemetrie)
//   D5 GPIO14 Board RX      -> GPIO16  <- Board TX (blau)  (Serial2 RX, "RX2")
//   D6 GPIO12 Board TX      -> GPIO17  -> Board RX (gruen) (Serial2 TX, "TX2")
//   D1 GPIO5  AUX1 Licht    -> GPIO25  (nur ueber MOSFET / Optokoppler / Relais-Modul schalten!)
//   D2 GPIO4  AUX2 Hupe     -> GPIO26
//   D0 GPIO16 LED (aktiv LOW) -> GPIO2 = blaue Onboard-LED (aktiv HIGH)
//   VIN / GND / 3V3         -> VIN / GND / 3V3
// Nicht benutzen: GPIO0, 2 (nur LED), 5, 12, 15 (Boot-Strapping), 6-11 (Flash), 34-39 (nur Eingang).
// USB (Serial0, GPIO1/3) bleibt frei fuer Log-Ausgabe und Absturz-Backtraces (115200 Baud).
#define PIN_CRSF_RX     18  // <- ER6 TX
#define PIN_CRSF_TX     19  // -> ER6 RX
#define PIN_STM_RX      16  // <- Board TX (blau)
#define PIN_STM_TX      17  // -> Board RX (gruen)
#define PIN_AUX1        25  // Licht
#define PIN_AUX2        26  // Hupe / Zusatz
#define PIN_LED          2  // Onboard-LED, aktiv HIGH
#define LED_ON_LEVEL  HIGH

#define CTRL_TICK_MS     5     // Steuer-Task: UARTs abholen alle 5 ms
#define KART_TX_MS       20    // KartLink: ein Befehl alle 20 ms (Board-Watchdog: Luecke ab 60 ms)

#define CRSF_BAUD           416666
#define WEB_TIMEOUT_MS      350    // Web-Heartbeat
#define RC_CHAN_TIMEOUT_MS  400    // CRSF-Kanaele muessen frischer sein
#define STM_TIMEOUT_MS      600    // Board-Antwort
#define REV_SWITCH_MAX_KMH  2.0f   // Rueckwaerts-Schalter wird nur unter dieser Geschwindigkeit uebernommen

// Profile library (/prof.bin): up to MAX_PROFILES profiles, the 3 positions of the profile switch ("slots")
// point to any of them.
#define MAX_PROFILES   12

// Ride logger: one speed sample per second while armed (km/h * 2 in one byte, max. 127 km/h).
#define RIDE_MAX_SEC      3600   // longest stored trace [s] (longer rides: summary is complete, trace keeps the first hour)
#define RIDE_MAX_FILES    20     // newest rides with trace in /rides (summaries: RIDE_MAX_SUMMARY)
#define RIDE_MAX_SUMMARY  100
#define RIDE_MIN_M        5      // shorter rides (armed, but not moved) are not stored

// Bluetooth LE (Nordic UART Service): one line per message, '\n'-terminated, same text as the WebSocket.
#define ENABLE_BLE     1
#define BLE_CLIENT_ID  7         // virtual client number of the BLE phone (WebSocket clients are 0..4)
#define BLE_FAST_MS    200       // fast telemetry over BLE at most every x ms (the radio is slower than Wi-Fi)

#define LOG_LINES  24
#define LOG_LEN    78
#define TERM_LEN   120
#define MAX_DRIVE_VAL 10000   // Obergrenze fuer Gas/Lenkung-Endwerte (int16-sicher)

#define CH_GLITCH_US   250    // CRSF-Kanalsprung groesser als das ...
#define CH_CONFIRM_US  120    // ... wird erst uebernommen, wenn der naechste Frame ihn bestaetigt
#define WS_RESERVE     48     // TCP-Puffer, der fuer Ping/Pong/Close frei bleiben muss

#define stmSerial  Serial2   // board
#define crsfSerial Serial1   // ELRS receiver (RX + TX)
WebServer server(80);

// Steuer-Task (Kern 1) und loop() (Web, Kern 1 niedrige Prio; WLAN laeuft auf Kern 0) teilen sich
// state/cfg. ctrlMutex schuetzt die Steuerung gegen gleichzeitige Aenderungen aus dem Web.
// Er wird NIE waehrend Netzwerk-Ein-/Ausgabe gehalten (ausser kurz vor einem Neustart).
static SemaphoreHandle_t ctrlMutex = nullptr;
static TaskHandle_t      ctrlTaskHandle = nullptr;
static portMUX_TYPE      logMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     otaActive = false;   // Firmware-Upload laeuft -> scharf schalten gesperrt

struct CtrlLock {                              // RAII, rekursiv: { CtrlLock l; ... }
  CtrlLock()  { xSemaphoreTakeRecursive(ctrlMutex, portMAX_DELAY); }
  ~CtrlLock() { xSemaphoreGiveRecursive(ctrlMutex); }
};

// ============================================================================
// PROTOKOLL-STRUKTUREN (ROBODURDEN GEN2 22B/9B, EFERU FOC 18B/8B, KARTLINK v2 20B/12B)
// ============================================================================
#define START_FRAME 0xABCD
#define KL_START    0xABCE   // KartLink v2 (eigene Board-Firmware, Inc/kartlink.h)

enum ProtocolMode : uint8_t {
  PROTO_ROBO  = 0,  // RoboDurden Gen2.x: 22B RX (0xABCD), 9B TX ('/'), CRC16-XMODEM
  PROTO_EFERU = 1,  // EFeru FOC:         18B RX (0xABCD), 8B TX (0xABCD), XOR
  PROTO_KART  = 2   // KartLink v2:       20B RX (0xABCE), 12B TX (0xABCE), CRC16-CCITT-FALSE, Watchdog + Notaus
};

// ---- KartLink v2: muss exakt zu Inc/kartlink.h der Board-Firmware passen ----
#define KLF_ARMED          0x01
#define KLF_ESTOP          0x02
#define KLS_ESTOP          0x01   // Notaus verriegelt
#define KLS_ESTOP_BRAKING  0x02   // ... und bremst noch
#define KLS_VLIM           0x04   // Tempolimit wirkt (n_max)
#define KLS_REGEN_LIM      0x08   // Rekuperation wird begrenzt (Akkuschutz)
#define KLS_DISSIPATE      0x10   // Bremsenergie wird verheizt
#define KLS_RELEASE_READY  0x20   // Link lange genug sauber: ARM aus -> ein (Gas 0) gibt frei
#define KLS_IN_SERVICE     0x40   // Board-Watchdog aktiv (letzter Befehl war ARMED)
#define KLS_MOTORS_ON      0x80

typedef struct __attribute__((packed)) {
  uint16_t start;        // 0xABCE
  int16_t  steer;
  int16_t  speed;
  uint8_t  seq;          // +1 pro Befehl
  uint8_t  flags;        // KLF_*
  uint16_t vlimRpm;      // Tempolimit [U/min Rad], 0 = aus
  uint16_t crc;          // CRC-16/CCITT-FALSE ueber 10 Bytes
} KartCommand;           // 12 Bytes

typedef struct __attribute__((packed)) {
  uint16_t start;        // 0xABCE
  int16_t  speedR;       // [rpm]
  int16_t  speedL;       // [rpm]
  int16_t  batV;         // [V*100]
  int16_t  temp;         // [degC*10]
  int16_t  iBat;         // [A*100], + Entladen / - Laden
  uint8_t  seqEcho;
  uint8_t  state;        // KLS_*
  uint8_t  cause;        // Notaus-Ursache: 1 Luecke, 2 Frame kaputt, 3 Sequenz, 4 Kill (ESP)
  uint8_t  anomalies;    // aktuelle Anomalien in Folge
  uint8_t  errL;
  uint8_t  errR;
  uint16_t crc;          // CRC-16/CCITT-FALSE ueber 18 Bytes
} KartFeedback;          // 20 Bytes

static const char *const KL_CAUSE_NAME[5] = { "-", "link gap", "broken frame", "sequence error", "kill switch" };

enum ParamType : uint8_t { PT_U8, PT_U16, PT_I16, PT_FLOAT100, PT_CV, PT_BOOL, PT_CHR, PT_CHO };   // CHR/CHO: RC channel 0..15 (O: 255 = none)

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
// WebSocket-Server mit Slot-Pruefung. Auf dem ESP32 liefert WiFiClient keinen freien
// TCP-Pufferplatz (availableForWrite = 0) - es wird also nur "verbunden" geprueft.
// Ein langsames Handy kann hier hoechstens loop() bremsen, nie mehr die Steuerung
// (die laeuft im eigenen Task).
class KartWsServer : public WebSocketsServer {
 public:
  explicit KartWsServer(uint16_t port) : WebSocketsServer(port) {}
  // 0 = kein Client in diesem Slot, 1 = verbunden aber Puffer voll, 2 = bereit
  uint8_t sendState(uint8_t num, size_t len) {
    (void)len;
    if (num >= WEBSOCKETS_SERVER_CLIENT_MAX) return 0;
    WSclient_t &c = _clients[num];
    if (c.status != WSC_CONNECTED || c.tcp == nullptr || !c.tcp->connected()) return 0;
    return 2;
  }
};
KartWsServer webSocket(81);

static uint32_t wsDrops = 0;   // verworfene Telemetrie-Frames (Handy zu langsam)

// ---- Bluetooth LE: Nordic UART Service, one JSON / text line per message ('\n'-terminated) ----
// The phone app is "client" BLE_CLIENT_ID: it gets the same replies and broadcasts as a WebSocket client.
// NimBLE-Arduino (library manager: "NimBLE-Arduino" by h2zero) - the built-in Bluedroid stack of the
// ESP32 core is ~500 KB larger and would not leave room for OTA updates.
static bool bleSkipBroadcast = false;      // set around a message that BLE should not get (too frequent / large)
#if ENABLE_BLE
#include <NimBLEDevice.h>
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_CHAR "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // phone -> ESP (write)
#define NUS_TX_CHAR "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP -> phone (notify)
#define BLE_RX_BUF  4096                   // an imported settings file arrives as one long line

static NimBLECharacteristic *nusTx = nullptr;
static volatile bool     bleConn = false;
static volatile bool     bleSub = false;     // the app has switched on notifications (CCCD) - only then send to it
static volatile int      bleDiscReason = 0;
static volatile bool     bleConnEvt = false, bleDiscEvt = false;   // handled in loop()
static volatile uint16_t bleMtu = 23;
static volatile uint16_t bleConnHandle = 0xFFFF;    // BLE_HS_CONN_HANDLE_NONE
static bool bleChWatch = false;                      // app shows the channel view: send all 16 channels 5x/s
static uint32_t bleRxLines = 0, bleTxMsgs = 0, bleTxFail = 0;

// RX ring buffer: filled by the NimBLE host task, emptied by loop()
static uint8_t  bleRx[BLE_RX_BUF];
static volatile uint16_t bleRxHead = 0, bleRxTail = 0;
static portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;

class BleSrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, NimBLEConnInfo &ci) override {
    // No connection-parameter request here: some phones drop the link if the peripheral asks for new
    // parameters while they are still discovering services. Nothing is sent until the app subscribes.
    (void)s;
    bleConnHandle = ci.getConnHandle();
    bleMtu = 23; bleSub = false; bleConn = true; bleConnEvt = true;
  }
  void onDisconnect(NimBLEServer *s, NimBLEConnInfo &ci, int reason) override {
    (void)s; (void)ci;
    bleConn = false; bleSub = false; bleDiscReason = reason; bleDiscEvt = true;
    NimBLEDevice::startAdvertising();
  }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo &ci) override { (void)ci; bleMtu = mtu; }
};

class BleTxCb : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *c, NimBLEConnInfo &ci, uint16_t subValue) override {
    (void)c; (void)ci;
    bleSub = (subValue & 1) != 0;                                  // bit 0 = notifications on
    // (no connection-parameter request from here: the app asks for a fast interval itself - some phones
    //  drop the link when the peripheral asks)
    if (bleSub) bleConnEvt = true;                                 // loop() logs it and the app gets its first data
  }
};

class BleRxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &ci) override {
    (void)ci;
    NimBLEAttValue v = c->getValue();
    const uint8_t *d = v.data();
    portENTER_CRITICAL(&bleMux);
    for (size_t i = 0; i < v.size(); i++) {
      uint16_t n = (uint16_t)((bleRxHead + 1) % BLE_RX_BUF);
      if (n == bleRxTail) break;                                   // full -> rest dropped (line is then invalid)
      bleRx[bleRxHead] = d[i];
      bleRxHead = n;
    }
    portEXIT_CRITICAL(&bleMux);
  }
};

static bool bleConnected() { return bleConn && bleSub && nusTx != nullptr; }

static bool     bleUp = false;            // Bluetooth started successfully
static uint32_t bleHeapUsed = 0;

static bool bleStart() {
  if (!NimBLEDevice::init(FW_NAME)) {
    klog("Bluetooth: init failed (free heap %u, largest block %u)", (unsigned)ESP.getFreeHeap(),
         (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    return false;
  }
  NimBLEDevice::setMTU(247);
  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new BleSrvCb());
  NimBLEService *svc = srv->createService(NUS_SERVICE);
  nusTx = svc->createCharacteristic(NUS_TX_CHAR, NIMBLE_PROPERTY::NOTIFY);
  nusTx->setCallbacks(new BleTxCb());
  NimBLECharacteristic *rx = svc->createCharacteristic(NUS_RX_CHAR, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new BleRxCb());
  srv->start();                        // NimBLE 2.x: starts all services
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  // Order matters: flags + 128-bit UUID (3 + 18 bytes) fill the 31-byte advertisement, the name goes into
  // the scan response. With the name first, NimBLE moved the UUID into the scan response - and many
  // Android phones do not match a service-UUID scan filter there, so the app never found the kart.
  adv->enableScanResponse(true);
  adv->addServiceUUID(svc->getUUID());
  adv->setName(FW_NAME);
  if (!adv->start()) { klog("Bluetooth: advertising failed to start"); return false; }
  return true;
}

// TX queue: whole lines go in (or a line is dropped whole when it is full), bleTxDrain() sends them out in
// notifications of (MTU - 3) bytes as fast as the radio takes them. Until 5.1.2 a notification that found
// no free buffer aborted the line half-way, and the next line was glued to the broken piece - the app got
// almost no valid JSON, worst at MTU 23 (20-byte pieces).
#define BLE_TX_BUF 6144
static uint8_t  bleTx[BLE_TX_BUF];
static uint16_t bleTxHead = 0, bleTxTail = 0;
static portMUX_TYPE bleTxMux = portMUX_INITIALIZER_UNLOCKED;

static void bleTxClear() { portENTER_CRITICAL(&bleTxMux); bleTxHead = bleTxTail = 0; portEXIT_CRITICAL(&bleTxMux); }

static void bleSendLine(const char *buf, size_t len) {
  if (!bleConnected()) return;
  portENTER_CRITICAL(&bleTxMux);
  size_t used = (size_t)((bleTxHead + BLE_TX_BUF - bleTxTail) % BLE_TX_BUF);
  bool fits = (len + 1) <= (BLE_TX_BUF - 1 - used);
  if (fits) {
    for (size_t i = 0; i <= len; i++) {
      bleTx[bleTxHead] = (i < len) ? (uint8_t)buf[i] : (uint8_t)'\n';
      bleTxHead = (uint16_t)((bleTxHead + 1) % BLE_TX_BUF);
    }
  }
  portEXIT_CRITICAL(&bleTxMux);
  if (fits) bleTxMsgs++; else bleTxFail++;
}

// Called from loop(): sends queued bytes until the stack has no free notification buffer, then waits for
// the next call (no delay() in loop).
static void bleTxDrain() {
  if (!bleConnected()) return;
  static uint8_t tmp[247];
  uint16_t chunk = (uint16_t)((bleMtu > 23 ? (bleMtu > 247 ? 247 : bleMtu) : 23) - 3);
  for (uint8_t k = 0; k < 24; k++) {
    uint16_t head = bleTxHead, tail = bleTxTail, n = 0;
    while (tail != head && n < chunk) { tmp[n++] = bleTx[tail]; tail = (uint16_t)((tail + 1) % BLE_TX_BUF); }
    if (!n) return;
    // Value passed WITH the notification and to the one connection: notify() without data only marks the
    // characteristic as changed, the stack reads the value later (already overwritten by the next piece ->
    // duplicated and lost pieces) and it always reports success. This form copies the bytes now and
    // returns false when no buffer is free.
    if (!nusTx->notify(tmp, n, bleConnHandle)) return;   // no buffer free -> same bytes again next time
    portENTER_CRITICAL(&bleTxMux); bleTxTail = tail; portEXIT_CRITICAL(&bleTxMux);
  }
}
#else
static bool bleConnected() { return false; }
static void bleSendLine(const char *, size_t) {}
#endif

// Any client (WebSocket or BLE) connected?
static bool anyClient() {
  return webSocket.connectedClients() > 0 || bleConnected();
}

// Sendet an einen Client (num >= 0) oder an alle (num < 0) - aber nur dorthin, wo Platz ist.
// Rueckgabe: true, wenn mindestens ein verbundener Client nicht bedient werden konnte.
static bool wsSend(int8_t num, const char *buf, size_t len) {
  bool dropped = false;
#if ENABLE_BLE
  if (num == BLE_CLIENT_ID) { bleSendLine(buf, len); return false; }
  if (num < 0 && !bleSkipBroadcast) bleSendLine(buf, len);
#endif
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
  char     apSsid[24]     = "LeTelemetryOS";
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
  uint8_t  protoMode        = PROTO_KART;
  uint32_t stmBaud          = 115200;
  uint16_t txIntervalMs     = 20;      // KartLink sendet immer alle 20 ms (KART_TX_MS)
  uint8_t  crcMode          = 0;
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
  uint8_t  chKill       = 255;   // NOT-AUS (hold: sofort entschaerfen; KartLink: Board-Notaus = Vollbremsung)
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

  // Log-Dateien (/logs): aelteste werden geloescht, wenn das Limit erreicht ist oder sie zu alt sind
  uint16_t logMaxKb     = 512;   // Obergrenze aller Logs [KB] (zusaetzlich max. 60 % des Dateisystems)
  uint8_t  logKeepDays  = 30;    // aelter als das -> loeschen (0 = nie; braucht die Uhrzeit vom Handy)
  uint8_t  logRideSec   = 2;     // Fahrdaten-Zeile alle x s (0 = nur Ereignisse)

  // Developer options (appended in 5.1.1: an older, shorter /ext.bin is still read, these keep their defaults)
  uint8_t  devPhoneDrive = 0;    // 1 = driving from the phone (web UI / app) allowed. Off by default: not safe enough
  // Ride end (5.2.0, in the former padding: older /ext.bin files read as 0 = end with DISARM, no switch)
  uint8_t  rideEnd       = 0;    // RIDE_END_DISARM / _APP / _SWITCH / _BOARD
  uint8_t  chRideP1      = 0;    // switch that ends the ride: channel + 1 (0 = none)
  uint8_t  devPad[1]     = {0};
} ext;
#define EXT_SIZE_V51 offsetof(ExtConfig, devPhoneDrive)   // size of /ext.bin written by 5.1.0 and older

// ============================================================================
// PROFILE LIBRARY (/prof.bin): up to MAX_PROFILES profiles; slot[0..2] = profile of switch position 1..3.
// cfg.profiles / ext.prof above are only read once to migrate old settings.
// ============================================================================
#define PROF_MAGIC 0x4C545031          // "LTP1"

struct ProfileLib {
  uint32_t      magic   = PROF_MAGIC;
  uint8_t       count   = 3;
  uint8_t       slot[3] = {0, 1, 2};
  ProfileConfig cfg[MAX_PROFILES];
  ProfileExt    ext[MAX_PROFILES];
} lib;

// Values of a new profile (= the old default "P2")
static const ProfileConfig PROF_DEF_CFG = {"NEW PROFILE", 680, 550, 25, 25, 32};
static const ProfileExt    PROF_DEF_EXT = {0, 0, 64, 100, 0};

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
  ERR_LOOPBACK_FAIL = 8, // E08
  ERR_BOARD_ESTOP   = 9  // E09 Board-Notaus (KartLink-Watchdog oder Kill)
};

static const char *const ERR_SHORT[10] = {
  "OK", "Board timeout", "Board checksum", "Phone timeout", "RC failsafe",
  "Arm interlock", "Battery low", "Board temp", "Loopback", "Board E-stop"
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

  // KartLink v2 (Board-Zustand aus der Rueckmeldung)
  uint8_t  kSeq            = 0;      // naechste Sequenznummer
  uint16_t vlimRpm         = 0;      // gesendetes Tempolimit [U/min], 0 = aus
  uint8_t  boardState      = 0;      // KLS_*
  uint8_t  boardCause      = 0;
  uint8_t  boardAnom       = 0;
  uint8_t  boardErrL       = 0;
  uint8_t  boardErrR       = 0;
  uint8_t  boardSeqEcho    = 0;
  uint32_t armedSinceMs    = 0;      // Zeitpunkt des Scharfschaltens (Notaus-Freigabe pruefen)
  bool     armBlocked      = false;  // Kill / OTA / Board-Notaus noch nicht freigabebereit
} state;

static bool isArmed() {
  return (cfg.ctrlSource == SRC_RC) ? state.rcArmed : state.webArmed;
}

// Active slot = position of the profile switch (0..2), cfg.activeProfile
static uint8_t profIdx() {
  return (cfg.activeProfile > 2) ? 1 : cfg.activeProfile;
}

// Library index of the profile in a slot
static uint8_t slotProf(uint8_t s) {
  uint8_t p = lib.slot[s > 2 ? 1 : s];
  return (p < lib.count) ? p : 0;
}

static uint8_t activeProfNo() {
  return slotProf(profIdx());
}

static ProfileConfig &activeProf() {
  return lib.cfg[activeProfNo()];
}

static ProfileExt &activeExt() {
  return lib.ext[activeProfNo()];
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

// Hardware-UART2 (GPIO16 RX / GPIO17 TX): voll duplex, kein Bit-Fehler durch WLAN-Interrupts.
void initStmSerial(uint32_t baud) {
  stmSerial.end();
  stmSerial.setRxBufferSize(512);
  stmSerial.begin(baud, SERIAL_8N1, PIN_STM_RX, PIN_STM_TX);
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

// Control-task stall statistics (see controlTask)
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

// client < 0 = broadcast. Buffers are static (only called from loop()).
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

// ============================================================================
// PERSISTENTE LOGS (/logs/NNNNN.log, eine Datei pro Start, max. 64 KB je Datei)
// ============================================================================
// Ein Flash-Schreibvorgang haelt beim ESP32 BEIDE Kerne kurz an (bis ~50 ms, selten mehr) - waehrend
// der Fahrt koennte das den Board-Watchdog ausloesen. Deshalb: scharf -> Zeilen nur im RAM sammeln
// (64 KB, ~35 min Fahrdaten alle 2 s), geschrieben wird erst 2 s nach dem Entschaerfen.
// Zusaetzlich liegen die letzten 2 KB in RTC-Speicher, der einen Absturz/Watchdog-Reset uebersteht:
// nach so einem Reset landen sie als "last lines before the crash" in der neuen Datei.
// Aufraeumen: aelteste Dateien zuerst, sobald die Summe ueber ext.logMaxKb (bzw. 60 % des Dateisystems)
// liegt, ausserdem Dateien aelter als ext.logKeepDays (nur wenn die Uhrzeit bekannt ist - die schickt
// das Handy bei jedem Verbinden).
#define LOG_DIR           "/logs"
#define PL_BUF_SIZE       (64 * 1024)    // RAM log buffer: at most this much ...
#define PL_BUF_MIN        (8 * 1024)     // ... at least this much ...
#define PL_HEAP_KEEP      (56 * 1024)    // ... and this much heap stays free for the running system
#define PL_EVENT_RESERVE  4096           // so viel bleibt im Puffer immer fuer Ereignisse (Fahrdaten werden vorher verworfen)
#define PL_FILE_MAX       (64 * 1024)
#define PL_MAX_FILES      100
#define PL_TAIL_SIZE      2048
#define PL_TAIL_MAGIC     0x4C544149UL
#define PL_EPOCH_VALID    1577836800L    // 2020-01-01: kleinere Zeitstempel = Uhr war unbekannt

static char        *plBuf      = nullptr;
static size_t       plBufSize  = 0;
static volatile size_t plLen   = 0;
static uint32_t     plDropped  = 0;
static portMUX_TYPE plMux      = portMUX_INITIALIZER_UNLOCKED;
static uint32_t     plFileNo   = 1;
static uint32_t     plUsedKb   = 0;       // zuletzt gemessene Summe aller Log-Dateien
static volatile bool timeKnown = false;   // Uhrzeit vom Handy gesetzt
static int32_t      tzOffMin   = 0;       // Zeitzone des Handys [min]

RTC_NOINIT_ATTR uint32_t plTailMagic;
RTC_NOINIT_ATTR uint32_t plTailPos;
RTC_NOINIT_ATTR char     plTail[PL_TAIL_SIZE];

static volatile bool plReady = false;    // plInit() fertig (vorher den Absturz-Ringpuffer nicht anfassen)

static void plAppend(const char *s, size_t n, bool event) {
  if (n == 0 || !plReady) return;
  portENTER_CRITICAL(&plMux);
  if (plTailMagic != PL_TAIL_MAGIC || plTailPos >= PL_TAIL_SIZE) { plTailPos = 0; plTailMagic = PL_TAIL_MAGIC; }
  for (size_t i = 0; i < n; i++) {                        // Absturz-Ringpuffer (RTC)
    plTail[plTailPos] = s[i];
    plTailPos = (plTailPos + 1) % PL_TAIL_SIZE;
  }
  if (plBuf) {
    size_t lim = event ? plBufSize : plBufSize - PL_EVENT_RESERVE;
    if (plLen + n <= lim) { memcpy(plBuf + plLen, s, n); plLen += n; }
    else                  { plDropped++; }
  }
  portEXIT_CRITICAL(&plMux);
}

// "2026-12-09 14:03:12" wenn die Uhrzeit bekannt ist, sonst Laufzeit "+123.4s"
static void plStamp(char *b, size_t sz) {
  if (timeKnown) {
    time_t t = time(nullptr) + (time_t)tzOffMin * 60;
    struct tm tmv;
    gmtime_r(&t, &tmv);
    strftime(b, sz, "%Y-%m-%d %H:%M:%S", &tmv);
  } else {
    uint32_t ms = millis();
    snprintf(b, sz, "+%lu.%lus", (unsigned long)(ms / 1000UL), (unsigned long)((ms / 100UL) % 10UL));
  }
}

static uint32_t plFileNum(const char *name) {             // "00012.log" -> 12, sonst 0
  const char *b = strrchr(name, '/');
  b = b ? b + 1 : name;
  if (strlen(b) != 9 || strcmp(b + 5, ".log") != 0) return 0;
  for (int i = 0; i < 5; i++) if (b[i] < '0' || b[i] > '9') return 0;
  return (uint32_t)atol(b);
}

static void plPath(uint32_t no, char *b, size_t sz) {
  snprintf(b, sz, LOG_DIR "/%05lu.log", (unsigned long)no);
}

struct PlEntry { uint32_t no; uint32_t size; time_t mt; };
static PlEntry plList[PL_MAX_FILES + 20];

// Liest das Log-Verzeichnis, sortiert aufsteigend (aelteste zuerst). Rueckgabe: Anzahl, *total = Bytes.
static int plScan(uint32_t *total) {
  int n = 0;
  uint32_t sum = 0;
  File d = LittleFS.open(LOG_DIR);
  if (d && d.isDirectory()) {
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
      uint32_t no = plFileNum(f.name());
      if (no && n < (int)(sizeof(plList) / sizeof(plList[0]))) {
        plList[n].no = no; plList[n].size = (uint32_t)f.size(); plList[n].mt = f.getLastWrite();
        sum += plList[n].size;
        n++;
      }
      f.close();
    }
  }
  if (d) d.close();
  for (int i = 1; i < n; i++) {                           // Insertion-Sort nach Nummer
    PlEntry e = plList[i];
    int j = i - 1;
    while (j >= 0 && plList[j].no > e.no) { plList[j + 1] = plList[j]; j--; }
    plList[j + 1] = e;
  }
  if (total) *total = sum;
  plUsedKb = (sum + 1023) / 1024;
  return n;
}

static uint32_t plBudget() {
  uint32_t b  = (uint32_t)ext.logMaxKb * 1024UL;
  uint32_t fs = (uint32_t)(((uint64_t)LittleFS.totalBytes() * 45) / 100);   // the rest: settings + rides
  return (b < fs) ? b : fs;
}

// Loescht aelteste Dateien (nie die aktuelle), bis Groesse/Anzahl passen, und zu alte Dateien. all = alles.
static void plCleanup(bool all) {
  uint32_t total = 0;
  int n = plScan(&total);
  uint32_t budget = plBudget();
  time_t now = time(nullptr);
  int files = n, deleted = 0;
  for (int i = 0; i < n; i++) {
    bool cur  = (plList[i].no == plFileNo);
    bool old  = timeKnown && ext.logKeepDays > 0 && plList[i].mt > PL_EPOCH_VALID &&
                (now - plList[i].mt) > (time_t)ext.logKeepDays * 86400;
    bool over = (total > budget) || (files > PL_MAX_FILES);
    if (all || (!cur && (old || over))) {
      char p[24];
      plPath(plList[i].no, p, sizeof(p));
      if (LittleFS.remove(p)) { total -= plList[i].size; files--; deleted++; }
    }
  }
  plUsedKb = (total + 1023) / 1024;
  if (deleted && !all) {
    char line[64];
    int k = snprintf(line, sizeof(line), "--- %d old log file(s) deleted ---\n", deleted);
    plAppend(line, (size_t)k, true);
  }
}

// Schreibt den RAM-Puffer in die aktuelle Datei. Nur aus loop() und nur unscharf aufrufen.
static void plFlush() {
  static uint32_t lastCleanMs = 0;
  if (!plBuf) return;
  size_t n = plLen;                                        // [0, n) aendert sich nicht, angehaengt wird dahinter
  if (n == 0) return;
  char path[24];
  plPath(plFileNo, path, sizeof(path));
  File f = LittleFS.open(path, "a");
  size_t w = 0, sz = 0;
  if (f) {
    w  = f.write((const uint8_t *)plBuf, n);
    sz = f.size();
    f.close();
  }
  portENTER_CRITICAL(&plMux);
  memmove(plBuf, plBuf + n, plLen - n);                    // auch bei Fehler verwerfen (sonst bleibt er voll)
  plLen -= n;
  uint32_t dropped = plDropped;
  plDropped = 0;
  portEXIT_CRITICAL(&plMux);
  if (dropped) {
    char line[80];
    int k = snprintf(line, sizeof(line), "--- %lu line(s) dropped: RAM log buffer was full ---\n", (unsigned long)dropped);
    plAppend(line, (size_t)k, true);
  }
  bool rolled = (sz >= PL_FILE_MAX);
  if (rolled) plFileNo = (plFileNo >= 99999) ? 1 : plFileNo + 1;
  if (rolled || w != n || (millis() - lastCleanMs) > 60000UL) {
    lastCleanMs = millis();
    plCleanup(false);
  }
}

static void plClearAll() {
  portENTER_CRITICAL(&plMux);
  plLen = 0;
  plDropped = 0;
  portEXIT_CRITICAL(&plMux);
  plCleanup(true);
}

// Beim Start: Verzeichnis, naechste Dateinummer, RAM-Puffer, Absturz-Ringpuffer uebernehmen
static void plInit(bool afterCrash) {
  LittleFS.mkdir(LOG_DIR);
  uint32_t mx = 0;
  int n = plScan(nullptr);
  for (int i = 0; i < n; i++) if (plList[i].no > mx) mx = plList[i].no;
  plFileNo = (mx >= 99999) ? 1 : mx + 1;

  // Adaptive size: keep PL_HEAP_KEEP free for the running system (web page, WebSocket clients, BLE
  // messages). A fixed 64 KB left too little and made Bluetooth fail to start.
  size_t freeH = ESP.getFreeHeap();
  size_t blk   = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  size_t want  = freeH > PL_HEAP_KEEP ? freeH - PL_HEAP_KEEP : 0;
  if (want > PL_BUF_SIZE) want = PL_BUF_SIZE;
  if (want > blk) want = blk;
  want &= ~(size_t)1023;
  if (want < PL_BUF_MIN) want = PL_BUF_MIN;
  plBufSize = want;
  plBuf = (char *)malloc(plBufSize);
  if (!plBuf) { plBufSize = PL_BUF_MIN; plBuf = (char *)malloc(plBufSize); }
  if (!plBuf) plBufSize = 0;

  bool tailOk = (plTailMagic == PL_TAIL_MAGIC && plTailPos < PL_TAIL_SIZE);
  if (afterCrash && tailOk && plBuf) {
    static const char hdr[] = "--- last log lines before the crash (previous run) ---\n";
    static const char end[] = "--- end of previous run ---\n";
    memcpy(plBuf, hdr, sizeof(hdr) - 1);
    size_t len = sizeof(hdr) - 1;
    bool started = false;                                  // ab dem ersten vollstaendigen Zeilenanfang
    for (uint32_t i = 0; i < PL_TAIL_SIZE; i++) {
      char c = plTail[(plTailPos + i) % PL_TAIL_SIZE];
      if (!started) { if (c == '\n') started = true; continue; }
      if (c == '\0') continue;
      plBuf[len++] = c;
    }
    if (len > 0 && plBuf[len - 1] != '\n') plBuf[len++] = '\n';
    memcpy(plBuf + len, end, sizeof(end) - 1);
    len += sizeof(end) - 1;
    plLen = len;
  }
  plTailMagic = PL_TAIL_MAGIC;                             // Ringpuffer fuer diesen Lauf neu beginnen
  plTailPos   = 0;
  memset(plTail, 0, sizeof(plTail));
  plReady = true;
  plCleanup(false);
}

// Fahrdaten-Zeile (aus loop()): solange scharf oder in Bewegung
static void plRideData(uint32_t now) {
  static uint32_t last = 0;
  if (ext.logRideSec == 0) return;
  if (!(isArmed() || state.speedKmh > 0.5f)) return;
  if (now - last < (uint32_t)ext.logRideSec * 1000UL) return;
  last = now;
  char st[24], b[112];
  plStamp(st, sizeof(st));
  int n = snprintf(b, sizeof(b), "%s D %.1f %.2f %.1f %.0f %d %d %02X %u %u\n", st, state.speedKmh,
                   state.voltageV, state.ampTotal, state.boardTempC, state.outSpeed, state.outSteer,
                   state.boardState, linkStats.lq, state.activeErr);
  if (n > 0) plAppend(b, (size_t)((n < (int)sizeof(b)) ? n : (int)sizeof(b) - 1), false);
}

// Schreiben nur unscharf, 2 s nach dem Entschaerfen, dann hoechstens alle 5 s (oder wenn der Puffer halb voll ist)
static void plService(uint32_t now) {
  static uint32_t lastFlush = 0, disarmedAt = 0;
  static bool wasArmed = false;
  plRideData(now);
  if (isArmed()) { wasArmed = true; return; }
  if (wasArmed) { wasArmed = false; disarmedAt = now; }
  if (otaActive || (now - disarmedAt) < 2000) return;
  size_t len = plLen;
  if (len == 0) return;
  if ((now - lastFlush) < 5000 && len < plBufSize / 2) return;
  lastFlush = now;
  plFlush();
}

// klog only writes into the ring buffer - sending happens later in flushOutput().
// Called from the control task AND from loop(): the ring buffer is guarded by a spinlock
// (only for the short copy, the formatting happens outside). Also mirrored to USB (Serial0).
static void klog(const char *fmt, ...) {
  char tmp[LOG_LEN - 10];
  char line[LOG_LEN];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  int n = snprintf(line, sizeof(line), "[%lu] %s", (unsigned long)(millis() / 1000UL), tmp);
  portENTER_CRITICAL(&logMux);
  memcpy(logBuf[logSeq % LOG_LINES], line, sizeof(line));
  logSeq++;
  if (logCount < LOG_LINES) logCount++;
  portEXIT_CRITICAL(&logMux);
  if (n > 0 && Serial.availableForWrite() > n + 2) Serial.println(line);   // never blocks

  char st[24], pl[LOG_LEN + 28];                                          // persistent log (file)
  plStamp(st, sizeof(st));
  int m = snprintf(pl, sizeof(pl), "%s %s\n", st, tmp);
  if (m > 0) plAppend(pl, (size_t)((m < (int)sizeof(pl)) ? m : (int)sizeof(pl) - 1), true);
}

static void copyLogLine(uint32_t seq, char *dst) {
  portENTER_CRITICAL(&logMux);
  memcpy(dst, logBuf[seq % LOG_LINES], LOG_LEN);
  portEXIT_CRITICAL(&logMux);
  dst[LOG_LEN - 1] = '\0';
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
  if (!anyClient()) {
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
  static char line[LOG_LEN];
  while (budget--) {
    if (termQTail != termQHead) {
      if (!wsSendLine(termQClient[termQTail], "term", termQ[termQTail])) break;   // client busy -> later
      termQTail = (uint8_t)((termQTail + 1) % TERMQ_N);
    } else if (backlogClient >= 0 && backlogSeq < backlogEnd) {
      if (backlogSeq + LOG_LINES >= logSeq) {
        copyLogLine(backlogSeq, line);
        if (!wsSendLine(backlogClient, "log", line)) break;
      }
      backlogSeq++;
      if (backlogSeq >= backlogEnd) backlogClient = -1;
    } else if (logSentSeq < logSeq) {
      if (logSeq - logSentSeq > LOG_LINES) logSentSeq = logSeq - LOG_LINES;
      copyLogLine(logSentSeq, line);
      wsSendLine(-1, "log", line);
      logSentSeq++;
    } else {
      break;
    }
  }
}

// ============================================================================
// RIDE LOGGER (/rides): one ride = from ARM to DISARM (every arm starts a new ride).
// Summary list /rides/index.bin (newest RIDE_MAX_SUMMARY), speed trace /rides/<id>.bin (1 byte per second,
// km/h * 2) for the newest RIDE_MAX_FILES rides. Written only while disarmed (flash write stalls both cores).
// ============================================================================
struct RideSummary {
  uint32_t id;
  uint32_t startEpoch;   // 0 = clock unknown (phone never connected)
  uint32_t distM;
  uint16_t durS;
  uint16_t movS;         // time above 1 km/h
  uint16_t topKmh10;
  uint16_t avgKmh10;     // distance / moving time
  uint16_t samples;      // trace length [s]
  uint8_t  slot;         // profile slot at the start (0..2)
  uint8_t  profNo;       // library profile at the start
};

static RideSummary rideList[RIDE_MAX_SUMMARY];
static uint16_t    rideCount   = 0;
static uint32_t    rideNextId  = 1;
static uint8_t     rideTrace[RIDE_MAX_SEC];
static RideSummary rideCur;
static bool        rideOn      = false;      // ride running (armed)
static uint32_t    rideStartMs = 0, rideLastSampleMs = 0;
// A finished ride waits here until loop() writes it (flash writes only while disarmed). Own buffer, so re-arming
// right away starts the next ride without losing the last one. Control task fills it only while it is free.
static RideSummary   rideDone;
static uint8_t       rideDoneTrace[RIDE_MAX_SEC];
static volatile bool rideDoneQueued = false;
static uint16_t      rideDropped = 0;         // rides lost because the previous one was not written yet
static float       rideDistM   = 0.0f, rideMovS = 0.0f, rideTop = 0.0f;
static uint16_t    rideAllTop10 = 0;         // all-time top speed of the stored rides

static void ridePath(uint32_t id, char *b, size_t sz) { snprintf(b, sz, "/rides/%05lu.bin", (unsigned long)id); }

static void rideRecalcTop() {
  rideAllTop10 = 0;
  for (uint16_t i = 0; i < rideCount; i++) if (rideList[i].topKmh10 > rideAllTop10) rideAllTop10 = rideList[i].topKmh10;
}

// How a ride ends (ext.rideEnd). It always starts with ARM.
#define RIDE_END_DISARM 0      // every DISARM ends it
#define RIDE_END_APP    1      // END RIDE button in the app / on the web page
#define RIDE_END_SWITCH 2      // flipping a switch on the remote (ext.chRideP1)
#define RIDE_END_BOARD  3      // board switched off (no board data for 3 s while disarmed, or the ESP lost power too)
static volatile bool rideEndReq    = false;   // RIDE_END from the app / web page (works in every mode)
static bool          rideCkptDirty = false;   // running ride changed since the last checkpoint (/rides/cur.bin)
static float         rideArmedS    = 0.0f;    // ride time = armed time (pauses while disarmed do not count)

// Control task: hand the running ride over to loop() for writing
static void rideFinish() {
  rideOn = false;
  rideCkptDirty = false;
  if (rideCur.distM < RIDE_MIN_M) return;
  if (rideDoneQueued) { rideDropped++; return; }
  rideDone = rideCur;
  memcpy(rideDoneTrace, rideTrace, rideCur.samples);
  rideDoneQueued = true;
}

// Control task, every control cycle (20 ms with KartLink)
static void rideTick(uint32_t now, float dtSec) {
  static bool    wasArmed = false;
  static int8_t  swLast   = -1;
  bool armed = isArmed();
  if (armed && !rideOn) {                     // ARM starts a new ride
    memset(&rideCur, 0, sizeof(rideCur));
    rideCur.startEpoch = timeKnown ? (uint32_t)time(nullptr) : 0;
    rideCur.slot   = profIdx();
    rideCur.profNo = activeProfNo();
    rideDistM = 0.0f; rideMovS = 0.0f; rideTop = 0.0f; rideArmedS = 0.0f;
    rideStartMs = now; rideLastSampleMs = now;
    rideOn = true;
  }
  if (rideOn) {
    float v = state.speedKmh;
    if (dtSec > 0.0f && dtSec < 0.5f) {
      rideDistM += v / 3.6f * dtSec;
      if (v > 1.0f) rideMovS += dtSec;
      if (armed) rideArmedS += dtSec;
    }
    if (v > rideTop) rideTop = v;
    if (armed) {                              // speed trace only while armed (a long pause does not fill it)
      while ((now - rideLastSampleMs) >= 1000) {
        rideLastSampleMs += 1000;
        if (rideCur.samples < RIDE_MAX_SEC) rideTrace[rideCur.samples++] = (uint8_t)constrain(lroundf(v * 2.0f), 0L, 255L);
      }
    } else {
      rideLastSampleMs = now;
    }
    rideCur.distM    = (uint32_t)rideDistM;
    rideCur.durS     = (uint16_t)min(65535.0f, rideArmedS);
    rideCur.movS     = (uint16_t)min(65535.0f, rideMovS);
    rideCur.topKmh10 = (uint16_t)lroundf(rideTop * 10.0f);
    rideCur.avgKmh10 = (rideMovS > 1.0f) ? (uint16_t)lroundf(rideDistM / rideMovS * 36.0f) : 0;
    if (wasArmed && !armed) rideCkptDirty = true;            // checkpoint at every disarm (see rideService)
  }

  // ---- end of the ride ----
  bool swFlip = false;
  uint8_t ch = (ext.chRideP1 >= 1 && ext.chRideP1 <= 16) ? (uint8_t)(ext.chRideP1 - 1) : 255;
  if (ch != 255 && state.rcConnected) {
    int8_t s = chHigh(ch) ? 1 : 0;
    swFlip = (swLast >= 0 && s != swLast);
    swLast = s;
  } else {
    swLast = -1;                              // signal lost: re-learn the position, a failsafe value is no flip
  }
  bool end = rideEndReq;
  if (end) rideEndReq = false;               // cleared only when seen (set by loop(), read here)
  switch (ext.rideEnd) {
    case RIDE_END_APP:    break;
    case RIDE_END_SWITCH: end = end || swFlip; break;
    case RIDE_END_BOARD:  end = end || (!armed && state.stmRxFrames > 0 && (now - state.lastStmRxMs) > 3000); break;
    default:              end = end || !armed; break;
  }
  if (rideOn && end) rideFinish();            // still armed (button / switch): the next ride starts right away
  wasArmed = armed;
}

static void rideWriteIndex() {
  File f = LittleFS.open("/rides/index.bin", "w");
  if (!f) return;
  f.write((const uint8_t *)rideList, sizeof(RideSummary) * rideCount);
  f.close();
}

static void rideSave() {
  if (!rideDoneQueued) return;
  RideSummary r = rideDone;                 // the control task leaves rideDone alone while it is queued
  r.id = rideNextId++;
  char p[24];
  ridePath(r.id, p, sizeof(p));
  File f = LittleFS.open(p, "w");
  if (f) { f.write(rideDoneTrace, r.samples); f.close(); }
  rideDoneQueued = false;
  if (rideCount >= RIDE_MAX_SUMMARY) {                       // drop the oldest summary
    memmove(&rideList[0], &rideList[1], sizeof(RideSummary) * (RIDE_MAX_SUMMARY - 1));
    rideCount = RIDE_MAX_SUMMARY - 1;
  }
  rideList[rideCount++] = r;
  rideWriteIndex();
  if (r.id > RIDE_MAX_FILES) {                               // keep only the newest traces
    ridePath(r.id - RIDE_MAX_FILES, p, sizeof(p));
    if (LittleFS.exists(p)) LittleFS.remove(p);
  }
  rideRecalcTop();
  klog("Ride #%lu saved: %.2f km, %u s, top %.1f, avg %.1f km/h", (unsigned long)r.id, r.distM / 1000.0f, r.durS,
       r.topKmh10 / 10.0f, r.avgKmh10 / 10.0f);
}

// Checkpoint of the running ride (/rides/cur.bin = summary + trace). If the ESP loses power with the board
// (mode "board off", or a crash), the next boot stores it as a finished ride.
#define RIDE_CKPT "/rides/cur.bin"
static bool rideCkptOnFlash = false;

static void rideCheckpoint() {
  RideSummary r;
  {
    CtrlLock l;
    r = rideCur;                              // the trace below r.samples does not change any more
    rideCkptDirty = false;
  }
  File f = LittleFS.open(RIDE_CKPT, "w");
  if (!f) return;
  f.write((const uint8_t *)&r, sizeof(r));
  f.write(rideTrace, r.samples);
  f.close();
  rideCkptOnFlash = true;
}

// Boot: a checkpoint left over = the ride ended by switching off. Store it like any finished ride.
static void rideRecover() {
  File f = LittleFS.open(RIDE_CKPT, "r");
  if (!f) return;
  RideSummary r;
  bool ok = f.read((uint8_t *)&r, sizeof(r)) == sizeof(r) && r.samples <= RIDE_MAX_SEC &&
            f.read(rideDoneTrace, r.samples) == r.samples;
  f.close();
  LittleFS.remove(RIDE_CKPT);
  if (!ok || r.distM < RIDE_MIN_M) return;
  rideDone = r;
  rideDoneQueued = true;
  rideSave();
  klog("Ride from before the power-off stored (%.2f km)", r.distM / 1000.0f);
}

// loop(): write a finished ride right after disarming
static void rideService(uint32_t now) {
  (void)now;
  bool armed = isArmed();
  if (rideDoneQueued && !armed && plReady) {
    rideSave();
    if (rideCkptOnFlash) { LittleFS.remove(RIDE_CKPT); rideCkptOnFlash = false; }   // belonged to the saved ride
  }
  if (!armed && plReady && !rideDoneQueued) {
    if (rideOn && rideCkptDirty && ext.rideEnd != RIDE_END_DISARM) rideCheckpoint();
    else if (!rideOn && rideCkptOnFlash) { LittleFS.remove(RIDE_CKPT); rideCkptOnFlash = false; }
  }
  if (rideDropped) {
    klog("Ride logger: %u ride(s) not stored (re-armed before the previous ride was written)", rideDropped);
    rideDropped = 0;
  }
}

// ---- Ride names: /rides/names.bin, records {id, name}. Only written while disarmed. ----
#define RIDE_NAME_LEN 28
struct RideName { uint32_t id; char name[RIDE_NAME_LEN]; };

// Printable text only, no characters that break JSON or HTML; cut on a UTF-8 character boundary.
static void rideNameClean(const char *in, char *out) {
  size_t n = 0;
  for (const char *s = in; *s && n < RIDE_NAME_LEN - 1; s++) {
    uint8_t c = (uint8_t)*s;
    if (c < 0x20 || c == '"' || c == '\\' || c == '<' || c == '>' || c == '&') continue;
    out[n++] = (char)c;
  }
  while (n > 0 && ((uint8_t)out[n - 1] & 0xC0) == 0x80) n--;            // drop a cut multi-byte character
  if (n > 0 && ((uint8_t)out[n - 1] & 0xC0) == 0xC0) n--;
  out[n] = 0;
  while (n > 0 && out[n - 1] == ' ') out[--n] = 0;
}

static bool rideIdStored(uint32_t id) {
  for (uint16_t i = 0; i < rideCount; i++) if (rideList[i].id == id) return true;
  return false;
}

// Rename (empty name = back to the number). Rewrites the file and drops names of rides that are gone.
static const char *rideRename(uint32_t id, const char *name) {
  if (isArmed()) return "not while armed";
  if (!rideIdStored(id)) return "no such ride";
  File out = LittleFS.open("/rides/names.tmp", "w");       // streamed copy: no big buffer on the stack
  if (!out) return "file error";
  uint16_t n = 0;
  File in = LittleFS.open("/rides/names.bin", "r");
  if (in) {
    RideName rec;
    while (n < RIDE_MAX_SUMMARY && in.read((uint8_t *)&rec, sizeof(rec)) == sizeof(rec)) {
      if (rec.id != id && rideIdStored(rec.id)) { out.write((const uint8_t *)&rec, sizeof(rec)); n++; }
    }
    in.close();
  }
  RideName nr;
  memset(&nr, 0, sizeof(nr));
  nr.id = id;
  rideNameClean(name, nr.name);
  if (nr.name[0] && n < RIDE_MAX_SUMMARY) out.write((const uint8_t *)&nr, sizeof(nr));
  out.close();
  LittleFS.remove("/rides/names.bin");
  LittleFS.rename("/rides/names.tmp", "/rides/names.bin");
  return nullptr;
}

static void rideInit() {
  if (!LittleFS.exists("/rides")) LittleFS.mkdir("/rides");
  rideCount = 0;
  File f = LittleFS.open("/rides/index.bin", "r");
  if (f) {
    size_t n = f.size() / sizeof(RideSummary);
    if (n > RIDE_MAX_SUMMARY) n = RIDE_MAX_SUMMARY;
    rideCount = (uint16_t)(f.read((uint8_t *)rideList, n * sizeof(RideSummary)) / sizeof(RideSummary));
    f.close();
  }
  rideNextId = rideCount ? rideList[rideCount - 1].id + 1 : 1;
  rideRecalcTop();
  rideRecover();
}

static void rideClearAll() {
  File d = LittleFS.open("/rides");
  if (d && d.isDirectory()) {
    char names[RIDE_MAX_FILES + 8][24];
    uint8_t n = 0;
    File e = d.openNextFile();
    while (e && n < RIDE_MAX_FILES + 8) {
      snprintf(names[n++], 24, "/rides/%s", e.name());
      e.close();
      e = d.openNextFile();
    }
    d.close();
    for (uint8_t i = 0; i < n; i++) LittleFS.remove(names[i]);
  }
  rideCount = 0;
  rideAllTop10 = 0;
  klog("All rides deleted");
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
  while (crsfSerial.available() && maxRead--) {
    if (crsfIdx >= sizeof(crsfBuf)) crsfIdx = 0; // Sicherheitsnetz
    crsfBuf[crsfIdx++] = (uint8_t)crsfSerial.read();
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

  crsfSerial.write(pkt, sizeof(pkt));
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
  crsfSerial.write(pkt, sizeof(pkt));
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

static inline uint16_t klCrc16(const uint8_t *d, uint8_t len) {
  return crc16Normal(d, len, 0xFFFF, 0x1021, 0x0000);   // CRC-16/CCITT-FALSE, wie kl_crc16() im Board
}

void sendStmCommand(int16_t steer, int16_t speed) {
  if (cfg.pauseTx) return;

  if (cfg.protoMode == PROTO_KART) {
    // Jeder Befehl bekommt eine neue Sequenznummer. Das Board zaehlt fehlende, doppelte und kaputte
    // Befehle; 3 in Folge (scharf) = Notaus mit Vollbremsung. Unscharf wird immer 0 gesendet.
    bool armed = isArmed();
    KartCommand cmd;
    cmd.start   = KL_START;
    cmd.steer   = armed ? steer : 0;
    cmd.speed   = armed ? speed : 0;
    cmd.seq     = state.kSeq++;
    cmd.flags   = (armed ? KLF_ARMED : 0) | (state.killActive ? KLF_ESTOP : 0);
    cmd.vlimRpm = state.vlimRpm;
    cmd.crc     = klCrc16((const uint8_t *)&cmd, sizeof(KartCommand) - 2);
    stmSerial.write((const uint8_t *)&cmd, sizeof(KartCommand));
    lastStmTxMs = millis();
    return;
  }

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
  } else if (cfg.protoMode == PROTO_KART) {
    KartFeedback f;
    memcpy(&f, buf, sizeof(KartFeedback));
    o.checksum = f.crc;
    o.volt     = (f.batV / 100.0f) * cfg.voltCalib;
    o.aux      = f.temp;
    o.spdL     = f.speedL;
    o.spdR     = f.speedR;
    o.amp      = f.iBat / 100.0f;          // + Entladen / - Laden (Rekuperation)
    o.tempC    = f.temp / 10.0f;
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

  bool crcOk;
  if (cfg.protoMode == PROTO_KART) {
    state.lastCalcCrc = klCrc16(rxBuf, len - 2);
    crcOk = (state.lastCalcCrc == d.checksum);
  } else {
    crcOk = verifyStmChecksum(len, d.checksum);
  }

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

  if (cfg.protoMode == PROTO_KART) {
    KartFeedback f;
    memcpy(&f, rxBuf, sizeof(KartFeedback));
    state.boardState   = f.state;
    state.boardCause   = f.cause;
    state.boardAnom    = f.anomalies;
    state.boardErrL    = f.errL;
    state.boardErrR    = f.errR;
    state.boardSeqEcho = f.seqEcho;
  }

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
  // Befehle werden nur noch vom Steuer-Task im festen Takt gesendet (Hardware-UART ist voll duplex).
}

void pollStmUart() {
  uint32_t now = millis();
  const uint8_t expectedLen = (cfg.protoMode == PROTO_ROBO) ? sizeof(RoboFeedback)
                            : (cfg.protoMode == PROTO_KART) ? sizeof(KartFeedback) : sizeof(EferuFeedback);
  const uint16_t startFrame = (cfg.protoMode == PROTO_KART) ? KL_START : START_FRAME;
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
      if (startWord == startFrame) {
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

  // ---------------- Board-Notaus (KartLink) ----------------
  // Das Board hat selbst voll gebremst (3 Anomalien in Folge oder Kill). Der ESP entschaerft sofort;
  // neu scharf erst, wenn das Board "freigabebereit" meldet (100 saubere Frames) und der ARM-Schalter
  // aus -> ein gelegt wird (Gas 0). Genau diese Folge gibt das Board dann auch frei.
  static bool prevBoardEstop = false;
  bool kartProto  = (cfg.protoMode == PROTO_KART);
  bool stmAlive   = (state.stmRxFrames > 0) && ((now - state.lastStmRxMs) < STM_TIMEOUT_MS);
  bool boardEstop = kartProto && stmAlive && (state.boardState & KLS_ESTOP);
  if (boardEstop != prevBoardEstop) {
    prevBoardEstop = boardEstop;
    if (boardEstop) {
      klog("BOARD E-STOP: %s (%u anomalies) - disarmed",
           KL_CAUSE_NAME[state.boardCause < 5 ? state.boardCause : 0], state.boardAnom);
      state.rcArmed         = false;
      state.armSwitchWasLow = false;
      state.webArmed        = false;
      state.webLock         = true;
      state.outSpeed        = 0;
    } else {
      klog("Board E-stop released");
    }
  }
  bool armBlocked = killHigh || otaActive || (boardEstop && !(state.boardState & KLS_RELEASE_READY));
  state.armBlocked = armBlocked;

  // ---------------- ARM-Logik (RC) ----------------
  // Scharf schalten nur: verbunden + ARM-Schalter HIGH + vorher LOW gesehen + Gas = 0 + kein Kill
  // + kein Board-Notaus, der noch nicht freigegeben werden kann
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
  } else if (!state.rcArmed && armBlocked) {
    state.armSwitchWasLow = false;     // gesperrt: Schalter muss nach der Freigabe erneut aus -> ein
  } else if (!state.rcArmed && state.armSwitchWasLow && thrIsZero) {
    state.rcArmed       = true;
    state.lastActivityMs = now;
  }

  // Board gibt den Notaus nach dem Scharfschalten nicht frei (z.B. Link wieder gestoert) -> wieder aus.
  // (RC wird oben scharf, Web zwischen zwei Durchlaeufen -> Zeitpunkt hier an der Flanke merken.)
  if (isArmed() && !prevArmed) state.armedSinceMs = now;
  if (boardEstop && isArmed() && (now - state.armedSinceMs) > 500) {
    state.rcArmed         = false;
    state.armSwitchWasLow = false;
    state.webArmed        = false;
    state.webLock         = true;
    klog("Board E-stop not released - disarmed, arm again");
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
  // Only with KartLink v2: the board limits the torque on its own measured speed (no UART delay) and brakes
  // downhill through its regen limiter. With the original EFeru / RoboDurden firmware there is no limit
  // (the web page / app show the option greyed out with the reason).
  // Global on/off: web / app / terminal (ext.vlimOff) AND optionally an RC switch (HIGH = on).
  {
    static bool warnedProto = false;
    bool globalOn = (ext.vlimOff == 0);
    if (ext.chVlimP1 >= 1 && ext.chVlimP1 <= 16 && state.rcConnected) {
      globalOn = globalOn && chHigh(ext.chVlimP1 - 1);
    }
    if (globalOn != state.vlimGlobalOn) {
      state.vlimGlobalOn = globalOn;
      klog(globalOn ? "Speed limit ON" : "Speed limit OFF (all profiles)");
    }

    bool wanted = globalOn && pe.vLimKmh > 0;
    bool active = wanted && cfg.protoMode == PROTO_KART;
    state.vlimActive = active;
    if (wanted && !active && isArmed() && !warnedProto) {
      klog("Speed limit %u km/h NOT active: needs protocol KartLink v2", pe.vLimKmh);
      warnedProto = true;
    }
    if (!isArmed()) warnedProto = false;
    // km/h -> rpm of the wheel; the board approaches a lower limit gently by itself
    float circM = (cfg.wheelDiameterMm / 1000.0f) * 3.14159f;
    state.vlimRpm = active ? (uint16_t)constrain(lroundf(pe.vLimKmh * 1000.0f / 60.0f / circM), 1L, 2000L) : 0;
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
      state.armedSinceMs = now;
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
  } else if (boardEstop) {
    err = ERR_BOARD_ESTOP;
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

// Schreibt eine Kopie (unter der Sperre gezogen): der Steuer-Task kann cfg/ext waehrenddessen aendern.
// Hinweis: waehrend eines Flash-Schreibvorgangs stehen beim ESP32 beide Kerne kurz (Cache aus) ->
// nur unscharf speichern (Board-Watchdog ist dann aus).
static uint32_t lastProfHash = 0;

static void writeConfig() {
  static SystemConfig c;
  static ExtConfig    e;
  static ProfileLib   p;
  {
    CtrlLock l;
    cfg.magic = CFG_MAGIC;
    ext.magic = EXT_MAGIC;
    lib.magic = PROF_MAGIC;
    c = cfg;
    e = ext;
    p = lib;
  }
  uint32_t h1 = fnv1a(&c, sizeof(c));
  uint32_t h2 = fnv1a(&e, sizeof(e));
  uint32_t h3 = fnv1a(&p, sizeof(p));
  bool wrote = false;
  if (h1 != lastSavedHash && writeBlob("/cfg.bin", &c, sizeof(c)))  { lastSavedHash = h1; wrote = true; }
  if (h2 != lastExtHash   && writeBlob("/ext.bin", &e, sizeof(e)))  { lastExtHash   = h2; wrote = true; }
  if (h3 != lastProfHash  && writeBlob("/prof.bin", &p, sizeof(p))) { lastProfHash  = h3; wrote = true; }
  if (wrote) klog("Configuration saved");
}

static void handleConfigSave(uint32_t now) {
  if (!cfgDirty) return;
  if ((now - cfgDirtyMs) < 1000) return;
  if (isArmed()) return;
  cfgDirty = false;                 // vor dem Schreiben: eine Aenderung waehrenddessen wird erneut gespeichert
  writeConfig();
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
  if (cfg.protoMode > PROTO_KART)      cfg.protoMode = PROTO_KART;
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

}

// One library profile: limits as on the web page, start value never above the end value
static void sanitizeProfile(uint8_t i) {
  ProfileConfig &p = lib.cfg[i];
  ProfileExt    &e = lib.ext[i];
  p.name[sizeof(p.name) - 1] = '\0';
  if (p.name[0] == '\0') snprintf(p.name, sizeof(p.name), "PROFILE %u", i + 1);
  p.maxSpeed    = constrain(p.maxSpeed, (int16_t)50, (int16_t)MAX_DRIVE_VAL);
  p.maxSteer    = constrain(p.maxSteer, (int16_t)50, (int16_t)MAX_DRIVE_VAL);
  p.thrExpo     = constrain(p.thrExpo,   (uint8_t)0, (uint8_t)80);
  p.steerExpo   = constrain(p.steerExpo, (uint8_t)0, (uint8_t)80);
  p.rampStep    = constrain(p.rampStep, (uint16_t)2, (uint16_t)2000);
  e.startSpeed  = constrain(e.startSpeed, (int16_t)0, p.maxSpeed);
  e.startSteer  = constrain(e.startSteer, (int16_t)0, p.maxSteer);
  e.rampDown    = constrain(e.rampDown, (uint16_t)2, (uint16_t)4000);
  e.revLimitPct = constrain(e.revLimitPct, (uint8_t)10, (uint8_t)100);
  e.vLimKmh     = constrain(e.vLimKmh, (uint8_t)0, (uint8_t)60);
}

static void sanitizeLib() {
  if (lib.count < 1 || lib.count > MAX_PROFILES) lib.count = 3;
  for (uint8_t i = 0; i < lib.count; i++) sanitizeProfile(i);
  for (uint8_t s = 0; s < 3; s++) if (lib.slot[s] >= lib.count) lib.slot[s] = 0;
}

// Old settings (3 fixed profiles in /cfg.bin + /ext.bin) -> library with the same 3 profiles in the 3 slots
static void migrateProfiles() {
  lib = ProfileLib();
  for (uint8_t i = 0; i < 3; i++) {
    lib.cfg[i] = cfg.profiles[i];
    lib.ext[i] = ext.prof[i];
    lib.slot[i] = i;
  }
  lib.count = 3;
}

static void sanitizeExt() {
  ext.chKill  = sanitizeCh(ext.chKill,  true, 255);
  ext.chLimit = sanitizeCh(ext.chLimit, true, 255);
  ext.vlimOff  = ext.vlimOff ? 1 : 0;
  if (ext.chVlimP1 > 16) ext.chVlimP1 = 0;
  if (ext.rideEnd > 3) ext.rideEnd = 0;
  if (ext.chRideP1 > 16) ext.chRideP1 = 0;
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
  if (ext.logMaxKb == 0) ext.logMaxKb = 512;
  ext.logMaxKb   = constrain(ext.logMaxKb, (uint16_t)32, (uint16_t)2048);
  ext.logRideSec = constrain(ext.logRideSec, (uint8_t)0, (uint8_t)60);
  if (ext.apChannel < 1 || ext.apChannel > 13) ext.apChannel = 6;
  ext.devPhoneDrive = ext.devPhoneDrive ? 1 : 0;
  if (!ext.devPhoneDrive && cfg.ctrlSource == SRC_WEB) cfg.ctrlSource = SRC_RC;   // phone driving is a developer option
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
    size_t fs = f ? f.size() : 0;
    if (f && (fs == sizeof(ExtConfig) || fs == EXT_SIZE_V51)) {
      ExtConfig tmp;                                     // defaults for fields the older file does not have
      size_t n = f.read((uint8_t *)&tmp, fs);
      if (n == fs && tmp.magic == EXT_MAGIC) {
        ext = tmp;
      }
    }
    if (f) f.close();
  }
  bool libOk = false;
  if (LittleFS.exists("/prof.bin")) {
    File f = LittleFS.open("/prof.bin", "r");
    if (f && f.size() == sizeof(ProfileLib)) {
      static ProfileLib tmp;
      size_t n = f.read((uint8_t *)&tmp, sizeof(ProfileLib));
      if (n == sizeof(ProfileLib) && tmp.magic == PROF_MAGIC) { lib = tmp; libOk = true; }
    }
    if (f) f.close();
  }
  if (!libOk) migrateProfiles();
  sanitizeConfig();
  sanitizeExt();
  sanitizeLib();
  lastSavedHash = fnv1a(&cfg, sizeof(cfg));
  lastExtHash   = fnv1a(&ext, sizeof(ext));
  lastProfHash  = libOk ? fnv1a(&lib, sizeof(lib)) : 0;   // migrated -> written at the next save
  if (!libOk) markConfigDirty();
}

// ============================================================================
// GEMEINSAME AKTIONEN (WebSocket + Terminal)
// ============================================================================
static void setControlSource(uint8_t s) {
  if (s > 1) return;
  if (s == SRC_WEB && !ext.devPhoneDrive) {
    klog("Phone driving is off - enable it in the developer options first");
    return;
  }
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
  if (pm < 0 || pm > PROTO_KART || pm == cfg.protoMode) return;
  if (isArmed()) { klog("Protocol change rejected: ARMED"); return; }
  cfg.protoMode         = (uint8_t)pm;
  state.detectedCrcMode = (pm == PROTO_ROBO) ? 5 : (pm == PROTO_KART) ? 4 : 1;
  state.boardState      = 0;
  resetUartStats();
  markConfigDirty();
  klog("Protocol: %s", pm == PROTO_ROBO ? "RoboDurden" : (pm == PROTO_KART ? "KartLink v2" : "EFeru"));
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

// ESP32 kennt nur feste Stufen (wifi_power_t) -> naechste Stufe <= Wunschwert
static void applyTxPower(uint8_t dbm) {
  wifi_power_t p;
  if      (dbm >= 20) p = WIFI_POWER_19_5dBm;
  else if (dbm >= 19) p = WIFI_POWER_19dBm;
  else if (dbm >= 18) p = WIFI_POWER_18_5dBm;
  else if (dbm >= 17) p = WIFI_POWER_17dBm;
  else if (dbm >= 15) p = WIFI_POWER_15dBm;
  else if (dbm >= 13) p = WIFI_POWER_13dBm;
  else if (dbm >= 11) p = WIFI_POWER_11dBm;
  else if (dbm >= 8)  p = WIFI_POWER_8_5dBm;
  else if (dbm >= 7)  p = WIFI_POWER_7dBm;
  else                p = WIFI_POWER_5dBm;
  WiFi.setTxPower(p);
}

static void doReboot() {
  if (cfgDirty && !isArmed()) writeConfig();
  if (!isArmed()) { klog("Reboot requested"); plFlush(); }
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
  {"apch",     &ext.apChannel,        PT_U8,       1,   13},
  {"logkb",    &ext.logMaxKb,         PT_U16,      32,  2048},
  {"logdays",  &ext.logKeepDays,      PT_U8,       0,   255},
  {"logsec",   &ext.logRideSec,       PT_U8,       0,   60}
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

// Keys: p1.spd p1.str p1.spd0 p1.str0 p1.expo p1.sexpo p1.ramp p1.rampd p1.rev p1.vlim (p1..p3 = profile in slot 1..3)
static bool handleProfileKey(const char *key, const char *val) {
  if (key[0] != 'p' || key[1] < '1' || key[1] > '3' || key[2] != '.') return false;
  uint8_t i = key[1] - '1';
  const char *f = key + 3;
  ProfileConfig &p = lib.cfg[slotProf(i)];
  ProfileExt    &e = lib.ext[slotProf(i)];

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
  tprintf("  profile <1-3> (slot) | src rc|web | disarm | trip reset | rides [clear]");
  tprintf("  aux1 on|off | aux2 on|off");
  tprintf("  get [key] | set <key> <value> | save");
  tprintf("  factory confirm | reboot");
  tprintf("  crashlog [clear] | logs [clear]   (files: http://<ESP-IP>/logs)");
  tprintf("  logkb (max size KB) logdays (0 = keep) logsec (ride data interval, 0 = off)");
  tprintf("Keys: wheel vcal dead steerred trim tx crc baud proto");
  tprintf("  limitmin batwarn batcut batlimp idle aux1auto aux1inv aux2inv");
  tprintf("  vlimoff (1 = all speed limits off)  vlimch (RC switch CH 1-16, 0 = none)");
  tprintf("  txpow (Wi-Fi dBm 5-20, live)  apch (1-13, reboot)");
  tprintf("  ssid pass apssid appass (reboot needed)");
  tprintf("  devdrive (developer option: 1 = phone driving allowed, stand only!)");
  tprintf("  p1..p3 .spd .str .spd0 .str0 .expo .sexpo .ramp .rampd .rev .vlim(km/h, 0=off)  (profile in slot 1..3)");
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
  tprintf("slots: 1=#%u 2=#%u 3=#%u (active slot %u)", slotProf(0) + 1, slotProf(1) + 1, slotProf(2) + 1, profIdx() + 1);
  for (uint8_t i = 0; i < lib.count; i++) {
    ProfileConfig &p = lib.cfg[i];
    ProfileExt    &x = lib.ext[i];
    tprintf("#%u %s: spd=%d..%d str=%d..%d expo=%u/%u ramp=%u/%u rev=%u%% vlim=%ukm/h",
            i + 1, p.name, x.startSpeed, p.maxSpeed, x.startSteer, p.maxSteer,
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

static void broadcastConfig();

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
  if (!strcmp(key, "devdrive")) {
    if (isArmed()) { tprintf("Error: ARMED - disarm first"); return; }
    ext.devPhoneDrive = (atoi(val) == 1) ? 1 : 0;
    if (!ext.devPhoneDrive && cfg.ctrlSource == SRC_WEB) setControlSource(SRC_RC);
    markConfigDirty(); broadcastConfig();
    tprintf("devdrive = %u (phone driving %s)", ext.devPhoneDrive, ext.devPhoneDrive ? "allowed - stand only!" : "off");
    return;
  }
  if (!strcmp(key, "crc") && isArmed()) { tprintf("Error: ARMED - disarm first"); return; }
  if (handleProfileKey(key, val)) return;
  if (handleParam(key, val)) {
    if (!strcmp(key, "txpow")) applyTxPower(ext.wifiTxDbm);
    return;
  }
  tprintf("Unknown key: %s (help)", key);
}

// ---- persistent crash / reset log (/crash.log, survives reboots) ----
static const char *resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWER-ON";
    case ESP_RST_EXT:       return "EXT-RESET";
    case ESP_RST_SW:        return "SOFT-RESTART";
    case ESP_RST_PANIC:     return "PANIC (exception/abort)";
    case ESP_RST_INT_WDT:   return "INTERRUPT-WDT";
    case ESP_RST_TASK_WDT:  return "TASK-WDT";
    case ESP_RST_WDT:       return "OTHER-WDT";
    case ESP_RST_DEEPSLEEP: return "DEEP-SLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dip)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

static bool isCrashReset(esp_reset_reason_t r) {
  return r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT ||
         r == ESP_RST_WDT || r == ESP_RST_BROWNOUT || r == ESP_RST_UNKNOWN;
}

// ---- Crash breadcrumbs ----
// RTC_NOINIT memory survives a panic / watchdog / brownout reset (not a power-off). loop() and the
// control task write the uptime and the armed state into it; after a crash the values show
// what the kart was doing. The full panic backtrace is printed on USB (Serial0, 115200 baud):
// decode it with the "ESP Exception Decoder" of the Arduino IDE.
#define CRASH_MAGIC 0x4B435253UL
RTC_NOINIT_ATTR uint32_t rtcMagic;
RTC_NOINIT_ATTR uint32_t rtcUptimeS;
RTC_NOINIT_ATTR uint32_t rtcArmed;
RTC_NOINIT_ATTR uint32_t rtcSpeed10;   // km/h * 10
RTC_NOINIT_ATTR uint32_t rtcLoopMagic;  // CRASH_MAGIC when rtcLoopCount is valid
RTC_NOINIT_ATTR uint32_t rtcLoopCount;  // crashes in a row, each within 30 s after boot

// Safe mode: after 3 crashes in a row shortly after boot, start without Bluetooth and with low Wi-Fi power,
// so the kart stays reachable over Wi-Fi (web page, 'crashlog') instead of rebooting every second.
#define SAFE_MODE_CRASHES 3
static bool safeMode = false;

static void updateBootLoop(esp_reset_reason_t r) {
  if (rtcLoopMagic != CRASH_MAGIC) { rtcLoopMagic = CRASH_MAGIC; rtcLoopCount = 0; }
  bool early = (rtcMagic != CRASH_MAGIC) || rtcUptimeS < 30;   // no breadcrumb yet = died within 0.5 s
  if (isCrashReset(r) && early) rtcLoopCount++;
  else rtcLoopCount = 0;
  safeMode = rtcLoopCount >= SAFE_MODE_CRASHES;
}

static void updateBreadcrumbs() {
  rtcUptimeS = millis() / 1000UL;
  rtcArmed   = isArmed() ? 1 : 0;
  rtcSpeed10 = (uint32_t)(state.speedKmh * 10.0f);
  rtcMagic   = CRASH_MAGIC;
}

static void appendCrashLog(esp_reset_reason_t r) {
  bool crumbs = (rtcMagic == CRASH_MAGIC);
  uint32_t up = rtcUptimeS, armed = rtcArmed, spd = rtcSpeed10;
  rtcMagic = 0;                                        // consume, never log twice
  if (!isCrashReset(r)) return;                        // normal power-on / own reboots: not interesting

  char line[110];
  if (crumbs) {
    snprintf(line, sizeof(line), "%s after %lus, %s, %lu.%lu km/h\n", resetReasonName(r),
             (unsigned long)up, armed ? "ARMED" : "disarmed", (unsigned long)(spd / 10), (unsigned long)(spd % 10));
  } else {
    snprintf(line, sizeof(line), "%s\n", resetReasonName(r));
  }
  File f = LittleFS.open("/crash.log", "a");
  if (!f) return;
  if (f.size() > 1400) {                                // keep the file small
    f.close();
    LittleFS.remove("/crash.log");
    f = LittleFS.open("/crash.log", "a");
    if (!f) return;
  }
  f.print(line);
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
    tprintf("%s %s  ARM:%s  SRC:%s  P%u (%s)  ERR:E0%u (%s)", FW_NAME, FW_VERSION, isArmed() ? "YES" : "no",
            cfg.ctrlSource == SRC_RC ? "RC" : "WEB", cfg.activeProfile + 1, activeProf().name,
            state.activeErr, ERR_SHORT[state.activeErr]);
    tprintf("Battery %.2fV  Current %.2fA  %.0fW  Speed %.1f km/h", state.voltageV, state.ampTotal, state.powerW, state.speedKmh);
    tprintf("Trip %.2f km  Total %.1f km  Limit %u%%  Limp %s", state.tripKm,
            ext.totalKm + state.odoPendingKm, state.limitPct, state.limpActive ? "ON" : "off");
    tprintf("RC: %s LQ %u%% RSSI -%u  Board: %lu OK / %lu CRC",
            state.rcConnected ? "OK" : "LOST", linkStats.lq, linkStats.rssi1,
            (unsigned long)state.stmRxFrames, (unsigned long)state.stmChecksumErrs);
    tprintf("Heap %u (max block %u)  Uptime %lus", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
            (unsigned long)(millis() / 1000UL));
    tprintf("Reset: %s  Control stalls: %lu (max %lu ms)", resetReasonName(esp_reset_reason()),
            (unsigned long)stallCount, (unsigned long)maxStallMs);
    tprintf("WS dropped frames: %lu (interval %lu ms)  Min heap %u  Ctrl stack free %u",
            (unsigned long)wsDrops, (unsigned long)fastIntervalMs, (unsigned)minHeap,
            ctrlTaskHandle ? (unsigned)uxTaskGetStackHighWaterMark(ctrlTaskHandle) : 0U);
    tprintf("Wi-Fi: %u dBm, channel %u, %u client(s)", ext.wifiTxDbm, (unsigned)WiFi.channel(),
            (unsigned)WiFi.softAPgetStationNum());
#if ENABLE_BLE
    tprintf("Bluetooth: %s, MTU %u, %lu lines in, %lu messages out, %lu failed", !bleUp ? "OFF (did not start)" : bleConnected() ? "app connected" : "advertising",
            (unsigned)bleMtu, (unsigned long)bleRxLines, (unsigned long)bleTxMsgs, (unsigned long)bleTxFail);
#endif
    if (cfg.protoMode == PROTO_KART) {
      tprintf("Board: state 0x%02X%s%s  cause %s  anomalies %u  err L%u R%u  vlim %u rpm",
              state.boardState, (state.boardState & KLS_ESTOP) ? " E-STOP" : "",
              (state.boardState & KLS_RELEASE_READY) ? " (release ready)" : "",
              KL_CAUSE_NAME[state.boardCause < 5 ? state.boardCause : 0], state.boardAnom,
              state.boardErrL, state.boardErrR, state.vlimRpm);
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
      tprintf("STA: %s  IP %u.%u.%u.%u", cfg.staSsid, st[0], st[1], st[2], st[3]);   // IPAddress[] = uint8_t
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
    else { LittleFS.remove("/cfg.bin"); LittleFS.remove("/ext.bin"); LittleFS.remove("/prof.bin"); tprintf("Factory reset - rebooting..."); flushOutput(true); delay(200); ESP.restart(); }
  } else if (!strcmp(cmd, "reboot")) {
    if (isArmed()) tprintf("Error: ARMED");
    else { tprintf("Rebooting..."); flushOutput(true); doReboot(); }
  } else if (!strcmp(cmd, "crashlog")) {
    termCrashLog(!strcmp(a1, "clear"));
  } else if (!strcmp(cmd, "logs")) {
    if (!strcmp(a1, "clear")) {
      if (isArmed()) tprintf("Error: ARMED - disarm first");
      else { plClearAll(); tprintf("All log files deleted"); }
    } else {
      uint32_t total = 0;
      int n = plScan(&total);
      tprintf("Logs: %d file(s), %lu KB of max. %lu KB, current file %05lu.log", n, (unsigned long)((total + 1023) / 1024),
              (unsigned long)(plBudget() / 1024), (unsigned long)plFileNo);
      tprintf("RAM buffer %u of %u bytes (written after disarming), keep %u days, ride data every %u s",
              (unsigned)plLen, (unsigned)plBufSize, ext.logKeepDays, ext.logRideSec);
      tprintf("Clock: %s.  Files: open http://<ESP-IP>/logs", timeKnown ? "set from phone" : "unknown (times are uptime)");
    }
  } else if (!strcmp(cmd, "rides")) {
    if (!strcmp(a1, "clear")) {
      if (isArmed()) tprintf("Error: ARMED - disarm first");
      else { rideClearAll(); tprintf("All rides deleted"); }
    } else {
      tprintf("%u ride(s) stored, all-time top %.1f km/h%s", rideCount, rideAllTop10 / 10.0f, rideOn ? ", ride running" : "");
      for (int i = (int)rideCount - 1, k = 0; i >= 0 && k < 8; i--, k++) {
        const RideSummary &r = rideList[i];
        tprintf("#%lu  %.2f km  %u:%02u min  avg %.1f  top %.1f km/h", (unsigned long)r.id, r.distM / 1000.0f,
                r.durS / 60, r.durS % 60, r.avgKmh10 / 10.0f, r.topKmh10 / 10.0f);
      }
    }
  } else if (!strcmp(cmd, "clear")) {    // wird im Browser lokal ausgefuehrt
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
<title>LeTelemetryOS</title>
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

  nav { display: grid; grid-template-columns: repeat(6, 1fr); background: var(--surface); border-bottom: 1px solid var(--border); }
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

  /* not available right now: greyed out, the line below says why */
  .na { opacity: 0.38; pointer-events: none; filter: grayscale(1); }
  .why { font-size: 10.5px; color: var(--accent); padding: 3px 0 7px 18px; position: relative; line-height: 1.35; }
  .why::before { content: "\26A0"; position: absolute; left: 2px; top: 2px; }
  .btnrow { margin-top: 10px; display: flex; justify-content: flex-end; gap: 8px; flex-wrap: wrap; }
  .ride-row { display: grid; grid-template-columns: 1.7fr 1fr 1fr 1fr 1fr; gap: 6px; padding: 8px 4px; border-bottom: 1px solid var(--border); font: 11px var(--mono); cursor: pointer; }
  .ride-row.head { color: var(--muted); cursor: default; font-weight: 700; font-size: 10px; }
  .ride-row.sel { background: var(--surface2); box-shadow: inset 3px 0 0 var(--accent); }
  .ride-empty { color: var(--muted); font-size: 11px; padding: 10px 2px; }
</style></head>
<body>

<header>
  <div class="brand">Le<span>Telemetry</span>OS // v5.2</div>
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
  <button onclick="showTab('rides', 5, this)">RIDES</button>
  <button onclick="showTab('debug', 3, this)">DEBUG</button>
  <button onclick="showTab('term', 4, this)">TERMINAL</button>
</nav>

<main>
  <section id="errWindow" class="card">
    <div class="card-head">
      <span>DIAGNOSTICS / ERROR CODES (E00–E09)</span>
      <span id="errWinTag" class="mono">STANDBY</span>
    </div>
    <div class="err-grid" id="errList"></div>
  </section>

  <!-- ===================== DRIVE ===================== -->
  <div id="page-drive" class="page active">
    <div class="card" id="cardSrc" style="display:none">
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
        <div style="display:flex;gap:4px;" id="profBtns">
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

    <div class="card" id="cardPad" style="display:none">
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
      <div class="seg-group" id="vlBtns">
        <button id="vlOn" class="seg-btn" onclick="setVlim(1)">LIMIT ON</button>
        <button id="vlOff" class="seg-btn" onclick="setVlim(0)">LIMIT OFF</button>
      </div>
      <div class="hint">Switches the km/h limits of all profiles on or off (saved). The limit per profile is set under TUNING &rarr; EDIT PROFILE, an optional remote switch under CHANNELS &rarr; SAFETY. The board limits the torque itself (KartLink v2) and brakes downhill through its regen limiter.</div>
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
      <div class="hint" id="learnMsg">LEARN next to a function: tap it, then move that stick, flip the switch or press the button on the remote. The channel that moves is picked; SAVE MAPPING keeps it.</div>
    </div>

    <div class="card">
      <div class="card-head"><span>DRIVING FUNCTIONS</span></div>
      <div class="row"><span>Auto-switch to remote when connected</span><input type="checkbox" id="mAutoRc"></div>
      <div class="row"><span>Throttle</span><select id="mThr"></select></div>
      <div class="row"><span>Steering</span><select id="mSteer"></select></div>
      <div class="row"><span>Motor enable (ARM switch)</span><select id="mArm"></select></div>
      <div class="row"><span>Profile switch (3-position)</span><select id="mProf"></select></div>
      <div class="row"><span>Brake / hold</span><select id="mBrake"></select></div>
      <div class="row" id="rowRev"><span>Reverse switch</span><select id="mRev"></select></div>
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
      <div class="row"><span>Kill switch (locks instantly; KartLink: board E-stop = full brake)</span><select id="mKill"></select></div>
      <div class="row"><span>Speed limit (pot)</span><select id="mLim"></select></div>
      <div class="row" id="rowVlimCh"><span>km/h speed limit on/off (switch, HIGH = on)</span><select id="mVlim"></select></div>
      <div class="row"><span>Aux 1: Light (switch)</span><select id="mAux1"></select></div>
      <div class="row"><span>Aux 2: Horn (button)</span><select id="mAux2"></select></div>
      <div class="row"><span>Light on automatically when armed</span><input type="checkbox" id="aux1Auto"></div>
      <div class="row"><span>Aux 1 inverted (active LOW)</span><input type="checkbox" id="aux1Inv"></div>
      <div class="row"><span>Aux 2 inverted (active LOW)</span><input type="checkbox" id="aux2Inv"></div>
      <div class="hint">Aux 1 = GPIO25, Aux 2 = GPIO26 (ESP32). Switch loads only via MOSFET, optocoupler or relay (3.3 V, max. a few mA).</div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveRcMap()">SAVE MAPPING</button>
      </div>
    </div>
  </div>

  <!-- ===================== TUNING ===================== -->
  <div id="page-tuning" class="page">
    <div class="card">
      <div class="card-head"><span>PROFILE SWITCH</span><span class="mono" id="ptActive">ACTIVE: --</span></div>
      <div class="row" id="rowSl0"><span>Position 1 (P1)</span><select id="sl0" onchange="setSlot(0)"></select></div>
      <div class="row" id="rowSl1"><span>Position 2 (P2)</span><select id="sl1" onchange="setSlot(1)"></select></div>
      <div class="row" id="rowSl2"><span>Position 3 (P3)</span><select id="sl2" onchange="setSlot(2)"></select></div>
      <div class="hint" id="slHint">Up to 12 profiles. The 3-position profile switch on the remote (or the P1&ndash;P3 buttons on DRIVE) selects the profile assigned here.</div>
    </div>

    <div class="card">
      <div class="card-head"><span>EDIT PROFILE</span><select id="pSel" onchange="selectProfEdit(parseInt(this.value))"></select></div>
      <div class="row"><span>Name</span><input type="text" id="pName" maxlength="15" style="width:150px;"></div>
      <div class="row"><span>Throttle: start value</span><input type="number" id="pSpd0" min="0" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Throttle: end value (maximum)</span><input type="number" id="pSpd" min="50" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering: start value</span><input type="number" id="pStr0" min="0" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering: end value</span><input type="number" id="pStr" min="50" max="10000" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Throttle expo (%)</span><input type="number" id="pTe" min="0" max="80" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Steering expo (%)</span><input type="number" id="pSe" min="0" max="80" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row"><span>Acceleration (step per cycle)</span><input type="number" id="pRu" min="2" max="2000" style="width:90px;"></div>
      <div class="row"><span>Deceleration (step per cycle)</span><input type="number" id="pRd" min="2" max="4000" style="width:90px;"></div>
      <div class="row"><span>Reverse max (% of end value)</span><input type="number" id="pRv" min="10" max="100" style="width:90px;" oninput="drawCurves()"></div>
      <div class="row" id="rowPVl"><span>Speed limit (km/h, 0 = off)</span><input type="number" id="pVl" min="0" max="60" style="width:90px;"></div>
      <div class="hint">The start value is the minimum output as soon as the stick leaves the deadzone. It helps when the motor only spins up from a certain value. The curves show stick position &rarr; output; the white line is the live output (only when the edited profile is active). Values above 1000 are possible, but only useful if your board accepts them.</div>
      <div class="graph-label"><span>THROTTLE</span><span id="liveThr">--</span></div>
      <canvas id="curve" class="plot tall"></canvas>
      <div class="graph-label"><span>STEERING</span><span id="liveStr">--</span></div>
      <canvas id="curveStr" class="plot tall"></canvas>
      <div class="legend">
        <span><i style="background:#38bdf8"></i>STANDSTILL</span>
        <span><i style="background:#38bdf8;opacity:.4"></i>FULL THROTTLE (<span id="lgRed">-0</span>%)</span>
        <span><i style="background:#fff;opacity:.6"></i>LIVE</span>
      </div>
      <div class="btnrow">
        <button class="btn" id="btnProfNew" onclick="newProf()">NEW (COPY)</button>
        <button class="btn danger" id="btnProfDel" onclick="delProf()">DELETE</button>
        <button class="btn" onclick="exportProf()">EXPORT</button>
        <button class="btn" id="btnProfImp" onclick="$('fileProf').click()">IMPORT</button>
        <button class="btn primary" onclick="saveProf()">SAVE PROFILE</button>
      </div>
      <input type="file" id="fileProf" accept=".json,application/json" style="display:none" onchange="importFile(this, true)">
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
      <div class="row" id="rowLimMin"><span>Speed limit minimum at pot (%)</span><input type="number" id="tLimMin" min="5" max="100" style="width:90px;"></div>
      <div class="row"><span>Auto-lock when idle (min, 0 = off)</span><input type="number" id="tIdle" min="0" max="60" style="width:90px;"></div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;">
        <button class="btn primary" onclick="saveTuning()">SAVE</button>
      </div>
    </div>
  </div>

  <!-- ===================== DEBUG ===================== -->
  <div id="page-debug" class="page">
    <div class="card">
      <div class="card-head"><span>BOARD UART (GPIO16=RX, GPIO17=TX)</span></div>
      <div class="row" id="rowProto">
        <span>Firmware protocol</span>
        <select id="uProto" onchange="onProtoChange()">
          <option value="0">0: ROBODURDEN GEN2</option>
          <option value="1">1: EFERU FOC (original)</option>
          <option value="2" selected>2: KARTLINK V2 (own board FW, watchdog)</option>
        </select>
      </div>
      <div class="row" id="rowBaud">
        <span>UART baud rate</span>
        <select id="uBaud" onchange="sendUartCfg()">
          <option value="9600">9600</option>
          <option value="19200">19200 (RoboDurden)</option>
          <option value="38400">38400</option>
          <option value="57600">57600</option>
          <option value="115200" selected>115200 (EFeru / KartLink)</option>
          <option value="230400">230400</option>
        </select>
      </div>
      <div class="row" id="rowCrc">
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
      <div class="row" id="rowTx">
        <span>Send interval to board (ms)</span>
        <input type="number" id="uTxMs" min="10" max="100" value="25" style="width:85px;" onchange="sendUartCfg()">
      </div>
      <div class="row" id="rowIgn"><span>Ignore checksums</span><input type="checkbox" id="dIgnCrc" onchange="sendUartCfg()"></div>
      <div class="row" id="rowPause"><span>Pause sending to board</span><input type="checkbox" id="dPauseTx" onchange="sendUartCfg()"></div>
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
      <div class="row" id="rowLoop"><span>Pin loopback test (bridge GPIO16–GPIO17 required!)</span><button class="btn" onclick="sendAction('loopback')">TEST</button></div>
      <div class="row"><span>CRSF Chan / Stats / CRC errors</span><span class="mono" id="dCrsfStats">0 / 0 / 0</span></div>
      <div class="row"><span>Free heap / uptime</span><span class="mono" id="dSys">-- / --</span></div>
      <div class="row" id="rowUpd"><span>Update firmware via browser (.bin)</span><button class="btn" onclick="location.href='/update'">UPDATE</button></div>
      <div class="hint">Login: admin + AP password. In the Arduino IDE: Sketch &rarr; Export compiled binary.</div>
    </div>

    <div class="card">
      <div class="card-head"><span>DEVELOPER OPTIONS</span></div>
      <div class="row" id="rowDev"><span>Drive with the phone (web UI / app)</span><input type="checkbox" id="devDrive" onchange="setDevDrive(this)"></div>
      <div class="hint">&#9888; Not safe enough for normal use: Wi-Fi and Bluetooth can drop out or lag, and a phone has no real kill switch. Only for tests on a stand with the wheels in the air. When on, the DRIVE tab shows the control source and the touch pad.</div>
    </div>

    <div class="card">
      <div class="card-head"><span>SETTINGS BACKUP</span><span class="mono" id="fwInfo">--</span></div>
      <div class="row" id="rowExport"><span>Export all settings and profiles (.json)</span><button class="btn" onclick="exportAll()">EXPORT</button></div>
      <div class="row" id="rowImport"><span>Import settings file</span><button class="btn" onclick="$('fileAll').click()">IMPORT</button></div>
      <input type="file" id="fileAll" accept=".json,application/json" style="display:none" onchange="importFile(this, false)">
      <div class="hint">Wi-Fi names and passwords are not part of the file. Importing replaces all settings and the profile library; arm again afterwards.</div>
    </div>

    <div class="card">
      <div class="card-head"><span>LOG FILES (ESP FLASH)</span><span class="mono" id="logInfo">--</span></div>
      <div class="row"><span>Show / download log files</span><button class="btn" onclick="window.open('/logs','_blank')">OPEN</button></div>
      <div class="row"><span>Max. size of all logs (KB, 32–2048)</span><input type="number" id="lKb" min="32" max="2048" style="width:90px;"></div>
      <div class="row"><span>Delete logs older than (days, 0 = never)</span><input type="number" id="lDays" min="0" max="255" style="width:80px;"></div>
      <div class="row"><span>Ride data every (s, 0 = events only)</span><input type="number" id="lSec" min="0" max="60" style="width:80px;"></div>
      <div style="margin-top:10px;display:flex;justify-content:flex-end;"><button class="btn primary" onclick="saveLog()">SAVE</button></div>
      <div class="hint">While armed, lines are collected in RAM and written 2 s after disarming (a flash write pauses the ESP32 for a moment). When the size limit is reached, the oldest files are deleted first. The age limit needs the clock - it is taken from the phone on every connect. After a crash the last lines before it are saved too.</div>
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
        <button class="btn danger" id="btnReboot" onclick="sendAction('reboot')">REBOOT ESP</button>
        <div style="display:flex;gap:8px;">
          <button class="btn" onclick="saveAp()">SAVE OWN NETWORK</button>
          <button class="btn primary" onclick="saveWifi()">SAVE ROUTER</button>
        </div>
      </div>
      <div class="hint">Wi-Fi changes apply after a reboot.</div>
    </div>
  </div>

  <!-- ===================== RIDES ===================== -->
  <div id="page-rides" class="page">
    <div class="card">
      <div class="card-head"><span>CURRENT RIDE</span><span><button class="btn" id="rEndBtn" style="display:none" onclick="rideEndNow()">END RIDE</button> <span class="mono" id="rNowTag">NOT ARMED</span></span></div>
      <div class="kpi-grid">
        <div class="kpi"><div class="kpi-label">DISTANCE</div><div class="kpi-val" id="rNowDist">0.00</div><div class="kpi-sub">KM</div></div>
        <div class="kpi"><div class="kpi-label">TIME</div><div class="kpi-val" id="rNowTime">0:00</div><div class="kpi-sub">MIN</div></div>
        <div class="kpi"><div class="kpi-label">AVERAGE</div><div class="kpi-val" id="rNowAvg">0.0</div><div class="kpi-sub">KM/H (MOVING)</div></div>
        <div class="kpi"><div class="kpi-label">TOP</div><div class="kpi-val" id="rNowTop">0.0</div><div class="kpi-sub">KM/H</div></div>
      </div>
      <div class="graph-label"><span>SPEED (LIVE, 1 VALUE / S)</span><span id="rLiveNow">--</span></div>
      <canvas id="rideLive" class="plot tall"></canvas>
    </div>

    <div class="card">
      <div class="card-head"><span>ALL RIDES</span><button class="btn" onclick="ridesRefresh()">REFRESH</button></div>
      <div class="kpi-grid">
        <div class="kpi"><div class="kpi-label">TOP SPEED</div><div class="kpi-val" id="rAllTop">0.0</div><div class="kpi-sub">KM/H ALL-TIME</div></div>
        <div class="kpi"><div class="kpi-label">RIDES</div><div class="kpi-val" id="rAllN">0</div><div class="kpi-sub">STORED</div></div>
        <div class="kpi"><div class="kpi-label">DISTANCE</div><div class="kpi-val" id="rAllKm">0.0</div><div class="kpi-sub">KM (STORED RIDES)</div></div>
        <div class="kpi"><div class="kpi-label">AVERAGE</div><div class="kpi-val" id="rAllAvg">0.0</div><div class="kpi-sub">KM/H (MOVING)</div></div>
      </div>
      <div style="margin-top:10px;" id="rideList"><div class="ride-empty">No rides yet.</div></div>
    </div>

    <div class="card" id="rideDetail" style="display:none">
      <div class="card-head"><span id="rdTitle">RIDE</span><span><button class="btn" onclick="rideRename()">RENAME</button> <button class="btn" onclick="rideExport()">EXPORT</button></span></div>
      <div class="hint mono" id="rdInfo">--</div>
      <canvas id="rideChart" class="plot tall"></canvas>
      <div class="legend"><span><i style="background:#38bdf8"></i>SPEED</span><span><i style="background:#f59e0b"></i>AVERAGE</span><span><i style="background:#ef4444"></i>TOP</span></div>
    </div>

    <div class="card">
      <div class="card-head"><span>RIDE START / END</span></div>
      <div class="row"><span>A ride ends with</span><select id="rEndMode" onchange="rideCfgUi()">
        <option value="0">DISARM</option><option value="1">END RIDE button (app / web)</option>
        <option value="2">Switch on the remote</option><option value="3">Board switched off</option></select></div>
      <div class="row" id="rowRideCh"><span>Switch (flip it = end the ride)</span><select id="mRideCh"></select></div>
      <div class="row"><span></span><button class="btn primary" onclick="rideCfgSave()">SAVE</button></div>
      <div class="hint" id="rEndHint"></div>
    </div>

    <div class="card">
      <div class="card-head"><span>STORAGE</span></div>
      <div class="row" id="rowRideClr"><span>Delete all stored rides</span><button class="btn danger" onclick="ridesClear()">DELETE ALL</button></div>
      <div class="hint">A ride starts with ARM and ends as chosen above; its time counts only while armed. Rides shorter than 5 m are not stored. The newest 100 rides keep their summary and name, the newest 20 also the speed graph (up to 1 h). EXPORT saves a ride as a file the Android app can import. GPS routes and the map are in the Android app: a browser only gives a page its location over HTTPS, and the kart page is plain HTTP.</div>
    </div>
  </div>

  <!-- ===================== TERMINAL ===================== -->  <div id="page-term" class="page">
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
  "E08: PIN LOOPBACK TEST FAILED",
  "E09: BOARD E-STOP (FULL BRAKE) - ARM OFF -> ON TO RELEASE"
];
const KL_CAUSE = ['-', 'LINK GAP', 'BROKEN FRAME', 'SEQUENCE ERROR', 'KILL SWITCH'];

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

let profData = [[320,350,0,0,35,30,18,36,100,0],[680,550,0,0,25,25,32,64,100,0],[1000,750,0,0,15,20,55,110,100,0]];
let profNames = ['ECO / INDOOR', 'STREET SPORT', 'TRACK MAX'], slots = [0, 1, 2], profMax = 12;
let editIdx = 1, profInit = false, activeProfNow = 1, profSelectLast = false;
let cfgCur = null, liveRc = 0, liveBoard = 0, liveSrc = -1, lastAvailKey = '';
let rideOnNow = false, rideLive = [], rideSel = 0, rideTrace = [], ridesData = [], ridesInit = false;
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

  { let h = '<option value="255">NONE</option>'; for (let i = 0; i < 16; i++) h += `<option value="${i}">CH ${i+1}</option>`; $('mRideCh').innerHTML = h; }
  const optional = ['mProf','mBrake','mRev','mKill','mLim','mVlim','mAux1','mAux2'];
  ['mThr','mSteer','mArm'].concat(optional).forEach(id => {
    let h = optional.indexOf(id) >= 0 ? '<option value="255">DISABLED</option>' : '';
    for (let i = 0; i < 16; i++) h += `<option value="${i}">CH ${i+1}</option>`;
    $(id).innerHTML = h;
    // LEARN button next to every channel choice
    const sel = $(id), w = document.createElement('div'), b = document.createElement('button');
    w.style.cssText = 'display:flex;gap:6px;align-items:center';
    sel.parentNode.insertBefore(w, sel); w.appendChild(sel);
    b.className = 'btn'; b.id = 'L_' + id; b.textContent = 'LEARN'; b.onclick = () => learnCh(id);
    w.appendChild(b);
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
  window.addEventListener('resize', () => { drawChart(); drawCurves(); drawRideLive(); drawRideChart(); });
  setInterval(sampleRideLive, 1000);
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
  if (name === 'rides') { if (!ridesInit) { ridesInit = true; ridesRefresh(); } drawRideLive(); drawRideChart(); }
}

/* ---------------- WebSocket ---------------- */
function connectWs() {
  ws = new WebSocket('ws://' + location.hostname + ':81/');
  ws.onopen = () => {
    setBadge('bWs', 'WS: OK', 'ok');
    $('termOut').innerHTML = '';
    ws.send('TIME:' + Math.floor(Date.now() / 1000) + ',' + (-new Date().getTimezoneOffset()));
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
      case 'rides': applyRides(d); break;
      case 'ride': applyRideTrace(d); break;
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
  const bs = d.bs || 0;
  setBadge('bArm', (bs & 1) ? ((bs & 0x20) ? 'E-STOP: ARM OFF/ON' : 'E-STOP') : (d.k ? 'KILL' : (d.a ? 'ARMED' : 'LOCKED')),
           ((bs & 1) || d.k || d.a) ? 'err' : '');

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
    updateProfButtons();
  }
  activeProfNow = slots[d.p] !== undefined ? slots[d.p] : d.p;
  const pd = profData[activeProfNow] || profData[0];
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
  const errKey = d.e * 64 + (d.e === 9 ? (d.bc || 0) * 2 + ((bs & 0x20) ? 1 : 0) : 0);
  if (show === 'block' && errKey !== lastErrShown) {
    lastErrShown = errKey;
    let tag = hasFault ? `ACTIVE: E0${d.e}` : 'MANUAL';
    if (d.e === 9) tag += ` (${KL_CAUSE[d.bc] || '?'}${(bs & 0x20) ? ', READY: ARM OFF -> ON' : ', WAIT FOR CLEAN LINK'})`;
    setText('errWinTag', tag);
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
  liveRc = d.r ? 1 : 0; liveBoard = d.b ? 1 : 0; liveSrc = d.s;
  updateAvail();
  kick();
}

// Slow frame (~4/s): values that change rarely
function setVlim(on) { send('VLIM_ON:' + on); }

function updateSlowTelemetry(d) {
  if (d.vg !== undefined) {
    setText('vlimTxt', !d.vg ? 'OFF' : (d.vl ? `ACTIVE: ${d.vl} KM/H` : 'ON (NO LIMIT IN THIS PROFILE)'));
  }
  if (d.proto !== proto) { proto = d.proto; setText('kTempSub', proto === 0 ? 'TOTAL CURRENT (A)' : 'BOARD TEMP (°C)'); }
  if (d.lu !== undefined) setText('logInfo', `${d.lu} / ${d.lb} KB, RAM ${d.lr}%`);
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
  if (d.ro !== undefined) updateRideNow(d);
  updateAvail();
}

/* ---------------- Channel learning ----------------
   LEARN, then move the stick / flip the switch / press the button: the channel that changed most from the moment
   LEARN was tapped (at least 300 us) is selected. Only the selection changes - SAVE MAPPING stores it. */
let lastCh = null, learnId = null, learnBase = null, learnT0 = 0;
function learnMsg(t, color) { const e = $('learnMsg'); e.textContent = t; e.style.color = color || ''; }
function learnEnd() { if (learnId) $('L_' + learnId).textContent = 'LEARN'; learnId = null; }
function learnCh(id) {
  if (learnId === id) { learnEnd(); learnMsg('Learning cancelled.'); return; }
  learnEnd();
  if ($(id).disabled) { learnMsg('This function is not available right now (see the reason next to it).', '#f87171'); return; }
  if (liveArmed) { learnMsg('Disarm first - moving the sticks while armed would drive the kart.', '#f87171'); return; }
  if (!lastCh || !liveRc) { learnMsg('No signal from the remote - switch it on and wait for ELRS OK.', '#f87171'); return; }
  learnId = id; learnBase = lastCh.slice(); learnT0 = Date.now();
  $('L_' + id).textContent = 'MOVE IT';
  learnMsg('Now move the stick, flip the switch or press the button for this function (10 s) ...', '#f59e0b');
}
function learnCheck(ch) {
  if (!learnId) return;
  if (liveArmed) { learnEnd(); learnMsg('Armed - learning stopped.', '#f87171'); return; }
  let best = -1, bd = 0;
  for (let i = 0; i < 16; i++) { const dd = Math.abs(ch[i] - learnBase[i]); if (dd > bd) { bd = dd; best = i; } }
  if (bd >= 300) {
    const sel = $(learnId);
    sel.value = String(best);
    learnEnd();
    sel.style.outline = '2px solid #4ade80'; setTimeout(() => sel.style.outline = '', 2500);
    learnMsg(`CH ${best + 1} selected - press SAVE MAPPING to keep it.`, '#4ade80');
  } else if (Date.now() - learnT0 > 10000) {
    learnEnd();
    learnMsg('Nothing moved far enough - try again and move it all the way.', '#f87171');
  }
}

function updateDebugTelemetry(d) {
  if (d.ch) {
    lastCh = d.ch.slice();
    learnCheck(d.ch);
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
  if (c.rideEnd !== undefined) { $('rEndMode').value = c.rideEnd; $('mRideCh').value = c.chRide; rideCfgUi(); }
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
  if (c.logKb !== undefined) { $('lKb').value = c.logKb; $('lDays').value = c.logDays; $('lSec').value = c.logSec; }
  setText('wIp', c.staIp ? 'STA: ' + c.staIp : 'STA: --');
  if (c.fw) setText('fwInfo', 'FW ' + c.fw);
  cfgCur = c;
  lastAvailKey = '';
  updateAvail();
  if (curTab === 'tuning') drawCurves();
}

/* ---------------- Profile (Start/Ende/Expo) ---------------- */
// Profile library: d.p = [[name, spd, str, spd0, str0, te, se, ru, rd, rv, vl], ...], d.sl = library index per switch position
function applyProfiles(d) {
  const oldCount = profData.length;
  profNames = d.p.map(a => a[0]);
  profData  = d.p.map(a => a.slice(1));
  slots     = d.sl || [0, 1, 2];
  profMax   = d.max || 12;
  if (!profInit) { editIdx = slots[d.act] || 0; profInit = true; }
  if (profSelectLast && profData.length > oldCount) editIdx = profData.length - 1;
  profSelectLast = false;
  if (editIdx >= profData.length) editIdx = profData.length - 1;
  const opts = profNames.map((n, i) => `<option value="${i}">#${i + 1} ${escHtml(n)}</option>`).join('');
  ['pSel', 'sl0', 'sl1', 'sl2'].forEach(id => { $(id).innerHTML = opts; });
  for (let s = 0; s < 3; s++) $('sl' + s).value = slots[s];
  lastProf = -1;
  updateProfButtons();
  fillProf();
  lastAvailKey = '';
  updateAvail();
}

function escHtml(t) { return String(t).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c])); }

// DRIVE buttons P1..P3 show the name of the profile in that switch position
function updateProfButtons() {
  for (let i = 0; i < 3; i++) {
    const b = el('prof' + i);
    const nm = (profNames[slots[i]] || '').split(' ')[0].slice(0, 9);
    const t = `P${i + 1} ${nm}`;
    if (b.textContent !== t) b.textContent = t;
    b.classList.toggle('primary', lastProf === i);
  }
  if (lastProf >= 0) setText('ptActive', `ACTIVE: P${lastProf + 1} = ${profNames[slots[lastProf]] || '?'}`);
}

function selectProfEdit(i) { editIdx = i; fillProf(); updateAvail(); }

function fillProf() {
  const p = profData[editIdx];
  if (!p) return;
  $('pSel').value = editIdx;
  $('pName').value = profNames[editIdx] || '';
  $('pSpd').value = p[0];  $('pStr').value = p[1];
  $('pSpd0').value = p[2]; $('pStr0').value = p[3];
  $('pTe').value = p[4];   $('pSe').value = p[5];
  $('pRu').value = p[6];   $('pRd').value = p[7];
  $('pRv').value = p[8];
  $('pVl').value = (p.length > 9) ? p[9] : 0;
  drawCurves();
}

function readProf() {
  const n = id => parseInt($(id).value) || 0;
  return { spd: n('pSpd'), str: n('pStr'), spd0: n('pSpd0'), str0: n('pStr0'), te: n('pTe'), se: n('pSe'), ru: n('pRu'), rd: n('pRd'), rv: n('pRv'), vl: Math.max(0, Math.min(60, n('pVl'))) };
}

function saveProf() {
  const p = readProf();
  const nm = $('pName').value.trim().replace(/[|"\\]/g, '').slice(0, 15);
  if (nm && nm !== profNames[editIdx]) send(`PROF_NAME:${editIdx}|${nm}`);
  send(`SAVE_PROF:${editIdx},${p.spd},${p.str},${p.spd0},${p.str0},${p.te},${p.se},${p.ru},${p.rd},${p.rv},${p.vl}`);
}

function setSlot(s) { send(`PROF_SLOT:${s},${$('sl' + s).value}`); }
function newProf() { profSelectLast = true; send(`PROF_ADD:${editIdx}`); }
function delProf() {
  if (confirm(`Delete profile "${profNames[editIdx]}"?`)) send(`PROF_DEL:${editIdx}`);
}

function profToObj(i) {
  const p = profData[i];
  return { name: profNames[i], spd: p[0], str: p[1], spd0: p[2], str0: p[3], expo: p[4], sexpo: p[5], ramp: p[6], rampd: p[7], rev: p[8], vlim: p[9] || 0 };
}

function downloadJson(obj, name) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 2)], { type: 'application/json' }));
  a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}

function exportProf() {
  const nm = (profNames[editIdx] || 'profile').replace(/[^A-Za-z0-9_-]+/g, '_');
  downloadJson({ app: 'LeTelemetryOS', kind: 'profile', profiles: [profToObj(editIdx)] }, `LeTelemetryOS_profile_${nm}.json`);
}

function exportAll() { location.href = '/export.json'; }

// Reads a .json file: profile files are added to the library, settings files replace everything
function importFile(inp, profOnly) {
  const file = inp.files && inp.files[0];
  inp.value = '';
  if (!file) return;
  const r = new FileReader();
  r.onload = () => {
    let o;
    try { o = JSON.parse(r.result); } catch (e) { alert('Not a valid JSON file.'); return; }
    if (!o || (o.app !== 'LeTelemetryOS' && o.app !== 'KART OS')) { alert('This is not a LeTelemetryOS file.'); return; }
    if (profOnly || o.kind === 'profile') {
      if (!Array.isArray(o.profiles) || !o.profiles.length) { alert('The file contains no profiles.'); return; }
      if (profData.length + o.profiles.length > profMax) alert(`Only ${profMax - profData.length} more profile(s) fit (max. ${profMax}).`);
      profSelectLast = true;
      send('PROF_IMPORT:' + JSON.stringify({ profiles: o.profiles }));
    } else {
      if (!confirm('Replace ALL settings and profiles with this file?')) return;
      send('IMPORT:' + JSON.stringify(o));
    }
  };
  r.readAsText(file);
}

/* ---------------- Availability: greyed out + reason line ---------------- */
// target gets class "na"; a ".why" line directly after it says why (always visible while greyed out)
function setNA(id, reason, noWhy) {
  const t = el(id);
  if (!t) return;
  t.classList.toggle('na', !!reason);
  const anchor = t.closest('.card-head, .btnrow') || t;      // inside a header / button row: line below it
  let w = document.querySelector(`.why[data-for="${id}"]`);
  if (reason && !noWhy) {
    if (!w) { w = document.createElement('div'); w.className = 'why'; w.dataset.for = id; anchor.after(w); }
    if (w.textContent !== reason) w.textContent = reason;
  } else if (w) {
    w.remove();
  }
}

function updateAvail() {
  if (!cfgCur) return;
  const c = cfgCur, armed = liveArmed;
  const key = [proto, armed, liveBoard, liveSrc, liveRc, editIdx, slots.join(), profData.length, c.chProf, c.bidir, c.chLim, c.dev].join('|');
  if (key === lastAvailKey) return;
  lastAvailKey = key;
  const pr = proto >= 0 ? proto : c.proto;
  const KL = pr === 2;
  const ARMED = armed ? 'Not while the motors are armed - disarm first.' : '';

  // speed limit: only the KartLink v2 board limits the speed
  const vlWhy = KL ? '' : 'Only with protocol KartLink v2 (DEBUG \u2192 BOARD UART). The original EFeru / RoboDurden firmware cannot limit the speed.';
  setNA('vlBtns', vlWhy);
  setNA('rowPVl', vlWhy);
  setNA('rowVlimCh', vlWhy);

  // board UART: KartLink has its own CRC and a fixed 20 ms frame
  setNA('rowProto', ARMED);
  setNA('rowBaud', ARMED);
  setNA('rowCrc', ARMED || (KL ? 'KartLink v2 always uses its own CRC16 (CCITT-FALSE).' : ''));
  setNA('rowTx', ARMED || (KL ? 'KartLink v2 sends a frame every 20 ms (fixed, the board watchdog expects it).' : ''));
  setNA('rowIgn', ARMED || (KL ? 'Not with KartLink v2 - the board rejects every broken frame by itself.' : ''));
  setNA('rowPause', ARMED || (KL ? 'Not with KartLink v2 - the board would stop with an E-stop (link gap).' : ''));
  setNA('rowLoop', ARMED);
  setNA('rowUpd', ARMED);
  setNA('rowImport', ARMED);
  setNA('rowRideClr', ARMED);
  setNA('btnReboot', ARMED, true);

  // phone control: developer option, hidden unless switched on
  const dev = c.dev === 1;
  $('cardSrc').style.display = dev ? '' : 'none';
  $('cardPad').style.display = dev ? '' : 'none';
  $('devDrive').checked = dev;
  setNA('rowDev', ARMED);
  if (!dev && webArmed) disarmWeb();
  // phone control only in PHONE mode
  setNA('webPadContainer', liveSrc === 0 ? 'Control source is REMOTE - switch to PHONE (WEB UI) at the top to drive with the phone.' : '');
  setNA('btnWebArm', liveSrc === 0 ? 'x' : '', true);

  // remote assignments that make other options pointless
  const chName = ch => 'CH' + (ch + 1);
  setNA('rowLimMin', c.chLim === 255 ? 'No speed-limit pot assigned (CHANNELS \u2192 SAFETY \u2192 Speed limit (pot)).' : '');
  setNA('rowRev', c.bidir ? 'Throttle mode "forward and reverse": the stick reverses directly, no switch needed.' : '');
  setNA('profBtns', (c.chProf !== 255 && liveSrc === 0 && liveRc) ? `The profile switch on the remote (${chName(c.chProf)}) selects the profile.` : '');
  setText('slHint', c.chProf === 255
    ? 'No profile switch assigned (CHANNELS) - choose the position with the P1\u2013P3 buttons on DRIVE. Up to 12 profiles.'
    : `Up to 12 profiles. The profile switch (${chName(c.chProf)}) or the P1\u2013P3 buttons on DRIVE select the profile assigned here.`);

  // profile library
  const inSlot = slots.indexOf(editIdx);
  setNA('btnProfDel', profData.length <= 1 ? 'The last profile cannot be deleted.'
        : (inSlot >= 0 ? `Assigned to switch position ${inSlot + 1} - assign another profile there first.` : ''));
  setNA('btnProfNew', profData.length >= profMax ? `Library full (${profMax} profiles) - delete one first.` : '');
  setNA('btnProfImp', profData.length >= profMax ? 'x' : '', true);
}

/* ---------------- Rides ---------------- */
function fmtDur(s) { s = Math.round(s); const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), x = s % 60; return h ? `${h}:${String(m).padStart(2, '0')}:${String(x).padStart(2, '0')}` : `${m}:${String(x).padStart(2, '0')}`; }
function fmtDate(ep) {
  if (!ep) return 'no clock';
  const d = new Date(ep * 1000);
  return `${String(d.getDate()).padStart(2, '0')}.${String(d.getMonth() + 1).padStart(2, '0')}. ${String(d.getHours()).padStart(2, '0')}:${String(d.getMinutes()).padStart(2, '0')}`;
}

function updateRideNow(d) {
  if (d.ro && !rideOnNow) rideLive = [];
  rideOnNow = !!d.ro;
  setText('rNowTag', d.ro ? 'RIDING' : (d.rd ? 'LAST RIDE' : 'NOT ARMED'));
  el('rEndBtn').style.display = d.ro ? '' : 'none';
  setText('rNowDist', (d.rd / 1000).toFixed(2));
  setText('rNowTime', fmtDur(d.rs));
  setText('rNowAvg', (d.ra / 10).toFixed(1));
  setText('rNowTop', (d.rt / 10).toFixed(1));
  setText('rAllTop', (d.at / 10).toFixed(1));
  if (d.rn !== undefined && ridesInit && d.rn !== ridesData.length && !d.ro) ridesRefresh();
}

function sampleRideLive() {
  if (!rideOnNow) return;
  rideLive.push(lastSpd);
  if (rideLive.length > 3600) rideLive.shift();
  if (curTab === 'rides' && !document.hidden) drawRideLive();
}

// speed trace: values in km/h, avg / top as horizontal lines
function drawSpeed(canvasId, arr, avg, top) {
  const c = sizeCanvas($(canvasId));
  if (!c) return;
  const { g, w, h } = c;
  const maxV = Math.max(10, Math.ceil((Math.max(top || 0, arrMax(arr, 0)) + 2) / 5) * 5);
  g.strokeStyle = 'rgba(255,255,255,0.07)'; g.lineWidth = 1;
  g.fillStyle = 'rgba(255,255,255,0.4)'; g.font = '10px ui-monospace, monospace';
  for (let v = 5; v < maxV; v += (maxV > 40 ? 10 : 5)) {
    const y = h - 4 - (v / maxV) * (h - 8);
    g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke();
    g.fillText(v, 3, y - 2);
  }
  if (arr.length >= 2) {
    g.beginPath();
    for (let i = 0; i < arr.length; i++) {
      const x = (i / (arr.length - 1)) * w, y = h - 4 - (Math.min(arr[i], maxV) / maxV) * (h - 8);
      if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
    }
    g.strokeStyle = '#38bdf8'; g.lineWidth = 1.6; g.lineJoin = 'round'; g.stroke();
    const mins = (arr.length - 1) / 60;
    g.fillText(mins >= 1 ? `${mins.toFixed(mins < 10 ? 1 : 0)} min` : `${arr.length - 1} s`, w - 52, h - 6);
  }
  const hline = (v, col) => {
    if (!v) return;
    const y = h - 4 - (Math.min(v, maxV) / maxV) * (h - 8);
    g.setLineDash([5, 4]); g.strokeStyle = col; g.lineWidth = 1;
    g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); g.setLineDash([]);
  };
  hline(avg, '#f59e0b');
  hline(top, '#ef4444');
}

function drawRideLive() {
  if (curTab !== 'rides') return;
  drawSpeed('rideLive', rideLive, 0, 0);
  setText('rLiveNow', rideOnNow ? `${lastSpd.toFixed(1)} km/h` : '--');
}

function ridesRefresh() { send('RIDES_GET'); }
function ridesClear() { if (confirm('Delete ALL stored rides?')) send('RIDES_CLEAR'); }

// r = [id, epoch, m, s, moving s, top*10, avg*10, samples, slot, profile]
function applyRides(d) {
  if (d.o === 0) ridesData = [];
  ridesData = ridesData.concat(d.r || []);
  setText('rAllN', d.n);
  setText('rAllKm', ((d.tm || 0) / 1000).toFixed(1));
  setText('rAllTop', ((d.at || 0) / 10).toFixed(1));
  let mv = 0, mm = 0;
  ridesData.forEach(r => { mv += r[4]; mm += r[2]; });
  setText('rAllAvg', mv > 0 ? (mm / mv * 3.6).toFixed(1) : '0.0');
  renderRideList();
}

function renderRideList() {
  let h = '<div class="ride-row head"><span>DATE</span><span>KM</span><span>TIME</span><span>AVG</span><span>TOP</span></div>';
  if (!ridesData.length) h += '<div class="ride-empty">No rides yet - a ride is stored after disarming (min. 5 m).</div>';
  ridesData.forEach(r => {
    h += `<div class="ride-row${r[0] === rideSel ? ' sel' : ''}" onclick="openRide(${r[0]})"><span>${r[10] ? r[10] : '#' + r[0]} ${fmtDate(r[1])}</span>` +
         `<span>${(r[2] / 1000).toFixed(2)}</span><span>${fmtDur(r[3])}</span><span>${(r[6] / 10).toFixed(1)}</span><span>${(r[5] / 10).toFixed(1)}</span></div>`;
  });
  $('rideList').innerHTML = h;
}

function openRide(id) {
  rideSel = id;
  rideTrace = [];
  document.querySelectorAll('.ride-row').forEach(e => e.classList.remove('sel'));
  const r = ridesData.find(x => x[0] === id);
  if (!r) return;
  $('rideDetail').style.display = '';
  setText('rdTitle', `${r[10] ? r[10] : 'RIDE #' + id} \u00b7 ${fmtDate(r[1])}`);
  setText('rdInfo', `${(r[2] / 1000).toFixed(2)} km \u00b7 ${fmtDur(r[3])} \u00b7 avg ${(r[6] / 10).toFixed(1)} \u00b7 top ${(r[5] / 10).toFixed(1)} km/h`);
  renderRideList();
  send('RIDE_GET:' + id);
  drawRideChart();
}

function applyRideTrace(d) {
  if (d.id !== rideSel) return;
  if (d.o === 0) rideTrace = [];
  rideTrace = rideTrace.concat((d.v || []).map(v => v / 2));
  drawRideChart();
}

const RIDE_END_HINT = [
  'Every DISARM ends the ride, the next ARM starts a new one.',
  'The ride goes on over disarm / arm until you press END RIDE (here or in the app). Switching the board off ends it too.',
  'Flipping the switch ends the ride (while armed the next one starts right away). Switching the board off ends it too.',
  'The ride goes on over disarm / arm and ends when the board is switched off (no board data for 3 s while disarmed). If the ESP is switched off with it, the ride is stored at the next start.'];
function rideCfgUi() {
  const m = +$('rEndMode').value;
  $('rowRideCh').style.display = m === 2 ? '' : 'none';
  setText('rEndHint', RIDE_END_HINT[m] || '');
}
function rideCfgSave() {
  const m = +$('rEndMode').value, ch = +$('mRideCh').value;
  if (m === 2 && ch === 255) { alert('Pick the switch channel first.'); return; }
  send('RIDE_CFG:' + m + ',' + ch);
}
function rideEndNow() { if (confirm('End the current ride now?')) send('RIDE_END'); }

function rideRename() {
  const r = ridesData.find(x => x[0] === rideSel);
  if (!r) return;
  if (liveArmed) { alert('Disarm first - the name is written to flash, which is only done while disarmed.'); return; }
  const n = prompt('Name for this ride (empty = number only):', r[10] || '');
  if (n === null) return;
  send('RIDE_NAME:' + rideSel + ',' + n.replace(/[\r\n]/g, ' ').slice(0, 27));
}

// Same file format as the Android app ("kind":"rides"), so the app can import it
function rideExport() {
  const r = ridesData.find(x => x[0] === rideSel);
  if (!r) return;
  if (rideTrace.length < r[7]) { alert('The speed graph is still loading - try again in a moment.'); return; }
  const o = { app: 'LeTelemetryOS', kind: 'rides', v: 1, rides: [{
    name: r[10] || '', start: r[1], distM: r[2], durS: r[3], movS: r[4], top: r[5] / 10, avg: r[6] / 10,
    speed: rideTrace, track: [] }] };
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(o)], { type: 'application/json' }));
  a.download = `ride_${r[0]}_${r[1] || 0}.json`;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 5000);
}

function drawRideChart() {
  if (curTab !== 'rides' || !rideSel) return;
  const r = ridesData.find(x => x[0] === rideSel);
  drawSpeed('rideChart', rideTrace, r ? r[6] / 10 : 0, r ? r[5] / 10 : 0);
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
  const tag = live ? '' : ' (' + (profNames[editIdx] || '#' + (editIdx + 1)) + ' INACTIVE)';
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
function setDevDrive(cb) {
  if (cb.checked && !confirm('Allow driving with the phone?\n\nWi-Fi and Bluetooth can drop out or lag and the phone has no real kill switch. Use it only on a stand with the wheels in the air.')) {
    cb.checked = false; return;
  }
  if (!cb.checked) disarmWeb();
  send(`DEV_DRIVE:${cb.checked ? 1 : 0}`);
}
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
  const v = $('uProto').value;
  if (v === '0')      { $('uBaud').value = '19200';  $('uCrcMode').value = '5'; }
  else if (v === '1') { $('uBaud').value = '115200'; $('uCrcMode').value = '1'; }
  else                { $('uBaud').value = '115200'; $('uCrcMode').value = '0'; $('uTxMs').value = '20'; }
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
function saveLog() {
  send(`SAVE_LOG:${parseInt($('lKb').value) || 512},${parseInt($('lDays').value) || 0},${parseInt($('lSec').value) || 0}`);
}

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
// Client numbers 0..4 = WebSocket, BLE_CLIENT_ID (7) = Bluetooth app.
static uint8_t cfgReqMask = 0, profReqMask = 0, ridesReqMask = 0, exportReqMask = 0;
static uint16_t ridesOff[8];                 // ride list paging per client (newest first)
static int8_t   traceClient = -1;            // one ride trace transfer at a time
static uint32_t traceId = 0;
static uint16_t traceOff = 0, traceLen = 0;

void sendConfigJson(uint8_t clientNum)   { if (clientNum < 8) cfgReqMask  |= (uint8_t)(1u << clientNum); }
void sendProfilesJson(uint8_t clientNum) { if (clientNum < 8) profReqMask |= (uint8_t)(1u << clientNum); }
static void sendRidesJson(uint8_t clientNum) {
  if (clientNum < 8) { ridesOff[clientNum] = 0; ridesReqMask |= (uint8_t)(1u << clientNum); }
}

// Profile changes reach every client (another phone / the app may show the same list)
static void broadcastProfiles() { profReqMask = 0xFF; }
static void broadcastConfig()   { cfgReqMask  = 0xFF; }

// 0 = not connected, 1 = busy, 2 = ready
static uint8_t clientState(uint8_t i, size_t n) {
  if (i == BLE_CLIENT_ID) return bleConnected() ? 2 : 0;
  if (i >= WEBSOCKETS_SERVER_CLIENT_MAX) return 0;
  return webSocket.sendState(i, n);
}

// ---- settings table: export (JSON) and import use the same keys and limits ----
struct SettingDef {
  const char *key;
  void       *ptr;
  uint8_t     type;
  long        mn;
  long        mx;
};

static const SettingDef SETTINGS[] = {
  {"autoRc",   &cfg.autoSwitchRc,     PT_BOOL, 0, 1},
  {"chThr",    &cfg.chThr,            PT_CHR,  0, 15},
  {"chSteer",  &cfg.chSteer,          PT_CHR,  0, 15},
  {"chArm",    &cfg.chArm,            PT_CHR,  0, 15},
  {"chProf",   &cfg.chProfile,        PT_CHO,  0, 15},
  {"chBrake",  &cfg.chBrake,          PT_CHO,  0, 15},
  {"chRev",    &cfg.chReverse,        PT_CHO,  0, 15},
  {"bidir",    &cfg.thrBidirectional, PT_BOOL, 0, 1},
  {"invThr",   &cfg.invThr,           PT_BOOL, 0, 1},
  {"invStr",   &cfg.invSteer,         PT_BOOL, 0, 1},
  {"invArm",   &cfg.invArm,           PT_BOOL, 0, 1},
  {"dead",     &cfg.deadzoneUs,       PT_U16,  0, 150},
  {"chKill",   &ext.chKill,           PT_CHO,  0, 15},
  {"chLim",    &ext.chLimit,          PT_CHO,  0, 15},
  {"chAux1",   &ext.chAux1,           PT_CHO,  0, 15},
  {"chAux2",   &ext.chAux2,           PT_CHO,  0, 15},
  {"a1Auto",   &ext.aux1AutoArm,      PT_BOOL, 0, 1},
  {"a1Inv",    &ext.aux1Inv,          PT_BOOL, 0, 1},
  {"a2Inv",    &ext.aux2Inv,          PT_BOOL, 0, 1},
  {"vlimOff",  &ext.vlimOff,          PT_U8,   0, 1},
  {"vlimCh",   &ext.chVlimP1,         PT_U8,   0, 16},     // channel + 1, 0 = none
  {"rideEnd",  &ext.rideEnd,          PT_U8,   0, 3},
  {"rideCh",   &ext.chRideP1,         PT_U8,   0, 16},     // channel + 1, 0 = none
  {"wheel",    &cfg.wheelDiameterMm,  PT_U16,  100, 600},
  {"vcal",     &cfg.voltCalib,        PT_FLOAT100, 80, 120},
  {"strRed",   &cfg.speedSteerReduce, PT_U8,   0, 80},
  {"trim",     &ext.steerTrimUs,      PT_I16,  -150, 150},
  {"bWarn",    &ext.batWarnCv,        PT_U16,  2500, 4300},  // centivolt
  {"bCut",     &ext.batCutCv,         PT_U16,  2500, 4300},
  {"bLimp",    &ext.batLimpPct,       PT_U8,   20, 100},
  {"limMin",   &ext.limitMinPct,      PT_U8,   5, 100},
  {"idle",     &ext.idleDisarmMin,    PT_U8,   0, 60},
  {"crcMode",  &cfg.crcMode,          PT_U8,   0, CRC_MODE_COUNT - 1},
  {"txMs",     &cfg.txIntervalMs,     PT_U16,  10, 200},
  {"ignCrc",   &cfg.ignoreChecksum,   PT_BOOL, 0, 1},
  {"showErr",  &cfg.showErrManual,    PT_BOOL, 0, 1},
  {"txDbm",    &ext.wifiTxDbm,        PT_U8,   5, 20},
  {"apCh",     &ext.apChannel,        PT_U8,   1, 13},
  {"logKb",    &ext.logMaxKb,         PT_U16,  32, 2048},
  {"logDays",  &ext.logKeepDays,      PT_U8,   0, 255},
  {"logSec",   &ext.logRideSec,       PT_U8,   0, 60}
};

static long settingGet(const SettingDef &d) {
  switch (d.type) {
    case PT_BOOL:     return *(bool *)d.ptr ? 1 : 0;
    case PT_U8: case PT_CHR: case PT_CHO: return *(uint8_t *)d.ptr;
    case PT_U16: case PT_CV: return *(uint16_t *)d.ptr;
    case PT_I16:      return *(int16_t *)d.ptr;
    case PT_FLOAT100: return lroundf(*(float *)d.ptr * 100.0f);
  }
  return 0;
}

// Value from an imported file. Wrong type -> ignored, out of range -> clamped; channel 255 = none.
static void settingSet(const SettingDef &d, JsonVariantConst v) {
  if (v.isNull()) return;
  if (d.type == PT_FLOAT100) {
    if (!v.is<float>()) return;
    *(float *)d.ptr = constrain(v.as<float>(), d.mn / 100.0f, d.mx / 100.0f);
    return;
  }
  long x;
  if (v.is<bool>()) x = v.as<bool>() ? 1 : 0;
  else if (v.is<long>()) x = v.as<long>();
  else return;
  if (d.type == PT_CHO && (x < d.mn || x > d.mx)) { *(uint8_t *)d.ptr = 255; return; }
  x = constrain(x, d.mn, d.mx);
  switch (d.type) {
    case PT_BOOL: *(bool *)d.ptr = (x != 0); break;
    case PT_U8: case PT_CHR: case PT_CHO: *(uint8_t *)d.ptr = (uint8_t)x; break;
    case PT_U16: case PT_CV: *(uint16_t *)d.ptr = (uint16_t)x; break;
    case PT_I16: *(int16_t *)d.ptr = (int16_t)x; break;
  }
}

static void profileToJson(JsonObject o, uint8_t i) {
  const ProfileConfig &p = lib.cfg[i];
  const ProfileExt    &e = lib.ext[i];
  o["name"] = p.name;     o["spd"] = p.maxSpeed;    o["str"] = p.maxSteer;
  o["spd0"] = e.startSpeed; o["str0"] = e.startSteer; o["expo"] = p.thrExpo; o["sexpo"] = p.steerExpo;
  o["ramp"] = p.rampStep; o["rampd"] = e.rampDown;  o["rev"] = e.revLimitPct; o["vlim"] = e.vLimKmh;
}

// Fills library slot i from a JSON profile (missing keys keep the defaults of a new profile)
static void profileFromJson(JsonObjectConst o, uint8_t i) {
  ProfileConfig p = PROF_DEF_CFG;
  ProfileExt    e = PROF_DEF_EXT;
  const char *nm = o["name"] | "IMPORTED";
  strlcpy(p.name, nm, sizeof(p.name));
  p.maxSpeed  = o["spd"]   | (int)p.maxSpeed;   p.maxSteer  = o["str"]   | (int)p.maxSteer;
  e.startSpeed = o["spd0"] | (int)e.startSpeed; e.startSteer = o["str0"] | (int)e.startSteer;
  p.thrExpo   = o["expo"]  | (int)p.thrExpo;    p.steerExpo = o["sexpo"] | (int)p.steerExpo;
  p.rampStep  = o["ramp"]  | (int)p.rampStep;   e.rampDown  = o["rampd"] | (int)e.rampDown;
  e.revLimitPct = o["rev"] | (int)e.revLimitPct; e.vLimKmh  = o["vlim"]  | (int)e.vLimKmh;
  lib.cfg[i] = p;
  lib.ext[i] = e;
  sanitizeProfile(i);
}

// Whole configuration without Wi-Fi names and passwords (file / app backup)
static void buildExport(JsonObject doc) {
  doc["app"]  = FW_NAME;
  doc["ver"]  = FW_VERSION;
  doc["kind"] = "settings";
  JsonObject s = doc["settings"].to<JsonObject>();
  for (size_t i = 0; i < sizeof(SETTINGS) / sizeof(SETTINGS[0]); i++) {
    const SettingDef &d = SETTINGS[i];
    if (d.type == PT_FLOAT100) s[d.key] = settingGet(d) / 100.0f;
    else if (d.type == PT_BOOL) s[d.key] = settingGet(d) != 0;
    else s[d.key] = settingGet(d);
  }
  s["proto"] = cfg.protoMode;
  s["baud"]  = cfg.stmBaud;
  JsonArray pa = doc["profiles"].to<JsonArray>();
  for (uint8_t i = 0; i < lib.count; i++) profileToJson(pa.add<JsonObject>(), i);
  JsonArray sl = doc["slots"].to<JsonArray>();
  for (uint8_t i = 0; i < 3; i++) sl.add(slotProf(i));
}

// IMPORT: settings and/or profiles. Only while disarmed. Returns a short result for the log.
static const char *importSettings(const char *json, size_t len) {
  if (isArmed()) return "rejected: ARMED - disarm first";
  JsonDocument doc;
  if (deserializeJson(doc, json, len)) return "rejected: not a valid JSON file";
  const char *app = doc["app"] | "";
  if (strcmp(app, FW_NAME) && strcmp(app, "KART OS")) return "rejected: not a LeTelemetryOS file";
  JsonObjectConst s = doc["settings"];
  if (!s.isNull()) {
    for (size_t i = 0; i < sizeof(SETTINGS) / sizeof(SETTINGS[0]); i++) settingSet(SETTINGS[i], s[SETTINGS[i].key]);
    if (s["proto"].is<int>()) applyProtocol(s["proto"].as<int>());
    if (s["baud"].is<long>())  applyBaud((uint32_t)s["baud"].as<long>());
    sanitizeConfig();
    sanitizeExt();
    applyTxPower(ext.wifiTxDbm);
  }
  JsonArrayConst pa = doc["profiles"];
  if (!pa.isNull() && pa.size() > 0) {
    uint8_t n = 0;
    for (JsonObjectConst o : pa) { if (n >= MAX_PROFILES) break; profileFromJson(o, n++); }
    lib.count = n;
    JsonArrayConst sl = doc["slots"];
    for (uint8_t i = 0; i < 3; i++) {
      int v = (!sl.isNull() && i < sl.size()) ? sl[i].as<int>() : i;
      lib.slot[i] = (uint8_t)((v >= 0 && v < n) ? v : 0);
    }
    sanitizeLib();
  }
  state.rcArmed = false;            // new mapping: arm again on purpose
  state.armSwitchWasLow = false;
  markConfigDirty();
  return "OK";
}

// PROF_IMPORT: append the profiles of a file to the library
static const char *importProfiles(const char *json, size_t len, uint8_t *added) {
  *added = 0;
  JsonDocument doc;
  if (deserializeJson(doc, json, len)) return "rejected: not a valid JSON file";
  JsonArrayConst pa = doc["profiles"];
  if (pa.isNull() || pa.size() == 0) return "rejected: no profiles in the file";
  for (JsonObjectConst o : pa) {
    if (lib.count >= MAX_PROFILES) return *added ? "library full - not all imported" : "rejected: library full (12 profiles)";
    profileFromJson(o, lib.count);
    lib.count++;
    (*added)++;
  }
  markConfigDirty();
  return "OK";
}

static void handleExportHttp() {
  static JsonDocument doc;
  {
    CtrlLock l;
    doc.clear();
    buildExport(doc.to<JsonObject>());
  }
  String out;
  serializeJsonPretty(doc, out);
  doc.clear();
  server.sendHeader("Content-Disposition", "attachment; filename=LeTelemetryOS_settings.json");
  server.send(200, "application/json", out);
}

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
    "\"wSsid\":\"%s\",\"apSsid\":\"%s\",\"staIp\":\"%s\",\"txDbm\":%u,\"apCh\":%u,\"vlimOn\":%d,\"chVlim\":%u,"
    "\"logKb\":%u,\"logDays\":%u,\"logSec\":%u,\"fw\":\"%s\",\"ble\":%d,\"armed\":%d,\"dev\":%u,\"src\":%u,"
    "\"rideEnd\":%u,\"chRide\":%u}",
    cfg.autoSwitchRc ? 1 : 0, cfg.chThr, cfg.chSteer, cfg.chArm, cfg.chProfile, cfg.chBrake, cfg.chReverse,
    cfg.thrBidirectional ? 1 : 0, cfg.invThr ? 1 : 0, cfg.invSteer ? 1 : 0, cfg.invArm ? 1 : 0, cfg.deadzoneUs,
    ext.chKill, ext.chLimit, ext.chAux1, ext.chAux2, ext.aux1AutoArm ? 1 : 0, ext.aux1Inv ? 1 : 0, ext.aux2Inv ? 1 : 0,
    cfg.wheelDiameterMm, cfg.voltCalib, cfg.speedSteerReduce, ext.steerTrimUs, ext.batWarnCv, ext.batCutCv,
    ext.batLimpPct, ext.limitMinPct, ext.idleDisarmMin,
    cfg.protoMode, (unsigned long)cfg.stmBaud, cfg.crcMode, cfg.txIntervalMs, cfg.showErrManual ? 1 : 0,
    cfg.ignoreChecksum ? 1 : 0, cfg.pauseTx ? 1 : 0,
    ssidEsc, apEsc, ip, ext.wifiTxDbm, ext.apChannel,
    ext.vlimOff ? 0 : 1, (ext.chVlimP1 >= 1 && ext.chVlimP1 <= 16) ? (unsigned)(ext.chVlimP1 - 1) : 255U,
    ext.logMaxKb, ext.logKeepDays, ext.logRideSec, FW_VERSION, ENABLE_BLE, isArmed() ? 1 : 0,
    ext.devPhoneDrive, cfg.ctrlSource,
    ext.rideEnd, (ext.chRideP1 >= 1 && ext.chRideP1 <= 16) ? (unsigned)(ext.chRideP1 - 1) : 255U
  );
  return clampLen(n, sz);
}

// {"type":"prof","act":<slot>,"sl":[3 library indices],"max":12,"p":[["name",spd,str,spd0,str0,te,se,ru,rd,rv,vl],...]}
static size_t buildProfilesJson(char *buf, size_t sz) {
  int n = snprintf(buf, sz, "{\"type\":\"prof\",\"act\":%u,\"sl\":[%u,%u,%u],\"max\":%u,\"p\":[",
                   profIdx(), slotProf(0), slotProf(1), slotProf(2), MAX_PROFILES);
  char nm[40];
  for (uint8_t i = 0; i < lib.count && n > 0 && (size_t)n < sz; i++) {
    ProfileConfig &p = lib.cfg[i];
    ProfileExt    &e = lib.ext[i];
    jsonEscape(p.name, nm, sizeof(nm));
    n += snprintf(buf + n, sz - n, "%s[\"%s\",%d,%d,%d,%d,%u,%u,%u,%u,%u,%u]", i ? "," : "", nm,
                  p.maxSpeed, p.maxSteer, e.startSpeed, e.startSteer, p.thrExpo, p.steerExpo,
                  p.rampStep, e.rampDown, e.revLimitPct, e.vLimKmh);
  }
  if (n > 0 && (size_t)n < sz) n += snprintf(buf + n, sz - n, "]}");
  return clampLen(n, sz);
}

// One page of the ride list (newest first): r = [id, start epoch, m, s, moving s, top*10, avg*10, samples, slot, profile, name]
#define RIDES_PAGE 20
static size_t buildRidesJson(char *buf, size_t sz, uint16_t off) {
  uint32_t totM = 0;
  for (uint16_t i = 0; i < rideCount; i++) totM += rideList[i].distM;
  // names of the rides on this page: one pass over the names file (names are stored clean, see rideNameClean)
  static char pageNames[RIDES_PAGE][RIDE_NAME_LEN];
  memset(pageNames, 0, sizeof(pageNames));
  File nf = LittleFS.open("/rides/names.bin", "r");
  if (nf) {
    RideName rec;
    while (nf.read((uint8_t *)&rec, sizeof(rec)) == sizeof(rec)) {
      rec.name[RIDE_NAME_LEN - 1] = 0;
      for (uint16_t k = 0; k < RIDES_PAGE && off + k < rideCount; k++)
        if (rideList[rideCount - 1 - (off + k)].id == rec.id) { memcpy(pageNames[k], rec.name, RIDE_NAME_LEN); break; }
    }
    nf.close();
  }
  int n = snprintf(buf, sz, "{\"type\":\"rides\",\"o\":%u,\"n\":%u,\"at\":%u,\"tm\":%lu,\"r\":[",
                   off, rideCount, rideAllTop10, (unsigned long)totM);
  for (uint16_t k = 0; k < RIDES_PAGE && off + k < rideCount && n > 0 && (size_t)n < sz; k++) {
    const RideSummary &r = rideList[rideCount - 1 - (off + k)];
    n += snprintf(buf + n, sz - n, "%s[%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,\"%s\"]", k ? "," : "",
                  (unsigned long)r.id, (unsigned long)r.startEpoch, (unsigned long)r.distM, r.durS, r.movS,
                  r.topKmh10, r.avgKmh10, r.samples, r.slot, r.profNo, pageNames[k]);
  }
  if (n > 0 && (size_t)n < sz) n += snprintf(buf + n, sz - n, "]}");
  return clampLen(n, sz);
}

// One page of a ride trace: v = speed in km/h * 2, one value per second
#define TRACE_PAGE 400
static size_t buildTraceJson(char *buf, size_t sz) {
  static uint8_t tr[TRACE_PAGE];
  uint16_t cnt = 0;
  char p[24];
  ridePath(traceId, p, sizeof(p));
  File f = LittleFS.open(p, "r");
  if (f) {
    traceLen = (uint16_t)min((size_t)RIDE_MAX_SEC, (size_t)f.size());
    if (f.seek(traceOff)) cnt = (uint16_t)f.read(tr, min((uint16_t)TRACE_PAGE, (uint16_t)(traceLen > traceOff ? traceLen - traceOff : 0)));
    f.close();
  } else {
    traceLen = 0;
  }
  int n = snprintf(buf, sz, "{\"type\":\"ride\",\"id\":%lu,\"o\":%u,\"n\":%u,\"v\":[", (unsigned long)traceId, traceOff, traceLen);
  for (uint16_t i = 0; i < cnt && n > 0 && (size_t)n < sz - 8; i++) n += snprintf(buf + n, sz - n, i ? ",%u" : "%u", tr[i]);
  if (n > 0 && (size_t)n < sz) n += snprintf(buf + n, sz - n, "]}");
  traceOff += cnt;
  if (cnt == 0 || traceOff >= traceLen) traceClient = -1;   // done (or file missing: one empty answer)
  return clampLen(n, sz);
}

// At most one queued reply per call, only to a client with room in its buffer.
static void servicePendingReplies() {
  if (!cfgReqMask && !profReqMask && !ridesReqMask && !exportReqMask && traceClient < 0) return;
  static char buf[2400];
  for (uint8_t i = 0; i < 8; i++) {
    uint8_t bit = (uint8_t)(1u << i);
    bool wantCfg = cfgReqMask & bit, wantProf = profReqMask & bit, wantRides = ridesReqMask & bit;
    bool wantExp = exportReqMask & bit, wantTrace = (traceClient == (int8_t)i);
    if (!wantCfg && !wantProf && !wantRides && !wantExp && !wantTrace) continue;
    uint8_t s = clientState(i, 1400);
    if (s == 0) {                                           // gone: drop everything for this client
      cfgReqMask &= (uint8_t)~bit; profReqMask &= (uint8_t)~bit; ridesReqMask &= (uint8_t)~bit;
      exportReqMask &= (uint8_t)~bit;
      if (wantTrace) traceClient = -1;
      continue;
    }
    if (s == 1) continue;                                   // busy -> try again next loop
    if (wantExp) {
      exportReqMask &= (uint8_t)~bit;
      String out;
      {
        JsonDocument doc;
        CtrlLock l;
        doc["type"] = "export";
        buildExport(doc["d"].to<JsonObject>());
        serializeJson(doc, out);
      }
      wsSend((int8_t)i, out.c_str(), out.length());
      return;
    }
    size_t n;
    if (wantCfg)        { n = buildConfigJson(buf, sizeof(buf));   cfgReqMask  &= (uint8_t)~bit; }
    else if (wantProf)  { n = buildProfilesJson(buf, sizeof(buf)); profReqMask &= (uint8_t)~bit; }
    else if (wantRides) {
      n = buildRidesJson(buf, sizeof(buf), ridesOff[i]);
      ridesOff[i] += RIDES_PAGE;
      if (ridesOff[i] >= rideCount) ridesReqMask &= (uint8_t)~bit;
    } else              { n = buildTraceJson(buf, sizeof(buf)); }
    wsSend((int8_t)i, buf, n);
    return;
  }
}

// Fast telemetry: only what changes quickly (~180 bytes). Rarely changing values go into
// the slow message. Small frames fit into the ESP's small TCP buffer (1 KB with lwIP
// "Lower Memory") - the old 450-byte frame filled it after two messages.
// Returns true if a connected client had to be skipped (buffer full).
bool broadcastFastTelemetry() {
  if (!anyClient()) return false;
  if (ESP.getFreeHeap() < 6000) return false;   // heap protection

  uint32_t now = millis();
  bool stmOk = (state.stmRxFrames > 0) && ((now - state.lastStmRxMs) < STM_TIMEOUT_MS);
  bool statsFresh = (linkStats.lastStatsMs > 0) && ((now - linkStats.lastStatsMs) < 1200);
  uint8_t lq = statsFresh ? linkStats.lq : 0;   // keine "Geister"-LQ nach Link-Verlust
  float x = (cfg.protoMode == PROTO_ROBO) ? state.ampTotal : state.boardTempC;

  static char buf[300];
  int n = snprintf(buf, sizeof(buf),
    "{\"type\":\"f\",\"e\":%u,\"s\":%u,\"a\":%d,\"k\":%d,\"r\":%d,\"b\":%d,\"sp\":%.1f,\"v\":%.2f,\"x\":%.2f,"
    "\"w\":%.0f,\"o\":%d,\"t\":%d,\"lq\":%u,\"a1\":%d,\"a2\":%d,\"pre\":%u,\"p\":%u,\"si\":%d,\"ss\":%d,"
    "\"bs\":%u,\"bc\":%u,\"ba\":%u}",
    state.activeErr, cfg.ctrlSource, isArmed() ? 1 : 0, state.killActive ? 1 : 0,
    state.rcConnected ? 1 : 0, stmOk ? 1 : 0, state.speedKmh, state.voltageV, x,
    state.powerW, state.outSpeed, state.outSteer, lq, state.aux1On ? 1 : 0, state.aux2On ? 1 : 0,
    state.preMask, profIdx(), state.stickThr, state.stickStr,
    (cfg.protoMode == PROTO_KART && stmOk) ? state.boardState : 0, state.boardCause, state.boardAnom
  );
  // BLE gets at most one fast frame per BLE_FAST_MS (the radio link is slower than Wi-Fi)
  static uint32_t lastBleMs = 0;
  bleSkipBroadcast = (now - lastBleMs) < BLE_FAST_MS;
  if (!bleSkipBroadcast) lastBleMs = now;
  bool dropped = wsSend(-1, buf, clampLen(n, sizeof(buf)));
  bleSkipBroadcast = false;
  return dropped;
}

bool broadcastSlowTelemetry() {
  if (!anyClient()) return false;
  if (ESP.getFreeHeap() < 6000) return false;
  static char buf[460];
  int n = snprintf(buf, sizeof(buf),
    "{\"type\":\"s\",\"proto\":%u,\"peak\":%.1f,\"pct\":%u,\"minV\":%.1f,\"pA\":%.1f,\"rssi\":%u,"
    "\"rpmL\":%d,\"rpmR\":%d,\"trip\":%.2f,\"odo\":%.1f,\"lim\":%u,\"limp\":%d,\"vg\":%d,\"vl\":%u,"
    "\"lu\":%lu,\"lb\":%lu,\"lr\":%u,\"ro\":%d,\"rd\":%lu,\"rs\":%u,\"rt\":%u,\"ra\":%u,\"at\":%u,\"rn\":%u,\"ble\":%d,\"rst\":%lu}",
    cfg.protoMode, state.peakSpeedKmh, state.batPercent, state.minVoltageV, state.peakAmp, linkStats.rssi1,
    state.rpmL, state.rpmR, state.tripKm, ext.totalKm + state.odoPendingKm,
    state.limitPct, state.limpActive ? 1 : 0,
    state.vlimGlobalOn ? 1 : 0, state.vlimActive ? (unsigned)activeExt().vLimKmh : 0U,
    (unsigned long)plUsedKb, (unsigned long)(plBudget() / 1024), (unsigned)((plLen * 100) / (plBufSize ? plBufSize : 1)),
    rideOn ? 1 : 0, (unsigned long)rideCur.distM, rideCur.durS, rideCur.topKmh10, rideCur.avgKmh10,
    max(rideAllTop10, rideOn ? rideCur.topKmh10 : (uint16_t)0), rideCount, bleConnected() ? 1 : 0,
    (unsigned long)(rideOn ? rideCur.startEpoch : 0)
  );
  return wsSend(-1, buf, clampLen(n, sizeof(buf)));
}

bool broadcastDebugTelemetry() {
  if (webSocket.connectedClients() == 0) return false;      // Wi-Fi page only (too large for BLE)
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
  const char *crcLabel = (cfg.protoMode == PROTO_KART) ? "KARTLINK CRC16-CCITT-F"
                       : (activeCrc > 0 && activeCrc < CRC_MODE_COUNT) ? CRC_MODE_NAMES[activeCrc] : "SCANNING...";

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
  bleSkipBroadcast = true;
  bool dropped = wsSend(-1, buf, clampLen(n, sizeof(buf)));
  bleSkipBroadcast = false;
  return dropped;
}

static void onWsEventLocked(uint8_t num, WStype_t type, uint8_t *payload, size_t length);

// Alle Web-Befehle laufen unter der Steuer-Sperre: der Steuer-Task sieht nie einen halb geaenderten Zustand.
// (Im Handler wird nur in Warteschlangen geschrieben, nicht gesendet - die Sperre ist nur kurz belegt.)
void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  CtrlLock l;
  onWsEventLocked(num, type, payload, length);
}

static void onWsEventLocked(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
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
    // Only with the developer option on and the source set to PHONE (web UI or app over Bluetooth)
    if (ext.devPhoneDrive && cfg.ctrlSource == SRC_WEB && sscanf(msg + 4, "%d,%d,%d", &arm, &thr, &str) == 3) {
      thr = constrain(thr, -1000, 1000);
      str = constrain(str, -1000, 1000);
      if (arm == 1) {
        if (state.webLock || state.killActive || (!state.webArmed && state.armBlocked)) {
          // nach Kill / Auto-Disarm / Board-Notaus erst nach aktivem Entschaerfen wieder moeglich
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
  } else if (strncmp(msg, "TIME:", 5) == 0) {
    // Uhrzeit + Zeitzone vom Handy (bei jedem Verbinden): Zeitstempel in den Logs und Alters-Loeschung
    char *e = nullptr;
    long long ep = strtoll(msg + 5, &e, 10);
    int tz = (e && *e == ',') ? atoi(e + 1) : 0;
    if (ep > PL_EPOCH_VALID) {
      tzOffMin = constrain(tz, -720, 840);
      long long diff = (long long)time(nullptr) - ep;
      if (!timeKnown || diff > 5 || diff < -5) {
        struct timeval tv;
        tv.tv_sec  = (time_t)ep;
        tv.tv_usec = 0;
        settimeofday(&tv, nullptr);
      }
      if (rideOn && rideCur.startEpoch == 0)           // ride started before the clock was known: date it back
        rideCur.startEpoch = (uint32_t)(ep - (long long)((millis() - rideStartMs) / 1000UL));
      if (!timeKnown) {
        timeKnown = true;
        klog("Clock set from phone (uptime %lus)", (unsigned long)(millis() / 1000UL));
      }
    }
  } else if (strncmp(msg, "SAVE_LOG:", 9) == 0) {
    int kb = ext.logMaxKb, days = ext.logKeepDays, sec = ext.logRideSec;
    if (sscanf(msg + 9, "%d,%d,%d", &kb, &days, &sec) == 3) {
      ext.logMaxKb    = (uint16_t)constrain(kb, 32, 2048);
      ext.logKeepDays = (uint8_t)constrain(days, 0, 255);
      ext.logRideSec  = (uint8_t)constrain(sec, 0, 60);
      markConfigDirty();
      klog("Log settings: max %u KB, keep %u days, ride data %u s", ext.logMaxKb, ext.logKeepDays, ext.logRideSec);
      sendConfigJson(num);
    }
  } else if (strncmp(msg, "TAB:", 4) == 0) {
    if (num != BLE_CLIENT_ID) state.uiActiveTab = (uint8_t)constrain(atoi(msg + 4), 0, 5);
  } else if (strncmp(msg, "CH_WATCH:", 9) == 0) {
#if ENABLE_BLE
    if (num == BLE_CLIENT_ID) bleChWatch = atoi(msg + 9) != 0;
#endif
  } else if (strcmp(msg, "GET_CFG") == 0) {
    sendConfigJson(num);
    sendProfilesJson(num);
  } else if (strcmp(msg, "LOG_GET") == 0) {
    sendLogBacklog(num);
  } else if (strncmp(msg, "CMD:", 4) == 0) {
    execCommand(num, msg + 4);
  } else if (strncmp(msg, "SET_SRC:", 8) == 0) {
    setControlSource((uint8_t)atoi(msg + 8));
    broadcastConfig();
  } else if (strncmp(msg, "DEV_DRIVE:", 10) == 0) {
    uint8_t on = (atoi(msg + 10) == 1) ? 1 : 0;
    if (isArmed()) {
      klog("Developer options: disarm first");
    } else if (on != ext.devPhoneDrive) {
      ext.devPhoneDrive = on;
      if (!on && cfg.ctrlSource == SRC_WEB) setControlSource(SRC_RC);
      markConfigDirty();
      klog("Developer option phone driving: %s", on ? "ON - drive only on a stand, keep the kill switch at hand" : "off");
    }
    broadcastConfig();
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
    if (got >= 10 && idx >= 0 && idx < lib.count) {          // idx = library index
      ProfileConfig &p = lib.cfg[idx];
      ProfileExt    &e = lib.ext[idx];
      p.maxSpeed    = (int16_t)constrain(spd, 50, MAX_DRIVE_VAL);
      p.maxSteer    = (int16_t)constrain(str, 50, MAX_DRIVE_VAL);
      e.startSpeed  = (int16_t)constrain(spd0, 0, MAX_DRIVE_VAL);
      e.startSteer  = (int16_t)constrain(str0, 0, MAX_DRIVE_VAL);
      p.thrExpo     = (uint8_t)constrain(te, 0, 80);
      p.steerExpo   = (uint8_t)constrain(se, 0, 80);
      p.rampStep    = (uint16_t)constrain(ru, 2, 2000);
      e.rampDown    = (uint16_t)constrain(rd, 2, 4000);
      e.revLimitPct = (uint8_t)constrain(rv, 10, 100);
      if (got >= 11) e.vLimKmh = (uint8_t)constrain(vl, 0, 60);
      sanitizeProfile((uint8_t)idx);
      markConfigDirty();
      klog("Profile #%d (%s) saved", idx + 1, p.name);
      broadcastProfiles();
    }
  } else if (strncmp(msg, "PROF_NAME:", 10) == 0) {
    // PROF_NAME:<idx>|<name>
    int idx = atoi(msg + 10);
    const char *sep = strchr(msg + 10, '|');
    if (sep && idx >= 0 && idx < lib.count) {
      char nm[sizeof(lib.cfg[0].name)];
      size_t k = 0;
      for (const char *c = sep + 1; *c && k < sizeof(nm) - 1; c++) if ((uint8_t)*c >= 0x20 && *c != '"' && *c != '\\') nm[k++] = *c;
      nm[k] = '\0';
      if (k) { strlcpy(lib.cfg[idx].name, nm, sizeof(nm)); markConfigDirty(); }
      broadcastProfiles();
    }
  } else if (strncmp(msg, "PROF_ADD:", 9) == 0) {
    // PROF_ADD:<copy from idx> (-1 = default values)
    int src = atoi(msg + 9);
    if (lib.count >= MAX_PROFILES) {
      klog("New profile rejected: library full (%u profiles) - delete one first", MAX_PROFILES);
    } else {
      uint8_t i = lib.count;
      if (src >= 0 && src < lib.count) { lib.cfg[i] = lib.cfg[src]; lib.ext[i] = lib.ext[src]; }
      else                             { lib.cfg[i] = PROF_DEF_CFG; lib.ext[i] = PROF_DEF_EXT; }
      char nm[24];
      snprintf(nm, sizeof(nm), "%.10s %u", (src >= 0 && src < lib.count) ? lib.cfg[src].name : "PROFILE", i + 1);
      strlcpy(lib.cfg[i].name, nm, sizeof(lib.cfg[i].name));
      lib.count++;
      sanitizeProfile(i);
      markConfigDirty();
      klog("Profile #%u (%s) created", i + 1, lib.cfg[i].name);
    }
    broadcastProfiles();
  } else if (strncmp(msg, "PROF_DEL:", 9) == 0) {
    int idx = atoi(msg + 9);
    if (idx < 0 || idx >= lib.count) {
      // ignore
    } else if (lib.count <= 1) {
      klog("Delete rejected: the last profile cannot be deleted");
    } else if (slotProf(0) == idx || slotProf(1) == idx || slotProf(2) == idx) {
      klog("Delete rejected: profile #%d is assigned to a switch position - assign another one first", idx + 1);
    } else {
      klog("Profile #%d (%s) deleted", idx + 1, lib.cfg[idx].name);
      for (uint8_t i = (uint8_t)idx; i + 1 < lib.count; i++) { lib.cfg[i] = lib.cfg[i + 1]; lib.ext[i] = lib.ext[i + 1]; }
      lib.count--;
      for (uint8_t s = 0; s < 3; s++) if (lib.slot[s] > idx) lib.slot[s]--;
      markConfigDirty();
    }
    broadcastProfiles();
  } else if (strncmp(msg, "PROF_SLOT:", 10) == 0) {
    // PROF_SLOT:<slot 0..2>,<library idx>
    int s = -1, idx = -1;
    if (sscanf(msg + 10, "%d,%d", &s, &idx) == 2 && s >= 0 && s <= 2 && idx >= 0 && idx < lib.count) {
      lib.slot[s] = (uint8_t)idx;
      markConfigDirty();
      klog("Switch position %d -> profile #%d (%s)", s + 1, idx + 1, lib.cfg[idx].name);
    }
    broadcastProfiles();
  } else if (strncmp(msg, "PROF_IMPORT:", 12) == 0) {
    uint8_t added = 0;
    const char *r = importProfiles(msg + 12, length - 12, &added);
    klog("Profile import: %s (%u added)", r, added);
    broadcastProfiles();
  } else if (strncmp(msg, "IMPORT:", 7) == 0) {
    const char *r = importSettings(msg + 7, length - 7);
    klog("Settings import: %s", r);
    cfgReqMask = 0xFF;
    broadcastProfiles();
  } else if (strcmp(msg, "EXPORT") == 0) {
    exportReqMask |= (uint8_t)(1u << (num & 7));
  } else if (strcmp(msg, "RIDES_GET") == 0) {
    sendRidesJson(num);
  } else if (strncmp(msg, "RIDE_GET:", 9) == 0) {
    traceId = (uint32_t)strtoul(msg + 9, nullptr, 10);
    traceOff = 0;
    traceLen = 0;
    traceClient = (int8_t)num;
  } else if (strncmp(msg, "RIDE_NAME:", 10) == 0) {     // RIDE_NAME:<id>,<name>  (empty name = number only)
    char *e = nullptr;
    uint32_t id = (uint32_t)strtoul(msg + 10, &e, 10);
    const char *nm = (e && *e == ',') ? e + 1 : "";
    const char *err = rideRename(id, nm);
    if (err) klog("Rename ride #%lu rejected: %s", (unsigned long)id, err);
    else { klog("Ride #%lu renamed", (unsigned long)id); ridesReqMask = 0xFF; memset(ridesOff, 0, sizeof(ridesOff)); }
  } else if (strncmp(msg, "RIDE_CFG:", 9) == 0) {      // RIDE_CFG:<end mode 0..3>,<switch channel 0..15 / 255>
    int md = 0, ch = 255;
    if (sscanf(msg + 9, "%d,%d", &md, &ch) >= 1) {
      ext.rideEnd  = (uint8_t)constrain(md, 0, 3);
      ext.chRideP1 = (ch >= 0 && ch < 16) ? (uint8_t)(ch + 1) : 0;
      markConfigDirty();
      klog("Ride end: %s", ext.rideEnd == RIDE_END_APP ? "END RIDE button" : ext.rideEnd == RIDE_END_SWITCH ? "switch" :
                           ext.rideEnd == RIDE_END_BOARD ? "board off" : "disarm");
      broadcastConfig();
    }
  } else if (strcmp(msg, "RIDE_END") == 0) {
    if (rideOn) { rideEndReq = true; klog("Ride ended (button)"); }
  } else if (strcmp(msg, "RIDES_CLEAR") == 0) {
    if (isArmed()) klog("Delete rides rejected: ARMED - disarm first");
    else { rideClearAll(); ridesReqMask = 0xFF; memset(ridesOff, 0, sizeof(ridesOff)); }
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
      applyTxPower(ext.wifiTxDbm);                 // Sendeleistung sofort, Kanal nach Neustart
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
// BLUETOOTH: received lines -> same command handler as the WebSocket (client BLE_CLIENT_ID)
// ============================================================================
#if ENABLE_BLE
static void bleService() {
  if (bleConnEvt) {
    bleConnEvt = false;
    if (bleSub) bleTxClear();                        // fresh start for a new subscriber
    klog(bleSub ? "Bluetooth app subscribed - sending data" : "Bluetooth app connected");
  }
  bleTxDrain();
  // Channel view / channel learning in the app: all 16 channels 5x per second while the app asks for them
  // (the web page gets them in the "dbg" frame, which is too large for Bluetooth)
  static uint32_t lastChMs = 0;
  if (bleChWatch && bleConnected() && millis() - lastChMs >= 200) {
    lastChMs = millis();
    char b[180];
    int n = snprintf(b, sizeof(b), "{\"type\":\"ch\",\"r\":%d,\"c\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]}",
                     state.rcConnected ? 1 : 0,
                     rcChannels[0], rcChannels[1], rcChannels[2], rcChannels[3], rcChannels[4], rcChannels[5],
                     rcChannels[6], rcChannels[7], rcChannels[8], rcChannels[9], rcChannels[10], rcChannels[11],
                     rcChannels[12], rcChannels[13], rcChannels[14], rcChannels[15]);
    bleSendLine(b, clampLen(n, sizeof(b)));
  }
  if (bleDiscEvt) {
    bleDiscEvt = false;
    bleTxClear();
    bleChWatch = false;
    CtrlLock l;
    uint8_t keep = (uint8_t)~(1u << BLE_CLIENT_ID);
    cfgReqMask &= keep; profReqMask &= keep; ridesReqMask &= keep; exportReqMask &= keep;
    if (termClient == BLE_CLIENT_ID) termClient = -1;
    if (traceClient == BLE_CLIENT_ID) traceClient = -1;
    if (backlogClient == BLE_CLIENT_ID) backlogClient = -1;
    if (state.webArmed && state.webOwner == (int8_t)BLE_CLIENT_ID) {
      // the driving app is gone -> off at once, not only after the 350 ms timeout
      state.webArmed    = false;
      state.webTimedOut = true;
      state.webThrRaw   = 0;
      state.webSteerRaw = 0;
      klog("Driving app disconnected - disarmed");
    }
    if (state.webOwner == (int8_t)BLE_CLIENT_ID) state.webOwner = -1;
    klog("Bluetooth app disconnected (reason 0x%03X)", (unsigned)bleDiscReason);
  }
  static char     line[BLE_RX_BUF];
  static uint16_t len = 0;
  static bool     overflow = false;
  uint16_t budget = 1024;
  while (budget--) {
    uint8_t c = 0;
    bool have;
    portENTER_CRITICAL(&bleMux);
    have = (bleRxTail != bleRxHead);
    if (have) { c = bleRx[bleRxTail]; bleRxTail = (uint16_t)((bleRxTail + 1) % BLE_RX_BUF); }
    portEXIT_CRITICAL(&bleMux);
    if (!have) break;
    if (c == '\n' || c == '\r') {
      if (len && !overflow) {
        line[len] = '\0';
        bleRxLines++;
        CtrlLock l;
        onWsEventLocked(BLE_CLIENT_ID, WStype_TEXT, (uint8_t *)line, len);
      } else if (overflow) {
        klog("Bluetooth: message too long (max. %u bytes) - ignored", BLE_RX_BUF - 1);
      }
      len = 0;
      overflow = false;
    } else if (len < BLE_RX_BUF - 1) {
      line[len++] = (char)c;
    } else {
      overflow = true;
    }
  }
}
#else
static void bleService() {}
#endif

// ============================================================================
// STATUS LED BLINKCODES (Onboard-LED GPIO2) & HILFSAUSGAENGE
// ============================================================================
static void setLed(bool on) {
  static int8_t last = -1;
  if (last == (int8_t)on) return;      // nur bei Aenderung schreiben
  last = (int8_t)on;
  digitalWrite(PIN_LED, on ? LED_ON_LEVEL : !LED_ON_LEVEL);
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
  // A pin is only configured as output once it is really needed (keeps GPIO25/GPIO26 free for other uses)
  if (!ready1 && (state.aux1On || ext.aux1Inv)) { pinMode(PIN_AUX1, OUTPUT); ready1 = true; l1 = -1; }
  if (!ready2 && (state.aux2On || ext.aux2Inv)) { pinMode(PIN_AUX2, OUTPUT); ready2 = true; l2 = -1; }
  if (ready1 && l1 != (int8_t)lv1) { l1 = (int8_t)lv1; digitalWrite(PIN_AUX1, lv1 ? HIGH : LOW); }
  if (ready2 && l2 != (int8_t)lv2) { l2 = (int8_t)lv2; digitalWrite(PIN_AUX2, lv2 ? HIGH : LOW); }
#endif
}

// ============================================================================
// CONTROL TASK, PAGE SERVING, OTA, SETUP & MAIN LOOP
// ============================================================================
bool staConnecting = false;

// ---- Steuer-Task (Kern 1, Prioritaet 5 - ueber loop()) ----
// Alle 5 ms: ELRS- und Board-UART abholen. Alle 20 ms (KartLink) bzw. txIntervalMs: Steuerung
// rechnen und genau EINEN Befehl senden. Laeuft unabhaengig von WLAN, Webseite und Handy;
// das Board erkennt jede Unregelmaessigkeit an der Sequenznummer.
static void controlTask(void *arg) {
  (void)arg;
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastCtrlMs = 0, lastCrsfTx = 0, lastBpsMs = 0, lastBytes = 0, lastCrumbMs = 0;

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_TICK_MS));
    CtrlLock l;
    uint32_t now = millis();

    pollCrsfUart();
    pollStmUart();

    if (now - lastBpsMs >= 1000) {
      state.stmBytesPerSec = state.stmBytesTotal - lastBytes;
      lastBytes = state.stmBytesTotal;
      lastBpsMs = now;
    }

    uint32_t period = (cfg.protoMode == PROTO_KART) ? KART_TX_MS : cfg.txIntervalMs;
    if (now - lastCtrlMs >= period) {
      uint32_t gap = now - lastCtrlMs;
      bool stalled = (lastCtrlMs != 0) && (gap > period * 3U + 40U);
      float dt = (gap > 200) ? 0.2f : (gap / 1000.0f);
      lastCtrlMs = now;
      if (stalled) {
        // The task was blocked (flash write, long web command): never continue with an old ramp value.
        state.outSpeed    = 0;
        state.targetSpeed = 0;
        stallCount++;
        if (gap > maxStallMs) maxStallMs = gap;
        klog("Control stall %lu ms - output reset", (unsigned long)gap);
        if (gap > 400 && isArmed()) {
          // The board has already braked by itself. Do not let it "wake up" and accelerate:
          // the driver has to arm again on purpose.
          state.rcArmed         = false;
          state.armSwitchWasLow = false;
          state.webArmed        = false;
          state.webLock         = true;
          klog("Disarmed after control stall - arm again");
        }
      }
      updateControlAndFailsafe(dt);
      sendStmCommand(state.outSteer, state.outSpeed);
      rideTick(now, dt);
    }

    if (now - lastCrsfTx >= 200) {
      lastCrsfTx = now;
      sendCrsfBatteryTelemetry();
#if ENABLE_CRSF_SPEED
      sendCrsfSpeedTelemetry();
#endif
    }

    if (now - lastCrumbMs >= 500) {
      lastCrumbMs = now;
      updateBreadcrumbs();
    }

    applyAuxOutputs();
    updateStatusLed();
  }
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

// Sends the web page in chunks. This only blocks loop() - the control task keeps running.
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
  const uint32_t startMs = millis();
  size_t pos = 0;
  while (pos < total) {
    if (!server.client().connected() || (millis() - startMs) > 15000UL) break;
    size_t n = total - pos;
    if (n > 2048) n = 2048;
    server.sendContent_P(INDEX_HTML + pos, n);
    pos += n;
    webSocket.loop();                  // a driving phone keeps its link while another one loads the page
  }
}

// ---- Log files in the browser: /logs (list), /logs/get?f=00012.log[&dl=1], POST /logs/clear ----
static void handleLogList() {
  if (!isArmed() && !otaActive) plFlush();               // show everything collected so far
  uint32_t total = 0;
  int n = plScan(&total);
  String h;
  h.reserve(1200 + n * 170);
  h += F("<!DOCTYPE html><html><head><meta name=viewport content=\"width=device-width,initial-scale=1\">"
         "<title>LeTelemetryOS logs</title><style>body{font-family:sans-serif;background:#111;color:#eee;padding:14px}"
         "a{color:#4cf}td{padding:4px 10px 4px 0;font-family:monospace}button{padding:6px 12px}</style></head><body>"
         "<h3>LeTelemetryOS - log files</h3><p>");
  char b[200];
  snprintf(b, sizeof(b), "%d file(s), %lu KB of max. %lu KB. Not yet written (RAM): %u bytes%s.<br>",
           n, (unsigned long)((total + 1023) / 1024), (unsigned long)(plBudget() / 1024), (unsigned)plLen,
           isArmed() ? " - written after disarming" : "");
  h += b;
  h += F("Lines: time, event text. Ride data lines \"D\": km/h, volt, amp (+ discharge / - charge), board &deg;C, "
         "throttle out, steer out, board state (hex: 01 E-stop, 04 speed limit, 08 regen limit, 10 dissipating), "
         "ELRS LQ %, error code.</p><table>");
  for (int i = n - 1; i >= 0; i--) {                       // newest first
    char name[12], when[24] = "-";
    snprintf(name, sizeof(name), "%05lu.log", (unsigned long)plList[i].no);
    if (plList[i].mt > PL_EPOCH_VALID) {
      time_t t = plList[i].mt + (time_t)tzOffMin * 60;
      struct tm tmv;
      gmtime_r(&t, &tmv);
      strftime(when, sizeof(when), "%Y-%m-%d %H:%M", &tmv);
    }
    snprintf(b, sizeof(b), "<tr><td><a href=\"/logs/get?f=%s\">%s</a></td><td>%lu KB</td><td>%s</td>"
             "<td><a href=\"/logs/get?f=%s&dl=1\">download</a></td></tr>",
             name, name, (unsigned long)((plList[i].size + 1023) / 1024), when, name);
    h += b;
  }
  h += F("</table><br><form method=POST action=/logs/clear onsubmit=\"return confirm('Delete ALL log files?')\">"
         "<button>DELETE ALL</button></form><p><a href=\"/\">back</a></p></body></html>");
  server.send(200, "text/html", h);
}

static void handleLogGet() {
  String f = server.arg("f");
  if (!plFileNum(f.c_str())) { server.send(400, "text/plain", "bad file name"); return; }
  File fl = LittleFS.open(String(LOG_DIR "/") + f, "r");
  if (!fl) { server.send(404, "text/plain", "not found"); return; }
  if (server.hasArg("dl")) server.sendHeader("Content-Disposition", "attachment; filename=LeTelemetryOS_" + f.substring(0, 5) + ".txt");
  server.streamFile(fl, "text/plain");
  fl.close();
}

static void handleLogClear() {
  if (isArmed()) { server.send(423, "text/plain", "ARMED - disarm first"); return; }
  plClearAll();
  klog("All log files deleted (web)");
  server.sendHeader("Location", "/logs");
  server.send(303);
}

#if ENABLE_OTA
// ---- Firmware update in the browser (/update) ----
// The password (= Wi-Fi password of the kart) is typed into the page and sent in the X-OTA-Pass header.
// Until 5.1.2 this was an HTTP login (user "admin") that nobody knew about - the browser asked again and
// again. Rejected while armed; while an upload runs, arming is blocked (otaActive).
static bool otaAuthOk = false, otaRejected = false;

static const char OTA_PAGE[] =
  "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content=\"width=device-width,initial-scale=1\">"
  "<title>LeTelemetryOS update</title><style>body{font-family:sans-serif;background:#111;color:#eee;padding:20px;max-width:560px}"
  "input,button{font-size:16px;margin:6px 0;padding:8px;width:100%;box-sizing:border-box}button{background:#f59e0b;border:0;color:#111;font-weight:bold}"
  "#bar{height:14px;background:#333;border-radius:4px;overflow:hidden}#fill{height:100%;width:0;background:#38bdf8}"
  ".hint{color:#999;font-size:13px}</style></head><body>"
  "<h3>LeTelemetryOS - firmware update (ESP32)</h3>"
  "<p class=hint>File: <b>LeTelemetryOS_ota.bin</b> from the GitHub release, or in the Arduino IDE Sketch &rarr; "
  "Export compiled binary &rarr; <b>LeTelemetryOS.ino.bin</b> (not bootloader / partitions / merged). The kart must be disarmed.</p>"
  "<label>Password (the Wi-Fi password of the kart)</label><input id=pw type=password autocomplete=current-password>"
  "<input id=f type=file accept=.bin><button id=go onclick=up()>UPDATE</button>"
  "<div id=bar><div id=fill></div></div><p id=st></p>"
  "<p class=hint><a href=/ style=color:#38bdf8>&larr; back</a></p>"
  "<script>function up(){var f=document.getElementById('f').files[0],s=document.getElementById('st');"
  "if(!f){s.textContent='Choose the .bin file first.';return}"
  "var x=new XMLHttpRequest(),d=new FormData();d.append('firmware',f,f.name);x.open('POST','/update');"
  "x.setRequestHeader('X-OTA-Pass',document.getElementById('pw').value);"
  "x.upload.onprogress=function(e){if(e.lengthComputable){var p=Math.round(e.loaded*100/e.total);"
  "document.getElementById('fill').style.width=p+'%';s.textContent='Uploading '+p+' %'}};"
  "x.onload=function(){s.textContent=x.responseText;s.style.color=x.status==200?'#4ade80':'#f87171';"
  "if(x.status==200)setTimeout(function(){location.href='/'},8000);else document.getElementById('go').disabled=false};"
  "x.onerror=function(){s.textContent='Connection lost - if the upload was complete, the kart is restarting.';"
  "document.getElementById('go').disabled=false};document.getElementById('go').disabled=true;x.send(d)}</script></body></html>";

static void otaSetup() {
  server.on("/update", HTTP_GET, []() { server.send(200, "text/html", OTA_PAGE); });
  server.on("/update", HTTP_POST,
    []() {                                           // after the upload
      if (otaRejected) {
        otaRejected = false;
        server.send(423, "text/plain", "ARMED - disarm before updating");
        return;
      }
      if (!otaAuthOk) {                              // no WWW-Authenticate header: the browser does not pop up a login
        server.send(403, "text/plain", "Wrong password - it is the Wi-Fi password of the kart (default kart1234).");
        return;
      }
      bool ok = !Update.hasError();
      server.sendHeader("Connection", "close");
      server.send(ok ? 200 : 500, "text/plain", ok ? "Update OK - the kart restarts, this page reloads in a few seconds."
                                                   : (String("Update FAILED: ") + Update.errorString()).c_str());
      if (ok) {
        klog("Firmware update OK - rebooting");
        plFlush();
        flushOutput(true);
        delay(300);
        ESP.restart();
      }
      otaActive = false;
    },
    []() {                                           // upload chunks
      HTTPUpload &up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        otaAuthOk   = server.header("X-OTA-Pass").equals(cfg.apPass);
        otaRejected = false;
        if (!otaAuthOk) { klog("OTA rejected: wrong password"); return; }
        otaActive = true;                            // from now on no arming ...
        if (isArmed()) {                             // ... and never while armed
          otaActive   = false;
          otaRejected = true;
          klog("OTA rejected: ARMED");
          return;
        }
        klog("OTA start: %s", up.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) klog("OTA begin failed: %s", Update.errorString());
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (otaActive && Update.isRunning()) Update.write(up.buf, up.currentSize);
      } else if (up.status == UPLOAD_FILE_END) {
        if (otaActive && Update.isRunning()) {
          if (Update.end(true)) klog("OTA OK: %u bytes", (unsigned)up.totalSize);
          else                  klog("OTA failed: %s", Update.errorString());
        }
      } else if (up.status == UPLOAD_FILE_ABORTED) {
        if (Update.isRunning()) Update.abort();
        otaActive = false;
        klog("OTA aborted");
      }
    });
}
#endif

// Router (STA) watchdog. While the ESP searches for an unreachable router it hops over all
// channels - the own network hops along and phones hang in "connecting...". So the STA part
// is switched off 10 s after boot (or 5 s after losing the router, e.g. driving away).
static void handleStaWatchdog(uint32_t now) {
  static uint32_t lastCheckMs = 0, badSinceMs = 0;
  if (now - lastCheckMs < 500) return;
  lastCheckMs = now;
  if (!(WiFi.getMode() & WIFI_STA)) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (staConnecting) klog("Router connected (channel %u)", (unsigned)WiFi.channel());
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
  digitalWrite(PIN_LED, !LED_ON_LEVEL);

  // USB (Serial0): log output + panic backtraces. TX buffer -> klog never blocks.
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);

  ctrlMutex = xSemaphoreCreateRecursiveMutex();

  WiFi.persistent(false);              // do not write WiFi data to flash on every boot

  if (!LittleFS.begin(true)) {         // true = format a damaged/empty file system once
    Serial.println("LittleFS mount failed");
  }
  loadConfig();
  state.detectedCrcMode = (cfg.protoMode == PROTO_ROBO) ? 5 : (cfg.protoMode == PROTO_KART ? 4 : 1);

  esp_reset_reason_t rr = esp_reset_reason();
  updateBootLoop(rr);                  // before appendCrashLog() consumes the breadcrumbs
  appendCrashLog(rr);

#if ENABLE_BLE
  // Bluetooth FIRST: the BLE controller + NimBLE host need ~40-50 KB of heap in one go. Started last
  // (5.1.0-5.1.2) it found only ~46 KB left after Wi-Fi and the 64 KB log buffer and failed to start.
  // Before Wi-Fi also means the two radios calibrate one after the other, not at the same moment.
  if (!safeMode) {
    uint32_t h0 = ESP.getFreeHeap();
    bleUp = bleStart();
    bleHeapUsed = h0 - ESP.getFreeHeap();
  }
#endif

  // ELRS receiver: hardware UART1, RX GPIO18 / TX GPIO19, 1 KB RX buffer against CRSF drops
  crsfSerial.setRxBufferSize(1024);
  crsfSerial.begin(CRSF_BAUD, SERIAL_8N1, PIN_CRSF_RX, PIN_CRSF_TX);

  // Hoverboard mainboard: hardware UART2, RX GPIO16 / TX GPIO17
  initStmSerial(cfg.stmBaud);
  sendStmCommand(0, 0);                // immediately a valid "stop" frame after a (brownout) reset

  // Pure WIFI_AP avoids channel-hopping freezes when no router is used.
  // Reduced TX power = smaller current peaks on the 3.3 V rail (brownouts).
  bool useSta = strlen(cfg.staSsid) > 0;
  WiFi.mode(useSta ? WIFI_AP_STA : WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(cfg.apSsid, cfg.apPass, ext.apChannel, 0, 4);
  applyTxPower(safeMode ? 8 : ext.wifiTxDbm);
  if (useSta) {
    WiFi.setAutoReconnect(false);      // no endless channel scanning; the watchdog decides
    WiFi.begin(cfg.staSsid, cfg.staPass);
    staConnecting = true;
  }

  snprintf(pageEtag, sizeof(pageEtag), "\"%08lx\"",
           (unsigned long)fnv1a(__DATE__ __TIME__, sizeof(__DATE__ __TIME__)));
  static const char *hdrKeys[] = { "If-None-Match", "X-OTA-Pass" };
  server.collectHeaders(hdrKeys, 2);
  server.on("/", servePage);
  server.on("/favicon.ico", []() { server.send(204); });   // answer the browser request quietly
  server.on("/logs", HTTP_GET, handleLogList);
  server.on("/logs/get", HTTP_GET, handleLogGet);
  server.on("/logs/clear", HTTP_POST, handleLogClear);
  server.on("/export.json", HTTP_GET, handleExportHttp);
#if ENABLE_OTA
  otaSetup();
#endif
  server.begin();

  webSocket.begin();
  webSocket.onEvent(onWsEvent);
  // Ping every 3 s; a client that does not answer twice is dropped. Otherwise dead phone
  // connections stay forever, occupy the client slots and block new connections.
  webSocket.enableHeartbeat(3000, 2500, 2);

  // Log RAM buffer last: it takes what Bluetooth and Wi-Fi left over (adaptive size, see plInit)
  plInit(isCrashReset(rr));            // log files: next number, RAM buffer, last lines before a crash
  rideInit();                          // ride logger: summaries of the stored rides

  klog("Boot OK (ESP32, %s %s)  Reset: %s", FW_NAME, FW_VERSION, resetReasonName(rr));
#if ENABLE_BLE
  if (bleUp) klog("Bluetooth ready (%s), uses %lu bytes of heap", FW_NAME, (unsigned long)bleHeapUsed);
  else if (!safeMode) klog("Bluetooth did NOT start (heap was %u) - app unavailable, web page still works",
                           (unsigned)(ESP.getFreeHeap() + plBufSize));
#endif
  if (isCrashReset(rr)) klog("CRASH before this boot: %s - see 'crashlog'", resetReasonName(rr));
  if (safeMode) klog("SAFE MODE: %lu crashes in a row right after boot - Bluetooth off, Wi-Fi 8 dBm. "
                     "Check the 3.3 V supply, then 'crashlog'. Normal again after the next clean restart.",
                     (unsigned long)rtcLoopCount);
  klog("Heap %u  Odometer %.1f km  Proto %u @ %lu baud", (unsigned)ESP.getFreeHeap(), ext.totalKm,
       cfg.protoMode, (unsigned long)cfg.stmBaud);
  klog("Log file %05lu.log, RAM buffer %u KB, %lu KB used", (unsigned long)plFileNo, (unsigned)(plBufSize / 1024),
       (unsigned long)plUsedKb);
  if (LittleFS.totalBytes() < 300UL * 1024UL)
    klog("WARNING: file system only %u KB - was partitions.csv used? (see sketch header)", (unsigned)(LittleFS.totalBytes() / 1024));
  if (ext.logRideSec) {
    static const char hdr[] = "# D = ride data: km/h volt amp degC throttle steer boardState LQ error\n";
    plAppend(hdr, sizeof(hdr) - 1, true);
  }

  // Control loop in its own task on core 1 (Wi-Fi runs on core 0), above loop() in priority
  xTaskCreatePinnedToCore(controlTask, "kartCtrl", 8192, nullptr, 5, &ctrlTaskHandle, 1);
}

void loop() {
  static uint32_t lastFastTelMs = 0;
  static uint32_t lastSlowTelMs = 0;
  static uint32_t lastDbgTelMs  = 0;
  static uint32_t lastHeapMs    = 0;

  server.handleClient();
  webSocket.loop();

  uint32_t now = millis();
  handleStaWatchdog(now);

  if (now - lastHeapMs >= 1000) {
    lastHeapMs = now;
    uint32_t h = ESP.getFreeHeap();
    if (h < minHeap) minHeap = h;
  }

  // At most one telemetry message per loop pass (spreads the network work).
  uint32_t slowEvery = (fastIntervalMs * 3 > 250) ? fastIntervalMs * 3 : 250;
  if (now - lastFastTelMs >= fastIntervalMs) {
    lastFastTelMs = now;
    noteWsResult(broadcastFastTelemetry());
  } else if (now - lastSlowTelMs >= slowEvery) {
    lastSlowTelMs = now;
    broadcastSlowTelemetry();
  } else if (now - lastDbgTelMs >= 300) {
    // Debug / channel data, only while the matching tab is open.
    lastDbgTelMs = broadcastDebugTelemetry() ? now - 250 : now;
  }

  // 60 s without a crash: the boot-loop counter starts again from zero
  if (rtcLoopCount && now > 60000) rtcLoopCount = 0;
  bleService();                        // Bluetooth app: received commands
  servicePendingReplies();
  flushOutput(false);
  handleConfigSave(now);
  rideService(now);                    // ride logger: write a finished ride (only disarmed)
  plService(now);                      // log files: ride data + write the RAM buffer (only disarmed)
  delay(1);                           // let the idle task run (loop shares core 1 with the control task)
}

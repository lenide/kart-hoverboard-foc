# 📜 Changelog

Version numbers cover the whole package: 🛹 board firmware, 📡 LeTelemetryOS (ESP32) and 📱 the Android app.

## [5.1.1] - 2026-12-11

### 🐛 Fixed
- 🛹 **Hard wheel shaking after an ESP crash.** The KartLink emergency brake braked at full current against the measured direction of rotation. At low speed that measurement lags up to 125 ms behind, so a light wheel on a stand was driven backwards past zero and swung back and forth for as long as the emergency stop stayed latched. Now the brake direction is fixed when the E-stop triggers, the brake ends for good at standstill and it never drives the wheel the other way. If the kart then starts rolling by itself (downhill), it brakes again. In the simulation: 61 → 1 torque reversals on the stand, kart behaviour unchanged.
- 📡 **The app could not find the kart over Bluetooth.** The 128-bit service UUID ended up in the scan response, where many Android phones ignore it for scan filters. The UUID is now in the advertisement itself, and the name moved to the scan response. The app also searches by name, so it finds a kart that still runs 5.1.0.

### 🛡️ Changed
- 🎮 **Driving from the phone is now a developer option and off by default.** Bluetooth and Wi-Fi can drop out or lag, and a phone has no real kill switch. The phone-control cards on the web page and the new DRIVE tab in the app only appear after you turn it on. Turn it on with the developer options in the app or on the web page (DEBUG tab), or with the terminal command `set devdrive 1`. It can't be switched while armed. Settings from 5.1.0 stay valid.
- 📱 **The app can drive** when that option is on: there is a source switch, an ENABLE button and two touch pads. Leaving the tab, sending the app to the background or losing the Bluetooth link disarms at once, not only after the 350 ms timeout.
- 📱 **The app is in English**, with German available under Setup → App → Language. To unlock the developer options, tap the version line 7 times.
- 📡 Bluetooth now starts 2 s after Wi-Fi, so the two radios don't calibrate at the same moment (that is the largest current peak of the boot).

### ➕ Added
- 📡 **Safe mode against boot loops.** After 3 crashes in a row shortly after boot, the ESP starts without Bluetooth and with 8 dBm Wi-Fi, so the web page and `crashlog` stay reachable. The next clean restart returns to normal.

## [5.1.0] - 2026-12-11

### ➕ Added
- 🏷️ **Rebranding: LeTelemetryOS** (formerly "Kart Telemetry OS"). The Wi-Fi and Bluetooth name is `LeTelemetryOS`, and the sketch now lives in this repository (`esp32/LeTelemetryOS`).
- 📱 **Android app** (native, Kotlin/Compose) over Bluetooth LE. It covers live data, profiles, all settings, rides, the console and export/import.
- 📶 **Bluetooth LE** on the ESP32 (Nordic UART Service, NimBLE). It has the same commands and telemetry as the web UI, but no driving commands.
- 🎛️ **Profile library** with up to 12 named profiles. Any profile can be assigned to the 3 positions of the profile switch, and single profiles can be created, copied, deleted, exported and imported.
- 🏁 **Ride logger** (RIDES tab). Every ride is saved with distance, duration, average speed (while moving), top speed and a speed trace at 1 sample/s. It also tracks the all-time top speed and keeps the latest 100 summaries and 20 traces.
- 💾 **Export/import settings** as JSON (`/export.json`, web UI and app). Wi-Fi credentials are not included.
- 🚫 **Greyed-out options show a reason.** Examples: the speed limit without KartLink, UART settings while armed, the reverse switch with bidirectional throttle, deleting a profile that is assigned to the switch.
- ⚙️ GitHub Actions build all three parts, and a tag `v*` creates a release.

### 🔧 Changed
- 🚦 The speed limit now needs KartLink v2, because the limiter runs on the board. The old ESP-side controller for the EFeru/RoboDurden firmware was removed: it could not brake through the regen limiter.
- 🗂️ **New partition table** (2 × 1.75 MB app for OTA, 384 KB storage). Coming from 5.0, flash once over USB; this resets the settings.
- 🛹 Speed limiter retuned. The gain adapts to the measured load, the limiter looks ahead while accelerating, and it only brakes if the kart doesn't slow down by itself. This stops the brake from knocking on the stand. *Not yet tested on the stand.*

### 🐛 Fixed
- 🛹 E09 right after arming. The USART interrupt didn't check the IDLE flag, so every feedback frame that was sent cut the next command in two.

## [5.0.0] - 2026-12-09
- 📡 Moved from the ESP8266 to the ESP32, with the control loop in its own task, OTA updates, a crash log and log files.
- 🔗 KartLink v2 between the ESP32 and the board, with a watchdog emergency stop (E09) and the speed limit on the board.
- 🔋 Battery current in the board's feedback.

## [4.4] - 2026-12-07
- 🏁 Last ESP8266 version (Kart Telemetry OS).
- 🛹 Board: regen limiting by a voltage curve (41.0–41.8 V, 8 A), dissipative braking via d-current, and battery calibration.

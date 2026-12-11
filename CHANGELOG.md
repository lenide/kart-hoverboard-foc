# Changelog

Version numbers cover the whole package (board firmware, LeTelemetryOS, app).

## [Unreleased]

### Fixed
- Board: **hard wheel shaking after an ESP crash.** The KartLink emergency brake braked at full current against the measured direction of rotation, which lags up to 125 ms behind at low speed. A light wheel (on a stand) was driven backwards past zero and swung back and forth for as long as the emergency stop stayed latched. Now the brake direction is fixed when the E-stop triggers, the brake ends for good at standstill and never drives the wheel the other way. If the kart then starts rolling by itself (downhill), it brakes again. Simulation: 61 → 1 torque reversals on the stand, kart behaviour unchanged.

## [5.1.0] - 2026-12-11

### Added
- **Rebranding: LeTelemetryOS** (formerly "Kart Telemetry OS"). Wi-Fi and Bluetooth name `LeTelemetryOS`. The sketch now lives in this repository (`esp32/LeTelemetryOS`).
- **Android app** (native, Kotlin/Compose) over Bluetooth LE: live data, profiles, all settings, rides, console, export/import.
- **Bluetooth LE** on the ESP32 (Nordic UART Service, NimBLE). Same commands and telemetry as the web UI, but no driving commands.
- **Profile library**: up to 12 named profiles. Any profile can be assigned to the 3 positions of the profile switch. Create, copy, delete, export and import single profiles.
- **Ride logger** (RIDES tab): every ride with distance, duration, average (while moving) and top speed, plus a speed trace at 1 sample/s. Also the all-time top speed. Keeps the latest 100 summaries and 20 traces.
- **Export/import settings** as JSON (`/export.json`, web UI and app). Wi-Fi credentials are not included.
- **Greyed-out options with a reason**, e.g. speed limit without KartLink, UART settings while armed, reverse switch with bidirectional throttle, deleting a profile that is assigned to the switch.
- GitHub Actions build all three parts. A tag `v*` creates a release.

### Changed
- The speed limit now requires KartLink v2 (limiter on the board). The old ESP-side controller for the EFeru/RoboDurden firmware was removed because it could not brake through the regen limiter.
- **New partition table** (2 × 1.75 MB app for OTA, 384 KB storage). Coming from 5.0, flash once over USB; this resets the settings.
- Board: speed limiter retuned. The gain adapts to the measured load, it looks ahead while accelerating, and it only brakes if the kart doesn't slow down by itself. This stops the brake from knocking on the stand. *Not yet tested on the stand.*

### Fixed
- Board: E09 right after arming. The USART interrupt didn't check the IDLE flag, so every feedback frame sent cut the next command in two.

## [5.0.0] - 2026-12-09
- Moved from the ESP8266 to the ESP32: control loop in its own task, OTA updates, crash log, log files.
- KartLink v2 between the ESP32 and the board, watchdog emergency stop (E09), speed limit on the board.
- Battery current in the board's feedback.

## [4.4] - 2026-12-07
- Last ESP8266 version (Kart Telemetry OS). Board: regen limiting by a voltage curve (41.0–41.8 V, 8 A), dissipative braking via d-current, battery calibration.

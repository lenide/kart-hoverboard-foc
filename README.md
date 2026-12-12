# Hoverboard Kart · LeTelemetryOS

[![Build](https://github.com/lenide/kart-hoverboard-foc/actions/workflows/build_on_commit.yml/badge.svg)](https://github.com/lenide/kart-hoverboard-foc/actions/workflows/build_on_commit.yml)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

> [!NOTE]
> **This project contains AI-generated content.** Large parts of the code (board firmware changes, the ESP32 sketch, the Android app) and of this documentation were written with the help of an AI assistant (Claude) and then tested by a human on one kart. Read the code before you trust it with your own vehicle, and test on a stand with the wheels in the air first.

A go-kart built from hoverboard parts: the stock mainboard drives the two hub motors with field-oriented control, an ESP32 sits in between as the "brain", and your phone shows everything live.

```
RadioMaster Pocket ──ELRS──▶ ER6 receiver ──CRSF──▶ ESP32 (LeTelemetryOS) ──KartLink v2──▶ hoverboard mainboard ──▶ 2 hub motors
                                                      │            │
                                           phone (Wi-Fi, web UI)   phone (Bluetooth, Android app)
```

**Ready-made files** (board firmware, ESP32 firmware, APK) are on the **[Releases page](https://github.com/lenide/kart-hoverboard-foc/releases)**.

---

## What's in the box

| Part | Folder | Runs on |
|---|---|---|
| **Board firmware**: FOC motor control + KartLink v2, regen limiting, speed limiter | `Src/`, `Inc/` | Hoverboard mainboard (STM32F103 / GD32F103) |
| **LeTelemetryOS**: receiver input, control loop, telemetry, web UI, Bluetooth | `esp32/LeTelemetryOS/` | ESP32 DevKit V1 |
| **LeTelemetryOS app**: settings and live telemetry over Bluetooth | `android/` | Android 8.0+ |

### Board firmware
- 🔗 **KartLink v2**: a 12-byte command every 20 ms with CRC16 and sequence numbers. 3 bad frames in a row → emergency stop with full brake (E09). Driving is only possible again after 100 clean frames and ARM off → on.
- 🔋 **Regen limiting**: braking current follows the battery voltage (41.0–41.8 V, max. 8 A), so a full battery doesn't make the BMS cut out mid-brake.
- 🔥 **Dissipative braking**: when the battery can't take more energy, the brake energy is turned into heat in the motors (d-current).
- 🐢 **Speed limiter on the board**: limits torque based on the real wheel speed and brakes downhill through the regen limiter.

### LeTelemetryOS (ESP32)
- 📡 ELRS/CRSF input from the ER6, telemetry back to the radio (battery, speed)
- ⏱️ Control loop on its own CPU core, independent of Wi-Fi and Bluetooth
- 🌐 Web UI over its own Wi-Fi: live data, channel mapping (LEARN: move the stick or switch on the remote to assign it), profiles, diagnostics, terminal, logs, OTA updates
- 🎚️ **Profile library**: up to 12 named profiles, any of them on the 3 positions of the profile switch
- 📈 **Ride logger**: every ride with a speed graph, average and top speed, a name and file export. It starts with ARM and ends with DISARM, an END RIDE button, a switch on the remote or when the board is switched off (your choice)
- 💾 **Backup**: export and import all settings and profiles as JSON
- 🚫 Options that can't be used right now are **greyed out, with the reason shown below**

### Android app
- Native app (Kotlin / Jetpack Compose), not a web app
- Live view, profiles, all settings, rides with graphs, console, export and import
- GPS route of every ride from the phone, a speed heat map on OpenStreetMap, AVG / TOP / MIN for any section you tap, replay, GPX export and import
- English by default, German under Setup → App → Language
- 🧪 **Driving from the phone is a hidden developer option** (app and web page), off by default. Bluetooth and Wi-Fi can drop out or lag and a phone has no real kill switch, so use it only on a stand with the wheels in the air. In the app: Setup → Developer options (at the bottom) → SHOW, then turn on "Drive with the phone". A DRIVE tab appears in the bottom bar.

---

## Compared with the original firmware

This is based on [EFeru's hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC). Here's an honest comparison.

### 👍 Advantages
- **Safer link**: the original USART protocol has a simple checksum and a timeout. KartLink adds CRC16, sequence numbers and a watchdog that brakes hard if the link starts to fail, not only when it stops completely.
- **Braking with a full battery**: the original firmware always brakes with full regen, which can trip the BMS on a full battery and leave you without brakes. Here regen is limited by voltage and the rest is dissipated in the motors.
- **Speed limit that still brakes properly**: the limiter works on torque instead of the speed-mode `n_max`, so downhill braking still goes through the regen limiter.
- **USART receive fix**: the original interrupt handler could split incoming commands on every transmit interrupt. Fixed here.
- **Complete system**: radio, telemetry, phone UI, app, profiles and ride logging are included, so no extra remote board is needed.

### 👎 Disadvantages
- **Only `VARIANT_USART` is maintained.** The other variants (ADC, PPM, PWM, Nunchuk, Hovercar, …) are still in the code but are not tested with these changes. Use the original project for them.
- **Needs the ESP32.** KartLink is not compatible with the original 8-byte protocol, so other remotes or sideboards won't talk to it. You can turn it off (`KARTLINK_ENABLE` in `Inc/config.h`) to get the original protocol back, but then the board-side speed limit is gone.
- **Tested on one kart only**: one battery (10S), one set of motors (10" hub motors). Values like the regen voltage curve fit that setup and probably need changing for yours.
- **Dissipative braking heats the motors.** Long downhill braking with a full battery makes them warm; keep an eye on it.
- **Smaller community.** The original has a wiki, many users and years of field testing. This is a one-person project with AI-written code.
- **Harder to update**: upstream fixes from EFeru have to be merged by hand.

---

## Wiring

| ESP32 | Connects to |
|---|---|
| GPIO16 (RX2) | Board **TX**: right sideboard cable, USART3 (PB10) |
| GPIO17 (TX2) | Board **RX**: right sideboard cable, USART3 (PB11) |
| GPIO18 (RX1) | ER6 **TX** |
| GPIO19 (TX1) | ER6 **RX** (for telemetry back to the radio) |
| GPIO25 / GPIO26 | Aux 1 (light) / Aux 2 (horn), only through a MOSFET or relay |
| GPIO2 | Status LED (blink code = error number) |
| GND | Common ground with the board and the receiver |

The board's USART3 pins are 5 V tolerant, and the ESP32's 3.3 V levels work directly. Give the ESP32 its own clean 5 V supply.

---

## Flashing

### Board (STM32)
With [PlatformIO](https://platformio.org/) and an ST-Link, environment `VARIANT_USART` (already the default in `platformio.ini`):
```
pio run -e VARIANT_USART -t upload
```
Or flash `hoverboard_VARIANT_USART.bin` from the release with the ST-Link tool. The important settings are in [`Inc/config.h`](Inc/config.h): `KARTLINK_ENABLE`, `REGEN_*` and `KL_VLIM_*`.

### ESP32 (LeTelemetryOS)
**With the Arduino IDE:**
1. Boards Manager: install **esp32 by Espressif** (version 4.0.0)
2. Library Manager: install **WebSockets** (Markus Sattler), **ArduinoJson** (Benoit Blanchon) and **NimBLE-Arduino** (h2zero)
3. Open `esp32/LeTelemetryOS/LeTelemetryOS.ino`
4. Board **ESP32 Dev Module**, Partition Scheme **"Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)"**. The `partitions.csv` in the sketch folder is used automatically; the menu choice only makes the size check pass.
5. Upload

**Without the Arduino IDE:** flash `LeTelemetryOS_full_0x0.bin` from the release at address 0x0, e.g. `esptool.py write_flash 0x0 LeTelemetryOS_full_0x0.bin`. Later updates work over Wi-Fi at `http://192.168.4.1/update` with `LeTelemetryOS_ota.bin`; the password on that page is the kart's Wi-Fi password.

> [!IMPORTANT]
> **Coming from Kart OS 5.0?** The partition table changed. Flash once over USB; this formats the storage and **resets all settings**. Write them down first with `dump` in the terminal.

### App
Open `LeTelemetryOS.apk` from the release on your phone. You have to allow installing apps from unknown sources. Tap **CONNECT**; the app connects to the first kart it finds and reconnects automatically after that.

**Building it yourself:** put JDK 17, Gradle 8.11.1 and the Android SDK (platform 35, build tools 35) into `%USERPROFILE%\Android` (`jdk-17…`, `gradle-8.11.1`, `sdk`), then run `android\build-apk.ps1`. The APK ends up in `android\app\build\outputs\apk\release\`.

---

## Using it

- **Wi-Fi**: network `LeTelemetryOS`, password `kart1234` (please change it), page `http://192.168.4.1`
- **Bluetooth**: device name `LeTelemetryOS`
- **Terminal** (web UI or app): `help`, `status`, `dump`, `rides`, `set <key> <value>`, `profile <1-3>`
- **Error codes**

| Code | Meaning |
|---|---|
| E01 | Board not responding |
| E02 | Checksum errors |
| E03 | Phone disconnected |
| E04 | Radio link lost |
| E05 | ARM lock |
| E06 | Battery empty |
| E07 | Board too hot |
| E08 | Loopback test |
| E09 | Board emergency stop |

---

## KartLink v2 in short

| Direction | Content |
|---|---|
| ESP → board, 12 bytes | `0xABCE`, steering, throttle, sequence, flags (ARMED, ESTOP), speed limit [rpm], CRC16-CCITT-FALSE |
| Board → ESP, 20 bytes | Speed L/R, battery voltage, temperature, battery current, sequence echo, state, E-stop cause, anomalies, errors L/R, CRC |

Both sides are kept in sync by hand (`Inc/kartlink.h` ↔ the sketch). If you change one side, change the other.

---

## Versions

See [CHANGELOG.md](CHANGELOG.md). Pushing a tag `vX.Y.Z` automatically builds a release with the board firmware, ESP32 firmware and APK.

---

## License and credits

The board firmware is based on [hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC) by Emanuel Feru and the work before it (among others Niklas Fauth). It is licensed under the **GNU GPL v3** (see [LICENSE](LICENSE)), and so is this project. The license file and the copyright notices in the source files have to stay. If you share the firmware, the source code has to stay available too.

Mainboard documents (schematics, datasheets) are in [`docs/`](docs/).

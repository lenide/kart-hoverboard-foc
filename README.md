# kart-hoverboard-foc · LeTelemetryOS

[![Build](https://github.com/lenide/kart-hoverboard-foc/actions/workflows/build_on_commit.yml/badge.svg)](https://github.com/lenide/kart-hoverboard-foc/actions/workflows/build_on_commit.yml)
[![Release](https://img.shields.io/github/v/release/lenide/kart-hoverboard-foc?label=release)](https://github.com/lenide/kart-hoverboard-foc/releases/latest)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
![Board](https://img.shields.io/badge/board-STM32F103%20%7C%20GD32F103-informational)
![ESP32](https://img.shields.io/badge/ESP32-Arduino%20core%204.0-informational)
![Android](https://img.shields.io/badge/Android-8.0%2B-3DDC84)

**Turn two hoverboard hub motors into a go-kart drive:** field-oriented motor control on the stock mainboard, an ESP32 that does the radio, safety and telemetry, and a web page plus an Android app to watch and set everything.

> [!NOTE]
> **This project contains AI-generated content.** Large parts of the code (board firmware changes, the ESP32 sketch, the Android app) and of this documentation were written with an AI assistant (Claude) and tested by a human on one kart. Read the code before you trust it with your own vehicle, and test on a stand with the wheels in the air first.

**Ready-made files** (board firmware, ESP32 firmware, Android APK) for every version are on the **[Releases page](https://github.com/lenide/kart-hoverboard-foc/releases)**.

---

## Table of Contents

* [Overview](#overview)
* [Screenshots](#screenshots)
* [Hardware](#hardware)
* [Board firmware](#board-firmware)
  * [Compared with the original firmware](#compared-with-the-original-firmware)
* [LeTelemetryOS (ESP32)](#letelemetryos-esp32)
* [Android app](#android-app)
* [Flashing](#flashing)
* [Using it](#using-it)
* [KartLink v2](#kartlink-v2)
* [Repository layout](#repository-layout)
* [Versions](#versions)
* [Contributing](#contributing)
* [License and credits](#license-and-credits)

---

## Overview

<p align="center"><img src="docs/kart/system.svg" alt="System overview: remote, receiver, ESP32, mainboard and motors, with the web page and the Android app" width="900"></p>

| Part | Folder | Runs on |
|---|---|---|
| **Board firmware**: FOC motor control, KartLink v2, regen limiting, speed limiter | [`Src/`](Src), [`Inc/`](Inc) | Hoverboard mainboard (STM32F103 / GD32F103) |
| **LeTelemetryOS**: receiver input, control loop, safety, telemetry, web page, Bluetooth | [`esp32/LeTelemetryOS/`](esp32/LeTelemetryOS) | ESP32 DevKit V1 |
| **LeTelemetryOS app**: live data, settings, rides with GPS map | [`android/`](android) | Android 8.0 and newer |

---

## Screenshots

The web page of the ESP32, shown here with demo data.

| Live view | Rides |
|:---:|:---:|
| <img src="docs/kart/web_live.png" alt="Web page, live view" width="420"> | <img src="docs/kart/web_rides.png" alt="Web page, rides" width="420"> |

---

## Hardware

What this was built and tested with:

| Part | Used here | Notes |
|---|---|---|
| Mainboard | Hoverboard mainboard with one MCU (STM32F103RCT6 or GD32F103RCT6) | The ones with a sideboard on each side. Split boards (one MCU per wheel) are not supported. |
| Motors | 2 × 10" hub motors with hall sensors | From the same hoverboard |
| Battery | 10S Li-ion (36 V nominal, 42 V full) with BMS | The regen limits in `Inc/config.h` are set for 10S |
| ESP32 | ESP32 DevKit V1 (ESP32-WROOM-32) | Own clean 5 V supply |
| Radio | ELRS transmitter + ELRS receiver with CRSF output | Any CRSF receiver should work |
| Programmer | ST-Link V2 | For the mainboard (SWD header) |

**Wiring the ESP32**

| ESP32 | Connects to |
|---|---|
| GPIO16 (RX2) | Board **TX**: right sideboard cable, USART3 (PB10) |
| GPIO17 (TX2) | Board **RX**: right sideboard cable, USART3 (PB11) |
| GPIO18 (RX1) | Receiver **TX** |
| GPIO19 (TX1) | Receiver **RX** (telemetry back to the radio) |
| GPIO25 / GPIO26 | Aux 1 (light) / Aux 2 (horn), only through a MOSFET or relay |
| GPIO2 | Status LED (blink code = error number) |
| GND | Common ground with the board and the receiver |

The board's USART3 pins are 5 V tolerant, so the ESP32's 3.3 V levels work directly. Never connect the red 15 V wire of the sideboard cable to the ESP32.

For the mainboard pinout, unlocking the MCU and the SWD header, see the [wiki of the original project](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki). Schematics and datasheets are in [`docs/`](docs).

---

## Board firmware

Based on [hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC) (FOC, torque mode, `VARIANT_USART`), with these additions:

- 🔗 **KartLink v2**: a 12-byte command every 20 ms with CRC16 and sequence numbers. 3 bad frames in a row → emergency stop with full brake (E09). Driving is only possible again after 100 clean frames and ARM off → on.
- 🔋 **Regen limiting**: the braking current follows the battery voltage (41.0–41.8 V, max. 8 A), so a full battery doesn't make the BMS cut out in the middle of braking.
- 🔥 **Dissipative braking**: when the battery can't take more energy, the braking energy is turned into heat in the motors (d-axis current).
- 🐢 **Speed limiter on the board**: limits torque based on the real wheel speed and brakes downhill through the regen limiter.
- 🛠️ **USART receive fix**: commands are no longer cut in two by the transmit interrupt.

The important settings are in [`Inc/config.h`](Inc/config.h): `KARTLINK_ENABLE`, `REGEN_*` and `KL_VLIM_*`.

### Compared with the original firmware

| | Original (EFeru) | This project |
|---|---|---|
| Input variants | ADC, PPM, PWM, iBUS, Nunchuk, USART, hovercar, … | **Only `VARIANT_USART` is maintained**; the others are in the code but untested |
| Serial protocol | 8 bytes, XOR checksum, timeout | KartLink v2: CRC16, sequence numbers, watchdog with emergency brake |
| Braking with a full battery | Full regen, the BMS may cut out | Regen follows the voltage, the rest is turned into heat in the motors |
| Speed limit | Speed mode `n_max` (bypasses the regen limit downhill) | Torque limiter that brakes through the regen limiter |
| Remote, telemetry, phone | Not included | ESP32 with ELRS, web page, Android app, profiles, ride log |
| Compatibility | Works with the usual sideboards and remotes | Needs the ESP32 (switch KartLink off for the old protocol) |
| Testing | Many users, years of use, a wiki | One kart, one person, AI-written code |

If you want one of the other input variants, use the original project.

---

## LeTelemetryOS (ESP32)

- 📡 ELRS / CRSF input with failsafe, telemetry back to the radio (battery, speed)
- ⏱️ Control loop in its own task on its own CPU core, independent of Wi-Fi and Bluetooth
- 🌐 Web page over its own Wi-Fi: live data, channel mapping with LEARN (move the stick or switch on the remote to assign it), profiles, diagnostics, terminal, logs, OTA updates
- 🎚️ **Profile library**: up to 12 named profiles, any of them on the 3 positions of the profile switch
- 📈 **Ride log**: speed graph, average and top speed, distance, names, file export. A ride starts with ARM and ends with DISARM, an END RIDE button, a switch on the remote or when the board is switched off (your choice)
- 🛡️ Pre-flight checks before arming, error codes on the page and the LED, safe mode after repeated crashes
- 💾 **Backup**: export and import all settings and profiles as JSON
- 🚫 Options that can't be used right now are **greyed out, with the reason shown below**

## Android app

- Native app (Kotlin, Jetpack Compose), connects over Bluetooth LE
- Live view with graphs, profiles, all settings, the remote's 16 channels, console, settings export and import
- 🗺️ **Rides with GPS**: the phone records the route of every ride, the map (OpenStreetMap) shows it as a **speed heat map**. Tap the route to get **AVG / TOP / MIN** for that section (the section gets longer when you zoom out), or watch a **replay**. Export as JSON or GPX, import GPX from other apps
- English by default, German under Setup → App → Language
- 🧪 **Driving with the phone is a hidden developer option**, off by default. Bluetooth and Wi-Fi can drop out or lag and a phone has no real kill switch, so use it only on a stand with the wheels in the air (Setup → Developer options → SHOW).

---

## Flashing

### Board (STM32 / GD32)
With [PlatformIO](https://platformio.org/) and an ST-Link, environment `VARIANT_USART` (already the default in [`platformio.ini`](platformio.ini)):
```
pio run -e VARIANT_USART -t upload
```
Or flash `hoverboard_VARIANT_USART.bin` from the release with the ST-Link tool. A new board usually has to be unlocked first (see the wiki of the original project).

### ESP32 (LeTelemetryOS)
**With the Arduino IDE:**
1. Boards Manager: install **esp32 by Espressif** (version 4.0.0)
2. Library Manager: install **WebSockets** (Markus Sattler), **ArduinoJson** (Benoit Blanchon) and **NimBLE-Arduino** (h2zero)
3. Open [`esp32/LeTelemetryOS/LeTelemetryOS.ino`](esp32/LeTelemetryOS/LeTelemetryOS.ino)
4. Board **ESP32 Dev Module**, Partition Scheme **"Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)"**. The `partitions.csv` in the sketch folder is used automatically; the menu choice only makes the size check pass.
5. Upload

**Without the Arduino IDE:** flash `LeTelemetryOS_full_0x0.bin` from the release at address 0x0, for example `esptool.py write_flash 0x0 LeTelemetryOS_full_0x0.bin`. Later updates work over Wi-Fi at `http://192.168.4.1/update` with `LeTelemetryOS_ota.bin`; the password there is the kart's Wi-Fi password.

> [!IMPORTANT]
> **Coming from Kart OS 5.0?** The partition table changed. Flash once over USB; this formats the storage and **resets all settings**. Write them down first with `dump` in the terminal.

### Android app
Open `LeTelemetryOS.apk` from the release on your phone (installing apps from unknown sources has to be allowed). Tap **CONNECT**: the app connects to the first kart it finds and reconnects by itself after that.

**Building it yourself:** put JDK 17, Gradle 8.11.1 and the Android SDK (platform 35, build tools 35) into `%USERPROFILE%\Android` (`jdk-17…`, `gradle-8.11.1`, `sdk`), then run `android\build-apk.ps1`. The APK ends up in `android\app\build\outputs\apk\release\`.

---

## Using it

- **Wi-Fi**: network `LeTelemetryOS`, password `kart1234` (change it!), page `http://192.168.4.1`
- **Bluetooth**: device name `LeTelemetryOS`
- **Terminal** (web page or app): `help`, `status`, `dump`, `rides`, `set <key> <value>`, `profile <1-3>`

| Code | Meaning | Code | Meaning |
|---|---|---|---|
| E01 | Board not responding | E06 | Battery empty |
| E02 | Checksum errors | E07 | Board too hot |
| E03 | Phone disconnected (phone driving) | E08 | Loopback test failed |
| E04 | Radio link lost (failsafe) | E09 | Board emergency stop |
| E05 | ARM lock (ARM off / throttle not zero / kill) | | |

---

## KartLink v2

| Direction | Content |
|---|---|
| ESP → board, 12 bytes, every 20 ms | `0xABCE`, steering, throttle, sequence, flags (ARMED, ESTOP), speed limit [rpm], CRC16-CCITT-FALSE |
| Board → ESP, 20 bytes | Speed L/R, battery voltage, temperature, battery current, sequence echo, state, E-stop cause, anomalies, errors L/R, CRC |

Both sides are kept in sync by hand ([`Inc/kartlink.h`](Inc/kartlink.h) ↔ the sketch). If you change one side, change the other.

---

## Repository layout

| Path | Content |
|---|---|
| `Src/`, `Inc/` | Board firmware (C, STM32 HAL) |
| `Drivers/`, `MDK-ARM/`, `platformio.ini`, `Makefile` | STM32 libraries and build files |
| `esp32/LeTelemetryOS/` | ESP32 sketch and its partition table |
| `android/` | Android app (Gradle project) |
| `docs/` | Schematics, datasheets, pictures |
| `.github/workflows/` | CI: builds everything on every push, a `v*` tag makes a release |

---

## Versions

See [CHANGELOG.md](CHANGELOG.md). Pushing a tag `vX.Y.Z` builds a release with the board firmware, the ESP32 firmware and the APK.

---

## Contributing

Bug reports and pull requests are welcome. Please:

- say which version (board, ESP32, app) and which hardware you use;
- add the log from the web page (DEBUG → logs) or the terminal output of `status` for problems while driving;
- test changes to braking, arming or the link on a stand with the wheels in the air first, and describe that test in the pull request.

---

## License and credits

The board firmware is based on [hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC) by Emanuel Feru and the work before it (among others Niklas Fauth). It is licensed under the **GNU GPL v3** (see [LICENSE](LICENSE)), and so is this whole project, including the ESP32 sketch and the Android app. The license file and the copyright notices in the source files have to stay. If you share the firmware, the source code has to stay available too.

Map data in the app © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors.

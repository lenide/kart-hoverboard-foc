# Hoverboard-Kart mit LeTelemetryOS

[![Build](https://github.com/lenide/kart-hoverboard-foc/actions/workflows/build_on_commit.yml/badge.svg)](https://github.com/lenide/kart-hoverboard-foc/actions/workflows/build_on_commit.yml)
[![Lizenz: GPL v3](https://img.shields.io/badge/Lizenz-GPLv3-blue.svg)](LICENSE)

Ein Go-Kart auf Basis eines Hoverboard-Mainboards. Das Repository enthält drei Teile, die zusammengehören:

| Teil | Ordner | Läuft auf |
|---|---|---|
| **Board-Firmware**: FOC-Motorregelung mit KartLink v2, Regen-Begrenzung und Tempobegrenzer | `Src/`, `Inc/` | Hoverboard-Mainboard (STM32F103 / GD32F103) |
| **LeTelemetryOS**: Funkempfänger, Steuerung, Telemetrie, Webseite, Bluetooth | `esp32/LeTelemetryOS/` | ESP32 DevKit V1 |
| **LeTelemetryOS-App**: Einstellungen und Telemetrie per Bluetooth | `android/` | Android 8+ |

```
RadioMaster Pocket ──ELRS──> ER6-Empfänger ──CRSF──> ESP32 (LeTelemetryOS) ──KartLink v2──> Hoverboard-Board ──> 2 Motoren
                                                        │   │
                                     Handy (WLAN, Webseite)  Handy (Bluetooth, App)
```

Fertige Dateien gibt es unter **[Releases](https://github.com/lenide/kart-hoverboard-foc/releases)**: Board-Firmware, ESP32-Firmware und APK.

---

## Funktionen

**Board-Firmware** (Variante `VARIANT_USART`, Drehmoment-Modus)
- **KartLink v2**: Paket alle 20 ms mit CRC16 und Sequenznummer. 3 Unregelmäßigkeiten hintereinander → Notaus mit Vollbremsung (E09). Freigabe erst nach 100 sauberen Paketen und ARM aus → an.
- **Regen-Begrenzung**: Bremsstrom abhängig von der Akkuspannung (41,0–41,8 V, max. 8 A), damit das BMS bei vollem Akku nicht abschaltet. Darüber wird die Bremsenergie im Motor verheizt (d-Strom).
- **Tempobegrenzer im Board**: begrenzt das Drehmoment auf die gemessene Raddrehzahl. Bremst bergab über den Regen-Begrenzer.

**LeTelemetryOS** (ESP32)
- ELRS/CRSF-Empfang (ER6), Telemetrie zurück zur Fernsteuerung (Akku, Geschwindigkeit)
- Steuer-Task auf eigenem Kern, unabhängig von WLAN und Bluetooth
- Webseite über das eigene WLAN: Live-Werte, Kanalbelegung, Profile, Diagnose, Terminal, Logs, OTA-Update
- Bluetooth LE für die Android-App
- **Profil-Bibliothek**: bis zu 12 Profile, beliebig auf die 3 Stellungen des Profilschalters gelegt
- **Fahrten-Logger**: jede Fahrt mit Geschwindigkeitsverlauf, Schnitt und Top-Speed
- **Sicherung**: Einstellungen und Profile als JSON exportieren und importieren
- Was gerade nicht geht, ist **ausgegraut**, und darunter steht **warum**

**App**
- Nativ (Kotlin / Jetpack Compose), keine WebApp
- Live-Anzeige, Profile, alle Einstellungen, Fahrten mit Graph, Konsole, Export/Import
- Fahren per Handy geht absichtlich nur über die Webseite: Die App stellt ein und zeigt an.

---

## Verkabelung

| ESP32 | Gegenstelle |
|---|---|
| GPIO16 (RX2) | Board **TX**: rechtes Sideboard-Kabel, USART3 (PB10) |
| GPIO17 (TX2) | Board **RX**: rechtes Sideboard-Kabel, USART3 (PB11) |
| GPIO18 (RX1) | ER6 **TX** |
| GPIO19 (TX1) | ER6 **RX** (für die Telemetrie zur Fernsteuerung) |
| GPIO25 / GPIO26 | Aux 1 (Licht) / Aux 2 (Hupe), nur über MOSFET oder Relais |
| GPIO2 | Status-LED (Blinkcode = Fehlernummer) |
| GND | gemeinsame Masse mit Board und Empfänger |

Das USART3-Kabel des Boards ist 5-V-tolerant, die 3,3-V-Pegel des ESP32 passen direkt. Der ESP32 braucht eine eigene, saubere 5-V-Versorgung.

---

## Flashen

### Board (STM32)
[PlatformIO](https://platformio.org/), Umgebung `VARIANT_USART` (in `platformio.ini` voreingestellt), mit ST-Link:
```
pio run -e VARIANT_USART -t upload
```
Oder die Datei `hoverboard_VARIANT_USART.bin` aus dem Release mit dem ST-Link-Programm flashen. Wichtige Einstellungen stehen in [`Inc/config.h`](Inc/config.h): `KARTLINK_ENABLE`, `REGEN_*` und `KL_VLIM_*`.

### ESP32 (LeTelemetryOS)
**Arduino IDE:**
1. Boardverwalter: **esp32 by Espressif** (Version 4.0.0)
2. Bibliotheksverwalter: **WebSockets** (Markus Sattler), **ArduinoJson** (Benoit Blanchon), **NimBLE-Arduino** (h2zero)
3. `esp32/LeTelemetryOS/LeTelemetryOS.ino` öffnen
4. Board **ESP32 Dev Module**, Partition Scheme **„Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)“**. Die `partitions.csv` im Sketch-Ordner wird automatisch verwendet; die Auswahl ist nur für die Größenprüfung nötig.
5. Hochladen

**Ohne Arduino IDE:** `LeTelemetryOS_full_0x0.bin` aus dem Release komplett ab Adresse 0x0 flashen, z. B. mit `esptool.py write_flash 0x0 LeTelemetryOS_full_0x0.bin`. Spätere Updates gehen per WLAN: `http://192.168.4.1/update` mit `LeTelemetryOS_ota.bin`.

> **Umstieg von Kart OS 5.0:** Die Partitionstabelle ist neu. Einmal per USB flashen. Dabei wird der Speicher formatiert und alle Einstellungen gehen verloren; vorher mit `dump` im Terminal notieren.

### App
`LeTelemetryOS.apk` aus dem Release auf dem Handy öffnen. Die Installation aus unbekannten Quellen muss dafür erlaubt sein. In der App auf **VERBINDEN** tippen und das Kart wählen; danach verbindet sie sich automatisch neu.

**Selbst bauen:** JDK 17, Gradle 8.11.1 und das Android-SDK (Plattform 35, Build-Tools 35) nach `%USERPROFILE%\Android` legen (`jdk-17…`, `gradle-8.11.1`, `sdk`), dann `android\build-apk.ps1` ausführen. Die APK landet in `android\app\build\outputs\apk\release\`.

---

## Bedienung

- **WLAN**: Netz `LeTelemetryOS`, Passwort `kart1234` (bitte ändern), Seite `http://192.168.4.1`
- **Bluetooth**: Gerätename `LeTelemetryOS`
- **Terminal** (Webseite oder App): `help`, `status`, `dump`, `rides`, `set <key> <wert>`, `profile <1-3>`
- **Fehlercodes**: E01 Board antwortet nicht · E02 Checksumme · E03 Handy weg · E04 Funk weg · E05 ARM-Sperre · E06 Akku leer · E07 Board heiß · E08 Loopback-Test · E09 Board-Notaus

---

## KartLink v2 (kurz)

| Richtung | Inhalt |
|---|---|
| ESP → Board, 12 Byte | `0xABCE`, Lenkung, Gas, Sequenz, Flags (ARMED, ESTOP), Tempolimit [U/min], CRC16-CCITT-FALSE |
| Board → ESP, 20 Byte | Drehzahl L/R, Akkuspannung, Temperatur, Akkustrom, Sequenz-Echo, Zustand, Notaus-Ursache, Anomalien, Fehler L/R, CRC |

Beide Seiten sind von Hand abgeglichen (`Inc/kartlink.h` ↔ Sketch). Wer eine Seite ändert, muss die andere mitziehen.

---

## Versionen

Siehe [CHANGELOG.md](CHANGELOG.md). Ein Tag `vX.Y.Z` baut automatisch ein Release mit Board-Firmware, ESP32-Firmware und APK.

---

## Lizenz und Herkunft

Die Board-Firmware basiert auf [hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC) von Emanuel Feru und dessen Vorgängern (u. a. Niklas Fauth). Sie steht unter der **GNU GPL v3** (siehe [LICENSE](LICENSE)). Das gilt damit auch für dieses Projekt: Die Lizenzdatei und die Copyright-Hinweise in den Quelldateien müssen erhalten bleiben. Der Quellcode bleibt offen, wenn die Firmware weitergegeben wird.

Unterlagen zum Mainboard (Schaltpläne, Datenblätter) liegen in [`docs/`](docs/).

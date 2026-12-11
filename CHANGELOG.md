# Changelog

Versionsnummern gelten für das ganze Paket (Board-Firmware, LeTelemetryOS, App).

## [Unreleased]

### Behoben
- Board: **Hartes Zittern der Räder nach einem ESP-Absturz.** Die KartLink-Notbremse bremste mit vollem Strom gegen die gemessene Drehrichtung, die bei niedriger Drehzahl bis zu 125 ms hinterherläuft. Ein leichtes Rad (auf dem Bock) wurde dadurch über null hinaus rückwärts getrieben und pendelte hin und her, solange die Notbremse eingerastet war. Jetzt wird die Bremsrichtung beim Auslösen festgelegt, die Bremse endet beim Stillstand endgültig und treibt das Rad nie in die Gegenrichtung. Rollt das Kart danach von selbst wieder an (bergab), bremst sie erneut. Simulation: Bock 61 → 1 Richtungswechsel, Kart unverändert.

## [5.1.0] - 2026-12-11

### Neu
- **Rebranding: LeTelemetryOS** (vorher „Kart Telemetry OS“). WLAN- und Bluetooth-Name `LeTelemetryOS`. Der Sketch liegt jetzt im Repository (`esp32/LeTelemetryOS`).
- **Android-App** (nativ, Kotlin/Compose) über Bluetooth LE: Live-Werte, Profile, alle Einstellungen, Fahrten, Konsole, Export/Import.
- **Bluetooth LE** im ESP32 (Nordic UART Service, NimBLE). Gleiche Befehle und Telemetrie wie die Webseite, aber ohne Fahrbefehle.
- **Profil-Bibliothek**: bis zu 12 Profile mit Namen. Die 3 Stellungen des Profilschalters bekommen beliebige Profile zugewiesen. Neu, kopieren, löschen, einzeln exportieren und importieren.
- **Fahrten-Logger** (Tab RIDES): jede Fahrt mit Strecke, Dauer, Schnitt (in Fahrt) und Top-Speed, Verlauf 1 Wert/s. Dazu der Top-Speed aller Zeiten. Gespeichert werden die neuesten 100 Zusammenfassungen und 20 Verläufe.
- **Einstellungen exportieren/importieren** als JSON (`/export.json`, Webseite und App). WLAN-Zugangsdaten sind nicht enthalten.
- **Ausgegraute Optionen mit Begründung**: z. B. Tempolimit ohne KartLink, UART-Einstellungen während der Fahrt, Rückwärtsschalter bei Gas vor/zurück, Profil-Löschen bei zugewiesenem Profil.
- GitHub Actions bauen alle drei Teile. Ein Tag `v*` erzeugt ein Release.

### Geändert
- Das Tempolimit gibt es nur noch mit KartLink v2 (Begrenzer im Board). Der alte ESP-seitige Regler für die EFeru-/RoboDurden-Firmware ist entfernt, weil er nicht über den Regen-Begrenzer bremsen konnte.
- **Neue Partitionstabelle** (2 × 1,75 MB App für OTA, 384 KB Speicher). Beim Umstieg von 5.0 einmal per USB flashen; die Einstellungen werden dabei zurückgesetzt.
- Board: Tempobegrenzer neu abgestimmt. Die Verstärkung wird an die gemessene Last angepasst, es gibt Vorhalt beim Beschleunigen, und die Bremse greift erst, wenn das Kart nicht von selbst langsamer wird. Damit klopft die Bremse auf dem Bock nicht mehr. *Auf dem Bock noch nicht getestet.*

### Behoben
- Board: E09 sofort beim Scharfschalten. Der USART-Interrupt prüfte nicht das IDLE-Flag, deshalb zerschnitt jede gesendete Rückmeldung den nächsten Befehl.

## [5.0.0] - 2026-12-09
- Umstieg vom ESP8266 auf den ESP32: Steuerung in eigenem Task, OTA-Update, Absturzprotokoll, Log-Dateien.
- KartLink v2 zwischen ESP32 und Board, Watchdog-Notaus (E09), Tempolimit im Board.
- Akkustrom in der Rückmeldung des Boards.

## [4.4] - 2026-12-07
- Letzte ESP8266-Version (Kart Telemetry OS). Board: Regen-Begrenzung über eine Spannungskurve (41,0–41,8 V, 8 A), Verheizen per d-Strom, Akku-Kalibrierung.

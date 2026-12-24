# 📜 Changelog

Version numbers cover the whole package: 🛹 board firmware, 📡 LeTelemetryOS (ESP32) and 📱 the Android app.

## [5.2.1] - 2026-12-24

App only; the ESP firmware stays 5.2.0 and the board firmware is unchanged.

### ➕ Added
- ☑️ **Select several rides (app).** Hold a ride or tap SELECT. A bar at the bottom offers ALL / NONE, EMOJI, JOIN and DELETE.
- 🧹 **CLEAN UP (app).** Finds rides shorter than a number of seconds (default 10) and / or without a name, with "one of them" or "both" when both are ticked. Rides with an emoji are kept unless you untick that. SELECT marks the matches in the list so you can check them first; DELETE removes them right away.
- 🔗 **Join rides (app).** Two or more rides with a GPS route become one, in the order you set with ▲ ▼, with a name of their own and, if you want, the single rides deleted afterwards. The map draws no line between the parts, and the heat map does not count a stretch twice. The joined ride exists only in the app.
- 🏷️ **Emoji in front of a ride's name (app).** 24 to pick from or your own from the keyboard, for one ride or all selected ones. It is stored in the app and in exported files; the kart and the web page keep the plain name.

### 🔧 Changed
- 📱 **New look: "pit wall".** Black, white and signal yellow, monospaced figures like a timing screen, sections with a yellow rule instead of boxes, thin lines between rows, square corners. The map is dark too, so the coloured route stands out.
- 📱 Deleting a ride that is stored on the kart hides it in the app, because the kart can only delete all rides at once. Storage → SHOW HIDDEN KART RIDES brings them back. GPS routes in the app are really deleted.

### 🐛 Fixed
- 🗺️ **Holes in the route when zoomed out.** Points closer than 2 px were skipped, and in slow stretches the skipped time added up to a fake pause, so no line was drawn. Pauses are now checked between neighbouring points.
- 🗺️ **Lines that jumped, flickered or vanished when zoomed in.** Segments ending far outside the screen are now cut at the edge before they are drawn.
- 🗺️ **Missing map tiles at the highest zoom.** OpenStreetMap tiles end at zoom 19, so the map stops there. Tiles are scaled for high-density screens (readable streets), the map no longer paints over the bars above and below it, and the light-grey loading grid and the repeated worlds when zoomed far out are gone.

## [5.2.0] - 2026-12-12

### ➕ Added
- 🗺️ **GPS route of every ride (app).** While the app is connected over Bluetooth, the phone records where the kart drives, only while it is armed and with the kart's own wheel speed. The route belongs to exactly that ride because it uses the kart's ride start time. It keeps recording with the screen off; a notification shows that. Routes are stored in the app, because the ESP has no room for GPS data. The web page cannot do this: browsers give the location only to HTTPS pages, and the kart page is plain HTTP.
- 🔥 **Speed heat map (app).** MAP shows one ride, HEAT MAP shows all routes, coloured from blue (slow) to red (fast), on OpenStreetMap.
- 👆 **Tap the route for section statistics.** AVG, TOP and MIN of the stretch around the tapped spot. The stretch follows the zoom: zoomed out it is long, zoomed in only a few metres. On the heat map of all rides it covers every pass through the circle.
- ▶️ **Replay (app).** A dot drives the route at 1×, 4×, 16× or 64× speed, in the speed colour, with a slider to jump.
- ✏️ **Rename rides** (web page and app). The name is stored on the kart, so both show it.
- 📤 **Export and import rides.** Web page: EXPORT per ride. App: EXPORT per ride, EXPORT ALL, GPX for other apps (Google Earth, Strava, …) and IMPORT of the app's own files, the web page's files and any GPX track.
- 🏁 **How a ride ends is a setting** (Rides tab, web page and app): with DISARM, with an END RIDE button (app or web), by flipping a switch on the remote (with LEARN), or when the board is switched off. A ride always starts with ARM. END RIDE is also available in the other modes.

### 🔧 Changed
- 📡 Every ARM starts a new ride. Before, re-arming within 2 s continued the previous ride. Rides from 5 m on are stored (before: 30 m), right after they end (before: 2 s later).
- 📡 A ride's time counts only while armed, and its speed graph has no gaps from pauses.
- 📡 A running ride is written to flash at every disarm (not in the mode "end with DISARM"). If the ESP is switched off with the board, the ride is stored at the next start.

## [5.1.5] - 2026-12-12

### ➕ Added
- 🎛️ **Assign channels by moving them on the remote (web page and app).** Every channel choice has a LEARN button: tap it, then move the stick, flip the switch or press the button for that function. The channel that changed most (at least 300 µs) is selected, and SAVE stores it. Learning is refused while the kart is armed, because moving the sticks would drive it, and it gives up after 10 s if nothing moves far enough.
- 📱 **All 16 remote channels in the app** (Setup → Remote channels), live as bars with the µs value and the function each channel is assigned to. The ESP sends them over Bluetooth 5 times per second only while that screen is open (`CH_WATCH:1`).

## [5.1.4] - 2026-12-12

App only; the ESP firmware stays 5.1.3 and the board firmware is unchanged.

### 🔧 Changed
- 📱 **The developer options are easy to find.** Setup now always ends with a "Developer options" card with a SHOW button (after a warning). Before, they only appeared after tapping the version line 7 times, and nothing said so. With "Drive with the phone" switched on, the card points to the DRIVE tab in the bottom bar.

## [5.1.3] - 2026-12-12

### 🐛 Fixed
- 📡 **Bluetooth did not start at all (since 5.1.0).** It started last, after Wi-Fi and the 64 KB log buffer, and found only about 46 KB of free memory, too little for the Bluetooth stack. The kart was then invisible to every phone. Bluetooth now starts first (it needs about 37 KB), and the log buffer takes only what is left. If Bluetooth still fails, the log and the `status` command say so.
- 📡 **Data over Bluetooth arrived in broken pieces.** The ESP marked the value as changed and overwrote it with the next piece before the radio had sent it, so pieces were doubled or lost and a line that hit a full buffer was cut off half-way. The app got almost no valid lines, which is why the graphs and the ride list stayed empty. Lines now go through a send queue and are sent whole or not at all. Checked from a PC: 44 of 44 lines valid, even with 20-byte pieces.
- 🌐 **The firmware update kept asking for a password.** It wanted the user name `admin` and the Wi-Fi password, which nothing said. The update page now has a password field (the kart's Wi-Fi password), a progress bar and a clear message for a wrong password or a failed update.

### 🔧 Changed
- 📱 **The app connects by itself** as soon as the search finds the kart. Before, the list showed the kart with signal strength and address and waited for a tap that nothing asked for. Each kart in the list also has a CONNECT button, and a progress bar shows while connecting.
- 📱 From the 3rd failed attempt on, Android waits in the background for the kart and connects as soon as it sees it, which gets past streaks of `code 133`. After connecting, the app asks for a fast connection interval itself (the ESP no longer asks, some phones dropped the link because of that).
- 📱 Every connection step is written to the console with the time, so a failed connection can be reported.

### ➕ Added
- 📱 **Live graphs** in the Live tab for power, battery voltage and current (or board temperature), each for the last 2 minutes with min/max.
- 📱 **Rides:** the speed graph of a ride opens right below the ride you tap (before, it appeared under the whole list), and the newest ride is opened at once.

## [5.1.2] - 2026-12-12

### 🐛 Fixed
- 📡📱 **The app could find the kart but not connect.** Right after a phone connected, the ESP already sent telemetry in 20-byte pieces, before the phone had read the services and switched on notifications. That flooded the link, and many phones gave up during service discovery. The ESP now sends nothing until the app has subscribed, and it no longer asks for new connection parameters in the middle of the setup.
- 📱 The connection is now built step by step, with a timeout per step and automatic retries. The status line shows the step and the Android error code (for example `code 133`), so a failure can be traced. If the service list is missing, the app clears Android's cached copy and tries again.
- 📡 If Bluetooth fails to start, the ESP logs it and keeps running without Bluetooth instead of crashing.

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
Sketch: `esp32/kart_telemetry_os/` in the release's source code. Board firmware at that time: [`90f41ab`](../../commit/90f41ab).

- 📡 **Moved from the ESP8266 to the ESP32 DevKit V1.** The control loop runs in its own task on core 1 every 5 ms, with Wi-Fi, the web page and the WebSocket beside it, so a slow phone or a page download can no longer delay it. Hardware UARTs only (ELRS on Serial1, board on Serial2), no more SoftwareSerial.
- 🔗 **KartLink v2**, a new protocol matched to this board firmware: a 12-byte command with sequence number, ARMED/E-STOP flags, speed limit and CRC16, and 20-byte feedback with current, temperature, board state and E-stop cause.
- 🛑 **Board watchdog**: 3 anomalies in a row (missing, broken or out-of-sequence frame) while armed make the board brake fully by itself (E09). The kill switch now triggers this E-stop instead of only disarming.
- 🚦 The km/h limit is applied by the board (torque limiter on its measured speed), so downhill braking goes through the regen limiter.
- 🗒️ Log files at `http://<ESP-IP>/logs`, OTA updates and a crash log with the ESP32's reset reason.
- 🔋 Board: battery current in the feedback.

## [4.4] - 2026-12-07
Sketch: `esp8266/kart_telemetry_os/` in the release's source code. Board firmware at that time: [`af25fda`](../../commit/af25fda).

- 🏁 Last ESP8266 version (Kart Telemetry OS).
- 🚦 Real speed limit per profile (km/h, 0 = off), for example for a kids' profile. Switched with the profile switch, set in the web UI.
- 🛹 Board: regen limiting by a voltage curve (41.0–41.8 V, 8 A), dissipative braking via d-current, and battery calibration.

## [4.3] - 2026-12-06
ESP8266 sketch only (the board firmware was not in this repository yet).

- 🛡️ **Safety and stability.** Sending over WebSocket and HTTP never blocks the control loop any more (before, a bad phone Wi-Fi could stall it for up to 5 s while the board kept the old value).
- 📶 CRSF: strict frame lengths and a glitch filter; a channel jump has to be confirmed by a second frame.
- 🔌 Board TX at high baud rates without interrupts, so Wi-Fi interrupts can't corrupt bits.
- ⏹️ Disarming sets the output to 0 at once (no brake ramp with leftover throttle). Web control only from the client that armed, and a disconnect means off at once.
- 🔒 UART and OTA changes are locked while armed.
- 📡 Wi-Fi: adjustable transmit power (fewer brownouts), selectable channel, dead WebSocket connections are found by ping, losing the router falls back to the own network.
- 🌡️ EFeru board temperature fixed (always ×10), CRC auto-detect only after 3 hits.

## [4.2] - 2026-12-05
ESP8266 sketch only.

- 🧯 **Crash log** (`crashlog` in the terminal): reset reason and uptime, kept across reboots.
- 🏎️ Speed sent to the radio as a CRSF GPS frame (sensor "GSpd", km/h).
- ↩️ The reverse switch is only accepted below 2 km/h.
- ⚙️ OTA, AUX outputs and the CRSF speed can be switched off at compile time.

## [4.1] - 2026-12-05
ESP8266 sketch only.

- ⚡ The web page is sent in small pieces, and the control loop and both UARTs keep running in between.
- 🖥️ Terminal output goes through a queue, so it no longer delays the control loop. Main-loop stalls are counted.

## [4.0] - 2026-12-05
ESP8266 sketch only.

- 💡 **AUX outputs**: light (GPIO5) and horn (GPIO4), only through a MOSFET, optocoupler or relay module.
- 🖥️ **Terminal** in the web UI with `status`, `dump`, `get`/`set`, `help` and more, plus an event log.
- 🎛️ Profiles, radio, UART and Wi-Fi settings editable in the web UI and the terminal; own network name and password.
- 🔄 OTA update in the browser.

## [3.1] - 2026-12-05
ESP8266 sketch only. The oldest version that still exists.

- 📡 ESP8266 (NodeMCU / Wemos D1 Mini) between an ELRS receiver (CRSF, RadioMaster ER6) and the hoverboard mainboard.
- 🔗 Both board protocols: RoboDurden Gen2 (22/9 bytes, CRC16) and EFeru FOC (18/8 bytes, XOR), with CRC auto-detection.
- 🎛️ 3 profiles with throttle/steering end values and expo, chosen with a switch on the remote.
- 📱 Web UI over the ESP's own Wi-Fi, with live telemetry and driving from the phone.
- 🔋 Battery telemetry back to the radio, error codes E01–E08 (board timeout, checksum, phone, failsafe, ARM lock, battery, temperature, loopback).
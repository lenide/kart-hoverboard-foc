package io.github.lenide.letelemetryos

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import org.json.JSONObject
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.roundToInt

private fun f1(v: Double) = String.format(Locale.US, "%.1f", v)
private fun f2(v: Double) = String.format(Locale.US, "%.2f", v)
private fun dur(s: Int): String = if (s >= 3600) String.format(Locale.US, "%d:%02d:%02d", s / 3600, (s % 3600) / 60, s % 60)
                                   else String.format(Locale.US, "%d:%02d", s / 60, s % 60)
private fun date(ep: Long): String = if (ep <= 0) "ohne Uhrzeit" else SimpleDateFormat("dd.MM.yy HH:mm", Locale.GERMANY).format(Date(ep * 1000))

@Composable
private fun Scroll(content: @Composable () -> Unit) {
    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(vertical = 6.dp)) {
        content()
        Spacer(Modifier.height(30.dp))
    }
}

@Composable
fun Confirm(text: String, onYes: () -> Unit, onDismiss: () -> Unit) {
    AlertDialog(
        onDismissRequest = onDismiss,
        confirmButton = { TextButton(onClick = { onDismiss(); onYes() }) { Text("JA", color = CAccent) } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("ABBRECHEN") } },
        text = { Text(text) },
    )
}

// ============================================================ LIVE
@Composable
fun LiveScreen(a: MainActivity) {
    val m = a.model
    val f = m.fast
    val s = m.slow
    Scroll {
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 4.dp), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            Badge(if (f.rcOk) "ELRS ${f.lq}%" else "ELRS AUS", if (f.rcOk) COk else CAccent)
            Badge(if (f.boardOk) "BOARD OK" else "BOARD WARTET", if (f.boardOk) COk else CAccent)
            val est = (f.boardState and 1) != 0
            Badge(if (est) "NOTAUS" else if (f.kill) "KILL" else if (f.armed) "SCHARF" else "GESPERRT", if (est || f.kill || f.armed) CErr else CMuted)
            Badge(if (f.src == 0) "FERNST." else "HANDY", CInfo)
        }
        if (f.err > 0) {
            Card("Fehler") {
                Text(ERR_TEXT.getOrElse(f.err) { "E0${f.err}" }, color = CErr, fontWeight = FontWeight.Bold)
                if (f.err == 9) Hint("Ursache: ${KL_CAUSE.getOrElse(f.boardCause) { "?" }}" +
                        if ((f.boardState and 0x20) != 0) " - bereit: ARM aus -> an" else " - warte auf saubere Verbindung")
            }
        }
        Card("Geschwindigkeit") {
            Row(verticalAlignment = Alignment.Bottom) {
                Text(f1(f.speed), fontSize = 56.sp, fontFamily = Mono, fontWeight = FontWeight.Bold, color = CText)
                Text("  km/h   Spitze ${f1(s.peak)}", color = CMuted, fontSize = 13.sp, modifier = Modifier.padding(bottom = 12.dp))
            }
            SpeedChart(m.liveSpeed.toList(), height = 110.dp)
            Hint("Letzte 2 Minuten")
        }
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Kpi("AKKU", f2(f.volt), "${s.pct}% (MIN ${if (s.minV < 90) f1(s.minV) else "--"} V)", Modifier.weight(1f))
            Kpi(if (s.proto == 0) "STROM" else "BOARD-TEMP", f1(f.x), if (s.proto == 0) "A" else "°C", Modifier.weight(1f))
        }
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Kpi("LEISTUNG", "${f.watt.roundToInt()}", "W (SPITZE ${f1(s.peakA)} A)", Modifier.weight(1f))
            Kpi("ELRS", "${f.lq}%", "RSSI -${s.rssi} dBm", Modifier.weight(1f))
        }
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Kpi("TRIP", f2(s.trip), "KM", Modifier.weight(1f))
            Kpi("GESAMT", f1(s.odo), "KM", Modifier.weight(1f))
        }
        Card("Profil") {
            val why = m.whySlotButtons
            Row(Modifier.fillMaxWidth().alpha(if (why == null) 1f else 0.4f), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                for (i in 0..2) {
                    val nm = m.profiles.getOrNull(m.slots[i])?.name ?: "P${i + 1}"
                    val act = f.slot == i
                    Button(
                        onClick = { a.send("SET_PROF:$i") }, enabled = why == null, modifier = Modifier.weight(1f),
                        colors = ButtonDefaults.buttonColors(containerColor = if (act) CAccent else CSurface2, contentColor = if (act) Color(0xFF111111) else CText),
                    ) { Text("P${i + 1}\n$nm", fontSize = 11.sp, maxLines = 2) }
                }
            }
            Why(why)
        }
        Card("Tempolimit") {
            val why = m.whySpeedLimit
            Row(Modifier.fillMaxWidth().alpha(if (why == null) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
                Text(
                    if (!s.vlimGlobal) "AUS" else if (s.vlimKmh > 0) "AKTIV: ${s.vlimKmh} km/h" else "AN (dieses Profil ohne Limit)",
                    color = CAccent, fontFamily = Mono, modifier = Modifier.weight(1f)
                )
                Switch(checked = m.ci("vlimOn", 1) == 1, enabled = why == null, onCheckedChange = { a.send("VLIM_ON:${if (it) 1 else 0}"); a.send("GET_CFG") })
            }
            Why(why)
        }
        Card("Licht & Status") {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedButton(onClick = { a.send("AUX:1,2") }, modifier = Modifier.weight(1f)) { Text(if (f.aux1) "LICHT AN" else "LICHT AUS", color = if (f.aux1) CInfo else CText) }
                OutlinedButton(onClick = { a.send("ACT:reset_trip") }, modifier = Modifier.weight(1f)) { Text("TRIP RESET", color = CText) }
            }
            Text("Vorflug: " + PRE_NAMES.mapIndexed { i, n -> (if ((f.pre shr i) and 1 == 1) "✓ " else "✗ ") + n }.joinToString("  "),
                 color = CMuted, fontSize = 11.sp, modifier = Modifier.padding(top = 6.dp))
            Hint("Fahren per Handy geht nur ueber die Webseite (WLAN) - die App stellt ein und zeigt an.")
        }
    }
}

// ============================================================ PROFILES
@Composable
fun ProfilesScreen(a: MainActivity) {
    val m = a.model
    var sel by remember { mutableIntStateOf(-1) }
    var askDel by remember { mutableStateOf(false) }
    val form = remember { Form() }
    if (sel < 0 && m.profiles.isNotEmpty()) sel = m.slots.getOrElse(m.fast.slot) { 0 }
    if (sel >= m.profiles.size) sel = m.profiles.size - 1
    LaunchedEffect(m.profVersion, sel) {
        val p = m.profiles.getOrNull(sel) ?: return@LaunchedEffect
        form["name"] = p.name
        listOf("spd", "str", "spd0", "str0", "te", "se", "ru", "rd", "rv", "vl").forEachIndexed { i, k -> form[k] = p.v[i].toString() }
    }
    LaunchedEffect(m.profiles.size) { if (a.selectNewProfile && m.profiles.isNotEmpty()) { sel = m.profiles.size - 1; a.selectNewProfile = false } }
    val opts = m.profiles.mapIndexed { i, p -> "$i" to "#${i + 1} ${p.name}" }
    Scroll {
        Card("Profilschalter") {
            for (s in 0..2) PickRow("Stellung ${s + 1} (P${s + 1})", opts, m.slots[s].toString()) { a.send("PROF_SLOT:$s,$it") }
            val ch = m.ci("chProf", 255)
            Hint(if (ch == 255) "Kein Profilschalter zugewiesen - Stellung mit P1-P3 auf LIVE waehlen. Bis zu ${m.profMax} Profile."
                 else "Bis zu ${m.profMax} Profile. Der Profilschalter (CH${ch + 1}) oder P1-P3 waehlen das hier zugewiesene Profil.")
        }
        if (m.profiles.isEmpty()) { Card("Profile") { Hint("Noch keine Daten - mit dem Kart verbinden.") } } else ProfileEditor(a, form, sel, { sel = it }, { askDel = true })
    }
    if (askDel) Confirm("Profil \"${m.profiles.getOrNull(sel)?.name}\" loeschen?", { a.send("PROF_DEL:$sel") }, { askDel = false })
}

@Composable
private fun ProfileEditor(a: MainActivity, form: Form, sel: Int, onSel: (Int) -> Unit, onDel: () -> Unit) {
    val m = a.model
    val opts = m.profiles.mapIndexed { i, p -> "$i" to "#${i + 1} ${p.name}" }
    run {
        Card("Profil bearbeiten") {
            PickRow("Profil", opts, sel.toString()) { onSel(it.toInt()) }
            NumRow("Name", form, "name", width = 170.dp, text = true)
            NumRow("Gas: Startwert", form, "spd0")
            NumRow("Gas: Endwert (Maximum)", form, "spd")
            NumRow("Lenkung: Startwert", form, "str0")
            NumRow("Lenkung: Endwert", form, "str")
            NumRow("Gas-Expo (%)", form, "te")
            NumRow("Lenk-Expo (%)", form, "se")
            NumRow("Beschleunigung (Schritt/Zyklus)", form, "ru")
            NumRow("Verzoegerung (Schritt/Zyklus)", form, "rd")
            NumRow("Rueckwaerts max (% vom Endwert)", form, "rv")
            NumRow("Tempolimit (km/h, 0 = aus)", form, "vl", why = m.whySpeedLimit)
            Buttons(Act("SPEICHERN", true) {
                val nm = form["name"].trim().replace(Regex("[|\"\\\\]"), "").take(15)
                if (nm.isNotEmpty() && nm != m.profiles[sel].name) a.send("PROF_NAME:$sel|$nm")
                a.send("SAVE_PROF:$sel,${form.i("spd")},${form.i("str")},${form.i("spd0")},${form.i("str0")},${form.i("te")},${form.i("se")},${form.i("ru")},${form.i("rd")},${form.i("rv")},${form.i("vl").coerceIn(0, 60)}")
            })
        }
        Card("Bibliothek") {
            val full = m.profiles.size >= m.profMax
            val inSlot = m.slots.indexOf(sel)
            val whyDel = if (m.profiles.size <= 1) "Das letzte Profil kann nicht geloescht werden."
                         else if (inSlot >= 0) "Liegt auf Schalterstellung ${inSlot + 1} - dort zuerst ein anderes Profil zuweisen." else null
            val whyNew = if (full) "Bibliothek voll (${m.profMax} Profile) - zuerst eins loeschen." else null
            Buttons(
                Act("NEU (KOPIE)", !full) { a.selectNewProfile = true; a.send("PROF_ADD:$sel") },
                Act("LOESCHEN", whyDel == null) { onDel() },
                primaryLast = false,
            )
            Why(whyNew); Why(whyDel)
            Buttons(
                Act("EXPORT", true) {
                    val o = JSONObject().put("app", "LeTelemetryOS").put("kind", "profile")
                        .put("profiles", org.json.JSONArray().put(m.profiles[sel].toJson()))
                    a.saveFile("LeTelemetryOS_profile_${m.profiles[sel].name.replace(Regex("[^A-Za-z0-9_-]+"), "_")}.json", o.toString(2))
                },
                Act("IMPORT", !full) { a.pickImport(true) },
                primaryLast = false,
            )
            Hint("Export speichert das gewaehlte Profil als Datei. Import fuegt die Profile einer Datei zur Bibliothek hinzu.")
        }
    }
}

// ============================================================ SETUP
private val RC_KEYS = listOf("autoRc", "chThr", "chSteer", "chArm", "chProf", "chBrake", "chRev", "bidir", "invThr", "invStr", "invArm", "dead")
private val EXT_KEYS = listOf("chKill", "chLim", "chVlim", "chAux1", "chAux2", "a1Auto", "a1Inv", "a2Inv")
private val TUN_KEYS = listOf("wheel", "vcal", "strRed", "trim", "bLimp", "limMin", "idle")
private val UART_KEYS = listOf("proto", "stmBaud", "crcMode", "txMs", "ignCrc", "pauseTx")
private val OTHER_KEYS = listOf("logKb", "logDays", "logSec", "apCh", "txDbm", "apSsid", "wSsid")

@Composable
fun SetupScreen(a: MainActivity) {
    val m = a.model
    val form = remember { Form() }
    var askReboot by remember { mutableStateOf(false) }
    LaunchedEffect(m.cfgVersion) {
        val c = m.cfg ?: return@LaunchedEffect
        form.load(c, RC_KEYS + EXT_KEYS + TUN_KEYS + UART_KEYS + OTHER_KEYS)
        form["bWarn"] = f1(c.optInt("bWarn") / 100.0)
        form["bCut"] = f1(c.optInt("bCut") / 100.0)
        form["apPass"] = ""; form["wPass"] = ""
    }
    LaunchedEffect(m.exportVersion) {
        val e = m.exportJson ?: return@LaunchedEffect
        m.exportJson = null
        a.saveFile("LeTelemetryOS_settings.json", e.toString(2))
    }
    if (m.cfg == null) { Scroll { Card("Setup") { Hint("Noch keine Daten - mit dem Kart verbinden.") } }; return }
    val armed = m.whyArmed
    Scroll {
        Card("Fernsteuerung") {
            BoolRow("Automatisch auf Fernsteuerung, wenn verbunden", form, "autoRc")
            ChRow("Gas", form, "chThr", false)
            ChRow("Lenkung", form, "chSteer", false)
            ChRow("Motor-Freigabe (ARM)", form, "chArm", false)
            ChRow("Profilschalter (3 Stufen)", form, "chProf", true)
            ChRow("Bremse / Halten", form, "chBrake", true)
            ChRow("Rueckwaertsschalter", form, "chRev", true, if (form.b("bidir")) "Gasmodus vor- und rueckwaerts: der Stick faehrt direkt rueckwaerts, kein Schalter noetig." else null)
            PickRow("Gasmodus", listOf("0" to "Nur vorwaerts", "1" to "Vor + rueck"), if (form.b("bidir")) "1" else "0") { form["bidir"] = it }
            BoolRow("Gas invertieren", form, "invThr")
            BoolRow("Lenkung invertieren", form, "invStr")
            BoolRow("ARM invertieren", form, "invArm")
            NumRow("Totzone (µs)", form, "dead")
            Buttons(Act("SPEICHERN", true) {
                a.send("SAVE_RC:${form.bit("autoRc")},${form.i("chThr")},${form.i("chSteer")},${form.i("chArm")},${form.i("chProf")},${form.i("chBrake")},${form.i("chRev")},${form.bit("bidir")},${form.bit("invThr")},${form.bit("invStr")},${form.bit("invArm")},${form.i("dead")}")
            })
        }
        Card("Sicherheit & Zusatz") {
            ChRow("Kill-Schalter (Notaus)", form, "chKill", true)
            ChRow("Speed-Limit (Poti)", form, "chLim", true)
            ChRow("Tempolimit an/aus (Schalter)", form, "chVlim", true, m.whySpeedLimit)
            ChRow("Aux 1: Licht", form, "chAux1", true)
            ChRow("Aux 2: Hupe", form, "chAux2", true)
            BoolRow("Licht automatisch an, wenn scharf", form, "a1Auto")
            BoolRow("Aux 1 invertiert (aktiv LOW)", form, "a1Inv")
            BoolRow("Aux 2 invertiert (aktiv LOW)", form, "a2Inv")
            Buttons(Act("SPEICHERN", true) {
                a.send("SAVE_EXT:${form.i("chKill")},${form.i("chLim")},${form.i("chAux1")},${form.i("chAux2")},${form.bit("a1Auto")},${form.bit("a1Inv")},${form.bit("a2Inv")},${form.i("chVlim")}")
            })
        }
        Card("Fahrzeug & Akku") {
            NumRow("Raddurchmesser (mm)", form, "wheel")
            NumRow("Spannungs-Kalibrierung", form, "vcal")
            NumRow("Lenkung bei Vollgas reduzieren (%)", form, "strRed")
            NumRow("Lenk-Trimmung (µs)", form, "trim")
            NumRow("Schonmodus unter (V)", form, "bWarn")
            NumRow("Schonmodus-Leistung (%)", form, "bLimp")
            NumRow("Fehler E06 unter (V)", form, "bCut")
            NumRow("Speed-Limit Minimum am Poti (%)", form, "limMin", if (form.i("chLim", 255) == 255) "Kein Poti fuer das Speed-Limit zugewiesen (oben: Sicherheit & Zusatz)." else null)
            NumRow("Auto-Sperre bei Leerlauf (min, 0 = aus)", form, "idle")
            Buttons(Act("SPEICHERN", true) {
                a.send("SAVE_TUN:${form.i("wheel")},${form["vcal"].replace(',', '.')},${form.i("strRed")},${form.i("trim")},${(form.d("bWarn") * 100).roundToInt()},${(form.d("bCut") * 100).roundToInt()},${form.i("bLimp")},${form.i("limMin")},${form.i("idle")}")
            })
        }
        Card("Board-UART") {
            val kl = form.i("proto") == 2
            val fixed = armed ?: if (kl) "Bei KartLink v2 fest vorgegeben (eigene CRC16, Paket alle 20 ms, Board-Watchdog)." else null
            PickRow("Protokoll", listOf("0" to "RoboDurden", "1" to "EFeru (original)", "2" to "KartLink v2"), form["proto"], armed) { form["proto"] = it }
            PickRow("Baudrate", listOf("9600", "19200", "38400", "57600", "115200", "230400").map { it to it }, form["stmBaud"], armed) { form["stmBaud"] = it }
            NumRow("Checksummen-Modus (0 = auto)", form, "crcMode", fixed)
            NumRow("Sendeintervall (ms)", form, "txMs", fixed)
            BoolRow("Checksummen ignorieren", form, "ignCrc", fixed)
            BoolRow("Senden pausieren", form, "pauseTx", fixed)
            Buttons(Act("SPEICHERN", armed == null) {
                a.send("SAVE_UART:${form.i("stmBaud")},${form.i("txMs")},${form.bit("ignCrc")},${form.bit("pauseTx")},${form.i("crcMode")},${form.i("proto")}")
                a.send("GET_CFG")
            })
            Why(armed)
        }
        Card("WLAN") {
            NumRow("Eigenes Netz: Name", form, "apSsid", width = 170.dp, text = true)
            NumRow("Eigenes Netz: Passwort (leer = gleich)", form, "apPass", width = 170.dp, password = true)
            NumRow("Router: Name (leer = nur eigenes Netz)", form, "wSsid", width = 170.dp, text = true)
            NumRow("Router: Passwort", form, "wPass", width = 170.dp, password = true)
            NumRow("Kanal (1-13, nach Neustart)", form, "apCh")
            NumRow("Sendeleistung dBm (5-20)", form, "txDbm")
            Buttons(
                Act("FUNK", true) { a.send("SAVE_RADIO:${form.i("apCh")},${form.i("txDbm")}") },
                Act("EIGENES NETZ", true) { a.send("SAVE_AP:${form["apSsid"]}|${form["apPass"]}") },
                Act("ROUTER", true) { a.send("SAVE_WIFI:${form["wSsid"]}|${form["wPass"]}") },
                primaryLast = false,
            )
            Hint("Namen und Passwoerter gelten nach einem Neustart des ESP.")
        }
        Card("Logs") {
            NumRow("Max. Groesse aller Logs (KB)", form, "logKb")
            NumRow("Loeschen nach (Tage, 0 = nie)", form, "logDays")
            NumRow("Fahrdaten alle (s, 0 = aus)", form, "logSec")
            Buttons(Act("SPEICHERN", true) { a.send("SAVE_LOG:${form.i("logKb")},${form.i("logDays")},${form.i("logSec")}") })
        }
        Card("Sicherung") {
            Buttons(
                Act("EXPORT", true) { a.send("EXPORT") },
                Act("IMPORT", armed == null) { a.pickImport(false) },
                primaryLast = false,
            )
            Why(armed)
            Hint("Alle Einstellungen und Profile als .json-Datei. WLAN-Namen und Passwoerter sind nicht enthalten. Import ersetzt alles.")
        }
        Card("System") {
            Text("Firmware ${m.cs("fw").ifEmpty { "?" }}  ·  App ${a.appVersion}", color = CMuted, fontSize = 12.sp, fontFamily = Mono)
            Buttons(Act("ESP NEU STARTEN", armed == null) { askReboot = true }, primaryLast = false)
            Why(armed)
        }
    }
    if (askReboot) Confirm("ESP jetzt neu starten?", { a.send("ACT:reboot") }, { askReboot = false })
}

// ============================================================ RIDES
@Composable
fun RidesScreen(a: MainActivity) {
    val m = a.model
    val s = m.slow
    var sel by remember { mutableStateOf(0L) }
    var askClear by remember { mutableStateOf(false) }
    LaunchedEffect(Unit) { a.send("RIDES_GET") }
    LaunchedEffect(s.rideCount, s.rideOn) { if (!s.rideOn && s.rideCount != m.rides.size) a.send("RIDES_GET") }
    Scroll {
        Card("Aktuelle Fahrt", right = { Text(if (s.rideOn) "FAEHRT" else "STEHT", color = if (s.rideOn) COk else CMuted, fontSize = 11.sp, fontFamily = Mono) }) {
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Kpi("STRECKE", f2(s.rideDistM / 1000.0), "KM", Modifier.weight(1f))
                Kpi("ZEIT", dur(s.rideDurS), "MIN", Modifier.weight(1f))
            }
            Spacer(Modifier.height(8.dp))
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Kpi("SCHNITT", f1(s.rideAvg10 / 10.0), "KM/H (IN FAHRT)", Modifier.weight(1f))
                Kpi("TOP", f1(s.rideTop10 / 10.0), "KM/H", Modifier.weight(1f))
            }
        }
        Card("Alle Fahrten", right = { TextButton(onClick = { a.send("RIDES_GET") }) { Text("AKTUALISIEREN", fontSize = 11.sp) } }) {
            val mv = m.rides.sumOf { it.movS }
            val mm = m.rides.sumOf { it.distM }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Kpi("TOP ALLER ZEITEN", f1(s.allTop10 / 10.0), "KM/H", Modifier.weight(1f))
                Kpi("SCHNITT", if (mv > 0) f1(mm.toDouble() / mv * 3.6) else "0.0", "KM/H (IN FAHRT)", Modifier.weight(1f))
            }
            Spacer(Modifier.height(8.dp))
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Kpi("FAHRTEN", "${m.rides.size}", "GESPEICHERT", Modifier.weight(1f))
                Kpi("STRECKE", f1(m.ridesTotalM / 1000.0), "KM", Modifier.weight(1f))
            }
            Spacer(Modifier.height(8.dp))
            if (m.rides.isEmpty()) Hint("Noch keine Fahrten - eine Fahrt wird nach dem Entschaerfen gespeichert (min. 30 m).")
            m.rides.forEach { r ->
                Row(
                    Modifier.fillMaxWidth().background(if (r.id == sel) CSurface2 else Color.Transparent)
                        .clickable { sel = r.id; a.send("RIDE_GET:${r.id}") }.padding(vertical = 8.dp, horizontal = 4.dp)
                ) {
                    val st = TextStyle(fontSize = 11.sp, fontFamily = Mono, color = CText)
                    Text("#${r.id} ${date(r.epoch)}", style = st, modifier = Modifier.weight(1.8f))
                    Text("${f2(r.distM / 1000.0)} km", style = st, modifier = Modifier.weight(1.1f))
                    Text(dur(r.durS), style = st, modifier = Modifier.weight(0.9f))
                    Text("Ø${f1(r.avg10 / 10.0)}", style = st, modifier = Modifier.weight(0.9f))
                    Text("▲${f1(r.top10 / 10.0)}", style = st, modifier = Modifier.weight(0.9f))
                }
            }
        }
        val r = m.rides.firstOrNull { it.id == sel }
        if (r != null) {
            Card("Fahrt #${r.id}") {
                Text("${date(r.epoch)}  ·  ${f2(r.distM / 1000.0)} km  ·  ${dur(r.durS)}", color = CMuted, fontSize = 12.sp, fontFamily = Mono)
                val t = m.trace
                if (t != null && t.first == r.id) {
                    SpeedChart(t.second, r.avg10 / 10.0, r.top10 / 10.0, 170.dp)
                    Text("— Geschwindigkeit   - - Schnitt ${f1(r.avg10 / 10.0)}   - - Top ${f1(r.top10 / 10.0)} km/h", color = CMuted, fontSize = 10.sp)
                    if (t.second.isEmpty()) Hint("Fuer diese Fahrt ist kein Verlauf mehr gespeichert (nur die neuesten 20).")
                } else {
                    Hint("Lade Verlauf ...")
                }
            }
        }
        Card("Speicher") {
            Buttons(Act("ALLE LOESCHEN", m.whyArmed == null) { askClear = true }, primaryLast = false)
            Why(m.whyArmed)
            Hint("Fahrt = scharf bis entschaerft. Die neuesten 100 Fahrten behalten die Zusammenfassung, die neuesten 20 auch den Verlauf (bis 1 h).")
        }
    }
    if (askClear) Confirm("ALLE gespeicherten Fahrten loeschen?", { a.send("RIDES_CLEAR"); sel = 0 }, { askClear = false })
}

// ============================================================ CONSOLE
@Composable
fun ConsoleScreen(a: MainActivity) {
    val m = a.model
    var cmd by remember { mutableStateOf("") }
    val list = rememberLazyListState()
    LaunchedEffect(m.log.size) { if (m.log.isNotEmpty()) list.scrollToItem(m.log.size - 1) }
    Column(Modifier.fillMaxSize().padding(10.dp)) {
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            listOf("status", "dump", "rides", "help").forEach { c ->
                OutlinedButton(onClick = { a.send("CMD:$c") }) { Text(c.uppercase(), fontSize = 10.sp, color = CText) }
            }
        }
        LazyColumn(
            state = list,
            modifier = Modifier.weight(1f).fillMaxWidth().padding(vertical = 8.dp).background(CBg).padding(6.dp)
        ) {
            items(m.log) { l ->
                Text(l, fontFamily = Mono, fontSize = 11.sp, lineHeight = 15.sp,
                     color = if (Regex("E0[1-9]|error|rejected|lost|kill", RegexOption.IGNORE_CASE).containsMatchIn(l)) CErr else if (l.startsWith("  ")) CText else CMuted)
            }
        }
        Row(verticalAlignment = Alignment.CenterVertically) {
            OutlinedTextField(
                value = cmd, onValueChange = { cmd = it }, singleLine = true, modifier = Modifier.weight(1f),
                placeholder = { Text("help = Befehle") }, textStyle = TextStyle(fontFamily = Mono, fontSize = 13.sp, color = CText),
            )
            Spacer(Modifier.padding(4.dp))
            Button(onClick = {
                val c = cmd.trim()
                if (c.isNotEmpty()) { m.addLog("> $c"); a.send("CMD:$c"); cmd = "" }
            }, colors = ButtonDefaults.buttonColors(containerColor = CAccent, contentColor = Color(0xFF111111))) { Text("SENDEN") }
        }
    }
}

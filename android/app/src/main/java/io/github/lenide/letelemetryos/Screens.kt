package io.github.lenide.letelemetryos

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.ExperimentalFoundationApi
import androidx.compose.foundation.background
import androidx.compose.foundation.combinedClickable
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.offset
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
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
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.IntOffset
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.delay
import org.json.JSONObject
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.roundToInt

internal fun f1(v: Double) = String.format(Locale.US, "%.1f", v)
internal fun f2(v: Double) = String.format(Locale.US, "%.2f", v)
internal fun dur(s: Int): String = if (s >= 3600) String.format(Locale.US, "%d:%02d:%02d", s / 3600, (s % 3600) / 60, s % 60)
                                   else String.format(Locale.US, "%d:%02d", s / 60, s % 60)
internal fun date(ep: Long): String = if (ep <= 0) tr("no clock", "ohne Uhrzeit")
    else if (Lang.de) SimpleDateFormat("dd.MM.yy HH:mm", Locale.GERMANY).format(Date(ep * 1000))
    else SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(Date(ep * 1000))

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
        confirmButton = { TextButton(onClick = { onDismiss(); onYes() }) { Text(tr("YES", "JA"), color = CAccent) } },
        dismissButton = { TextButton(onClick = onDismiss) { Text(tr("CANCEL", "ABBRECHEN")) } },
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
            Badge(if (f.rcOk) "ELRS ${f.lq}%" else tr("ELRS OFF", "ELRS AUS"), if (f.rcOk) COk else CAccent)
            Badge(if (f.boardOk) "BOARD OK" else tr("BOARD WAIT", "BOARD WARTET"), if (f.boardOk) COk else CAccent)
            val est = (f.boardState and 1) != 0
            Badge(if (est) tr("E-STOP", "NOTAUS") else if (f.kill) "KILL" else if (f.armed) tr("ARMED", "SCHARF") else tr("LOCKED", "GESPERRT"),
                  if (est || f.kill || f.armed) CErr else CMuted)
            Badge(if (f.src == 0) tr("REMOTE", "FERNST.") else tr("PHONE", "HANDY"), CInfo)
        }
        if (f.err > 0) {
            Card(tr("Error", "Fehler")) {
                Text(errText(f.err), color = CErr, fontWeight = FontWeight.Bold)
                if (f.err == 9) Hint(tr("Cause: ", "Ursache: ") + klCause(f.boardCause) +
                        if ((f.boardState and 0x20) != 0) tr(" - ready: ARM off -> on", " - bereit: ARM aus -> an")
                        else tr(" - waiting for a clean link", " - warte auf saubere Verbindung"))
            }
        }
        Card(tr("Speed", "Geschwindigkeit")) {
            Row(verticalAlignment = Alignment.Bottom) {
                Text(f1(f.speed), fontSize = 56.sp, fontFamily = Mono, fontWeight = FontWeight.Bold, color = CText)
                Text("  km/h   " + tr("peak", "Spitze") + " ${f1(s.peak)}", color = CMuted, fontSize = 13.sp, modifier = Modifier.padding(bottom = 12.dp))
            }
            SpeedChart(m.liveSpeed.toList(), height = 110.dp)
            Hint(tr("Last 2 minutes", "Letzte 2 Minuten"))
        }
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Kpi(tr("BATTERY", "AKKU"), f2(f.volt), "${s.pct}% (MIN ${if (s.minV < 90) f1(s.minV) else "--"} V)", Modifier.weight(1f))
            Kpi(if (s.proto == 0) tr("CURRENT", "STROM") else tr("BOARD TEMP", "BOARD-TEMP"), f1(f.x), if (s.proto == 0) "A" else "°C", Modifier.weight(1f))
        }
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Kpi(tr("POWER", "LEISTUNG"), "${f.watt.roundToInt()}", tr("W (PEAK ", "W (SPITZE ") + "${f1(s.peakA)} A)", Modifier.weight(1f))
            Kpi("ELRS", "${f.lq}%", "RSSI -${s.rssi} dBm", Modifier.weight(1f))
        }
        Row(Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Kpi("TRIP", f2(s.trip), "KM", Modifier.weight(1f))
            Kpi(tr("TOTAL", "GESAMT"), f1(s.odo), "KM", Modifier.weight(1f))
        }
        Card(tr("Graphs (last 2 minutes)", "Graphen (letzte 2 Minuten)")) {
            LineChart(tr("POWER", "LEISTUNG"), "W", m.livePower.toList(), CAccent, decimals = 0, minSpan = 100.0)
            LineChart(tr("BATTERY", "AKKU"), "V", m.liveVolt.toList(), COk, decimals = 2, zeroBased = false, minSpan = 0.5)
            if (s.proto == 0) LineChart(tr("CURRENT", "STROM"), "A", m.liveX.toList(), CErr, minSpan = 2.0)
            else LineChart(tr("BOARD TEMP", "BOARD-TEMP"), "°C", m.liveX.toList(), CErr, zeroBased = false, minSpan = 5.0)
            Hint(tr("Battery: watch how far the voltage drops under load - a big drop means a weak or empty pack.",
                    "Akku: Wie weit die Spannung unter Last einbricht, zeigt den Zustand - starker Einbruch = schwacher oder leerer Akku."))
        }
        Card(tr("Profile", "Profil")) {
            val why = m.whySlotButtons
            Row(Modifier.fillMaxWidth().alpha(if (why == null) 1f else 0.4f), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                for (i in 0..2) {
                    val nm = m.profiles.getOrNull(m.slots[i])?.name ?: "P${i + 1}"
                    val act = f.slot == i
                    Button(
                        onClick = { a.send("SET_PROF:$i") }, enabled = why == null, modifier = Modifier.weight(1f),
                        colors = ButtonDefaults.buttonColors(containerColor = if (act) CAccent else CSurface2, contentColor = if (act) COnAccent else CText),
                    ) { Text("P${i + 1}\n$nm", fontSize = 11.sp, maxLines = 2) }
                }
            }
            Why(why)
        }
        Card(tr("Speed limit", "Tempolimit")) {
            val why = m.whySpeedLimit
            Row(Modifier.fillMaxWidth().alpha(if (why == null) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
                Text(
                    if (!s.vlimGlobal) tr("OFF", "AUS") else if (s.vlimKmh > 0) tr("ACTIVE: ", "AKTIV: ") + "${s.vlimKmh} km/h"
                    else tr("ON (this profile has no limit)", "AN (dieses Profil ohne Limit)"),
                    color = CAccent, fontFamily = Mono, modifier = Modifier.weight(1f)
                )
                Switch(checked = m.ci("vlimOn", 1) == 1, enabled = why == null, onCheckedChange = { a.send("VLIM_ON:${if (it) 1 else 0}"); a.send("GET_CFG") })
            }
            Why(why)
        }
        Card(tr("Light & status", "Licht & Status")) {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedButton(onClick = { a.send("AUX:1,2") }, modifier = Modifier.weight(1f)) {
                    Text(if (f.aux1) tr("LIGHT ON", "LICHT AN") else tr("LIGHT OFF", "LICHT AUS"), color = if (f.aux1) CInfo else CText)
                }
                OutlinedButton(onClick = { a.send("ACT:reset_trip") }, modifier = Modifier.weight(1f)) { Text("TRIP RESET", color = CText) }
            }
            Text(tr("Pre-flight: ", "Vorflug: ") + preNames().mapIndexed { i, n -> (if ((f.pre shr i) and 1 == 1) "✓ " else "✗ ") + n }.joinToString("  "),
                 color = CMuted, fontSize = 11.sp, modifier = Modifier.padding(top = 6.dp))
        }
    }
}

// ============================================================ DRIVE (developer option)
@Composable
fun DriveScreen(a: MainActivity) {
    val m = a.model
    val f = m.fast
    var enabled by remember { mutableStateOf(false) }
    var thr by remember { mutableFloatStateOf(0f) }     // -1..1
    var str by remember { mutableFloatStateOf(0f) }
    val connected = a.linkState == BleLink.State.CONNECTED
    val phoneSrc = f.src == 1
    val why = when {
        !connected -> tr("Not connected.", "Nicht verbunden.")
        !m.devDrive -> tr("Phone driving is off on the kart (Setup -> Developer options).", "Fahren per Handy ist am Kart aus (Setup -> Entwickleroptionen).")
        !phoneSrc -> tr("Control source is REMOTE - switch to PHONE above.", "Steuerquelle ist FERNSTEUERUNG - oben auf HANDY umschalten.")
        else -> null
    }
    if (why != null && enabled) enabled = false

    // Heartbeat: the ESP disarms if no command arrives for 350 ms. Skip a beat instead of queueing stale commands.
    LaunchedEffect(enabled) {
        if (!enabled) { if (connected) a.sendQuiet("DRV:0,0,0"); return@LaunchedEffect }
        while (enabled) {
            if (a.bleQueued() < 2) a.sendQuiet("DRV:1,${(thr * 1000).roundToInt()},${(str * 1000).roundToInt()}")
            delay(100)
        }
    }
    DisposableEffect(Unit) { onDispose { a.sendQuiet("DRV:0,0,0") } }   // leaving the tab always disarms
    LaunchedEffect(a.paused) { if (a.paused) enabled = false }           // app in the background -> off

    Scroll {
        Card(tr("Developer option", "Entwickleroption")) {
            Text(tr("⚠ Not safe enough for normal use. Bluetooth can drop out or lag and the phone has no real kill switch. " +
                    "Only on a stand with the wheels in the air, keep the kill switch on the remote at hand.",
                    "⚠ Nicht sicher genug fuer den normalen Betrieb. Bluetooth kann abbrechen oder verzoegern und das Handy hat keinen echten Notaus. " +
                    "Nur aufgebockt mit Raedern in der Luft, Kill-Schalter an der Fernsteuerung griffbereit."),
                 color = CAccent, fontSize = 12.sp, lineHeight = 16.sp)
        }
        Card(tr("Control source", "Steuerquelle")) {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                for ((i, label) in listOf(tr("REMOTE", "FERNSTEUERUNG"), tr("PHONE", "HANDY")).withIndex()) {
                    val act = f.src == i
                    Button(
                        onClick = { enabled = false; a.send("SET_SRC:$i") }, modifier = Modifier.weight(1f),
                        enabled = connected && m.devDrive && !f.armed,
                        colors = ButtonDefaults.buttonColors(containerColor = if (act) CAccent else CSurface2, contentColor = if (act) COnAccent else CText),
                    ) { Text(label, fontSize = 12.sp) }
                }
            }
            Why(if (f.armed && !enabled) m.whyArmed else null)
        }
        Card(tr("Drive", "Fahren"), right = {
            Text(if (f.armed) tr("ARMED", "SCHARF") else tr("OFF", "AUS"), color = if (f.armed) CErr else CMuted, fontFamily = Mono, fontSize = 11.sp)
        }) {
            Button(
                onClick = { if (enabled) enabled = false else if (why == null) { thr = 0f; str = 0f; enabled = true } },
                enabled = why == null || enabled, modifier = Modifier.fillMaxWidth(),
                colors = ButtonDefaults.buttonColors(containerColor = if (enabled) CErr else CSurface2, contentColor = CText),
            ) { Text(if (enabled) tr("ENABLE: ON - tap to stop", "FREIGABE: AN - tippen zum Stoppen") else tr("ENABLE: OFF", "FREIGABE: AUS")) }
            Why(why)
            Spacer(Modifier.height(10.dp))
            Row(Modifier.fillMaxWidth().alpha(if (enabled) 1f else 0.4f), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                Pad(tr("THROTTLE", "GAS"), vertical = true, value = thr, active = enabled, modifier = Modifier.weight(1f)) { thr = it }
                Pad(tr("STEERING", "LENKUNG"), vertical = false, value = str, active = enabled, modifier = Modifier.weight(1f)) { str = it }
            }
            Text(tr("Throttle", "Gas") + " ${(thr * 100).roundToInt()} %   " + tr("Steering", "Lenkung") + " ${(str * 100).roundToInt()} %   " +
                 tr("Speed", "Tempo") + " ${f1(f.speed)} km/h", color = CMuted, fontSize = 11.sp, fontFamily = Mono, modifier = Modifier.padding(top = 8.dp))
            Hint(tr("Release a pad and it springs back to zero. Leaving this tab, the app going to the background or a lost link disarms at once.",
                    "Loslassen setzt das Feld auf null zurueck. Tab verlassen, App im Hintergrund oder Verbindungsabbruch entschaerfen sofort."))
        }
    }
}

/** Touch pad: drag along one axis, value -1..1, springs back to 0 on release. */
@Composable
private fun Pad(label: String, vertical: Boolean, value: Float, active: Boolean, modifier: Modifier, onValue: (Float) -> Unit) {
    BoxWithConstraints(modifier.height(220.dp).clip(RoundedCornerShape(10.dp)).background(CSurface2)
        .pointerInput(active, vertical) {
            if (!active) return@pointerInput
            detectDragGestures(
                onDragStart = { },
                onDragEnd = { onValue(0f) },
                onDragCancel = { onValue(0f) },
            ) { change, _ ->
                val p = change.position
                val v = if (vertical) 1f - 2f * (p.y / size.height) else 2f * (p.x / size.width) - 1f
                onValue(v.coerceIn(-1f, 1f))
                change.consume()
            }
        }
    ) {
        val d = LocalDensity.current
        val wPx = with(d) { maxWidth.toPx() }
        val hPx = with(d) { maxHeight.toPx() }
        val knob = with(d) { 44.dp.toPx() }
        val x = if (vertical) (wPx - knob) / 2 else (value + 1f) / 2f * (wPx - knob)
        val y = if (vertical) (1f - value) / 2f * (hPx - knob) else (hPx - knob) / 2
        Text(label, color = CMuted, fontSize = 11.sp, modifier = Modifier.align(Alignment.TopCenter).padding(top = 6.dp))
        Box(Modifier.offset { IntOffset(x.roundToInt(), y.roundToInt()) }.size(44.dp).clip(CircleShape).background(if (active) CAccent else CMuted))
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
        Card(tr("Profile switch", "Profilschalter")) {
            for (s in 0..2) PickRow(tr("Position", "Stellung") + " ${s + 1} (P${s + 1})", opts, m.slots[s].toString()) { a.send("PROF_SLOT:$s,$it") }
            val ch = m.ci("chProf", 255)
            Hint(if (ch == 255) tr("No profile switch assigned - pick the position with P1-P3 on LIVE. Up to ${m.profMax} profiles.",
                                   "Kein Profilschalter zugewiesen - Stellung mit P1-P3 auf LIVE waehlen. Bis zu ${m.profMax} Profile.")
                 else tr("Up to ${m.profMax} profiles. The profile switch (CH${ch + 1}) or P1-P3 select the profile assigned here.",
                         "Bis zu ${m.profMax} Profile. Der Profilschalter (CH${ch + 1}) oder P1-P3 waehlen das hier zugewiesene Profil."))
        }
        if (m.profiles.isEmpty()) { Card(tr("Profiles", "Profile")) { Hint(tr("No data yet - connect to the kart.", "Noch keine Daten - mit dem Kart verbinden.")) } }
        else ProfileEditor(a, form, sel, { sel = it }, { askDel = true })
    }
    if (askDel) Confirm(tr("Delete profile \"${m.profiles.getOrNull(sel)?.name}\"?", "Profil \"${m.profiles.getOrNull(sel)?.name}\" loeschen?"),
                        { a.send("PROF_DEL:$sel") }, { askDel = false })
}

@Composable
private fun ProfileEditor(a: MainActivity, form: Form, sel: Int, onSel: (Int) -> Unit, onDel: () -> Unit) {
    val m = a.model
    val opts = m.profiles.mapIndexed { i, p -> "$i" to "#${i + 1} ${p.name}" }
    Card(tr("Edit profile", "Profil bearbeiten")) {
        PickRow(tr("Profile", "Profil"), opts, sel.toString()) { onSel(it.toInt()) }
        NumRow("Name", form, "name", width = 170.dp, text = true)
        NumRow(tr("Throttle: start value", "Gas: Startwert"), form, "spd0")
        NumRow(tr("Throttle: end value (maximum)", "Gas: Endwert (Maximum)"), form, "spd")
        NumRow(tr("Steering: start value", "Lenkung: Startwert"), form, "str0")
        NumRow(tr("Steering: end value", "Lenkung: Endwert"), form, "str")
        NumRow(tr("Throttle expo (%)", "Gas-Expo (%)"), form, "te")
        NumRow(tr("Steering expo (%)", "Lenk-Expo (%)"), form, "se")
        NumRow(tr("Acceleration (step/cycle)", "Beschleunigung (Schritt/Zyklus)"), form, "ru")
        NumRow(tr("Deceleration (step/cycle)", "Verzoegerung (Schritt/Zyklus)"), form, "rd")
        NumRow(tr("Reverse max (% of end value)", "Rueckwaerts max (% vom Endwert)"), form, "rv")
        NumRow(tr("Speed limit (km/h, 0 = off)", "Tempolimit (km/h, 0 = aus)"), form, "vl", why = m.whySpeedLimit)
        Buttons(Act(tr("SAVE", "SPEICHERN"), true) {
            val nm = form["name"].trim().replace(Regex("[|\"\\\\]"), "").take(15)
            if (nm.isNotEmpty() && nm != m.profiles[sel].name) a.send("PROF_NAME:$sel|$nm")
            a.send("SAVE_PROF:$sel,${form.i("spd")},${form.i("str")},${form.i("spd0")},${form.i("str0")},${form.i("te")},${form.i("se")},${form.i("ru")},${form.i("rd")},${form.i("rv")},${form.i("vl").coerceIn(0, 60)}")
        })
    }
    Card(tr("Library", "Bibliothek")) {
        val full = m.profiles.size >= m.profMax
        val inSlot = m.slots.indexOf(sel)
        val whyDel = if (m.profiles.size <= 1) tr("The last profile cannot be deleted.", "Das letzte Profil kann nicht geloescht werden.")
                     else if (inSlot >= 0) tr("Assigned to switch position ${inSlot + 1} - assign another profile there first.",
                                              "Liegt auf Schalterstellung ${inSlot + 1} - dort zuerst ein anderes Profil zuweisen.") else null
        val whyNew = if (full) tr("Library full (${m.profMax} profiles) - delete one first.", "Bibliothek voll (${m.profMax} Profile) - zuerst eins loeschen.") else null
        Buttons(
            Act(tr("NEW (COPY)", "NEU (KOPIE)"), !full) { a.selectNewProfile = true; a.send("PROF_ADD:$sel") },
            Act(tr("DELETE", "LOESCHEN"), whyDel == null) { onDel() },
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
        Hint(tr("Export saves the selected profile as a file. Import adds the profiles of a file to the library.",
                "Export speichert das gewaehlte Profil als Datei. Import fuegt die Profile einer Datei zur Bibliothek hinzu."))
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
    var askDev by remember { mutableStateOf(false) }
    var askUnlock by remember { mutableStateOf(false) }
    var taps by remember { mutableIntStateOf(0) }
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
    val armed = m.whyArmed
    Scroll {
        Card("App") {
            PickRow(tr("Language", "Sprache"), listOf("en" to "English", "de" to "Deutsch"), if (Lang.de) "de" else "en") { a.setLanguage(it == "de") }
            Text(tr("Firmware ", "Firmware ") + m.cs("fw").ifEmpty { "?" } + "  ·  App ${a.appVersion}",
                 color = CMuted, fontSize = 12.sp, fontFamily = Mono,
                 modifier = Modifier.padding(top = 6.dp).clickable {
                     if (a.devUnlocked) return@clickable
                     taps++
                     if (taps >= 7) { a.unlockDev(true); a.toast(tr("Developer options unlocked", "Entwickleroptionen freigeschaltet")) }
                     else if (taps >= 4) a.toast(tr("${7 - taps} more taps for the developer options", "Noch ${7 - taps}x tippen fuer die Entwickleroptionen"))
                 })
        }
        if (m.cfg == null) { Card("Setup") { Hint(tr("No data yet - connect to the kart.", "Noch keine Daten - mit dem Kart verbinden.")) } }
        else SetupCards(a, form, armed) { askReboot = true }
        if (a.devUnlocked) {
            Card(tr("Developer options", "Entwickleroptionen")) {
                val why = if (m.cfg == null) tr("Not connected.", "Nicht verbunden.") else armed
                Row(Modifier.fillMaxWidth().alpha(if (why == null) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
                    Text(tr("Drive with the phone", "Fahren per Handy"), color = CText, fontSize = 14.sp, modifier = Modifier.weight(1f))
                    Switch(checked = m.devDrive, enabled = why == null, onCheckedChange = { on ->
                        if (on) askDev = true else { a.sendQuiet("DRV:0,0,0"); a.send("DEV_DRIVE:0") }
                    })
                }
                Why(why)
                Hint(tr("Not safe enough for normal use: Bluetooth and Wi-Fi can drop out or lag, and a phone has no real kill switch. " +
                        "When on, a DRIVE tab appears (also on the web page). The setting is stored on the kart.",
                        "Nicht sicher genug fuer den normalen Betrieb: Bluetooth und WLAN koennen abbrechen oder verzoegern, ein Handy hat keinen echten Notaus. " +
                        "Wenn an, erscheint ein Tab FAHREN (auch auf der Webseite). Die Einstellung wird im Kart gespeichert."))
                if (m.devDrive) Hint(tr("On: the DRIVE tab is in the bottom bar.", "An: Der Tab FAHREN ist unten in der Leiste."))
                Buttons(Act(tr("HIDE DEVELOPER OPTIONS", "ENTWICKLEROPTIONEN AUSBLENDEN"), true) { a.unlockDev(false); taps = 0 }, primaryLast = false)
            }
        } else {
            // Visible entry point (the 7 taps on the version line still work): before, nothing said the options existed
            Card(tr("Developer options", "Entwickleroptionen")) {
                Hint(tr("Hidden settings for testing, e.g. driving with the phone.", "Versteckte Einstellungen zum Testen, z. B. Fahren per Handy."))
                Buttons(Act(tr("SHOW", "EINBLENDEN"), true) { askUnlock = true }, primaryLast = false)
            }
        }
    }
    if (askUnlock) Confirm(
        tr("Show the developer options?\n\nThey are meant for testing on a stand, not for normal riding.",
           "Entwickleroptionen einblenden?\n\nSie sind zum Testen am Stand gedacht, nicht fuer den normalen Betrieb."),
        { a.unlockDev(true) }, { askUnlock = false })
    if (askReboot) Confirm(tr("Restart the ESP now?", "ESP jetzt neu starten?"), { a.send("ACT:reboot") }, { askReboot = false })
    if (askDev) Confirm(
        tr("Allow driving with the phone?\n\nBluetooth and Wi-Fi can drop out or lag and the phone has no real kill switch. Use it only on a stand with the wheels in the air.",
           "Fahren per Handy erlauben?\n\nBluetooth und WLAN koennen abbrechen oder verzoegern und das Handy hat keinen echten Notaus. Nur aufgebockt mit Raedern in der Luft benutzen."),
        { a.send("DEV_DRIVE:1") }, { askDev = false })
}

@Composable
private fun SetupCards(a: MainActivity, form: Form, armed: String?, onReboot: () -> Unit) {
    val m = a.model
    val learn = remember { Learn() }
    // the kart sends all 16 channels while this screen is open
    // (keyed on the link state: after a reconnect the request is sent again - the ESP forgets it on disconnect)
    DisposableEffect(a.linkState) {
        if (a.linkState == BleLink.State.CONNECTED) a.sendQuiet("CH_WATCH:1")
        onDispose { a.sendQuiet("CH_WATCH:0"); learn.key = null }
    }
    LaunchedEffect(m.channels) { learn.check(m.channels, m.fast.armed, form) }
    fun learnFor(k: String): () -> Unit = { learn.start(k, m.channels, m.channelsRc, m.fast.armed) }
    Card(tr("Remote channels (live)", "Fernsteuer-Kanaele (live)")) {
        ChannelGrid(m.channels, m.channelsRc, form)
        learn.msg?.let { Text(it, color = learn.msgColor, fontSize = 12.sp, modifier = Modifier.padding(top = 6.dp)) }
            ?: Hint(tr("LEARN next to a function: tap it, then move that stick, flip the switch or press the button on the remote.",
                       "LERNEN neben einer Funktion: antippen, dann den Stick bewegen, den Schalter umlegen oder den Knopf auf der Fernbedienung druecken."))
    }
    Card(tr("Remote control", "Fernsteuerung")) {
        BoolRow(tr("Switch to the remote automatically when it connects", "Automatisch auf Fernsteuerung, wenn verbunden"), form, "autoRc")
        ChRow(tr("Throttle", "Gas"), form, "chThr", false, learn = learn, onLearn = learnFor("chThr"))
        ChRow(tr("Steering", "Lenkung"), form, "chSteer", false, learn = learn, onLearn = learnFor("chSteer"))
        ChRow(tr("Motor enable (ARM)", "Motor-Freigabe (ARM)"), form, "chArm", false, learn = learn, onLearn = learnFor("chArm"))
        ChRow(tr("Profile switch (3 positions)", "Profilschalter (3 Stufen)"), form, "chProf", true, learn = learn, onLearn = learnFor("chProf"))
        ChRow(tr("Brake / hold", "Bremse / Halten"), form, "chBrake", true, learn = learn, onLearn = learnFor("chBrake"))
        ChRow(tr("Reverse switch", "Rueckwaertsschalter"), form, "chRev", true, learn = learn, onLearn = learnFor("chRev"), why =
              if (form.b("bidir")) tr("Throttle mode forward + reverse: the stick reverses directly, no switch needed.",
                                      "Gasmodus vor- und rueckwaerts: der Stick faehrt direkt rueckwaerts, kein Schalter noetig.") else null)
        PickRow(tr("Throttle mode", "Gasmodus"), listOf("0" to tr("Forward only", "Nur vorwaerts"), "1" to tr("Forward + reverse", "Vor + rueck")),
                if (form.b("bidir")) "1" else "0") { form["bidir"] = it }
        BoolRow(tr("Invert throttle", "Gas invertieren"), form, "invThr")
        BoolRow(tr("Invert steering", "Lenkung invertieren"), form, "invStr")
        BoolRow(tr("Invert ARM", "ARM invertieren"), form, "invArm")
        NumRow(tr("Deadzone (µs)", "Totzone (µs)"), form, "dead")
        Buttons(Act(tr("SAVE", "SPEICHERN"), true) {
            a.send("SAVE_RC:${form.bit("autoRc")},${form.i("chThr")},${form.i("chSteer")},${form.i("chArm")},${form.i("chProf")},${form.i("chBrake")},${form.i("chRev")},${form.bit("bidir")},${form.bit("invThr")},${form.bit("invStr")},${form.bit("invArm")},${form.i("dead")}")
        })
    }
    Card(tr("Safety & extras", "Sicherheit & Zusatz")) {
        ChRow(tr("Kill switch (emergency stop)", "Kill-Schalter (Notaus)"), form, "chKill", true, learn = learn, onLearn = learnFor("chKill"))
        ChRow(tr("Speed limit (pot)", "Speed-Limit (Poti)"), form, "chLim", true, learn = learn, onLearn = learnFor("chLim"))
        ChRow(tr("Speed limit on/off (switch)", "Tempolimit an/aus (Schalter)"), form, "chVlim", true, m.whySpeedLimit, learn, learnFor("chVlim"))
        ChRow(tr("Aux 1: light", "Aux 1: Licht"), form, "chAux1", true, learn = learn, onLearn = learnFor("chAux1"))
        ChRow(tr("Aux 2: horn", "Aux 2: Hupe"), form, "chAux2", true, learn = learn, onLearn = learnFor("chAux2"))
        BoolRow(tr("Light on automatically while armed", "Licht automatisch an, wenn scharf"), form, "a1Auto")
        BoolRow(tr("Aux 1 inverted (active LOW)", "Aux 1 invertiert (aktiv LOW)"), form, "a1Inv")
        BoolRow(tr("Aux 2 inverted (active LOW)", "Aux 2 invertiert (aktiv LOW)"), form, "a2Inv")
        Buttons(Act(tr("SAVE", "SPEICHERN"), true) {
            a.send("SAVE_EXT:${form.i("chKill")},${form.i("chLim")},${form.i("chAux1")},${form.i("chAux2")},${form.bit("a1Auto")},${form.bit("a1Inv")},${form.bit("a2Inv")},${form.i("chVlim")}")
        })
    }
    Card(tr("Vehicle & battery", "Fahrzeug & Akku")) {
        NumRow(tr("Wheel diameter (mm)", "Raddurchmesser (mm)"), form, "wheel")
        NumRow(tr("Voltage calibration", "Spannungs-Kalibrierung"), form, "vcal")
        NumRow(tr("Reduce steering at full throttle (%)", "Lenkung bei Vollgas reduzieren (%)"), form, "strRed")
        NumRow(tr("Steering trim (µs)", "Lenk-Trimmung (µs)"), form, "trim")
        NumRow(tr("Limp mode below (V)", "Schonmodus unter (V)"), form, "bWarn")
        NumRow(tr("Limp mode power (%)", "Schonmodus-Leistung (%)"), form, "bLimp")
        NumRow(tr("Error E06 below (V)", "Fehler E06 unter (V)"), form, "bCut")
        NumRow(tr("Speed limit minimum on the pot (%)", "Speed-Limit Minimum am Poti (%)"), form, "limMin",
               if (form.i("chLim", 255) == 255) tr("No speed-limit pot assigned (above: Safety & extras).", "Kein Poti fuer das Speed-Limit zugewiesen (oben: Sicherheit & Zusatz).") else null)
        NumRow(tr("Auto-disarm when idle (min, 0 = off)", "Auto-Sperre bei Leerlauf (min, 0 = aus)"), form, "idle")
        Buttons(Act(tr("SAVE", "SPEICHERN"), true) {
            a.send("SAVE_TUN:${form.i("wheel")},${form["vcal"].replace(',', '.')},${form.i("strRed")},${form.i("trim")},${(form.d("bWarn") * 100).roundToInt()},${(form.d("bCut") * 100).roundToInt()},${form.i("bLimp")},${form.i("limMin")},${form.i("idle")}")
        })
    }
    Card(tr("Board UART", "Board-UART")) {
        val kl = form.i("proto") == 2
        val fixed = armed ?: if (kl) tr("Fixed with KartLink v2 (own CRC16, a frame every 20 ms, board watchdog).",
                                         "Bei KartLink v2 fest vorgegeben (eigene CRC16, Paket alle 20 ms, Board-Watchdog).") else null
        PickRow(tr("Protocol", "Protokoll"), listOf("0" to "RoboDurden", "1" to tr("EFeru (original)", "EFeru (original)"), "2" to "KartLink v2"), form["proto"], armed) { form["proto"] = it }
        PickRow("Baud", listOf("9600", "19200", "38400", "57600", "115200", "230400").map { it to it }, form["stmBaud"], armed) { form["stmBaud"] = it }
        NumRow(tr("Checksum mode (0 = auto)", "Checksummen-Modus (0 = auto)"), form, "crcMode", fixed)
        NumRow(tr("Send interval (ms)", "Sendeintervall (ms)"), form, "txMs", fixed)
        BoolRow(tr("Ignore checksums", "Checksummen ignorieren"), form, "ignCrc", fixed)
        BoolRow(tr("Pause sending", "Senden pausieren"), form, "pauseTx", fixed)
        Buttons(Act(tr("SAVE", "SPEICHERN"), armed == null) {
            a.send("SAVE_UART:${form.i("stmBaud")},${form.i("txMs")},${form.bit("ignCrc")},${form.bit("pauseTx")},${form.i("crcMode")},${form.i("proto")}")
            a.send("GET_CFG")
        })
        Why(armed)
    }
    Card(tr("Wi-Fi", "WLAN")) {
        NumRow(tr("Own network: name", "Eigenes Netz: Name"), form, "apSsid", width = 170.dp, text = true)
        NumRow(tr("Own network: password (empty = keep)", "Eigenes Netz: Passwort (leer = gleich)"), form, "apPass", width = 170.dp, password = true)
        NumRow(tr("Router: name (empty = own network only)", "Router: Name (leer = nur eigenes Netz)"), form, "wSsid", width = 170.dp, text = true)
        NumRow(tr("Router: password", "Router: Passwort"), form, "wPass", width = 170.dp, password = true)
        NumRow(tr("Channel (1-13, after restart)", "Kanal (1-13, nach Neustart)"), form, "apCh")
        NumRow(tr("Transmit power dBm (5-20)", "Sendeleistung dBm (5-20)"), form, "txDbm")
        Buttons(
            Act(tr("RADIO", "FUNK"), true) { a.send("SAVE_RADIO:${form.i("apCh")},${form.i("txDbm")}") },
            Act(tr("OWN NETWORK", "EIGENES NETZ"), true) { a.send("SAVE_AP:${form["apSsid"]}|${form["apPass"]}") },
            Act("ROUTER", true) { a.send("SAVE_WIFI:${form["wSsid"]}|${form["wPass"]}") },
            primaryLast = false,
        )
        Hint(tr("Names and passwords apply after the ESP restarts.", "Namen und Passwoerter gelten nach einem Neustart des ESP."))
    }
    Card("Logs") {
        NumRow(tr("Max. size of all logs (KB)", "Max. Groesse aller Logs (KB)"), form, "logKb")
        NumRow(tr("Delete after (days, 0 = never)", "Loeschen nach (Tage, 0 = nie)"), form, "logDays")
        NumRow(tr("Ride data every (s, 0 = off)", "Fahrdaten alle (s, 0 = aus)"), form, "logSec")
        Buttons(Act(tr("SAVE", "SPEICHERN"), true) { a.send("SAVE_LOG:${form.i("logKb")},${form.i("logDays")},${form.i("logSec")}") })
    }
    Card(tr("Backup", "Sicherung")) {
        Buttons(
            Act("EXPORT", true) { a.send("EXPORT") },
            Act("IMPORT", armed == null) { a.pickImport(false) },
            primaryLast = false,
        )
        Why(armed)
        Hint(tr("All settings and profiles as a .json file. Wi-Fi names and passwords are not included. Import replaces everything.",
                "Alle Einstellungen und Profile als .json-Datei. WLAN-Namen und Passwoerter sind nicht enthalten. Import ersetzt alles."))
    }
    Card("System") {
        Buttons(Act(tr("RESTART ESP", "ESP NEU STARTEN"), armed == null) { onReboot() }, primaryLast = false)
        Why(armed)
    }
}

// ============================================================ RIDES
/** One row of the ride list: a ride on the kart (with the phone's GPS route when there is one), or one only in the app. */
class RideItem(val esp: Ride?, val track: Track?, emojis: Map<String, String>) {
    val key: String = if (esp != null) "e${esp.id}" else "t${track?.file}"
    val start: Long = esp?.epoch?.takeIf { it > 0 } ?: track?.start ?: 0
    val name: String = esp?.name?.takeIf { it.isNotEmpty() } ?: track?.name ?: ""
    val distM: Int = esp?.distM ?: track?.distM ?: 0
    val durS: Int = esp?.durS ?: track?.durS ?: 0
    val movS: Int = esp?.movS ?: track?.movS ?: 0
    val top10: Int = esp?.top10 ?: track?.top10 ?: 0
    val avg10: Int = esp?.avg10 ?: track?.avg10 ?: 0
    val hasRoute: Boolean get() = track?.hasRoute == true
    /** Key of the emoji note: the ride start (the kart ride and its route share it), a merged ride its own file. */
    val metaKey: String = when {
        track?.merged == true -> "f${track.file}"
        start > 0 -> "s$start"
        track != null -> "f${track.file}"
        else -> "e${esp?.id}"
    }
    /** Key under which a kart ride is hidden in the app (id + start: ids start again after DELETE ALL). */
    val hideKey: String? = esp?.let { "e${it.id}_${it.epoch}" }
    val emoji: String = emojis[metaKey] ?: track?.emoji ?: ""
    fun title(): String = name.ifEmpty { if (esp != null) "#${esp.id}" else tr("Ride", "Fahrt") }
    fun label(): String = if (emoji.isNotEmpty()) "$emoji ${title()}" else title()
}

/** Kart rides + the app's routes, matched by the ride start (the route uses the kart's own start time). */
private fun mergeRides(rides: List<Ride>, tracks: List<Track>, meta: RideMeta): List<RideItem> {
    val used = HashSet<String>()
    val hidden = meta.hidden.toHashSet()
    val emojis = meta.emoji.toMap()
    val items = rides.filter { "e${it.id}_${it.epoch}" !in hidden }.map { r ->
        val t = if (r.epoch > 0) tracks.firstOrNull { !it.merged && it.file !in used && kotlin.math.abs(it.start - r.epoch) <= 3 } else null
        if (t != null) used.add(t.file)
        RideItem(r, t, emojis)
    }
    return (items + tracks.filter { it.file !in used }.map { RideItem(null, it, emojis) }).sortedByDescending { it.start }
}

/** Routes for the heat map: a merged ride replaces the rides it was made of, so no stretch counts twice. */
private fun heatRoutes(items: List<RideItem>): List<Track> {
    val routes = items.mapNotNull { it.track }.filter { it.hasRoute }
    val files = routes.map { it.file }.toHashSet()
    val mergedUsed = routes.filter { it.merged && it.src.any { f -> f !in files } }
    val covered = mergedUsed.flatMap { it.src }.toHashSet()
    return routes.filter { if (it.merged) it in mergedUsed else it.file !in covered }
}

/** Deleting: the app's routes are deleted, kart rides are hidden in the app (the kart can only delete all at once). */
private fun deleteRides(a: MainActivity, list: List<RideItem>, routesOnly: Boolean) {
    list.forEach { r -> r.track?.let { a.tracks.delete(it) } }
    if (!routesOnly) a.meta.hide(list.mapNotNull { it.hideKey })
}

private fun setRideEmoji(a: MainActivity, list: List<RideItem>, e: String) {
    a.meta.setEmoji(list.map { it.metaKey }, e)
    list.forEach { r -> r.track?.let { a.tracks.save(it.withEmoji(e)) } }
}

/** Joins the routes in the given order into one new ride (only in the app). */
private fun mergeSelected(a: MainActivity, ordered: List<RideItem>, name: String, deleteParts: Boolean) {
    val parts = ordered.mapNotNull { it.track?.takeIf { t -> t.hasRoute } }
    if (parts.size < 2) return
    val emoji = ordered.firstOrNull { it.emoji.isNotEmpty() }?.emoji ?: ""
    val t = Track.merge(parts, a.tracks.newFile(parts.first().start), name, emoji)
    a.tracks.save(t)
    if (emoji.isNotEmpty()) a.meta.setEmoji(listOf("f${t.file}"), emoji)
    if (deleteParts) deleteRides(a, ordered.filter { it.hasRoute }, false)
    a.toast(tr("${parts.size} rides joined into one", "${parts.size} Fahrten zu einer verbunden"))
}

/** One ride as a file object (same format as EXPORT on the web page). */
private fun rideJson(it: RideItem, speed: List<Double>): JSONObject {
    val o = it.track?.toJson() ?: JSONObject().put("track", org.json.JSONArray())
    o.put("name", it.name).put("start", it.start).put("distM", it.distM).put("durS", it.durS).put("movS", it.movS)
        .put("top", it.top10 / 10.0).put("avg", it.avg10 / 10.0)
    if (it.emoji.isNotEmpty()) o.put("emoji", it.emoji) else o.remove("emoji")
    if (speed.isNotEmpty()) o.put("speed", org.json.JSONArray(speed.map { v -> (v * 2).roundToInt() / 2.0 }))
    return o
}

private fun fileStamp(ep: Long): String = if (ep > 0) SimpleDateFormat("yyyy-MM-dd_HHmm", Locale.US).format(Date(ep * 1000)) else "ride"

private fun gpsStatus(a: MainActivity): Pair<String, Color> {
    val r = a.rec
    return when {
        !a.gpsEnabled -> tr("GPS route: off", "GPS-Route: aus") to CMuted
        !a.hasLocPerm() -> tr("GPS route: no location permission (switch it off and on again to ask)", "GPS-Route: keine Standort-Berechtigung (aus- und wieder einschalten, um zu fragen)") to CErr
        a.linkState != BleLink.State.CONNECTED -> tr("GPS route: starts when the kart is connected", "GPS-Route: startet, wenn das Kart verbunden ist") to CMuted
        !r.providerOn -> tr("GPS route: location is switched off on the phone", "GPS-Route: Standort ist am Handy ausgeschaltet") to CErr
        r.recording -> tr("GPS route: recording · ${r.points} points", "GPS-Route: zeichnet auf · ${r.points} Punkte") +
            (r.fix?.let { "  (±${it.accuracy.roundToInt()} m)" } ?: tr("  (waiting for a fix)", "  (warte auf GPS)")) to COk
        r.fix == null -> tr("GPS route: waiting for a GPS fix ...", "GPS-Route: warte auf GPS-Empfang ...") to CAccent
        else -> tr("GPS route: ready (±${r.fix!!.accuracy.roundToInt()} m) - records with the next ride", "GPS-Route: bereit (±${r.fix!!.accuracy.roundToInt()} m) - zeichnet mit der naechsten Fahrt auf") to COk
    }
}

private fun rideEndHint(mode: String): String = when (mode) {
    "1" -> tr("The ride goes on over disarm / arm until you press END RIDE (here or on the web page). Switching the board off ends it too.",
              "Die Fahrt laeuft ueber Entschaerfen / Scharfschalten weiter, bis du FAHRT BEENDEN drueckst (hier oder auf der Webseite). Board ausschalten beendet sie auch.")
    "2" -> tr("Flipping the switch ends the ride (while armed the next one starts right away). Switching the board off ends it too.",
              "Schalter umlegen beendet die Fahrt (im scharfen Zustand beginnt sofort die naechste). Board ausschalten beendet sie auch.")
    "3" -> tr("The ride goes on over disarm / arm and ends when the board is switched off (no board data for 3 s while disarmed). If the ESP goes off with it, the ride is stored at the next start.",
              "Die Fahrt laeuft ueber Entschaerfen / Scharfschalten weiter und endet, wenn das Board ausgeschaltet wird (3 s keine Board-Daten im entschaerften Zustand). Geht der ESP mit aus, wird die Fahrt beim naechsten Start gespeichert.")
    else -> tr("Every DISARM ends the ride, the next ARM starts a new one.", "Jedes Entschaerfen beendet die Fahrt, das naechste Scharfschalten startet eine neue.")
}

@OptIn(ExperimentalFoundationApi::class)
@Composable
fun RidesScreen(a: MainActivity) {
    val m = a.model
    val s = m.slow
    var sel by remember { mutableStateOf("") }
    var askClear by remember { mutableStateOf(false) }
    var askEnd by remember { mutableStateOf(false) }
    var mapView by remember { mutableStateOf<Pair<String, List<Track>>?>(null) }
    var rename by remember { mutableStateOf<RideItem?>(null) }
    var selecting by remember { mutableStateOf(false) }
    val picked = remember { mutableStateListOf<String>() }
    var askCleanup by remember { mutableStateOf(false) }
    var askEmoji by remember { mutableStateOf<List<RideItem>?>(null) }
    var askMerge by remember { mutableStateOf<List<RideItem>?>(null) }
    var askDelete by remember { mutableStateOf<List<RideItem>?>(null) }
    val connected = a.linkState == BleLink.State.CONNECTED

    val mv = mapView
    if (mv != null) { RideMapScreen(mv.first, mv.second) { mapView = null }; return }

    LaunchedEffect(Unit) { if (connected) a.send("RIDES_GET") }
    LaunchedEffect(s.rideCount, s.rideOn) { if (connected && !s.rideOn && s.rideCount != m.rides.size) a.send("RIDES_GET") }
    val items = mergeRides(m.rides, a.tracks.list.toList(), a.meta)
    val chosen = items.filter { it.key in picked }
    fun toggle(k: String) { if (k in picked) picked.remove(k) else picked.add(k) }
    fun endSelect() { selecting = false; picked.clear() }
    BackHandler(enabled = selecting) { endSelect() }
    // open the newest ride right away
    val newest = items.firstOrNull()
    LaunchedEffect(newest?.key) {
        if (sel.isEmpty() && !selecting && newest != null) { sel = newest.key; newest.esp?.let { a.sendQuiet("RIDE_GET:${it.id}") } }
    }
    val inRide = tr("KM/H (MOVING)", "KM/H (IN FAHRT)")
    Column(Modifier.fillMaxSize()) {
        Box(Modifier.weight(1f).fillMaxWidth()) {
            Scroll {
                Card(tr("Current ride", "Aktuelle Fahrt"), right = {
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        if (s.rideOn) TextButton(onClick = { askEnd = true }) { Text(tr("END RIDE", "FAHRT BEENDEN"), fontSize = 11.sp, color = CAccent) }
                        Text(if (s.rideOn) tr("RIDING", "FAEHRT") else tr("STOPPED", "STEHT"), color = if (s.rideOn) COk else CMuted, fontSize = 11.sp, fontFamily = Mono)
                    }
                }) {
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Kpi(tr("DISTANCE", "STRECKE"), f2(s.rideDistM / 1000.0), "KM", Modifier.weight(1f))
                        Kpi(tr("TIME", "ZEIT"), dur(s.rideDurS), "MIN", Modifier.weight(1f))
                    }
                    Spacer(Modifier.height(8.dp))
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Kpi(tr("AVERAGE", "SCHNITT"), f1(s.rideAvg10 / 10.0), inRide, Modifier.weight(1f))
                        Kpi("TOP", f1(s.rideTop10 / 10.0), "KM/H", Modifier.weight(1f))
                    }
                    val (gt, gc) = gpsStatus(a)
                    Text(gt, color = gc, fontSize = 11.sp, modifier = Modifier.padding(top = 8.dp))
                }

                Card(tr("All rides", "Alle Fahrten"), right = { TextButton(onClick = { a.send("RIDES_GET") }) { Text(tr("REFRESH", "AKTUALISIEREN"), fontSize = 11.sp) } }) {
                    val mvS = m.rides.sumOf { it.movS }
                    val mm = m.rides.sumOf { it.distM }
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Kpi(tr("ALL-TIME TOP", "TOP ALLER ZEITEN"), f1(s.allTop10 / 10.0), "KM/H", Modifier.weight(1f))
                        Kpi(tr("AVERAGE", "SCHNITT"), if (mvS > 0) f1(mm.toDouble() / mvS * 3.6) else "0.0", inRide, Modifier.weight(1f))
                    }
                    Spacer(Modifier.height(8.dp))
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Kpi(tr("RIDES", "FAHRTEN"), "${items.size}", tr("SAVED", "GESPEICHERT"), Modifier.weight(1f))
                        Kpi(tr("DISTANCE", "STRECKE"), f1(m.ridesTotalM / 1000.0), tr("KM (KART)", "KM (KART)"), Modifier.weight(1f))
                    }
                    Spacer(Modifier.height(8.dp))
                    val heat = heatRoutes(items)
                    Buttons(
                        Act(tr("IMPORT", "IMPORTIEREN"), true) { a.pickRideImport() },
                        Act(tr("EXPORT ALL", "ALLE EXPORTIEREN"), items.isNotEmpty()) {
                            a.saveFile("letelemetryos_rides_${fileStamp(System.currentTimeMillis() / 1000)}.json",
                                RideFiles.wrap(items.map { rideJson(it, it.track?.speed ?: emptyList()) }))
                        },
                        Act(tr("HEAT MAP", "HEATMAP"), heat.isNotEmpty()) { mapView = tr("All routes", "Alle Routen") to heat },
                    )
                    Buttons(
                        Act(tr("SELECT", "AUSWAEHLEN"), items.isNotEmpty() && !selecting) { selecting = true; picked.clear(); sel = "" },
                        Act(tr("CLEAN UP", "AUFRAEUMEN"), items.isNotEmpty()) { askCleanup = true },
                        primaryLast = false,
                    )
                    Spacer(Modifier.height(6.dp))
                    if (items.isEmpty()) Hint(tr("No rides yet - a ride is stored when it ends (min. 5 m).", "Noch keine Fahrten - eine Fahrt wird gespeichert, wenn sie endet (min. 5 m)."))
                    else if (selecting) Hint(tr("Tap rides to select them. Back or DONE ends the selection.", "Tippe Fahrten an, um sie auszuwaehlen. Zurueck oder FERTIG beendet die Auswahl."))
                    else Hint(tr("Tap a ride for its graph, map, name and export, hold it to select several. 🗺 = with GPS route.",
                                 "Tippe auf eine Fahrt fuer Verlauf, Karte, Name und Export, halte sie gedrueckt fuer Mehrfachauswahl. 🗺 = mit GPS-Route."))
                    items.forEach { r ->
                        val open = r.key == sel && !selecting
                        val on = r.key in picked
                        Row(
                            Modifier.fillMaxWidth()
                                .background(if (on || open) CSel else Color.Transparent)
                                .combinedClickable(
                                    onClick = {
                                        if (selecting) toggle(r.key)
                                        else if (open) sel = ""
                                        else { sel = r.key; r.esp?.let { a.sendQuiet("RIDE_GET:${it.id}") } }
                                    },
                                    onLongClick = { if (!selecting) { selecting = true; picked.clear(); sel = "" }; toggle(r.key) },
                                )
                                .padding(vertical = 10.dp, horizontal = 4.dp),
                            verticalAlignment = Alignment.CenterVertically,
                        ) {
                            if (selecting) { TickBox(on); Spacer(Modifier.width(8.dp)) }
                            val st = TextStyle(fontSize = 11.sp, fontFamily = Mono, color = CText)
                            Column(Modifier.weight(1.8f)) {
                                Text((if (r.hasRoute) "🗺 " else "") + r.label(), style = st.copy(color = if (open || on) CAccent else if (r.name.isNotEmpty()) CText else CMuted), maxLines = 1)
                                Text(date(r.start) + (if (r.track?.merged == true) tr("  · joined", "  · verbunden") else ""), style = st.copy(color = CMuted, fontSize = 10.sp))
                            }
                            Text("${f2(r.distM / 1000.0)} km", style = st, modifier = Modifier.weight(1.1f))
                            Text(dur(r.durS), style = st, modifier = Modifier.weight(0.9f))
                            Text("▲${f1(r.top10 / 10.0)}", style = st, modifier = Modifier.weight(0.9f))
                            if (!selecting) Text(if (open) "▾" else "›", color = CAccent, fontSize = 16.sp)
                        }
                        if (open) RideDetail(a, r, onMap = { mapView = r.label() + " · " + date(r.start) to listOf(r.track!!) },
                                             onRename = { rename = r }, onEmoji = { askEmoji = listOf(r) }, onDelete = { askDelete = listOf(r) })
                        Rule()
                    }
                }

                RideEndCard(a)

                Card(tr("GPS route (phone)", "GPS-Route (Handy)")) {
                    Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
                        Label(tr("Record the GPS route of each ride", "GPS-Route jeder Fahrt aufzeichnen"), Modifier.weight(1f))
                        Switch(checked = a.gpsEnabled, onCheckedChange = { a.setGps(it) })
                    }
                    val (gt, gc) = gpsStatus(a)
                    Text(gt, color = gc, fontSize = 11.sp, modifier = Modifier.padding(vertical = 4.dp))
                    Hint(tr("While the app is connected over Bluetooth, the phone records where the kart drives (only while armed), with the kart's own speed. Routes are stored in the app - the ESP has no room for them. The web page cannot do this: browsers give the location only to HTTPS pages.",
                            "Solange die App per Bluetooth verbunden ist, zeichnet das Handy auf, wo das Kart faehrt (nur im scharfen Zustand), mit der Geschwindigkeit vom Kart. Die Routen liegen in der App - auf dem ESP ist dafuer kein Platz. Die Webseite kann das nicht: Browser geben den Standort nur an HTTPS-Seiten."))
                }

                Card(tr("Storage", "Speicher")) {
                    Buttons(Act(tr("DELETE ALL ON THE KART", "ALLE AUF DEM KART LOESCHEN"), m.whyArmed == null && connected) { askClear = true }, primaryLast = false)
                    Why(m.whyArmed)
                    if (a.meta.hidden.isNotEmpty()) {
                        Buttons(Act(tr("SHOW HIDDEN KART RIDES (${a.meta.hidden.size})", "AUSGEBLENDETE KART-FAHRTEN ZEIGEN (${a.meta.hidden.size})"), true) { a.meta.showAll() }, primaryLast = false)
                    }
                    Hint(tr("The kart keeps the latest 100 rides (summary and name), the latest 20 also their speed graph (up to 1 h). The GPS routes in the app stay until you delete them. Deleting a kart ride in the app only hides it here - the kart can only delete all rides at once.",
                            "Das Kart behaelt die neuesten 100 Fahrten (Zusammenfassung und Name), die neuesten 20 auch den Verlauf (bis 1 h). Die GPS-Routen in der App bleiben, bis du sie loeschst. Eine Kart-Fahrt in der App loeschen blendet sie nur hier aus - das Kart kann nur alle Fahrten auf einmal loeschen."))
                }
            }
        }
        if (selecting) SelectBar(
            n = chosen.size, total = items.size,
            canMerge = chosen.count { it.hasRoute } >= 2,
            onAll = { picked.clear(); picked.addAll(items.map { it.key }) },
            onNone = { picked.clear() },
            onEmoji = { askEmoji = chosen },
            onMerge = { askMerge = chosen },
            onDelete = { askDelete = chosen },
            onDone = { endSelect() },
        )
    }
    if (askClear) Confirm(tr("Delete ALL rides stored on the kart? (The GPS routes in the app stay.)", "ALLE auf dem Kart gespeicherten Fahrten loeschen? (Die GPS-Routen in der App bleiben.)"),
        { a.send("RIDES_CLEAR"); sel = "" }, { askClear = false })
    if (askEnd) Confirm(tr("End the current ride now?", "Aktuelle Fahrt jetzt beenden?"), { a.send("RIDE_END") }, { askEnd = false })
    if (askCleanup) CleanupDialog(items,
        onPick = { list -> selecting = true; sel = ""; picked.clear(); picked.addAll(list.map { it.key }) },
        onDelete = { list -> askDelete = list },
        onDismiss = { askCleanup = false })
    askDelete?.let { list ->
        DeleteDialog(list, onDelete = { routesOnly -> deleteRides(a, list, routesOnly); picked.removeAll(list.map { it.key }.toSet()); if (list.any { it.key == sel }) sel = "" },
                     onDismiss = { askDelete = null })
    }
    askEmoji?.let { list -> EmojiDialog(list, onPick = { e -> setRideEmoji(a, list, e) }, onDismiss = { askEmoji = null }) }
    askMerge?.let { list ->
        MergeDialog(list, onMerge = { ordered, name, del -> mergeSelected(a, ordered, name, del); endSelect() }, onDismiss = { askMerge = null })
    }
    rename?.let { r -> RenameDialog(a, r) { rename = null } }
}

@Composable
private fun RenameDialog(a: MainActivity, r: RideItem, onDone: () -> Unit) {
    var text by remember { mutableStateOf(r.name) }
    val why = if (r.esp != null) a.model.whyArmed ?: if (a.linkState != BleLink.State.CONNECTED)
        tr("Connect to the kart to rename this ride.", "Mit dem Kart verbinden, um diese Fahrt umzubenennen.") else null else null
    AlertDialog(
        onDismissRequest = onDone,
        confirmButton = {
            TextButton(enabled = why == null, onClick = {
                val n = text.replace('\n', ' ').trim().take(27)
                r.esp?.let { a.send("RIDE_NAME:${it.id},$n") }
                r.track?.let { a.tracks.save(it.withName(n)) }
                onDone()
            }) { Text(tr("SAVE", "SPEICHERN"), color = if (why == null) CAccent else CMuted) }
        },
        dismissButton = { TextButton(onClick = onDone) { Text(tr("CANCEL", "ABBRECHEN")) } },
        title = { Text(tr("Name of the ride", "Name der Fahrt"), fontSize = 16.sp) },
        text = {
            Column {
                OutlinedTextField(value = text, onValueChange = { if (it.length <= 27) text = it }, singleLine = true,
                    placeholder = { Text(r.title()) }, textStyle = TextStyle(fontSize = 15.sp, color = CText))
                Hint(tr("Empty = only the number. Stored on the kart (web page and app) and with the route. The emoji is set with EMOJI.",
                        "Leer = nur die Nummer. Wird auf dem Kart (Webseite und App) und bei der Route gespeichert. Das Emoji setzt du mit EMOJI."))
                Why(why)
            }
        },
    )
}

/** How a ride ends: DISARM, END RIDE button, a switch on the remote (with LEARN) or the board switching off. */
@Composable
private fun RideEndCard(a: MainActivity) {
    val m = a.model
    val form = remember { Form() }
    val learn = remember { Learn() }
    LaunchedEffect(m.cfgVersion) { form.load(m.cfg, listOf("rideEnd", "chRide")) }
    val mode = form["rideEnd"].ifEmpty { "0" }
    val why = if (m.cfg == null) tr("Connect to the kart first.", "Erst mit dem Kart verbinden.") else null
    // the remote's channels stream only while the switch can be learned here
    DisposableEffect(a.linkState, mode) {
        val on = a.linkState == BleLink.State.CONNECTED && mode == "2"
        if (on) a.sendQuiet("CH_WATCH:1")
        onDispose { if (on) a.sendQuiet("CH_WATCH:0") }
    }
    LaunchedEffect(m.channels) { learn.check(m.channels, m.fast.armed, form) }
    Card(tr("Ride start / end", "Fahrt Start / Ende")) {
        Hint(tr("A ride always starts with ARM.", "Eine Fahrt startet immer mit dem Scharfschalten (ARM)."))
        PickRow(tr("A ride ends with", "Eine Fahrt endet mit"), listOf(
            "0" to "DISARM", "1" to tr("END RIDE button", "Knopf FAHRT BEENDEN"),
            "2" to tr("Switch on the remote", "Schalter an der Fernbed."), "3" to tr("Board switched off", "Board ausgeschaltet"),
        ), mode, why) { form["rideEnd"] = it }
        if (mode == "2") {
            if (form["chRide"].isEmpty()) form["chRide"] = "255"
            ChRow(tr("Switch (flip it = end)", "Schalter (umlegen = Ende)"), form, "chRide", true, why, learn) {
                learn.start("chRide", m.channels, m.channelsRc, m.fast.armed)
            }
            learn.msg?.let { Text(it, color = learn.msgColor, fontSize = 11.sp) }
        }
        Hint(rideEndHint(mode))
        val chOk = mode != "2" || (form["chRide"].isNotEmpty() && form["chRide"] != "255")
        Buttons(Act(tr("SAVE", "SPEICHERN"), why == null && chOk) { a.send("RIDE_CFG:$mode,${form["chRide"].ifEmpty { "255" }}") })
        if (!chOk && why == null) Why(tr("Pick the switch first (or LEARN it).", "Erst den Schalter waehlen (oder LERNEN)."))
    }
}

/** All 16 remote channels as bars (988-2012 µs), with the function each one is assigned to in the form. */
@Composable
private fun ChannelGrid(ch: List<Int>, rcOk: Boolean, form: Form) {
    if (ch.size < 16) { Hint(tr("Waiting for channel data ...", "Warte auf Kanaldaten ...")); return }
    if (!rcOk) Text(tr("No signal from the remote - values are the failsafe defaults.", "Kein Signal von der Fernbedienung - Werte sind die Failsafe-Vorgaben."), color = CErr, fontSize = 11.sp)
    val names = listOf(
        "chThr" to tr("THROTTLE", "GAS"), "chSteer" to tr("STEER", "LENKUNG"), "chArm" to "ARM", "chProf" to tr("PROFILE", "PROFIL"),
        "chBrake" to tr("BRAKE", "BREMSE"), "chRev" to tr("REVERSE", "RUECKW."), "chKill" to "KILL", "chLim" to "LIMIT",
        "chVlim" to "KM/H", "chAux1" to tr("LIGHT", "LICHT"), "chAux2" to tr("HORN", "HUPE"),
    )
    for (row in 0 until 8) {
        Row(Modifier.fillMaxWidth().padding(vertical = 2.dp), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            for (col in 0..1) {
                val i = row * 2 + col
                val v = ch[i]
                val fn = names.filter { form.i(it.first, 255) == i }.joinToString(" ") { it.second }
                Column(Modifier.weight(1f)) {
                    Row {
                        Text("CH${i + 1}", color = CMuted, fontSize = 10.sp, fontFamily = Mono)
                        Text(" $fn", color = CAccent, fontSize = 10.sp, fontFamily = Mono, maxLines = 1, modifier = Modifier.weight(1f))
                        Text("$v", color = CText, fontSize = 10.sp, fontFamily = Mono)
                    }
                    val frac = ((v - 988) / 1024f).coerceIn(0f, 1f)
                    Box(Modifier.fillMaxWidth().height(6.dp).clip(RoundedCornerShape(3.dp)).background(CSurface2)) {
                        Box(Modifier.fillMaxWidth(frac).height(6.dp).background(if (fn.isNotEmpty()) CAccent else CInfo))
                    }
                }
            }
        }
    }
}

@Composable
private fun RideDetail(a: MainActivity, r: RideItem, onMap: () -> Unit, onRename: () -> Unit, onEmoji: () -> Unit, onDelete: () -> Unit) {
    val m = a.model
    Column(Modifier.fillMaxWidth().padding(start = 4.dp, end = 4.dp, bottom = 10.dp)) {
        Text(
            "${date(r.start)}  ·  ${f2(r.distM / 1000.0)} km  ·  ${dur(r.durS)}  ·  Ø${f1(r.avg10 / 10.0)} km/h",
            color = CMuted, fontSize = 11.sp, fontFamily = Mono, modifier = Modifier.padding(vertical = 4.dp)
        )
        // speed trace: from the kart (newest 20 rides), else the one the app recorded with the route
        val t = m.trace
        val kart = if (r.esp != null && t != null && t.first == r.esp.id) t.second else null
        val speed = if (!kart.isNullOrEmpty()) kart else r.track?.speed ?: emptyList()
        if (speed.isNotEmpty()) {
            SpeedChart(speed, r.avg10 / 10.0, r.top10 / 10.0, 170.dp)
            Text(tr("— speed   - - average ", "— Geschwindigkeit   - - Schnitt ") + f1(r.avg10 / 10.0) + "   - - Top ${f1(r.top10 / 10.0)} km/h   ·   " +
                 "${speed.size} s", color = CMuted, fontSize = 10.sp)
        } else if (r.esp != null && kart == null) {
            Hint(tr("Loading graph ...", "Lade Verlauf ..."))
        } else {
            Hint(tr("No speed graph stored for this ride any more (the kart keeps the latest 20).", "Fuer diese Fahrt ist kein Verlauf mehr gespeichert (das Kart behaelt die neuesten 20)."))
        }
        if (r.track?.merged == true) Hint(tr("Joined from ${r.track.src.size} rides (only in the app).", "Aus ${r.track.src.size} Fahrten verbunden (nur in der App)."))
        if (!r.hasRoute) Hint(tr("No GPS route for this ride (the app was not connected, or GPS was off).", "Keine GPS-Route fuer diese Fahrt (App war nicht verbunden oder GPS aus)."))
        val title = r.label()
        Buttons(
            Act(tr("RENAME", "UMBENENNEN"), true, onRename),
            Act("EMOJI", true, onEmoji),
            Act(tr("MAP", "KARTE"), r.hasRoute, onMap),
        )
        Buttons(
            Act(tr("DELETE", "LOESCHEN"), true, onDelete),
            Act(tr("EXPORT", "EXPORT"), true) {
                a.saveFile("ride_${fileStamp(r.start)}.json", RideFiles.wrap(listOf(rideJson(r, speed))))
            },
            Act("GPX", r.hasRoute) { r.track?.let { tk -> a.saveGpxFile("ride_${fileStamp(r.start)}.gpx", RideFiles.gpx(tk, title)) } },
            primaryLast = false,
        )
    }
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
                placeholder = { Text(tr("help = commands", "help = Befehle")) }, textStyle = TextStyle(fontFamily = Mono, fontSize = 13.sp, color = CText),
            )
            Spacer(Modifier.padding(4.dp))
            Button(onClick = {
                val c = cmd.trim()
                if (c.isNotEmpty()) { m.addLog("> $c"); a.send("CMD:$c"); cmd = "" }
            }, colors = ButtonDefaults.buttonColors(containerColor = CAccent, contentColor = COnAccent)) { Text(tr("SEND", "SENDEN")) }
        }
    }
}

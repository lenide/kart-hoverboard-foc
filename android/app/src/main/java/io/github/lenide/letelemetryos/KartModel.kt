package io.github.lenide.letelemetryos

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import org.json.JSONArray
import org.json.JSONObject

/** Fast telemetry ("f", ~5/s over Bluetooth). */
data class Fast(
    val err: Int = 0, val src: Int = 0, val armed: Boolean = false, val kill: Boolean = false,
    val rcOk: Boolean = false, val boardOk: Boolean = false, val speed: Double = 0.0, val volt: Double = 0.0,
    val x: Double = 0.0, val watt: Double = 0.0, val out: Int = 0, val steer: Int = 0, val lq: Int = 0,
    val aux1: Boolean = false, val aux2: Boolean = false, val pre: Int = 0, val slot: Int = 1,
    val boardState: Int = 0, val boardCause: Int = 0, val boardAnom: Int = 0,
)

/** Slow telemetry ("s", ~4/s). */
data class Slow(
    val proto: Int = -1, val peak: Double = 0.0, val pct: Int = 0, val minV: Double = 99.0, val peakA: Double = 0.0,
    val rssi: Int = 0, val rpmL: Int = 0, val rpmR: Int = 0, val trip: Double = 0.0, val odo: Double = 0.0,
    val lim: Int = 100, val limp: Boolean = false, val vlimGlobal: Boolean = true, val vlimKmh: Int = 0,
    val rideOn: Boolean = false, val rideDistM: Int = 0, val rideDurS: Int = 0, val rideTop10: Int = 0,
    val rideAvg10: Int = 0, val allTop10: Int = 0, val rideCount: Int = 0, val rideStart: Long = 0,
)

/** One library profile: v = spd, str, spd0, str0, expo, sexpo, ramp, rampd, rev, vlim */
data class Profile(val name: String, val v: List<Int>) {
    fun toJson(): JSONObject = JSONObject().apply {
        put("name", name); put("spd", v[0]); put("str", v[1]); put("spd0", v[2]); put("str0", v[3])
        put("expo", v[4]); put("sexpo", v[5]); put("ramp", v[6]); put("rampd", v[7]); put("rev", v[8]); put("vlim", v[9])
    }
}

/** Ride summary: id, start (epoch s, 0 = unknown), metres, armed seconds, moving seconds, top/avg km/h * 10, name ("" = none) */
data class Ride(val id: Long, val epoch: Long, val distM: Int, val durS: Int, val movS: Int, val top10: Int, val avg10: Int, val samples: Int, val name: String = "")

fun errText(i: Int): String = when (i) {
    0 -> tr("All OK", "Alles OK")
    1 -> tr("E01: Board not responding", "E01: Board antwortet nicht")
    2 -> tr("E02: Board checksum errors", "E02: Board-Checksummenfehler")
    3 -> tr("E03: Phone link lost", "E03: Handy-Verbindung verloren")
    4 -> tr("E04: Radio link lost (failsafe)", "E04: Funkverbindung verloren (Failsafe)")
    5 -> tr("E05: ARM lock (ARM off / throttle not zero / kill)", "E05: ARM-Sperre (ARM aus / Gas nicht null / Kill)")
    6 -> tr("E06: Battery voltage too low", "E06: Akkuspannung zu niedrig")
    7 -> tr("E07: Board too hot (>65 °C)", "E07: Board zu heiss (>65 °C)")
    8 -> tr("E08: Pin loopback test failed", "E08: Pin-Loopback-Test fehlgeschlagen")
    9 -> tr("E09: Board emergency stop (full brake) - ARM off -> on to release", "E09: Board-Notaus (Vollbremsung) - ARM aus -> an zum Loesen")
    else -> "E0$i"
}

fun klCause(i: Int): String = when (i) {
    0 -> "-"
    1 -> tr("Link gap", "Verbindungsluecke")
    2 -> tr("Broken frame", "Kaputtes Paket")
    3 -> tr("Sequence error", "Sequenzfehler")
    4 -> tr("Kill switch", "Kill-Schalter")
    else -> "?"
}

fun preNames(): List<String> = listOf(
    tr("Radio", "Funk"), "Board", tr("Battery", "Akku"), tr("ARM off", "ARM aus"), tr("Throttle zero", "Gas null"), tr("Kill clear", "Kill frei"),
)
/** Everything the app knows about the kart. Compose reads the state objects directly. */
class KartModel {
    var fast by mutableStateOf(Fast())
    var slow by mutableStateOf(Slow())
    var cfg by mutableStateOf<JSONObject?>(null)
    var cfgVersion by mutableIntStateOf(0)            // +1 on every config message (forms reload)
    var profiles by mutableStateOf<List<Profile>>(emptyList())
    var slots by mutableStateOf(listOf(0, 1, 2))
    var profMax by mutableIntStateOf(12)
    var profVersion by mutableIntStateOf(0)
    var rides by mutableStateOf<List<Ride>>(emptyList())
    var ridesTotalM by mutableStateOf(0L)
    var trace by mutableStateOf<Pair<Long, List<Double>>?>(null)   // ride id -> speeds (1/s)
    val log = mutableStateListOf<String>()
    val liveSpeed = mutableStateListOf<Double>()       // last 120 s for the live charts (one value per second)
    val livePower = mutableStateListOf<Double>()
    val liveVolt = mutableStateListOf<Double>()
    val liveX = mutableStateListOf<Double>()           // current (A) or board temperature (°C), see slow.proto
    var channels by mutableStateOf<List<Int>>(emptyList())   // all 16 remote channels (µs), only while the app asks (CH_WATCH)
    var channelsRc by mutableStateOf(false)
    var lastFastMs by mutableStateOf(0L)
    var exportJson: JSONObject? = null                 // set by an "export" reply, consumed by the UI
    var exportVersion by mutableIntStateOf(0)
    var onFast: ((Fast) -> Unit)? = null              // hooks for the GPS recorder
    var onSlow: ((Slow) -> Unit)? = null

    private var ridesAcc = ArrayList<Ride>()
    private var traceAcc = ArrayList<Double>()

    fun reset() {
        fast = Fast(); slow = Slow(); cfg = null; lastFastMs = 0
        liveSpeed.clear(); livePower.clear(); liveVolt.clear(); liveX.clear()
    }

    fun addLog(t: String) {
        log.add(t)
        if (log.size > 400) log.removeRange(0, log.size - 400)
    }

    fun handle(line: String) {
        val d = try { JSONObject(line) } catch (_: Exception) { return }
        when (d.optString("type")) {
            "f" -> {
                fast = Fast(
                    err = d.optInt("e"), src = d.optInt("s"), armed = d.optInt("a") == 1, kill = d.optInt("k") == 1,
                    rcOk = d.optInt("r") == 1, boardOk = d.optInt("b") == 1, speed = d.optDouble("sp", 0.0),
                    volt = d.optDouble("v", 0.0), x = d.optDouble("x", 0.0), watt = d.optDouble("w", 0.0),
                    out = d.optInt("o"), steer = d.optInt("t"), lq = d.optInt("lq"), aux1 = d.optInt("a1") == 1,
                    aux2 = d.optInt("a2") == 1, pre = d.optInt("pre"), slot = d.optInt("p", 1),
                    boardState = d.optInt("bs"), boardCause = d.optInt("bc"), boardAnom = d.optInt("ba"),
                )
                lastFastMs = System.currentTimeMillis()
                onFast?.invoke(fast)
            }
            "s" -> {
                slow = Slow(
                    proto = d.optInt("proto", -1), peak = d.optDouble("peak", 0.0), pct = d.optInt("pct"),
                    minV = d.optDouble("minV", 99.0), peakA = d.optDouble("pA", 0.0), rssi = d.optInt("rssi"),
                    rpmL = d.optInt("rpmL"), rpmR = d.optInt("rpmR"), trip = d.optDouble("trip", 0.0),
                    odo = d.optDouble("odo", 0.0), lim = d.optInt("lim", 100), limp = d.optInt("limp") == 1,
                    vlimGlobal = d.optInt("vg", 1) == 1, vlimKmh = d.optInt("vl"),
                    rideOn = d.optInt("ro") == 1, rideDistM = d.optInt("rd"), rideDurS = d.optInt("rs"),
                    rideTop10 = d.optInt("rt"), rideAvg10 = d.optInt("ra"), allTop10 = d.optInt("at"),
                    rideCount = d.optInt("rn"), rideStart = d.optLong("rst"),
                )
                onSlow?.invoke(slow)
            }
            "cfg" -> { cfg = d; cfgVersion++ }
            "prof" -> {
                val p = d.optJSONArray("p") ?: JSONArray()
                profiles = (0 until p.length()).map { i ->
                    val a = p.getJSONArray(i)
                    Profile(a.optString(0), (1..10).map { k -> a.optInt(k) })
                }
                val sl = d.optJSONArray("sl")
                slots = if (sl != null && sl.length() == 3) listOf(sl.getInt(0), sl.getInt(1), sl.getInt(2)) else listOf(0, 1, 2)
                profMax = d.optInt("max", 12)
                profVersion++
            }
            "rides" -> {
                if (d.optInt("o") == 0) ridesAcc = ArrayList()
                val r = d.optJSONArray("r") ?: JSONArray()
                for (i in 0 until r.length()) {
                    val a = r.getJSONArray(i)
                    ridesAcc.add(Ride(a.optLong(0), a.optLong(1), a.optInt(2), a.optInt(3), a.optInt(4), a.optInt(5), a.optInt(6), a.optInt(7), a.optString(10, "")))
                }
                rides = ArrayList(ridesAcc)
                ridesTotalM = d.optLong("tm")
            }
            "ride" -> {
                val id = d.optLong("id")
                if (d.optInt("o") == 0) traceAcc = ArrayList()
                val v = d.optJSONArray("v") ?: JSONArray()
                for (i in 0 until v.length()) traceAcc.add(v.optInt(i) / 2.0)
                trace = id to ArrayList(traceAcc)
            }
            "ch" -> {
                val c = d.optJSONArray("c") ?: JSONArray()
                channels = (0 until c.length()).map { c.optInt(it) }
                channelsRc = d.optInt("r") == 1
            }
            "export" -> { exportJson = d.optJSONObject("d"); exportVersion++ }
            "log" -> addLog(d.optString("t"))
            "term" -> addLog("  " + d.optString("t"))
        }
    }

    fun sampleLive() {
        if (lastFastMs == 0L) return
        fun push(l: MutableList<Double>, v: Double) { l.add(v); if (l.size > 120) l.removeAt(0) }
        push(liveSpeed, fast.speed)
        push(livePower, fast.watt)
        if (fast.volt > 1.0) push(liveVolt, fast.volt)      // 0 V = no board data yet, would squash the scale
        push(liveX, fast.x)
    }

    // ---------------- config helpers ----------------
    fun ci(key: String, def: Int = 0): Int = cfg?.optInt(key, def) ?: def
    fun cb(key: String): Boolean = cfg?.optBoolean(key, false) ?: false
    fun cs(key: String): String = cfg?.optString(key, "") ?: ""

    val proto: Int get() = if (slow.proto >= 0) slow.proto else ci("proto", 2)
    val kartLink: Boolean get() = proto == 2
    /** developer option on the ESP: driving from the phone allowed */
    val devDrive: Boolean get() = ci("dev", 0) == 1

    // ---------------- availability: null = available, otherwise the reason ----------------
    val whyArmed: String? get() = if (fast.armed) tr("Not while the motors are armed - disarm first.", "Nicht waehrend die Motoren scharf sind - erst entschaerfen.") else null
    val whySpeedLimit: String? get() = if (!kartLink)
        tr("Only with protocol KartLink v2 (Setup -> Board UART). The original EFeru / RoboDurden firmware cannot limit the speed.", "Nur mit Protokoll KartLink v2 (Setup -> Board-UART). Die originale EFeru-/RoboDurden-Firmware kann die Geschwindigkeit nicht begrenzen.") else null
    val whyKartLinkFixed: String? get() = whyArmed ?: if (kartLink) tr("Fixed with KartLink v2 (own CRC16, a frame every 20 ms).", "Bei KartLink v2 fest vorgegeben (eigene CRC16, Paket alle 20 ms).") else null
    val whyLimMin: String? get() = if (ci("chLim", 255) == 255) tr("No speed-limit pot assigned (Setup -> Safety).", "Kein Poti fuer das Speed-Limit zugewiesen (Setup -> Sicherheit).") else null
    val whyReverse: String? get() = if (cb("bidir")) tr("Throttle mode forward + reverse: the stick reverses directly, no switch needed.", "Gasmodus vor- und rueckwaerts: der Stick faehrt direkt rueckwaerts, kein Schalter noetig.") else null
    val whySlotButtons: String? get() {
        val ch = ci("chProf", 255)
        return if (ch != 255 && fast.src == 0 && fast.rcOk) tr("The profile switch on the remote (CH${ch + 1}) selects the profile.", "Der Profilschalter an der Fernsteuerung (CH${ch + 1}) waehlt das Profil.") else null
    }
}

package io.github.lenide.letelemetryos

import android.annotation.SuppressLint
import android.content.Context
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.util.Xml
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateMapOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import org.json.JSONArray
import org.json.JSONObject
import org.xmlpull.v1.XmlPullParser
import java.io.File
import java.io.StringReader
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.TimeZone
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin
import kotlin.math.sqrt

/** One GPS fix: seconds since the ride start, position, speed (km/h: kart wheel speed when connected, else GPS), accuracy (m). */
class TrackPoint(val t: Double, val lat: Double, val lon: Double, val kmh: Double, val acc: Double)

fun geoDist(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
    val r = 6371000.0
    val dLat = Math.toRadians(lat2 - lat1)
    val dLon = Math.toRadians(lon2 - lon1)
    val a = sin(dLat / 2) * sin(dLat / 2) + cos(Math.toRadians(lat1)) * cos(Math.toRadians(lat2)) * sin(dLon / 2) * sin(dLon / 2)
    return 2 * r * asin(sqrt(min(1.0, a)))
}

/** A ride stored in the app: GPS route + speed trace (one value per armed second), with its summary. */
class Track(
    val file: String,
    val start: Long,                 // epoch s (same as the kart's ride start), 0 = unknown
    val name: String,
    val points: List<TrackPoint>,
    val speed: List<Double>,
    val distM: Int, val durS: Int, val movS: Int, val top10: Int, val avg10: Int,
    val emoji: String = "",          // prefix chosen in the app ("" = none), only in the app
    val src: List<String> = emptyList(),   // merged ride: files of the rides it was made of (empty = a normal ride)
) {
    val hasRoute: Boolean get() = points.size >= 2
    val merged: Boolean get() = src.isNotEmpty()

    fun withName(n: String) = Track(file, start, n, points, speed, distM, durS, movS, top10, avg10, emoji, src)
    fun withEmoji(e: String) = Track(file, start, name, points, speed, distM, durS, movS, top10, avg10, e, src)

    fun toJson(): JSONObject {
        val sp = JSONArray()
        speed.forEach { sp.put((it * 2).roundToInt() / 2.0) }
        val tr = JSONArray()
        points.forEach { p ->
            tr.put(JSONArray().put((p.t * 10).roundToInt() / 10.0).put(r6(p.lat)).put(r6(p.lon))
                .put((p.kmh * 10).roundToInt() / 10.0).put(p.acc.roundToInt()))
        }
        val o = JSONObject().put("name", name).put("start", start).put("distM", distM).put("durS", durS).put("movS", movS)
            .put("top", top10 / 10.0).put("avg", avg10 / 10.0).put("speed", sp).put("track", tr)
        if (emoji.isNotEmpty()) o.put("emoji", emoji)
        if (src.isNotEmpty()) o.put("src", JSONArray(src))
        return o
    }

    companion object {
        private fun r6(v: Double) = (v * 1e6).roundToInt() / 1e6

        /** Summary from the data; values given in a file (from the kart) win when present. */
        fun build(file: String, start: Long, name: String, points: List<TrackPoint>, speed: List<Double>, given: JSONObject? = null): Track {
            var dist = 0.0
            var mov = 0
            var top = 0.0
            if (speed.isNotEmpty()) {
                speed.forEach { v -> dist += v / 3.6; if (v > 1.0) mov++; if (v > top) top = v }
            } else {
                for (i in 1 until points.size) {
                    val d = geoDist(points[i - 1].lat, points[i - 1].lon, points[i].lat, points[i].lon)
                    val dt = points[i].t - points[i - 1].t
                    dist += d
                    if (dt in 0.1..10.0 && d / dt > 0.3) mov += dt.roundToInt()
                }
            }
            points.forEach { if (it.kmh > top) top = it.kmh }
            val dur = if (speed.isNotEmpty()) speed.size else points.lastOrNull()?.t?.roundToInt() ?: 0
            var distM = dist.roundToInt()
            var durS = dur
            var movS = mov
            var top10 = (top * 10).roundToInt()
            var avg10 = if (mov > 0) (dist / mov * 36).roundToInt() else 0
            if (given != null) {
                if (given.optInt("distM") > 0) distM = given.optInt("distM")
                if (given.optInt("durS") > 0) durS = given.optInt("durS")
                if (given.optInt("movS") > 0) movS = given.optInt("movS")
                if (given.optDouble("top", 0.0) > 0) top10 = (given.optDouble("top") * 10).roundToInt()
                if (given.optDouble("avg", 0.0) > 0) avg10 = (given.optDouble("avg") * 10).roundToInt()
            }
            return Track(file, start, name, points, speed, distM, durS, movS, top10, avg10)
        }

        fun fromJson(o: JSONObject, file: String): Track {
            val sp = o.optJSONArray("speed") ?: JSONArray()
            val speed = (0 until sp.length()).map { sp.optDouble(it, 0.0) }
            val tr = o.optJSONArray("track") ?: JSONArray()
            val pts = ArrayList<TrackPoint>(tr.length())
            for (i in 0 until tr.length()) {
                val a = tr.optJSONArray(i) ?: continue
                pts.add(TrackPoint(a.optDouble(0), a.optDouble(1), a.optDouble(2), a.optDouble(3, 0.0), a.optDouble(4, 0.0)))
            }
            val b = build(file, o.optLong("start"), o.optString("name"), pts, speed, o)
            val sa = o.optJSONArray("src")
            val src = if (sa == null) emptyList() else (0 until sa.length()).map { sa.optString(it) }.filter { it.isNotEmpty() }
            return Track(b.file, b.start, b.name, b.points, b.speed, b.distM, b.durS, b.movS, b.top10, b.avg10, o.optString("emoji"), src)
        }

        /** Pause put between two merged parts: longer than the 20 s the map treats as a pause, so no line joins them. */
        private const val MERGE_GAP_S = 25.0

        /**
         * One ride made of several, in the given order: the routes one after the other (each part shifted in time to
         * start after the one before), speed traces joined, totals added up. The start is the first part's start.
         */
        fun merge(parts: List<Track>, file: String, name: String, emoji: String): Track {
            val pts = ArrayList<TrackPoint>()
            val spd = ArrayList<Double>()
            var end = 0.0
            parts.forEachIndexed { k, t ->
                if (t.points.isEmpty()) return@forEachIndexed
                val off = (if (k == 0 || pts.isEmpty()) 0.0 else end + MERGE_GAP_S) - t.points.first().t
                t.points.forEach { p -> pts.add(TrackPoint(p.t + off, p.lat, p.lon, p.kmh, p.acc)) }
                end = pts.last().t
            }
            val allSpeed = parts.all { it.speed.isNotEmpty() }
            if (allSpeed) parts.forEach { spd.addAll(it.speed) }
            val distM = parts.sumOf { it.distM }
            val movS = parts.sumOf { it.movS }
            val given = JSONObject().put("distM", distM).put("durS", parts.sumOf { it.durS }).put("movS", movS)
                .put("top", parts.maxOf { it.top10 } / 10.0)
                .put("avg", if (movS > 0) distM.toDouble() / movS * 3.6 else 0.0)
            val b = build(file, parts.first().start, name, pts, spd, given)
            return Track(b.file, b.start, b.name, b.points, b.speed, b.distM, b.durS, b.movS, b.top10, b.avg10, emoji, parts.map { it.file })
        }
    }
}

/**
 * The app's own notes on rides that are not in the ride files: the emoji of rides that exist only on the kart, and
 * the kart rides hidden in the app (the kart can only delete all rides at once, so "delete" hides them here).
 */
class RideMeta(ctx: Context) {
    private val sp = ctx.getSharedPreferences("ridemeta", Context.MODE_PRIVATE)
    val emoji = mutableStateMapOf<String, String>()
    val hidden = mutableStateListOf<String>()

    init {
        try {
            val e = JSONObject(sp.getString("emoji", "{}") ?: "{}")
            e.keys().forEach { k -> emoji[k] = e.optString(k) }
            val h = JSONArray(sp.getString("hidden", "[]") ?: "[]")
            for (i in 0 until h.length()) hidden.add(h.optString(i))
        } catch (_: Exception) { }
    }

    private fun store() {
        val e = JSONObject()
        emoji.forEach { (k, v) -> e.put(k, v) }
        sp.edit().putString("emoji", e.toString()).putString("hidden", JSONArray(hidden.toList()).toString()).apply()
    }

    fun setEmoji(keys: Collection<String>, e: String) { keys.forEach { emoji[it] = e }; store() }
    fun hide(keys: Collection<String>) { keys.forEach { if (it !in hidden) hidden.add(it) }; store() }
    fun showAll() { hidden.clear(); store() }
}

/** The app's own ride files: filesDir/tracks/<start>_<n>.json */
class TrackStore(ctx: Context) {
    private val dir = File(ctx.filesDir, "tracks").apply { mkdirs() }
    private val main = Handler(Looper.getMainLooper())
    val list = mutableStateListOf<Track>()
    var loaded by mutableStateOf(false)

    fun load() {
        Thread {
            val all = (dir.listFiles() ?: emptyArray()).filter { it.name.endsWith(".json") }.mapNotNull { f ->
                try { Track.fromJson(JSONObject(f.readText()), f.name) } catch (_: Exception) { null }
            }.sortedByDescending { it.start }
            main.post { list.clear(); list.addAll(all); loaded = true }
        }.start()
    }

    fun newFile(start: Long, alsoUsed: Collection<String> = emptyList()): String {
        val base = if (start > 0) start else System.currentTimeMillis() / 1000
        var n = 0
        while (File(dir, "${base}_$n.json").exists() || list.any { it.file == "${base}_$n.json" } || "${base}_$n.json" in alsoUsed) n++
        return "${base}_$n.json"
    }

    /** The route recorded for the kart ride with this start (never a merged ride, which shares its first part's start). */
    fun byStart(start: Long): Track? = if (start <= 0) null else list.firstOrNull { it.start == start && !it.merged }

    fun save(t: Track) {
        try { File(dir, t.file).writeText(t.toJson().toString()) } catch (_: Exception) { return }
        val i = list.indexOfFirst { it.file == t.file }
        if (i >= 0) list[i] = t else { list.add(t); list.sortByDescending { it.start } }
    }

    fun delete(t: Track) {
        File(dir, t.file).delete()
        list.removeAll { it.file == t.file }
    }
}

/** Ride files: export (JSON for the app / web page, GPX for other apps) and import. */
object RideFiles {
    fun wrap(rides: List<JSONObject>): String =
        JSONObject().put("app", "LeTelemetryOS").put("kind", "rides").put("v", 1).put("rides", JSONArray(rides)).toString()

    private fun iso(epochMs: Long): String =
        SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).apply { timeZone = TimeZone.getTimeZone("UTC") }.format(Date(epochMs))

    private fun esc(s: String) = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\"", "&quot;")

    fun gpx(t: Track, title: String): String {
        val sb = StringBuilder()
        sb.append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n")
        sb.append("<gpx version=\"1.1\" creator=\"LeTelemetryOS\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n")
        sb.append("<metadata><name>").append(esc(title)).append("</name>")
        if (t.start > 0) sb.append("<time>").append(iso(t.start * 1000)).append("</time>")
        sb.append("</metadata>\n<trk><name>").append(esc(title)).append("</name><trkseg>\n")
        t.points.forEach { p ->
            sb.append(String.format(Locale.US, "<trkpt lat=\"%.6f\" lon=\"%.6f\">", p.lat, p.lon))
            if (t.start > 0) sb.append("<time>").append(iso(t.start * 1000 + (p.t * 1000).toLong())).append("</time>")
            sb.append(String.format(Locale.US, "<extensions><speed>%.2f</speed></extensions></trkpt>\n", p.kmh / 3.6))
        }
        sb.append("</trkseg></trk>\n</gpx>\n")
        return sb.toString()
    }

    private fun parseIso(s: String): Long? {
        val fmts = listOf("yyyy-MM-dd'T'HH:mm:ss'Z'", "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'", "yyyy-MM-dd'T'HH:mm:ssXXX", "yyyy-MM-dd'T'HH:mm:ss.SSSXXX")
        for (f in fmts) {
            try {
                return SimpleDateFormat(f, Locale.US).apply { timeZone = TimeZone.getTimeZone("UTC") }.parse(s.trim())?.time
            } catch (_: Exception) { }
        }
        return null
    }

    /** Any GPX with a track: speed from <speed> (m/s) when present, else from the positions. */
    fun parseGpx(text: String, store: TrackStore): Track? {
        val p = Xml.newPullParser()
        p.setFeature(XmlPullParser.FEATURE_PROCESS_NAMESPACES, false)
        p.setInput(StringReader(text))
        data class Raw(val lat: Double, val lon: Double, var ms: Long? = null, var mps: Double? = null)
        val raw = ArrayList<Raw>()
        var name = ""
        var cur: Raw? = null
        var tag = ""
        var inTrk = false
        while (p.next() != XmlPullParser.END_DOCUMENT) {
            when (p.eventType) {
                XmlPullParser.START_TAG -> {
                    tag = p.name.substringAfter(':')
                    if (tag == "trk") inTrk = true
                    if (tag == "trkpt" || tag == "rtept") {
                        val la = p.getAttributeValue(null, "lat")?.toDoubleOrNull()
                        val lo = p.getAttributeValue(null, "lon")?.toDoubleOrNull()
                        cur = if (la != null && lo != null) Raw(la, lo) else null
                    }
                }
                XmlPullParser.TEXT -> {
                    val v = p.text ?: ""
                    val c = cur
                    if (c != null && tag == "time") c.ms = parseIso(v)
                    else if (c != null && tag == "speed") c.mps = v.trim().toDoubleOrNull()
                    else if (c == null && tag == "name" && inTrk && name.isEmpty()) name = v.trim()
                }
                XmlPullParser.END_TAG -> {
                    val t = p.name.substringAfter(':')
                    if ((t == "trkpt" || t == "rtept") && cur != null) { raw.add(cur!!); cur = null }
                    tag = ""
                }
            }
        }
        if (raw.size < 2) return null
        val t0 = raw.first().ms
        val pts = ArrayList<TrackPoint>(raw.size)
        raw.forEachIndexed { i, r ->
            val t = if (t0 != null && r.ms != null) (r.ms!! - t0) / 1000.0 else i.toDouble()
            var kmh = (r.mps ?: -1.0) * 3.6
            if (kmh < 0 && i > 0) {
                val q = raw[i - 1]
                val dt = if (q.ms != null && r.ms != null) (r.ms!! - q.ms!!) / 1000.0 else 1.0
                kmh = if (dt > 0) geoDist(q.lat, q.lon, r.lat, r.lon) / dt * 3.6 else 0.0
            }
            pts.add(TrackPoint(t, r.lat, r.lon, max(0.0, kmh), 0.0))
        }
        val start = (t0 ?: 0L) / 1000
        return Track.build(store.newFile(start), start, name, pts, emptyList())
    }

    /** Our own JSON ("kind":"rides"): one Track per ride. */
    fun parseRides(o: JSONObject, store: TrackStore): List<Track> {
        val a = o.optJSONArray("rides") ?: return emptyList()
        val out = ArrayList<Track>()
        for (i in 0 until a.length()) {
            val r = a.optJSONObject(i) ?: continue
            out.add(Track.fromJson(r, store.newFile(r.optLong("start"), out.map { it.file })))
        }
        return out
    }
}

/**
 * Phone GPS while the kart's ride is running. Points are taken only while armed (that is when the kart moves);
 * the start time is the kart's own ride start, so the route belongs to exactly that ride.
 */
class GpsRecorder(ctx: Context, private val store: TrackStore) : LocationListener {
    private val lm = ctx.getSystemService(Context.LOCATION_SERVICE) as LocationManager
    var listening by mutableStateOf(false); private set
    var recording by mutableStateOf(false); private set
    var fix by mutableStateOf<Location?>(null); private set
    var points by mutableIntStateOf(0); private set
    var kartKmh: () -> Double? = { null }       // fresh kart speed, null when there is none

    private var file = ""
    var start = 0L; private set             // start of the ride being recorded (epoch s)
    private var startMs = 0L
    private var name = ""
    private var armed = false
    private val pts = ArrayList<TrackPoint>()
    private val spd = ArrayList<Double>()
    private var nextSampleMs = 0L
    private var lastSaveMs = 0L

    val providerOn: Boolean get() = try { lm.isProviderEnabled(LocationManager.GPS_PROVIDER) } catch (_: Exception) { false }

    @SuppressLint("MissingPermission")    // the caller checks the location permission
    fun listen(on: Boolean) {
        if (on == listening) return
        if (on) {
            try {
                lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, this, Looper.getMainLooper())
                listening = true
            } catch (_: Exception) { }
        } else {
            try { lm.removeUpdates(this) } catch (_: Exception) { }
            listening = false
            fix = null
        }
    }

    /** Ride running on the kart. kartStart = its start (epoch s, 0 = unknown). Continues a route saved earlier for the same ride. */
    fun begin(kartStart: Long) {
        if (recording) return
        val old = store.byStart(kartStart)
        pts.clear(); spd.clear()
        if (old != null) {
            file = old.file; name = old.name; pts.addAll(old.points); spd.addAll(old.speed)
        } else {
            file = store.newFile(kartStart); name = ""
        }
        start = if (kartStart > 0) kartStart else System.currentTimeMillis() / 1000
        startMs = start * 1000
        nextSampleMs = System.currentTimeMillis() + 1000
        lastSaveMs = System.currentTimeMillis()
        points = pts.size
        recording = true
    }

    /** Fast telemetry while recording: one speed value per armed second (like the kart's own trace). */
    fun kart(kmh: Double, isArmed: Boolean) {
        armed = isArmed
        if (!recording) return
        val now = System.currentTimeMillis()
        if (!isArmed) { nextSampleMs = now + 1000; return }
        while (now >= nextSampleMs && spd.size < 6 * 3600) { spd.add(kmh); nextSampleMs += 1000 }
        if (now - lastSaveMs > 30000) { lastSaveMs = now; save() }       // the app may be closed in the middle of a ride
    }

    fun end() {
        if (!recording) return
        recording = false
        save()
    }

    private fun save() {
        if (pts.size < 2) return                          // no route: the kart has the ride anyway
        val old = store.list.firstOrNull { it.file == file }          // keeps a name / emoji given while it is recorded
        val t = Track.build(file, start, old?.name ?: name, ArrayList(pts), ArrayList(spd))
        store.save(if (old != null && old.emoji.isNotEmpty()) t.withEmoji(old.emoji) else t)
    }

    override fun onLocationChanged(l: Location) {
        fix = l
        if (!recording || !armed) return
        if (l.hasAccuracy() && l.accuracy > 30f) return    // poor fix: would draw zigzags
        val k = kartKmh() ?: (if (l.hasSpeed()) l.speed * 3.6 else 0.0)
        val t = (System.currentTimeMillis() - startMs) / 1000.0
        val last = pts.lastOrNull()
        if (last != null && abs(t - last.t) < 0.5) return
        pts.add(TrackPoint(t, l.latitude, l.longitude, k, if (l.hasAccuracy()) l.accuracy.toDouble() else 0.0))
        points = pts.size
    }

    @Deprecated("Deprecated in Java")
    override fun onStatusChanged(provider: String?, status: Int, extras: Bundle?) { }
    override fun onProviderEnabled(provider: String) { }
    override fun onProviderDisabled(provider: String) { }
}

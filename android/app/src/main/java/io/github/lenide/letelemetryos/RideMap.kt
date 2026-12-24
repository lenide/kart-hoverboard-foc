package io.github.lenide.letelemetryos

import android.graphics.Canvas
import android.graphics.ColorMatrix
import android.graphics.ColorMatrixColorFilter
import android.graphics.Paint
import android.graphics.Point
import android.view.MotionEvent
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableDoubleStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import kotlinx.coroutines.delay
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.util.BoundingBox
import org.osmdroid.util.GeoPoint
import org.osmdroid.views.CustomZoomButtonsController
import org.osmdroid.views.MapView
import org.osmdroid.views.overlay.CopyrightOverlay
import org.osmdroid.views.overlay.Overlay
import java.util.Locale
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

// speed colours: slow blue -> green -> yellow -> fast red
private val HEAT = intArrayOf(0xFF3B82F6.toInt(), 0xFF22C55E.toInt(), 0xFFEAB308.toInt(), 0xFFEF4444.toInt())

fun heatColor(frac: Double): Int {
    val f = frac.coerceIn(0.0, 1.0) * (HEAT.size - 1)
    val i = min(HEAT.size - 2, f.toInt())
    val k = f - i
    fun ch(c: Int, s: Int) = (c shr s) and 0xFF
    fun mix(s: Int) = (ch(HEAT[i], s) + (ch(HEAT[i + 1], s) - ch(HEAT[i], s)) * k).toInt()
    return (0xFF shl 24) or (mix(16) shl 16) or (mix(8) shl 8) or mix(0)
}

/** Section around a tapped spot: length (m), average / top / min speed (km/h), number of rides in it. */
class SectionStats(val lenM: Double, val avg: Double, val top: Double, val min: Double, val rides: Int, val all: Boolean)

private class HeatOverlay(val tracks: List<Track>, val maxKmh: Double, private val density: Float) : Overlay() {
    val geo: List<List<GeoPoint>> = tracks.map { t -> t.points.map { GeoPoint(it.lat, it.lon) } }
    val boxes: List<BoundingBox?> = geo.map { g -> if (g.size >= 2) BoundingBox.fromGeoPoints(g) else null }
    var selTrack = -1
    var selFrom = 0
    var selTo = -1
    var selCenter: GeoPoint? = null
    var selRadiusM = 0.0
    var marker: GeoPoint? = null
    var markerColor = 0xFFFFFFFF.toInt()
    var onTap: ((Float, Float, MapView) -> Unit)? = null

    private val line = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 5f * density; strokeCap = Paint.Cap.ROUND }
    private val hl = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 12f * density; strokeCap = Paint.Cap.ROUND; color = 0xFFFFFFFF.toInt() }
    private val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f * density; color = 0xFFFFFFFF.toInt() }
    private val ringFill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL; color = 0x33FFFFFF }
    private val dot = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val dotRim = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 3f * density; color = 0xFF111111.toInt() }
    private val pt = Point()
    private val prev = Point()

    fun visible(ti: Int, v: BoundingBox): Boolean {
        val b = boxes[ti] ?: return false
        return b.latSouth <= v.latNorth && b.latNorth >= v.latSouth && b.lonWest <= v.lonEast && b.lonEast >= v.lonWest
    }

    // drawing area: the view plus a margin for the line width (lines are clipped to it, see seg())
    private var clipL = 0f
    private var clipT = 0f
    private var clipR = 0f
    private var clipB = 0f

    /**
     * Draws a line clipped to the view (Liang-Barsky). Without it, zoomed in, a segment can end hundreds of
     * thousands of pixels outside the screen - the GPU canvas then draws it wrong or not at all (lines that jump,
     * flicker or vanish while panning).
     */
    private fun seg(c: Canvas, x0: Float, y0: Float, x1: Float, y1: Float, paint: Paint) {
        val dx = x1 - x0
        val dy = y1 - y0
        var t0 = 0f
        var t1 = 1f
        for (k in 0..3) {                                  // left, right, top, bottom edge (no lambdas: runs per segment)
            val p = when (k) { 0 -> -dx; 1 -> dx; 2 -> -dy; else -> dy }
            val q = when (k) { 0 -> x0 - clipL; 1 -> clipR - x0; 2 -> y0 - clipT; else -> clipB - y0 }
            if (p == 0f) { if (q < 0f) return; continue }
            val r = q / p
            if (p < 0f) { if (r > t1) return; if (r > t0) t0 = r }
            else { if (r < t0) return; if (r < t1) t1 = r }
        }
        c.drawLine(x0 + t0 * dx, y0 + t0 * dy, x0 + t1 * dx, y0 + t1 * dy, paint)
    }

    override fun draw(c: Canvas, mv: MapView, shadow: Boolean) {
        if (shadow) return
        val pj = mv.projection
        val view = mv.boundingBox
        val m = 16f * density
        clipL = -m; clipT = -m; clipR = mv.width + m; clipB = mv.height + m
        if (selTrack >= 0 && selTo > selFrom) {                       // selected section: white outline under the colours
            val g = geo[selTrack]
            pj.toPixels(g[selFrom], prev)
            for (i in selFrom + 1..selTo) {
                pj.toPixels(g[i], pt)
                seg(c, prev.x.toFloat(), prev.y.toFloat(), pt.x.toFloat(), pt.y.toFloat(), hl)
                prev.set(pt.x, pt.y)
            }
        }
        for (ti in geo.indices) {
            if (!visible(ti, view)) continue
            val g = geo[ti]
            val p = tracks[ti].points
            pj.toPixels(g[0], prev)
            var pause = false                                         // a pause since the last drawn point
            for (i in 1 until g.size) {
                if (p[i].t - p[i - 1].t > 20.0) pause = true          // longer gap = a pause, no line across it
                pj.toPixels(g[i], pt)
                val dx = (pt.x - prev.x).toFloat()
                val dy = (pt.y - prev.y).toFloat()
                // closer than 2 px: skip (zoomed out). The pause check above looks at neighbouring points, so
                // skipped points no longer add up to a fake "pause" that left holes in slow stretches.
                if (!pause && dx * dx + dy * dy < 4f && i < g.size - 1) continue
                if (!pause) {
                    line.color = heatColor(p[i].kmh / maxKmh)
                    seg(c, prev.x.toFloat(), prev.y.toFloat(), pt.x.toFloat(), pt.y.toFloat(), line)
                }
                prev.set(pt.x, pt.y)
                pause = false
            }
        }
        selCenter?.let { cg ->
            pj.toPixels(cg, pt)
            pj.toPixels(cg.destinationPoint(selRadiusM, 90.0), prev)
            val r = sqrt(((prev.x - pt.x) * (prev.x - pt.x) + (prev.y - pt.y) * (prev.y - pt.y)).toFloat())
            c.drawCircle(pt.x.toFloat(), pt.y.toFloat(), r, ringFill)
            c.drawCircle(pt.x.toFloat(), pt.y.toFloat(), r, ring)
        }
        marker?.let { m ->
            pj.toPixels(m, pt)
            dot.color = markerColor
            c.drawCircle(pt.x.toFloat(), pt.y.toFloat(), 9f * density, dot)
            c.drawCircle(pt.x.toFloat(), pt.y.toFloat(), 9f * density, dotRim)
        }
    }

    override fun onSingleTapConfirmed(e: MotionEvent, mapView: MapView): Boolean {
        onTap?.invoke(e.x, e.y, mapView)
        return true
    }
}

/**
 * Tap: the nearest route point within ~40 dp. The section size follows the zoom: about 50 dp of screen on
 * each side, so zoomed out = a long stretch, zoomed in = a few metres.
 * One ride: the stretch along the route. All rides: every pass through the circle.
 */
private fun pickSection(o: HeatOverlay, x: Float, y: Float, mv: MapView, density: Float): SectionStats? {
    o.selTrack = -1; o.selCenter = null
    val pj = mv.projection
    val view = mv.boundingBox
    val tol = 40f * density
    var bestD = tol * tol
    var bt = -1
    var bi = -1
    val p = Point()
    for (ti in o.geo.indices) {
        if (!o.visible(ti, view)) continue
        o.geo[ti].forEachIndexed { i, g ->
            pj.toPixels(g, p)
            val d = (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y)
            if (d < bestD) { bestD = d; bt = ti; bi = i }
        }
    }
    if (bt < 0) return null
    val c = o.geo[bt][bi]
    val edge = pj.fromPixels((x + 50f * density).toInt(), y.toInt())
    val radius = max(3.0, geoDist(c.latitude, c.longitude, edge.latitude, edge.longitude))
    if (o.tracks.size == 1) {
        val pts = o.tracks[bt].points
        var i0 = bi
        var acc = 0.0
        while (i0 > 0) {
            val d = geoDist(pts[i0 - 1].lat, pts[i0 - 1].lon, pts[i0].lat, pts[i0].lon)
            if (acc + d > radius || pts[i0].t - pts[i0 - 1].t > 20.0) break
            acc += d; i0--
        }
        var i1 = bi
        var acc2 = 0.0
        while (i1 < pts.size - 1) {
            val d = geoDist(pts[i1].lat, pts[i1].lon, pts[i1 + 1].lat, pts[i1 + 1].lon)
            if (acc2 + d > radius || pts[i1 + 1].t - pts[i1].t > 20.0) break
            acc2 += d; i1++
        }
        val sec = pts.subList(i0, i1 + 1)
        o.selTrack = bt; o.selFrom = i0; o.selTo = i1
        if (i1 == i0) { o.selCenter = c; o.selRadiusM = 3.0 }
        return SectionStats(acc + acc2, sec.sumOf { it.kmh } / sec.size, sec.maxOf { it.kmh }, sec.minOf { it.kmh }, 1, false)
    }
    val inside = ArrayList<Double>()
    val rides = HashSet<Int>()
    o.tracks.forEachIndexed { ti, t ->
        val b = o.boxes[ti] ?: return@forEachIndexed
        if (c.latitude < b.latSouth - 0.01 || c.latitude > b.latNorth + 0.01 || c.longitude < b.lonWest - 0.01 || c.longitude > b.lonEast + 0.01) return@forEachIndexed
        t.points.forEach { q -> if (geoDist(c.latitude, c.longitude, q.lat, q.lon) <= radius) { inside.add(q.kmh); rides.add(ti) } }
    }
    o.selCenter = c; o.selRadiusM = radius
    if (inside.isEmpty()) return null
    return SectionStats(radius * 2, inside.average(), inside.max(), inside.min(), rides.size, true)
}

private fun fmt1(v: Double) = String.format(Locale.US, "%.1f", v)
private fun mmss(s: Double): String { val t = s.toInt(); return String.format(Locale.US, "%d:%02d", t / 60, t % 60) }

/** Full-screen map of one ride (with replay) or of all rides (heat map). */
@Composable
fun RideMapScreen(title: String, tracks: List<Track>, onClose: () -> Unit) {
    BackHandler(onBack = onClose)
    val density = LocalDensity.current.density
    val maxKmh = remember(tracks) { max(10.0, tracks.maxOf { t -> t.points.maxOfOrNull { it.kmh } ?: 0.0 }) }
    val overlay = remember(tracks) { HeatOverlay(tracks, maxKmh, density) }
    var stats by remember(tracks) { mutableStateOf<SectionStats?>(null) }
    var tapped by remember(tracks) { mutableStateOf(false) }
    val single = tracks.size == 1
    // replay clock: pauses longer than 2 s are cut short, so the replay does not stand still
    val playT = remember(tracks) {
        val p = tracks.first().points
        DoubleArray(p.size).also { a -> for (i in 1 until p.size) a[i] = a[i - 1] + min(2.0, max(0.0, p[i].t - p[i - 1].t)) }
    }
    var t by remember(tracks) { mutableDoubleStateOf(-1.0) }
    var playing by remember(tracks) { mutableStateOf(false) }
    var mult by remember { mutableIntStateOf(4) }
    val mapRef = remember { arrayOfNulls<MapView>(1) }
    val dur = if (playT.isNotEmpty()) playT.last() else 0.0

    LaunchedEffect(playing, mult) {
        while (playing) {
            delay(50)
            val nt = max(0.0, t) + 0.05 * mult
            if (nt >= dur) { t = dur; playing = false } else t = nt
        }
    }
    DisposableEffect(Unit) { onDispose { mapRef[0]?.onDetach() } }

    // replay position: index + fraction on the replay clock
    var curKmh = 0.0
    var curPos: GeoPoint? = null
    if (single && t >= 0 && playT.size >= 2) {
        var lo = 0
        var hi = playT.size - 1
        while (hi - lo > 1) { val mid = (lo + hi) / 2; if (playT[mid] <= t) lo = mid else hi = mid }
        val p = tracks[0].points
        val span = playT[hi] - playT[lo]
        val k = if (span > 0) ((t - playT[lo]) / span).coerceIn(0.0, 1.0) else 0.0
        curPos = GeoPoint(p[lo].lat + (p[hi].lat - p[lo].lat) * k, p[lo].lon + (p[hi].lon - p[lo].lon) * k)
        curKmh = p[lo].kmh + (p[hi].kmh - p[lo].kmh) * k
    }

    Column(Modifier.fillMaxSize().background(CBg)) {
        Row(Modifier.fillMaxWidth().background(CBg).padding(horizontal = 4.dp), verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onClose) { Text(tr("‹ BACK", "‹ ZURUECK"), color = CAccent, fontSize = 12.sp) }
            Text(title, color = CText, fontWeight = FontWeight.Bold, fontSize = 13.sp, maxLines = 1, modifier = Modifier.weight(1f))
        }
        Rule(CAccent, 2.dp)
        // clipToBounds: the map view must not paint over the bars above / below while zooming or flinging
        Box(Modifier.weight(1f).fillMaxWidth().clipToBounds()) {
            AndroidView(
                modifier = Modifier.fillMaxSize(),
                factory = { ctx ->
                    MapView(ctx).apply {
                        setTileSource(TileSourceFactory.MAPNIK)
                        isTilesScaledToDpi = true                  // readable streets / labels on high-density screens
                        setMultiTouchControls(true)
                        zoomController.setVisibility(CustomZoomButtonsController.Visibility.NEVER)
                        // no repeated worlds / grey band above and below the map when zoomed far out
                        isHorizontalMapRepetitionEnabled = false
                        isVerticalMapRepetitionEnabled = false
                        setScrollableAreaLimitLatitude(MapView.getTileSystem().maxLatitude, MapView.getTileSystem().minLatitude, 0)
                        // dark placeholder while tiles load instead of the light-grey grid
                        overlayManager.tilesOverlay.setLoadingBackgroundColor(0xFF101010.toInt())
                        overlayManager.tilesOverlay.setLoadingLineColor(0xFF181818.toInt())
                        // dark map to go with the black app: tiles in grey, inverted and lifted a little, so the coloured route stands out
                        overlayManager.tilesOverlay.setColorFilter(darkTiles())
                        minZoomLevel = 3.0
                        maxZoomLevel = 19.0                         // OSM tiles end at 19: beyond that tiles went missing
                        controller.setZoom(16.0)
                        overlays.add(overlay)
                        overlays.add(CopyrightOverlay(ctx).apply { setTextColor(0xFF8C8C8C.toInt()) })
                        overlay.onTap = { x, y, mv ->
                            stats = pickSection(overlay, x, y, mv, density)
                            tapped = true
                            mv.invalidate()
                        }
                        val all = overlay.geo.flatten()
                        if (all.isNotEmpty()) controller.setCenter(all[all.size / 2])
                        addOnFirstLayoutListener { _, _, _, _, _ ->
                            if (all.size >= 2) {
                                val b = BoundingBox.fromGeoPoints(all)
                                if (b.latitudeSpan < 0.0005 && b.longitudeSpanWithDateLine < 0.0005) { controller.setZoom(18.5); controller.setCenter(b.centerWithDateLine) }
                                else zoomToBoundingBox(b, false, (40 * density).toInt())
                            }
                        }
                        mapRef[0] = this
                    }
                },
                update = { mv ->
                    overlay.marker = curPos
                    overlay.markerColor = heatColor(curKmh / maxKmh)
                    val cp = curPos
                    if (cp != null && playing) {
                        val b = mv.boundingBox
                        if (cp.latitude > b.latNorth || cp.latitude < b.latSouth || cp.longitude > b.lonEast || cp.longitude < b.lonWest) mv.controller.animateTo(cp)
                    }
                    mv.invalidate()
                },
            )
        }
        Column(Modifier.fillMaxWidth().background(CBg).padding(horizontal = 12.dp, vertical = 8.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text("0", color = CMuted, fontSize = 10.sp, fontFamily = Mono)
                Spacer(Modifier.width(6.dp))
                Box(
                    Modifier.weight(1f).height(8.dp).clip(RoundedCornerShape(4.dp))
                        .background(Brush.horizontalGradient(HEAT.map { Color(it) }))
                )
                Spacer(Modifier.width(6.dp))
                Text("${fmt1(maxKmh)} km/h", color = CMuted, fontSize = 10.sp, fontFamily = Mono)
            }
            Spacer(Modifier.height(6.dp))
            val s = stats
            if (s != null) {
                val head = if (s.all) tr("AREA Ø ${s.lenM.toInt()} m · ${s.rides} ride(s)", "BEREICH Ø ${s.lenM.toInt()} m · ${s.rides} Fahrt(en)")
                           else tr("SECTION ${s.lenM.toInt()} m", "ABSCHNITT ${s.lenM.toInt()} m")
                Text(head, color = CMuted, fontSize = 10.sp, fontFamily = Mono)
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Kpi("AVG", fmt1(s.avg), "KM/H", Modifier.weight(1f))
                    Kpi("TOP", fmt1(s.top), "KM/H", Modifier.weight(1f), CErr)
                    Kpi("MIN", fmt1(s.min), "KM/H", Modifier.weight(1f), CInfo)
                }
            } else {
                Hint(
                    if (tapped) tr("No route there - tap closer to the line.", "Dort ist keine Strecke - naeher an die Linie tippen.")
                    else tr("Tap the route: zoomed out = a long section, zoomed in = a short one.", "Tippe auf die Strecke: weit raus gezoomt = langer Abschnitt, nah ran = kurzer.")
                )
            }
            if (single && playT.size >= 2) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    TextButton(onClick = { if (t >= dur) t = 0.0; playing = !playing }) {
                        Text(if (playing) tr("PAUSE", "PAUSE") else tr("REPLAY", "REPLAY"), color = CAccent, fontSize = 12.sp)
                    }
                    TextButton(onClick = { mult = when (mult) { 1 -> 4; 4 -> 16; 16 -> 64; else -> 1 } }) {
                        Text("×$mult", color = CText, fontSize = 12.sp, fontFamily = Mono)
                    }
                    Slider(
                        value = max(0.0, t).toFloat(), onValueChange = { t = it.toDouble() }, valueRange = 0f..dur.toFloat().coerceAtLeast(1f),
                        modifier = Modifier.weight(1f),
                        colors = SliderDefaults.colors(thumbColor = CAccent, activeTrackColor = CAccent, inactiveTrackColor = CSurface2),
                    )
                }
                if (t >= 0) Text("${mmss(t)} / ${mmss(dur)}   ${fmt1(curKmh)} km/h", color = CText, fontSize = 11.sp, fontFamily = Mono)
            }
        }
    }
}

/** Grey, inverted OSM tiles: land ~ dark grey, roads darker, labels light. */
private fun darkTiles(): ColorMatrixColorFilter {
    val k = 1.6f
    val off = k * 255f + 10f
    val r = floatArrayOf(-k * 0.299f, -k * 0.587f, -k * 0.114f, 0f, off)
    return ColorMatrixColorFilter(ColorMatrix(r + r + r + floatArrayOf(0f, 0f, 0f, 1f, 0f)))
}

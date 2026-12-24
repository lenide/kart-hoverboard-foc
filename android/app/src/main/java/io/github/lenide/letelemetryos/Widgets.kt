package io.github.lenide.letelemetryos

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Shapes
import androidx.compose.material3.Typography
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateMapOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import org.json.JSONObject

// ---------------- colours: "pit wall" look - black, white, signal yellow, thin rules instead of boxes ----------------
val CBg = Color(0xFF000000)
val CSurface = Color(0xFF0A0A0A)
val CSurface2 = Color(0xFF161616)
val CBorder = Color(0xFF2A2A2A)
val CRule = Color(0xFF1E1E1E)          // row separators
val CText = Color(0xFFFFFFFF)
val CMuted = Color(0xFF8C8C8C)
val CAccent = Color(0xFFFFD400)
val COnAccent = Color(0xFF000000)
val CSel = Color(0xFF1A1700)           // selected row (yellow on black, very dark)
val COk = Color(0xFF2ECC71)
val CErr = Color(0xFFFF3B30)
val CInfo = Color(0xFF4FC3F7)
val Mono = FontFamily.Monospace
val Sharp = RoundedCornerShape(2.dp)

@Composable
fun AppTheme(content: @Composable () -> Unit) {
    val base = Typography()
    fun TextStyle.mono() = copy(fontFamily = Mono)
    MaterialTheme(
        colorScheme = darkColorScheme(
            primary = CAccent, onPrimary = COnAccent, secondary = CInfo, tertiary = CAccent,
            background = CBg, onBackground = CText, surface = CSurface, onSurface = CText,
            surfaceVariant = CSurface2, onSurfaceVariant = CMuted, outline = CBorder, outlineVariant = CRule, error = CErr,
            surfaceContainerLowest = CBg, surfaceContainerLow = CSurface, surfaceContainer = CSurface,
            surfaceContainerHigh = Color(0xFF111111), surfaceContainerHighest = CSurface2,
            primaryContainer = CSel, onPrimaryContainer = CAccent, secondaryContainer = CSel, onSecondaryContainer = CAccent,
        ),
        // everything in a monospaced face, like a timing screen
        typography = Typography(
            displayLarge = base.displayLarge.mono(), displayMedium = base.displayMedium.mono(), displaySmall = base.displaySmall.mono(),
            headlineLarge = base.headlineLarge.mono(), headlineMedium = base.headlineMedium.mono(), headlineSmall = base.headlineSmall.mono(),
            titleLarge = base.titleLarge.mono(), titleMedium = base.titleMedium.mono(), titleSmall = base.titleSmall.mono(),
            bodyLarge = base.bodyLarge.mono(), bodyMedium = base.bodyMedium.mono(), bodySmall = base.bodySmall.mono(),
            labelLarge = base.labelLarge.mono(), labelMedium = base.labelMedium.mono(), labelSmall = base.labelSmall.mono(),
        ),
        shapes = Shapes(extraSmall = Sharp, small = Sharp, medium = Sharp, large = RoundedCornerShape(3.dp), extraLarge = RoundedCornerShape(4.dp)),
        content = content,
    )
}

/** Thin horizontal rule (separates rows and sections). */
@Composable
fun Rule(color: Color = CRule, thick: Dp = 1.dp) {
    Box(Modifier.fillMaxWidth().height(thick).background(color))
}

/** Editable copy of settings: values as text, loaded from the ESP, sent with a save button. */
class Form {
    private val m = mutableStateMapOf<String, String>()
    operator fun get(k: String): String = m[k] ?: ""
    operator fun set(k: String, v: String) { m[k] = v }
    fun i(k: String, def: Int = 0): Int = m[k]?.trim()?.replace(',', '.')?.toDoubleOrNull()?.toInt() ?: def
    fun d(k: String, def: Double = 0.0): Double = m[k]?.trim()?.replace(',', '.')?.toDoubleOrNull() ?: def
    fun b(k: String): Boolean = m[k] == "1" || m[k] == "true"
    fun bit(k: String): Int = if (b(k)) 1 else 0
    fun load(o: JSONObject?, keys: List<String>) {
        if (o == null) return
        keys.forEach { k -> if (o.has(k)) m[k] = o.get(k).toString() }
    }
}

@Composable
fun Card(title: String, right: (@Composable () -> Unit)? = null, content: @Composable ColumnScope.() -> Unit) {
    // a section: bold spaced title on a yellow rule, no box around it
    Column(Modifier.fillMaxWidth().padding(start = 12.dp, end = 12.dp, top = 10.dp, bottom = 8.dp)) {
        Row(Modifier.fillMaxWidth().padding(bottom = 4.dp).heightIn(min = 32.dp), verticalAlignment = Alignment.CenterVertically) {
            Text(title.uppercase(), color = CText, fontSize = 12.sp, fontFamily = Mono, fontWeight = FontWeight.Bold,
                 letterSpacing = 2.sp, modifier = Modifier.weight(1f))
            right?.invoke()
        }
        Rule(CAccent, 2.dp)
        Spacer(Modifier.height(8.dp))
        content()
    }
}

/** Reason why something is greyed out - always visible while it is. */
@Composable
fun Why(text: String?) {
    if (text == null) return
    Text("⚠ $text", color = CAccent, fontSize = 11.sp, lineHeight = 14.sp, modifier = Modifier.padding(start = 2.dp, bottom = 6.dp))
}

@Composable
fun Hint(text: String) {
    Text(text, color = CMuted, fontSize = 11.sp, lineHeight = 14.sp, modifier = Modifier.padding(top = 2.dp, bottom = 4.dp))
}

@Composable
fun Label(text: String, modifier: Modifier) {
    Text(text, color = CText, fontSize = 13.sp, modifier = modifier)
}

@Composable
fun NumRow(label: String, form: Form, key: String, why: String? = null, width: Dp = 110.dp, password: Boolean = false, text: Boolean = false) {
    val on = why == null
    Row(Modifier.fillMaxWidth().padding(vertical = 3.dp).alpha(if (on) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
        Label(label, Modifier.weight(1f).padding(end = 8.dp))
        OutlinedTextField(
            value = form[key], onValueChange = { form[key] = it }, singleLine = true, enabled = on,
            keyboardOptions = KeyboardOptions(keyboardType = if (password) KeyboardType.Password else if (text) KeyboardType.Text else KeyboardType.Decimal),
            visualTransformation = if (password) PasswordVisualTransformation() else VisualTransformation.None,
            textStyle = TextStyle(fontSize = 14.sp, fontFamily = Mono, color = CText),
            modifier = Modifier.width(width),
        )
    }
    Why(why)
}

@Composable
fun BoolRow(label: String, form: Form, key: String, why: String? = null) {
    val on = why == null
    Row(Modifier.fillMaxWidth().padding(vertical = 2.dp).alpha(if (on) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
        Label(label, Modifier.weight(1f).padding(end = 8.dp))
        Switch(checked = form.b(key), onCheckedChange = { form[key] = if (it) "1" else "0" }, enabled = on)
    }
    Why(why)
}

@Composable
fun PickRow(label: String, options: List<Pair<String, String>>, value: String, why: String? = null, onPick: (String) -> Unit) {
    var open by remember { mutableStateOf(false) }
    val on = why == null
    Row(Modifier.fillMaxWidth().padding(vertical = 2.dp).alpha(if (on) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
        Label(label, Modifier.weight(1f).padding(end = 8.dp))
        Box {
            OutlinedButton(onClick = { open = true }, enabled = on) {
                Text(options.firstOrNull { it.first == value }?.second ?: value, fontSize = 12.sp, fontFamily = Mono, color = CText)
            }
            DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                options.forEach { (k, t) -> DropdownMenuItem(text = { Text(t, fontFamily = Mono) }, onClick = { open = false; onPick(k) }) }
            }
        }
    }
    Why(why)
}

fun channelOptions(optional: Boolean): List<Pair<String, String>> =
    (if (optional) listOf("255" to tr("OFF", "AUS")) else emptyList()) + (0 until 16).map { "$it" to "CH ${it + 1}" }

/**
 * Channel learning: LEARN, then move the stick / flip the switch / press the button on the remote. The channel that
 * changed most since LEARN (at least 300 µs) goes into the form; SAVE stores it. Same rule as on the web page.
 */
class Learn {
    var key by mutableStateOf<String?>(null)
    var msg by mutableStateOf<String?>(null)
    var msgColor by mutableStateOf(CMuted)
    var picked by mutableStateOf<String?>(null)        // key that was just learned (highlighted)
    private var base: List<Int> = emptyList()
    private var t0 = 0L

    fun start(k: String, channels: List<Int>, rcOk: Boolean, armed: Boolean) {
        if (key == k) { key = null; say(tr("Learning cancelled.", "Lernen abgebrochen."), CMuted); return }
        key = null
        when {
            armed -> say(tr("Disarm first - moving the sticks while armed would drive the kart.", "Erst entschaerfen - Stickbewegungen im scharfen Zustand wuerden das Kart fahren."), CErr)
            channels.size < 16 || !rcOk -> say(tr("No signal from the remote - switch it on and wait for ELRS OK.", "Kein Signal von der Fernbedienung - einschalten und auf ELRS OK warten."), CErr)
            else -> {
                key = k; base = channels; t0 = System.currentTimeMillis(); picked = null
                say(tr("Now move the stick, flip the switch or press the button for this function (10 s) ...",
                       "Jetzt den Stick bewegen, den Schalter umlegen oder den Knopf fuer diese Funktion druecken (10 s) ..."), CAccent)
            }
        }
    }

    /** Called with every new channel frame; returns true when a channel was put into the form. */
    fun check(channels: List<Int>, armed: Boolean, form: Form): Boolean {
        val k = key ?: return false
        if (armed) { key = null; say(tr("Armed - learning stopped.", "Scharf - Lernen gestoppt."), CErr); return false }
        if (channels.size < 16 || base.size < 16) return false
        var best = -1; var bd = 0
        for (i in 0 until 16) { val dd = kotlin.math.abs(channels[i] - base[i]); if (dd > bd) { bd = dd; best = i } }
        if (bd >= 300) {
            form[k] = "$best"; key = null; picked = k
            say(tr("CH ${best + 1} selected - press SAVE to keep it.", "CH ${best + 1} gewaehlt - mit SPEICHERN uebernehmen."), COk)
            return true
        }
        if (System.currentTimeMillis() - t0 > 10_000) {
            key = null
            say(tr("Nothing moved far enough - try again and move it all the way.", "Nichts weit genug bewegt - nochmal versuchen und ganz durchbewegen."), CErr)
        }
        return false
    }

    private fun say(t: String, c: Color) { msg = t; msgColor = c }
}

@Composable
fun ChRow(label: String, form: Form, key: String, optional: Boolean, why: String? = null, learn: Learn? = null, onLearn: (() -> Unit)? = null) {
    val on = why == null
    var open by remember { mutableStateOf(false) }
    val options = channelOptions(optional)
    Row(Modifier.fillMaxWidth().padding(vertical = 2.dp).alpha(if (on) 1f else 0.4f), verticalAlignment = Alignment.CenterVertically) {
        Label(label, Modifier.weight(1f).padding(end = 6.dp))
        if (learn != null && onLearn != null) {
            val active = learn.key == key
            OutlinedButton(onClick = onLearn, enabled = on, modifier = Modifier.padding(end = 6.dp),
                           contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 10.dp, vertical = 4.dp)) {
                Text(if (active) tr("MOVE IT", "BEWEGEN") else tr("LEARN", "LERNEN"), fontSize = 11.sp, color = if (active) CAccent else CText)
            }
        }
        Box {
            OutlinedButton(onClick = { open = true }, enabled = on,
                           border = if (learn?.picked == key) androidx.compose.foundation.BorderStroke(2.dp, COk) else null) {
                Text(options.firstOrNull { it.first == form[key] }?.second ?: form[key], fontSize = 12.sp, fontFamily = Mono, color = CText)
            }
            DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                options.forEach { (k, t) -> DropdownMenuItem(text = { Text(t, fontFamily = Mono) }, onClick = { open = false; form[key] = k; learn?.picked = null }) }
            }
        }
    }
    Why(why)
}

/** A button: label, enabled, action. */
data class Act(val label: String, val enabled: Boolean, val onClick: () -> Unit)

@Composable
fun Buttons(vararg items: Act, primaryLast: Boolean = true) {
    Row(Modifier.fillMaxWidth().padding(top = 8.dp), horizontalArrangement = Arrangement.spacedBy(8.dp, Alignment.End)) {
        items.forEachIndexed { i, (t, en, act) ->
            if (primaryLast && i == items.lastIndex) {
                Button(onClick = act, enabled = en, shape = Sharp,
                       colors = ButtonDefaults.buttonColors(containerColor = CAccent, contentColor = COnAccent, disabledContainerColor = CSurface2, disabledContentColor = CMuted)) {
                    Text(t, fontSize = 12.sp, fontFamily = Mono, fontWeight = FontWeight.Bold)
                }
            } else {
                OutlinedButton(onClick = act, enabled = en, shape = Sharp, border = BorderStroke(1.dp, if (en) Color(0xFF555555) else CBorder)) {
                    Text(t, fontSize = 12.sp, fontFamily = Mono, color = if (en) CText else CMuted)
                }
            }
        }
    }
}

@Composable
fun Kpi(label: String, value: String, sub: String, modifier: Modifier, color: Color = CText) {
    // plain figure on black with a thin rule under it, like a timing column
    Column(modifier.padding(vertical = 2.dp)) {
        Text(label, color = CMuted, fontSize = 10.sp, fontFamily = Mono, letterSpacing = 1.sp, maxLines = 1)
        Text(value, color = color, fontSize = 24.sp, fontFamily = Mono, fontWeight = FontWeight.Bold, maxLines = 1)
        Text(sub, color = CMuted, fontSize = 10.sp, fontFamily = Mono, maxLines = 1)
        Spacer(Modifier.height(4.dp))
        Rule()
    }
}

@Composable
fun Badge(text: String, color: Color) {
    Text(
        text, color = color, fontSize = 11.sp, fontFamily = Mono,
        modifier = Modifier.border(1.dp, color, Sharp).padding(horizontal = 7.dp, vertical = 2.dp)
    )
}

/**
 * General live chart: title with the current value on the left, min / max of the window on the right, a line
 * scaled to the data (with zeroBased the scale starts at 0, e.g. power; without it the scale hugs the values,
 * e.g. battery voltage, where 0.3 V of sag matters).
 */
@Composable
fun LineChart(title: String, unit: String, values: List<Double>, color: Color, decimals: Int = 1,
              zeroBased: Boolean = true, minSpan: Double = 1.0, height: Dp = 90.dp) {
    fun fmt(v: Double) = String.format(java.util.Locale.US, "%.${decimals}f", v)
    val lo0 = values.minOrNull() ?: 0.0
    val hi0 = values.maxOrNull() ?: 0.0
    Row(Modifier.fillMaxWidth().padding(top = 6.dp, bottom = 2.dp), verticalAlignment = Alignment.Bottom) {
        Text(title, color = CMuted, fontSize = 11.sp, fontFamily = Mono)
        Spacer(Modifier.width(8.dp))
        Text(if (values.isEmpty()) "--" else fmt(values.last()) + " " + unit, color = color, fontSize = 15.sp, fontFamily = Mono, fontWeight = FontWeight.Bold)
        Spacer(Modifier.weight(1f))
        if (values.isNotEmpty()) Text("min ${fmt(lo0)}  max ${fmt(hi0)}", color = CMuted, fontSize = 10.sp, fontFamily = Mono)
    }
    Canvas(
        Modifier.fillMaxWidth().height(height).background(CSurface).border(1.dp, CBorder)
    ) {
        val w = size.width
        val h = size.height
        var lo = if (zeroBased) minOf(0.0, lo0) else lo0
        var hi = hi0
        if (hi - lo < minSpan) { val mid = (hi + lo) / 2; lo = if (zeroBased && lo >= 0) 0.0 else mid - minSpan / 2; hi = lo + minSpan }
        val pad = (hi - lo) * 0.08
        lo -= if (zeroBased && lo >= 0) 0.0 else pad; hi += pad
        fun y(v: Double) = (h - 4f - ((v - lo) / (hi - lo)).toFloat() * (h - 8f))
        for (k in 1..3) drawLine(Color(0x1FFFFFFF), Offset(0f, h * k / 4f), Offset(w, h * k / 4f), 1f)
        if (values.size >= 2) {
            val p = Path()
            values.forEachIndexed { i, v ->
                val x = i.toFloat() / (values.size - 1) * w
                if (i == 0) p.moveTo(x, y(v)) else p.lineTo(x, y(v))
            }
            drawPath(p, color, style = Stroke(width = 4f))
        }
    }
}

/** Speed line chart: values in km/h, optional average / top as dashed lines. */
@Composable
fun SpeedChart(values: List<Double>, avg: Double = 0.0, top: Double = 0.0, height: Dp = 140.dp) {
    Canvas(
        Modifier.fillMaxWidth().height(height).background(CSurface).border(1.dp, CBorder)
    ) {
        val w = size.width
        val h = size.height
        val maxV = maxOf(10.0, Math.ceil((maxOf(top, values.maxOrNull() ?: 0.0) + 2.0) / 5.0) * 5.0)
        fun y(v: Double) = (h - 6f - (minOf(v, maxV) / maxV).toFloat() * (h - 12f))
        val step = if (maxV > 40) 10.0 else 5.0
        var g = step
        while (g < maxV) {
            drawLine(Color(0x1FFFFFFF), Offset(0f, y(g)), Offset(w, y(g)), 1f)
            g += step
        }
        if (values.size >= 2) {
            val p = Path()
            values.forEachIndexed { i, v ->
                val x = i.toFloat() / (values.size - 1) * w
                if (i == 0) p.moveTo(x, y(v)) else p.lineTo(x, y(v))
            }
            drawPath(p, CAccent, style = Stroke(width = 4f))
        }
        val dash = PathEffect.dashPathEffect(floatArrayOf(14f, 10f))
        if (avg > 0) drawLine(CText, Offset(0f, y(avg)), Offset(w, y(avg)), 2f, pathEffect = dash)
        if (top > 0) drawLine(CErr, Offset(0f, y(top)), Offset(w, y(top)), 2f, pathEffect = dash)
    }
    Spacer(Modifier.height(4.dp))
}

package io.github.lenide.letelemetryos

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
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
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

// ---------------- colours (same as the web page) ----------------
val CBg = Color(0xFF0D0F12)
val CSurface = Color(0xFF15181E)
val CSurface2 = Color(0xFF1B2028)
val CBorder = Color(0xFF2A303C)
val CText = Color(0xFFE6E9EF)
val CMuted = Color(0xFF8A93A3)
val CAccent = Color(0xFFF59E0B)
val COk = Color(0xFF22C55E)
val CErr = Color(0xFFEF4444)
val CInfo = Color(0xFF38BDF8)
val Mono = FontFamily.Monospace

@Composable
fun AppTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = darkColorScheme(
            primary = CAccent, onPrimary = Color(0xFF111111), secondary = CInfo,
            background = CBg, onBackground = CText, surface = CSurface, onSurface = CText,
            surfaceVariant = CSurface2, onSurfaceVariant = CMuted, outline = CBorder, error = CErr,
        ),
        content = content,
    )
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
    Column(
        Modifier.fillMaxWidth().padding(horizontal = 10.dp, vertical = 5.dp)
            .background(CSurface, RoundedCornerShape(6.dp)).border(1.dp, CBorder, RoundedCornerShape(6.dp))
            .padding(12.dp)
    ) {
        Row(Modifier.fillMaxWidth().padding(bottom = 6.dp), verticalAlignment = Alignment.CenterVertically) {
            Text(title.uppercase(), color = CMuted, fontSize = 11.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
            right?.invoke()
        }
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

@Composable
fun ChRow(label: String, form: Form, key: String, optional: Boolean, why: String? = null) {
    PickRow(label, channelOptions(optional), form[key], why) { form[key] = it }
}

/** A button: label, enabled, action. */
data class Act(val label: String, val enabled: Boolean, val onClick: () -> Unit)

@Composable
fun Buttons(vararg items: Act, primaryLast: Boolean = true) {
    Row(Modifier.fillMaxWidth().padding(top = 8.dp), horizontalArrangement = Arrangement.spacedBy(8.dp, Alignment.End)) {
        items.forEachIndexed { i, (t, en, act) ->
            if (primaryLast && i == items.lastIndex) {
                Button(onClick = act, enabled = en, colors = ButtonDefaults.buttonColors(containerColor = CAccent, contentColor = Color(0xFF111111))) { Text(t, fontSize = 12.sp) }
            } else {
                OutlinedButton(onClick = act, enabled = en) { Text(t, fontSize = 12.sp, color = if (en) CText else CMuted) }
            }
        }
    }
}

@Composable
fun Kpi(label: String, value: String, sub: String, modifier: Modifier, color: Color = CText) {
    Column(
        modifier.background(CSurface2, RoundedCornerShape(4.dp)).border(1.dp, CBorder, RoundedCornerShape(4.dp)).padding(9.dp)
    ) {
        Text(label, color = CMuted, fontSize = 10.sp)
        Text(value, color = color, fontSize = 21.sp, fontFamily = Mono, fontWeight = FontWeight.Bold)
        Text(sub, color = CMuted, fontSize = 10.sp, fontFamily = Mono)
    }
}

@Composable
fun Badge(text: String, color: Color) {
    Text(
        text, color = color, fontSize = 11.sp, fontFamily = Mono,
        modifier = Modifier.border(1.dp, color, RoundedCornerShape(3.dp)).padding(horizontal = 7.dp, vertical = 2.dp)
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
        Modifier.fillMaxWidth().height(height).background(CBg, RoundedCornerShape(4.dp)).border(1.dp, CBorder, RoundedCornerShape(4.dp))
    ) {
        val w = size.width
        val h = size.height
        var lo = if (zeroBased) minOf(0.0, lo0) else lo0
        var hi = hi0
        if (hi - lo < minSpan) { val mid = (hi + lo) / 2; lo = if (zeroBased && lo >= 0) 0.0 else mid - minSpan / 2; hi = lo + minSpan }
        val pad = (hi - lo) * 0.08
        lo -= if (zeroBased && lo >= 0) 0.0 else pad; hi += pad
        fun y(v: Double) = (h - 4f - ((v - lo) / (hi - lo)).toFloat() * (h - 8f))
        for (k in 1..3) drawLine(Color(0x14FFFFFF), Offset(0f, h * k / 4f), Offset(w, h * k / 4f), 1f)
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
        Modifier.fillMaxWidth().height(height).background(CBg, RoundedCornerShape(4.dp)).border(1.dp, CBorder, RoundedCornerShape(4.dp))
    ) {
        val w = size.width
        val h = size.height
        val maxV = maxOf(10.0, Math.ceil((maxOf(top, values.maxOrNull() ?: 0.0) + 2.0) / 5.0) * 5.0)
        fun y(v: Double) = (h - 6f - (minOf(v, maxV) / maxV).toFloat() * (h - 12f))
        val step = if (maxV > 40) 10.0 else 5.0
        var g = step
        while (g < maxV) {
            drawLine(Color(0x14FFFFFF), Offset(0f, y(g)), Offset(w, y(g)), 1f)
            g += step
        }
        if (values.size >= 2) {
            val p = Path()
            values.forEachIndexed { i, v ->
                val x = i.toFloat() / (values.size - 1) * w
                if (i == 0) p.moveTo(x, y(v)) else p.lineTo(x, y(v))
            }
            drawPath(p, CInfo, style = Stroke(width = 4f))
        }
        val dash = PathEffect.dashPathEffect(floatArrayOf(14f, 10f))
        if (avg > 0) drawLine(CAccent, Offset(0f, y(avg)), Offset(w, y(avg)), 2f, pathEffect = dash)
        if (top > 0) drawLine(CErr, Offset(0f, y(top)), Offset(w, y(top)), 2f, pathEffect = dash)
    }
    Spacer(Modifier.height(4.dp))
}

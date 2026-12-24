package io.github.lenide.letelemetryos

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

/** Square tick box (selection mode of the ride list). */
@Composable
fun TickBox(on: Boolean) {
    Box(
        Modifier.size(18.dp).background(if (on) CAccent else Color.Transparent, Sharp)
            .border(1.5.dp, if (on) CAccent else CMuted, Sharp),
        contentAlignment = Alignment.Center,
    ) {
        if (on) Text("✓", color = COnAccent, fontSize = 12.sp, fontWeight = FontWeight.Bold)
    }
}

@Composable
private fun CheckRow(label: String, on: Boolean, onChange: (Boolean) -> Unit, trailing: (@Composable () -> Unit)? = null) {
    Row(
        Modifier.fillMaxWidth().clickable { onChange(!on) }.padding(vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        TickBox(on)
        Spacer(Modifier.width(10.dp))
        Text(label, color = CText, fontSize = 14.sp, modifier = Modifier.weight(1f))
        trailing?.invoke()
    }
}

/** Bar at the bottom while rides are selected. */
@Composable
fun SelectBar(n: Int, total: Int, canMerge: Boolean, onAll: () -> Unit, onNone: () -> Unit,
              onEmoji: () -> Unit, onMerge: () -> Unit, onDelete: () -> Unit, onDone: () -> Unit) {
    Column(Modifier.fillMaxWidth().background(CBg)) {
        Rule(CAccent, 2.dp)
        Column(Modifier.padding(horizontal = 10.dp, vertical = 6.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(tr("$n of $total selected", "$n von $total gewaehlt"), color = CText, fontSize = 13.sp, fontFamily = Mono, modifier = Modifier.weight(1f))
            TextButton(onClick = if (n == total) onNone else onAll) { Text(if (n == total) tr("NONE", "KEINE") else tr("ALL", "ALLE"), fontSize = 12.sp, color = CText) }
            TextButton(onClick = onDone) { Text(tr("DONE", "FERTIG"), fontSize = 12.sp, color = CAccent) }
        }
        val pad = PaddingValues(horizontal = 6.dp, vertical = 6.dp)
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            OutlinedButton(onClick = onEmoji, enabled = n > 0, modifier = Modifier.weight(1f), contentPadding = pad) {
                Text("EMOJI", fontSize = 12.sp, color = if (n > 0) CText else CMuted)
            }
            OutlinedButton(onClick = onMerge, enabled = canMerge, modifier = Modifier.weight(1f), contentPadding = pad) {
                Text(tr("JOIN", "VERBINDEN"), fontSize = 12.sp, color = if (canMerge) CText else CMuted, maxLines = 1)
            }
            Button(onClick = onDelete, enabled = n > 0, modifier = Modifier.weight(1f), contentPadding = pad,
                   colors = ButtonDefaults.buttonColors(containerColor = CErr, contentColor = Color.White)) {
                Text(tr("DELETE", "LOESCHEN"), fontSize = 12.sp, maxLines = 1)
            }
        }
        }
    }
}

/** Find rides to delete: shorter than N seconds and / or without a name. */
@Composable
fun CleanupDialog(items: List<RideItem>, onPick: (List<RideItem>) -> Unit, onDelete: (List<RideItem>) -> Unit, onDismiss: () -> Unit) {
    var short by remember { mutableStateOf(true) }
    var secs by remember { mutableStateOf("10") }
    var noName by remember { mutableStateOf(false) }
    var both by remember { mutableStateOf(false) }          // both conditions (AND) instead of one of them (OR)
    var keepEmoji by remember { mutableStateOf(true) }
    val limit = secs.trim().toIntOrNull() ?: 0
    val hits = items.filter { r ->
        if (keepEmoji && r.emoji.isNotEmpty()) return@filter false
        val c = listOfNotNull(if (short) r.durS < limit else null, if (noName) r.name.isEmpty() else null)
        c.isNotEmpty() && if (both) c.all { it } else c.any { it }
    }
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(tr("Clean up rides", "Fahrten aufraeumen"), fontSize = 16.sp) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                CheckRow(tr("Shorter than", "Kuerzer als"), short, { short = it }) {
                    OutlinedTextField(
                        value = secs, onValueChange = { v -> if (v.length <= 5 && v.all { it.isDigit() }) secs = v },
                        singleLine = true, modifier = Modifier.width(76.dp),
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        textStyle = TextStyle(fontSize = 14.sp, fontFamily = Mono, color = CText),
                    )
                    Text("  s", color = CMuted, fontSize = 14.sp)
                }
                CheckRow(tr("Without a name", "Ohne Namen"), noName, { noName = it })
                if (short && noName) {
                    Row(Modifier.padding(start = 28.dp), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        Chip(tr("one of them", "eins davon"), !both) { both = false }
                        Chip(tr("both", "beides"), both) { both = true }
                    }
                }
                CheckRow(tr("Keep rides with an emoji", "Fahrten mit Emoji behalten"), keepEmoji, { keepEmoji = it })
                Spacer(Modifier.height(8.dp))
                Text(tr("${hits.size} ride(s) match", "${hits.size} Fahrt(en) passen"), color = if (hits.isEmpty()) CMuted else CAccent,
                     fontSize = 13.sp, fontFamily = Mono)
                hits.take(6).forEach { r ->
                    Text("${r.label()}  ·  ${date(r.start)}  ·  ${dur(r.durS)}", color = CMuted, fontSize = 11.sp, fontFamily = Mono, maxLines = 1)
                }
                if (hits.size > 6) Text(tr("... and ${hits.size - 6} more", "... und ${hits.size - 6} weitere"), color = CMuted, fontSize = 11.sp)
                Hint(tr("Length = armed time of the ride. SELECT marks them in the list so you can check them first.",
                        "Laenge = scharfe Zeit der Fahrt. MARKIEREN waehlt sie in der Liste aus, damit du sie vorher pruefen kannst."))
            }
        },
        confirmButton = {
            Row {
                TextButton(enabled = hits.isNotEmpty(), onClick = { onDismiss(); onPick(hits) }) {
                    Text(tr("SELECT", "MARKIEREN"), color = if (hits.isNotEmpty()) CText else CMuted)
                }
                TextButton(enabled = hits.isNotEmpty(), onClick = { onDismiss(); onDelete(hits) }) {
                    Text(tr("DELETE (${hits.size})", "LOESCHEN (${hits.size})"), color = if (hits.isNotEmpty()) CErr else CMuted)
                }
            }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text(tr("CANCEL", "ABBRECHEN")) } },
    )
}

@Composable
private fun Chip(text: String, on: Boolean, onClick: () -> Unit) {
    Text(
        text, color = if (on) COnAccent else CText, fontSize = 12.sp,
        modifier = Modifier.background(if (on) CAccent else Color.Transparent, Sharp)
            .border(1.dp, if (on) CAccent else CBorder, Sharp)
            .clickable(onClick = onClick).padding(horizontal = 10.dp, vertical = 5.dp)
    )
}

/** Confirm deleting: routes are deleted from the app, kart rides are hidden (the kart can only delete all at once). */
@Composable
fun DeleteDialog(list: List<RideItem>, onDelete: (routesOnly: Boolean) -> Unit, onDismiss: () -> Unit) {
    val nRoute = list.count { it.track != null }
    val nKart = list.count { it.esp != null }
    val both = list.count { it.esp != null && it.track != null }
    var text = if (list.size == 1) tr("Delete \"${list[0].label()}\"?", "\"${list[0].label()}\" loeschen?")
               else tr("Delete ${list.size} rides?", "${list.size} Fahrten loeschen?")
    if (nRoute > 0) text += tr("\n\n$nRoute GPS route(s) are deleted from the app.", "\n\n$nRoute GPS-Route(n) werden aus der App geloescht.")
    if (nKart > 0) text += tr("\n\n$nKart ride(s) from the kart are hidden in the app. They stay on the kart; Storage → SHOW HIDDEN brings them back.",
                              "\n\n$nKart Fahrt(en) vom Kart werden in der App ausgeblendet. Auf dem Kart bleiben sie; Speicher → AUSGEBLENDETE ZEIGEN holt sie zurueck.")
    AlertDialog(
        onDismissRequest = onDismiss,
        text = { Text(text) },
        confirmButton = {
            Row {
                if (both > 0) TextButton(onClick = { onDismiss(); onDelete(true) }) { Text(tr("ONLY ROUTES", "NUR ROUTEN"), color = CText) }
                TextButton(onClick = { onDismiss(); onDelete(false) }) { Text(tr("DELETE", "LOESCHEN"), color = CErr) }
            }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text(tr("CANCEL", "ABBRECHEN")) } },
    )
}

private val EMOJIS = listOf(
    "🏁", "🏆", "⚡", "🔥", "🚀", "🐢",
    "⭐", "❤️", "👍", "👎", "⚠️", "💥",
    "🧪", "🔧", "🔋", "🎥", "👥", "🅿️",
    "☀️", "🌧️", "❄️", "🌙", "🏠", "⛰️",
)

/** Emoji in front of the ride name (only in the app; the kart keeps the plain name). */
@Composable
fun EmojiDialog(list: List<RideItem>, onPick: (String) -> Unit, onDismiss: () -> Unit) {
    val same = list.map { it.emoji }.distinct().singleOrNull() ?: ""
    var cur by remember { mutableStateOf(same) }
    var own by remember { mutableStateOf(if (same.isNotEmpty() && same !in EMOJIS) same else "") }
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(if (list.size == 1) tr("Emoji for this ride", "Emoji fuer diese Fahrt") else tr("Emoji for ${list.size} rides", "Emoji fuer ${list.size} Fahrten"), fontSize = 16.sp) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                EMOJIS.chunked(6).forEach { row ->
                    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        row.forEach { e ->
                            val on = cur == e
                            Box(
                                Modifier.size(42.dp).background(if (on) CAccent.copy(alpha = 0.18f) else Color.Transparent, Sharp)
                                    .border(1.dp, if (on) CAccent else Color.Transparent, Sharp)
                                    .clickable { cur = e; own = "" },
                                contentAlignment = Alignment.Center,
                            ) { Text(e, fontSize = 22.sp) }
                        }
                    }
                }
                Spacer(Modifier.height(8.dp))
                OutlinedTextField(
                    value = own, onValueChange = { v -> if (v.length <= 12) { own = v; cur = v.trim() } }, singleLine = true,
                    label = { Text(tr("Or your own (keyboard)", "Oder eigenes (Tastatur)")) },
                    textStyle = TextStyle(fontSize = 18.sp, color = CText), modifier = Modifier.fillMaxWidth(),
                )
                Hint(tr("Only in the app - the kart and the web page keep the plain name.", "Nur in der App - Kart und Webseite behalten den Namen ohne Emoji."))
            }
        },
        confirmButton = {
            Row {
                TextButton(onClick = { onDismiss(); onPick("") }) { Text(tr("REMOVE", "ENTFERNEN"), color = CText) }
                TextButton(onClick = { onDismiss(); onPick(cur) }, enabled = cur.isNotEmpty()) {
                    Text(tr("SET", "SETZEN"), color = if (cur.isNotEmpty()) CAccent else CMuted)
                }
            }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text(tr("CANCEL", "ABBRECHEN")) } },
    )
}

/** Join rides with a route into one, in an order you choose. */
@Composable
fun MergeDialog(list: List<RideItem>, onMerge: (List<RideItem>, String, Boolean) -> Unit, onDismiss: () -> Unit) {
    val usable = remember(list) { list.filter { it.hasRoute }.sortedBy { it.start } }
    val order = remember(list) { mutableStateListOf<RideItem>().apply { addAll(usable) } }
    var name by remember(list) { mutableStateOf(usable.firstOrNull { it.name.isNotEmpty() }?.name ?: "") }
    var delParts by remember { mutableStateOf(false) }
    val skipped = list.size - usable.size
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(tr("Join ${order.size} rides", "${order.size} Fahrten verbinden"), fontSize = 16.sp) },
        text = {
            Column(Modifier.heightIn(max = 460.dp).verticalScroll(rememberScrollState())) {
                Hint(tr("Order of the parts (▲ ▼ moves a ride):", "Reihenfolge der Teile (▲ ▼ verschiebt eine Fahrt):"))
                order.forEachIndexed { i, r ->
                    Row(
                        Modifier.fillMaxWidth().padding(vertical = 2.dp).background(CSurface2, Sharp).padding(start = 8.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text("${i + 1}", color = CAccent, fontSize = 14.sp, fontFamily = Mono, fontWeight = FontWeight.Bold, modifier = Modifier.width(22.dp))
                        Column(Modifier.weight(1f)) {
                            Text(r.label(), color = CText, fontSize = 12.sp, fontFamily = Mono, maxLines = 1)
                            Text("${date(r.start)} · ${f2(r.distM / 1000.0)} km · ${dur(r.durS)}", color = CMuted, fontSize = 10.sp, fontFamily = Mono, maxLines = 1)
                        }
                        TextButton(onClick = { val t = order[i]; order[i] = order[i - 1]; order[i - 1] = t }, enabled = i > 0,
                                   contentPadding = PaddingValues(0.dp), modifier = Modifier.width(40.dp)) {
                            Text("▲", color = if (i > 0) CText else CBorder, fontSize = 14.sp)
                        }
                        TextButton(onClick = { val t = order[i]; order[i] = order[i + 1]; order[i + 1] = t }, enabled = i < order.size - 1,
                                   contentPadding = PaddingValues(0.dp), modifier = Modifier.width(40.dp)) {
                            Text("▼", color = if (i < order.size - 1) CText else CBorder, fontSize = 14.sp)
                        }
                    }
                }
                val track = order.mapNotNull { it.track }
                Text(
                    tr("Together: ", "Zusammen: ") + "${f2(track.sumOf { it.distM } / 1000.0)} km · ${dur(track.sumOf { it.durS })}",
                    color = CText, fontSize = 12.sp, fontFamily = Mono, modifier = Modifier.padding(top = 6.dp)
                )
                if (skipped > 0) Hint(tr("$skipped selected ride(s) without a GPS route are left out.", "$skipped gewaehlte Fahrt(en) ohne GPS-Route bleiben aussen vor."))
                Spacer(Modifier.height(8.dp))
                OutlinedTextField(
                    value = name, onValueChange = { if (it.length <= 40) name = it }, singleLine = true,
                    label = { Text(tr("Name of the new ride", "Name der neuen Fahrt")) },
                    textStyle = TextStyle(fontSize = 15.sp, color = CText), modifier = Modifier.fillMaxWidth(),
                )
                CheckRow(tr("Delete the single rides afterwards", "Einzelne Fahrten danach loeschen"), delParts, { delParts = it })
                Hint(tr("The new ride exists only in the app. Between the parts the map draws no line (a pause).",
                        "Die neue Fahrt gibt es nur in der App. Zwischen den Teilen zeichnet die Karte keine Linie (eine Pause)."))
            }
        },
        confirmButton = {
            TextButton(onClick = { onDismiss(); onMerge(order.toList(), name.trim(), delParts) }, enabled = order.size >= 2) {
                Text(tr("JOIN", "VERBINDEN"), color = if (order.size >= 2) CAccent else CMuted)
            }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text(tr("CANCEL", "ABBRECHEN")) } },
    )
}

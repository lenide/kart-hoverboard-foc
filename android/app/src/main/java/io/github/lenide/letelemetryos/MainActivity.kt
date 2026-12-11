package io.github.lenide.letelemetryos

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.content.Intent
import android.content.pm.PackageManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.ActivityResultLauncher
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.width
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Bluetooth
import androidx.compose.material.icons.filled.BluetoothConnected
import androidx.compose.material.icons.automirrored.filled.BluetoothSearching
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.Speed
import androidx.compose.material.icons.filled.Terminal
import androidx.compose.material.icons.filled.Timeline
import androidx.compose.material.icons.filled.Tune
import androidx.compose.material3.Icon
import androidx.compose.material3.NavigationBar
import androidx.compose.material3.NavigationBarItem
import androidx.compose.material3.NavigationBarItemDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import org.json.JSONObject

class MainActivity : ComponentActivity() {
    val model = KartModel()
    private lateinit var ble: BleLink
    var linkState by mutableStateOf(BleLink.State.IDLE)
    var linkMsg by mutableStateOf("Nicht verbunden")
    val found = mutableStateListOf<BleLink.Found>()
    var selectNewProfile = false
    var importConfirm by mutableStateOf<String?>(null)     // text of the confirmation dialog
    val appVersion: String by lazy {
        try { packageManager.getPackageInfo(packageName, 0).versionName ?: "?" } catch (_: Exception) { "?" }
    }

    private var pendingSave: String? = null
    private var pendingImport: JSONObject? = null
    private var importProfOnly = false
    private lateinit var saveDoc: ActivityResultLauncher<String>
    private lateinit var openDoc: ActivityResultLauncher<Array<String>>
    private lateinit var askPerms: ActivityResultLauncher<Array<String>>
    private val prefs by lazy { getSharedPreferences("letelemetryos", MODE_PRIVATE) }
    private val ticker = Handler(Looper.getMainLooper())

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        ble = BleLink(
            this,
            onLine = { model.handle(it) },
            onState = { s, msg -> onLink(s, msg) },
            onFound = { f -> if (found.none { it.address == f.address }) found.add(f) },
        )
        saveDoc = registerForActivityResult(ActivityResultContracts.CreateDocument("application/json")) { uri ->
            val t = pendingSave
            pendingSave = null
            if (uri != null && t != null) writeUri(uri, t)
        }
        openDoc = registerForActivityResult(ActivityResultContracts.OpenDocument()) { uri -> if (uri != null) readImport(uri) }
        askPerms = registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { res ->
            if (res.values.all { it }) scan() else toast("Ohne Bluetooth-Berechtigung kann die App das Kart nicht finden.")
        }
        setContent { AppTheme { App(this) } }
        tick()
        // reconnect to the last kart automatically
        prefs.getString("last", null)?.let { last -> if (hasPerms() && ble.bluetoothOn) connect(last) }
    }

    override fun onDestroy() {
        ticker.removeCallbacksAndMessages(null)
        ble.disconnect()
        super.onDestroy()
    }

    private fun tick() {
        model.sampleLive()
        ticker.postDelayed({ tick() }, 1000)
    }

    private fun onLink(s: BleLink.State, msg: String) {
        linkState = s
        linkMsg = msg
        if (s == BleLink.State.CONNECTED) {
            found.clear()
            model.reset()
            val tz = java.util.TimeZone.getDefault().getOffset(System.currentTimeMillis()) / 60000
            send("TIME:${System.currentTimeMillis() / 1000},$tz")
            send("GET_CFG")
            send("LOG_GET")
            send("RIDES_GET")
        }
    }

    // ---------------- Bluetooth ----------------
    private fun neededPerms(): Array<String> =
        if (Build.VERSION.SDK_INT >= 31) arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        else arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)

    private fun hasPerms(): Boolean = neededPerms().all { ContextCompat.checkSelfPermission(this, it) == PackageManager.PERMISSION_GRANTED }

    @SuppressLint("MissingPermission")   // checked by hasPerms() right above the call
    fun scan() {
        if (!hasPerms()) { askPerms.launch(neededPerms()); return }
        if (!ble.bluetoothOn) {
            try {
                startActivity(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE))
            } catch (_: Exception) { toast("Bitte Bluetooth einschalten") }
            return
        }
        found.clear()
        ble.startScan()
    }

    fun connect(address: String) {
        prefs.edit().putString("last", address).apply()
        ble.connect(address)
    }

    fun disconnect() {
        prefs.edit().remove("last").apply()
        ble.disconnect()
    }

    fun send(cmd: String): Boolean {
        val ok = ble.send(cmd)
        if (!ok && linkState != BleLink.State.CONNECTING) toast("Nicht verbunden")
        return ok
    }

    // ---------------- files ----------------
    fun saveFile(name: String, text: String) {
        pendingSave = text
        saveDoc.launch(name)
    }

    private fun writeUri(uri: Uri, text: String) {
        try {
            contentResolver.openOutputStream(uri)?.use { it.write(text.toByteArray(Charsets.UTF_8)) }
            toast("Gespeichert")
        } catch (e: Exception) { toast("Speichern fehlgeschlagen: ${e.message}") }
    }

    fun pickImport(profilesOnly: Boolean) {
        importProfOnly = profilesOnly
        openDoc.launch(arrayOf("application/json", "text/plain", "application/octet-stream"))
    }

    private fun readImport(uri: Uri) {
        val o = try {
            JSONObject(contentResolver.openInputStream(uri)?.bufferedReader()?.use { it.readText() } ?: "")
        } catch (_: Exception) { toast("Keine gueltige JSON-Datei"); return }
        val app = o.optString("app")
        if (app != "LeTelemetryOS" && app != "KART OS") { toast("Das ist keine LeTelemetryOS-Datei"); return }
        pendingImport = o
        val profiles = o.optJSONArray("profiles")?.length() ?: 0
        importConfirm = if (importProfOnly || o.optString("kind") == "profile") {
            if (profiles == 0) { toast("Die Datei enthaelt keine Profile"); return }
            "$profiles Profil(e) zur Bibliothek hinzufuegen?"
        } else {
            "ALLE Einstellungen und Profile durch diese Datei ersetzen?"
        }
    }

    fun confirmImport() {
        val o = pendingImport ?: return
        pendingImport = null
        if (importProfOnly || o.optString("kind") == "profile") {
            selectNewProfile = true
            send("PROF_IMPORT:" + JSONObject().put("profiles", o.getJSONArray("profiles")).toString())
        } else {
            send("IMPORT:$o")
        }
    }

    fun toast(t: String) = Toast.makeText(this, t, Toast.LENGTH_SHORT).show()
}

private data class Tab(val title: String, val icon: ImageVector)

private val TABS = listOf(
    Tab("Live", Icons.Filled.Speed),
    Tab("Profile", Icons.Filled.Tune),
    Tab("Setup", Icons.Filled.Settings),
    Tab("Fahrten", Icons.Filled.Timeline),
    Tab("Konsole", Icons.Filled.Terminal),
)

@Composable
fun App(a: MainActivity) {
    var tab by remember { mutableIntStateOf(0) }
    Column(Modifier.fillMaxSize().background(CBg).safeDrawingPadding()) {
        ConnectBar(a)
        Box(Modifier.weight(1f).fillMaxWidth()) {
            when (tab) {
                0 -> LiveScreen(a)
                1 -> ProfilesScreen(a)
                2 -> SetupScreen(a)
                3 -> RidesScreen(a)
                else -> ConsoleScreen(a)
            }
        }
        NavigationBar(containerColor = CSurface) {
            TABS.forEachIndexed { i, t ->
                NavigationBarItem(
                    selected = tab == i, onClick = { tab = i },
                    icon = { Icon(t.icon, contentDescription = t.title) },
                    label = { Text(t.title, fontSize = 11.sp) },
                    colors = NavigationBarItemDefaults.colors(selectedIconColor = CAccent, selectedTextColor = CAccent, indicatorColor = CSurface2),
                )
            }
        }
    }
    a.importConfirm?.let { q -> Confirm(q, { a.confirmImport() }, { a.importConfirm = null }) }
}

@Composable
private fun ConnectBar(a: MainActivity) {
    val st = a.linkState
    Column(Modifier.fillMaxWidth().background(CSurface).padding(horizontal = 12.dp, vertical = 8.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Icon(
                when (st) {
                    BleLink.State.CONNECTED -> Icons.Filled.BluetoothConnected
                    BleLink.State.SCANNING -> Icons.AutoMirrored.Filled.BluetoothSearching
                    else -> Icons.Filled.Bluetooth
                },
                contentDescription = null, tint = if (st == BleLink.State.CONNECTED) COk else CMuted,
            )
            Spacer(Modifier.width(8.dp))
            Column(Modifier.weight(1f)) {
                Text("LeTelemetryOS", color = CAccent, fontWeight = FontWeight.Bold, fontSize = 14.sp)
                Text(a.linkMsg, color = CMuted, fontSize = 11.sp)
            }
            if (st == BleLink.State.IDLE || st == BleLink.State.SCANNING) {
                OutlinedButton(onClick = { a.scan() }) { Text(if (st == BleLink.State.SCANNING) "SUCHE ..." else "VERBINDEN", fontSize = 12.sp, color = CText) }
            } else {
                OutlinedButton(onClick = { a.disconnect() }) { Text("TRENNEN", fontSize = 12.sp, color = CText) }
            }
        }
        if (st != BleLink.State.CONNECTED) {
            a.found.forEach { f ->
                Row(
                    Modifier.fillMaxWidth().clickable { a.connect(f.address) }.padding(vertical = 8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(f.name, color = CText, fontSize = 14.sp, modifier = Modifier.weight(1f))
                    Text("${f.rssi} dBm  ${f.address}", color = CMuted, fontSize = 11.sp, fontFamily = Mono)
                }
            }
        }
    }
}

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
import androidx.compose.material.icons.automirrored.filled.BluetoothSearching
import androidx.compose.material.icons.filled.Bluetooth
import androidx.compose.material.icons.filled.BluetoothConnected
import androidx.compose.material.icons.filled.Gamepad
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.Speed
import androidx.compose.material.icons.filled.Terminal
import androidx.compose.material.icons.filled.Timeline
import androidx.compose.material.icons.filled.Tune
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.NavigationBar
import androidx.compose.material3.NavigationBarItem
import androidx.compose.material3.NavigationBarItemDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.ui.graphics.Color
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import org.json.JSONObject

class MainActivity : ComponentActivity() {
    val model = KartModel()
    private lateinit var ble: BleLink
    var linkState by mutableStateOf(BleLink.State.IDLE)
    var linkMsg by mutableStateOf("")
    var paused by mutableStateOf(false)                     // app in the background: no driving commands
    var devUnlocked by mutableStateOf(false)                // developer options shown in Setup (stored in the app)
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
        Lang.de = prefs.getString("lang", "en") == "de"
        devUnlocked = prefs.getBoolean("dev", false)
        linkMsg = tr("Not connected", "Nicht verbunden")
        ble = BleLink(
            this,
            onLine = { model.handle(it) },
            onState = { s, msg -> onLink(s, msg) },
            onFound = { f ->
                val i = found.indexOfFirst { it.address == f.address }
                if (i < 0) found.add(f) else found[i] = f                  // keep the signal strength current
                // The first kart found is connected right away - before, the list only waited for a tap,
                // and nothing said so ("I see dBm and the MAC, then nothing happens").
                if (i < 0 && linkState == BleLink.State.SCANNING && f.name == "LeTelemetryOS") connect(f.address)
            },
        )
        saveDoc = registerForActivityResult(ActivityResultContracts.CreateDocument("application/json")) { uri ->
            val t = pendingSave
            pendingSave = null
            if (uri != null && t != null) writeUri(uri, t)
        }
        openDoc = registerForActivityResult(ActivityResultContracts.OpenDocument()) { uri -> if (uri != null) readImport(uri) }
        askPerms = registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { res ->
            if (res.values.all { it }) scan()
            else toast(tr("Without the Bluetooth permission the app cannot find the kart.", "Ohne Bluetooth-Berechtigung kann die App das Kart nicht finden."))
        }
        setContent { AppTheme { App(this) } }
        tick()
        // reconnect to the last kart automatically
        prefs.getString("last", null)?.let { last -> if (hasPerms() && ble.bluetoothOn) connect(last) }
    }

    override fun onPause() {
        paused = true
        ble.send("DRV:0,0,0")            // never keep driving from the background
        super.onPause()
    }

    override fun onResume() {
        super.onResume()
        paused = false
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
        if (msg != linkMsg) {                // every connection step in the console - that is what to report when it fails
            val t = java.text.SimpleDateFormat("HH:mm:ss", java.util.Locale.US).format(java.util.Date())
            model.addLog("$t BT: $msg")
        }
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
            } catch (_: Exception) { toast(tr("Please switch Bluetooth on", "Bitte Bluetooth einschalten")) }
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
        ble.send("DRV:0,0,0")
        prefs.edit().remove("last").apply()
        ble.disconnect()
    }

    fun send(cmd: String): Boolean {
        val ok = ble.send(cmd)
        if (!ok && linkState != BleLink.State.CONNECTING) toast(tr("Not connected", "Nicht verbunden"))
        return ok
    }

    /** Send without a toast (driving heartbeat). Drive commands are dropped while the app is in the background. */
    fun sendQuiet(cmd: String): Boolean {
        if (paused && cmd.startsWith("DRV:1")) return false
        return ble.send(cmd)
    }

    fun bleQueued(): Int = ble.queued

    fun setLanguage(de: Boolean) {
        Lang.de = de
        prefs.edit().putString("lang", if (de) "de" else "en").apply()
    }

    fun unlockDev(on: Boolean) {
        devUnlocked = on
        prefs.edit().putBoolean("dev", on).apply()
    }

    // ---------------- files ----------------
    fun saveFile(name: String, text: String) {
        pendingSave = text
        saveDoc.launch(name)
    }

    private fun writeUri(uri: Uri, text: String) {
        try {
            contentResolver.openOutputStream(uri)?.use { it.write(text.toByteArray(Charsets.UTF_8)) }
            toast(tr("Saved", "Gespeichert"))
        } catch (e: Exception) { toast(tr("Saving failed: ", "Speichern fehlgeschlagen: ") + e.message) }
    }

    fun pickImport(profilesOnly: Boolean) {
        importProfOnly = profilesOnly
        openDoc.launch(arrayOf("application/json", "text/plain", "application/octet-stream"))
    }

    private fun readImport(uri: Uri) {
        val o = try {
            JSONObject(contentResolver.openInputStream(uri)?.bufferedReader()?.use { it.readText() } ?: "")
        } catch (_: Exception) { toast(tr("Not a valid JSON file", "Keine gueltige JSON-Datei")); return }
        val app = o.optString("app")
        if (app != "LeTelemetryOS" && app != "KART OS") { toast(tr("This is not a LeTelemetryOS file", "Das ist keine LeTelemetryOS-Datei")); return }
        pendingImport = o
        val profiles = o.optJSONArray("profiles")?.length() ?: 0
        importConfirm = if (importProfOnly || o.optString("kind") == "profile") {
            if (profiles == 0) { toast(tr("The file contains no profiles", "Die Datei enthaelt keine Profile")); return }
            tr("Add $profiles profile(s) to the library?", "$profiles Profil(e) zur Bibliothek hinzufuegen?")
        } else {
            tr("Replace ALL settings and profiles with this file?", "ALLE Einstellungen und Profile durch diese Datei ersetzen?")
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

private enum class Tab { LIVE, DRIVE, PROFILES, SETUP, RIDES, CONSOLE }

@Composable
fun App(a: MainActivity) {
    var tab by remember { mutableStateOf(Tab.LIVE) }
    // The DRIVE tab exists only with the developer options unlocked in the app AND phone driving allowed on the kart
    val showDrive = a.devUnlocked && a.model.devDrive && a.linkState == BleLink.State.CONNECTED
    if (tab == Tab.DRIVE && !showDrive) tab = Tab.LIVE
    val tabs = buildList {
        add(Triple(Tab.LIVE, "Live", Icons.Filled.Speed))
        if (showDrive) add(Triple(Tab.DRIVE, tr("Drive", "Fahren"), Icons.Filled.Gamepad))
        add(Triple(Tab.PROFILES, tr("Profiles", "Profile"), Icons.Filled.Tune))
        add(Triple(Tab.SETUP, "Setup", Icons.Filled.Settings))
        add(Triple(Tab.RIDES, tr("Rides", "Fahrten"), Icons.Filled.Timeline))
        add(Triple(Tab.CONSOLE, tr("Console", "Konsole"), Icons.Filled.Terminal))
    }
    Column(Modifier.fillMaxSize().background(CBg).safeDrawingPadding()) {
        ConnectBar(a)
        Box(Modifier.weight(1f).fillMaxWidth()) {
            when (tab) {
                Tab.LIVE -> LiveScreen(a)
                Tab.DRIVE -> DriveScreen(a)
                Tab.PROFILES -> ProfilesScreen(a)
                Tab.SETUP -> SetupScreen(a)
                Tab.RIDES -> RidesScreen(a)
                Tab.CONSOLE -> ConsoleScreen(a)
            }
        }
        NavigationBar(containerColor = CSurface) {
            tabs.forEach { (t, title, icon) ->
                NavigationBarItem(
                    selected = tab == t, onClick = { tab = t },
                    icon = { Icon(icon, contentDescription = title) },
                    label = { Text(title, fontSize = 11.sp, maxLines = 1) },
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
                OutlinedButton(onClick = { a.scan() }) {
                    Text(if (st == BleLink.State.SCANNING) tr("SEARCHING ...", "SUCHE ...") else tr("CONNECT", "VERBINDEN"), fontSize = 12.sp, color = CText)
                }
            } else {
                OutlinedButton(onClick = { a.disconnect() }) { Text(tr("DISCONNECT", "TRENNEN"), fontSize = 12.sp, color = CText) }
            }
        }
        if (st == BleLink.State.IDLE || st == BleLink.State.SCANNING) {
            a.found.forEach { f ->
                Row(
                    Modifier.fillMaxWidth().clickable { a.connect(f.address) }.padding(vertical = 6.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(Modifier.weight(1f)) {
                        Text(f.name, color = CText, fontSize = 14.sp)
                        Text("${f.rssi} dBm  ${f.address}", color = CMuted, fontSize = 11.sp, fontFamily = Mono)
                    }
                    Button(onClick = { a.connect(f.address) }, colors = ButtonDefaults.buttonColors(containerColor = CAccent, contentColor = Color(0xFF111111))) {
                        Text(tr("CONNECT", "VERBINDEN"), fontSize = 12.sp)
                    }
                }
            }
        }
        if (st == BleLink.State.CONNECTING) {
            LinearProgressIndicator(Modifier.fillMaxWidth().padding(top = 6.dp), color = CAccent, trackColor = CSurface2)
        }
    }
}

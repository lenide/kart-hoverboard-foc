package io.github.lenide.letelemetryos

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.ParcelUuid
import java.io.ByteArrayOutputStream
import java.util.UUID

/**
 * Bluetooth LE link to the ESP32 (Nordic UART Service).
 * One message = one UTF-8 text line ending with '\n', in both directions - the same text protocol as the
 * WebSocket of the web page. All callbacks are delivered on the main thread.
 */
@SuppressLint("MissingPermission")   // permissions are requested by MainActivity before any call
class BleLink(
    private val ctx: Context,
    private val onLine: (String) -> Unit,
    private val onState: (State, String) -> Unit,
    private val onFound: (Found) -> Unit,
) {
    enum class State { IDLE, SCANNING, CONNECTING, CONNECTED }

    data class Found(val name: String, val address: String, val rssi: Int)

    companion object {
        val NUS: UUID = UUID.fromString("6e400001-b5a3-f393-e0a9-e50e24dcca9e")
        val RX: UUID = UUID.fromString("6e400002-b5a3-f393-e0a9-e50e24dcca9e")   // app -> ESP
        val TX: UUID = UUID.fromString("6e400003-b5a3-f393-e0a9-e50e24dcca9e")   // ESP -> app
        val CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")
        private const val SCAN_MS = 10_000L
    }

    private val main = Handler(Looper.getMainLooper())
    private val manager = ctx.getSystemService(BluetoothManager::class.java)
    private var gatt: BluetoothGatt? = null
    private var rxChar: BluetoothGattCharacteristic? = null
    private var mtu = 23
    private var state = State.IDLE
    private var wantAddress: String? = null       // reconnect target after an unwanted disconnect
    private val inBuf = ByteArrayOutputStream()
    private val outQ = ArrayDeque<ByteArray>()
    private var writing = false

    val bluetoothOn: Boolean get() = manager?.adapter?.isEnabled == true

    /** Pieces still waiting to be written (driving: skip a command instead of queueing stale ones). */
    val queued: Int get() = outQ.size + (if (writing) 1 else 0)

    private fun setState(s: State, msg: String) {
        state = s
        main.post { onState(s, msg) }
    }

    // ---------------- scan ----------------
    private val scanCb = object : ScanCallback() {
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            val name = result.scanRecord?.deviceName ?: result.device.name ?: "?"
            val f = Found(name, result.device.address, result.rssi)
            main.post { onFound(f) }
        }

        override fun onScanFailed(errorCode: Int) {
            setState(State.IDLE, tr("Scan failed (code $errorCode)", "Scan fehlgeschlagen (Code $errorCode)"))
        }
    }

    fun startScan() {
        val scanner = manager?.adapter?.bluetoothLeScanner ?: run {
            setState(State.IDLE, tr("Bluetooth is off", "Bluetooth ist aus")); return
        }
        stopScan()
        // Two filters (either one matches): the service UUID, and the name. Firmware 5.1.0 put the UUID into
        // the scan response, where many phones do not match UUID filters - the name filter still finds it.
        val filters = listOf(
            ScanFilter.Builder().setServiceUuid(ParcelUuid(NUS)).build(),
            ScanFilter.Builder().setDeviceName("LeTelemetryOS").build(),
        )
        val settings = ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build()
        scanner.startScan(filters, settings, scanCb)
        setState(State.SCANNING, tr("Searching for LeTelemetryOS ...", "Suche LeTelemetryOS ..."))
        main.postDelayed({ if (state == State.SCANNING) { stopScan(); setState(State.IDLE, tr("Search finished", "Suche beendet")) } }, SCAN_MS)
    }

    fun stopScan() {
        try { manager?.adapter?.bluetoothLeScanner?.stopScan(scanCb) } catch (_: Exception) { }
    }

    // ---------------- connection ----------------
    // Each step has a watchdog: a phone that silently hangs in a step (common with GATT error 133) is closed and
    // the whole connection is tried again, and the status line says which step failed - that is what to report.
    private var attempt = 0
    private var step = 0                          // increases with every step; a watchdog only fires for its own step
    private var noServiceCount = 0

    fun connect(address: String) {
        stopScan()
        closeGatt()
        wantAddress = address
        attempt++
        val dev: BluetoothDevice = manager?.adapter?.getRemoteDevice(address) ?: return
        setState(State.CONNECTING, tr("Connecting ... (attempt $attempt)", "Verbinde ... (Versuch $attempt)"))
        // a short pause after the scan: many phones fail with error 133 if the connection starts while scanning stops
        // From the 3rd attempt on: autoConnect = true. Android then waits in the background until it sees the
        // kart advertising and connects at that moment - slower, but it gets past the error-133 streaks that a
        // direct connect runs into on many phones.
        val auto = attempt >= 3
        main.postDelayed({
            if (wantAddress != address) return@postDelayed
            gatt = dev.connectGatt(ctx, auto, gattCb, BluetoothDevice.TRANSPORT_LE)
            watchdog(if (auto) 25_000 else 12_000, tr("no answer from the kart", "keine Antwort vom Kart"))
        }, 400)
    }

    fun disconnect() {
        wantAddress = null
        attempt = 0
        closeGatt()
        setState(State.IDLE, tr("Disconnected", "Getrennt"))
    }

    private fun closeGatt() {
        main.removeCallbacksAndMessages(null)
        step++
        gatt?.let { try { it.disconnect(); it.close() } catch (_: Exception) { } }
        gatt = null
        rxChar = null
        outQ.clear()
        writing = false
        inBuf.reset()
        mtu = 23
    }

    /** Arms a timeout for the current step; a later step (or closeGatt) makes it harmless. */
    private fun watchdog(ms: Long, what: String) {
        val my = ++step
        main.postDelayed({ if (step == my && state == State.CONNECTING) retry(what) }, ms)
    }

    private fun retry(why: String) {
        val again = wantAddress
        closeGatt()
        if (again == null) { setState(State.IDLE, tr("Disconnected", "Getrennt")); return }
        setState(State.CONNECTING, tr("Failed: $why - trying again ...", "Fehlgeschlagen: $why - neuer Versuch ..."))
        main.postDelayed({ if (wantAddress == again) connect(again) }, 1500)
    }

    /** Clears Android's cached service list of this device (hidden API; harmless if missing). */
    private fun refreshCache(g: BluetoothGatt) {
        try { g.javaClass.getMethod("refresh").invoke(g) } catch (_: Exception) { }
    }

    private fun discover(g: BluetoothGatt) {
        setState(State.CONNECTING, tr("Reading services ...", "Lese Dienste ..."))
        watchdog(10_000, tr("service discovery", "Diensterkennung"))
        if (!g.discoverServices()) retry(tr("service discovery did not start", "Diensterkennung startet nicht"))
    }

    private val gattCb = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            main.post {
                if (g != gatt) return@post                         // an old, already closed connection
                if (newState == BluetoothProfile.STATE_CONNECTED && status == BluetoothGatt.GATT_SUCCESS) {
                    setState(State.CONNECTING, tr("Connected - setting up ...", "Verbunden - richte ein ..."))
                    val my = ++step
                    main.postDelayed({ if (step == my && !g.requestMtu(247)) discover(g) }, 300)
                    main.postDelayed({ if (step == my) discover(g) }, 3_000)   // no MTU answer: go on with 23 bytes
                } else if (state == State.CONNECTED) {
                    attempt = 0
                    retry(tr("connection lost (code $status)", "Verbindung verloren (Code $status)"))
                } else {
                    retry(tr("connection refused (code $status)", "Verbindung abgelehnt (Code $status)"))
                }
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, newMtu: Int, status: Int) {
            main.post {
                if (g != gatt) return@post
                mtu = if (status == BluetoothGatt.GATT_SUCCESS) newMtu else 23
                discover(g)
            }
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            main.post {
                if (g != gatt) return@post
                val svc = g.getService(NUS)
                val tx = svc?.getCharacteristic(TX)
                rxChar = svc?.getCharacteristic(RX)
                if (tx == null || rxChar == null) {
                    noServiceCount++
                    refreshCache(g)                                // maybe an outdated cached service list
                    if (noServiceCount >= 3) {
                        noServiceCount = 0
                        val msg = tr("No LeTelemetryOS service found (code $status)", "Kein LeTelemetryOS-Dienst gefunden (Code $status)")
                        wantAddress = null; attempt = 0; closeGatt(); setState(State.IDLE, msg)
                    } else {
                        retry(tr("service not found (code $status)", "Dienst nicht gefunden (Code $status)"))
                    }
                    return@post
                }
                noServiceCount = 0
                setState(State.CONNECTING, tr("Subscribing ...", "Melde an ..."))
                watchdog(5_000, tr("notifications", "Benachrichtigungen"))
                g.setCharacteristicNotification(tx, true)
                val d = tx.getDescriptor(CCCD) ?: run { retry("CCCD"); return@post }
                if (Build.VERSION.SDK_INT >= 33) {
                    g.writeDescriptor(d, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)
                } else {
                    @Suppress("DEPRECATION")
                    d.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                    @Suppress("DEPRECATION")
                    g.writeDescriptor(d)
                }
            }
        }

        override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, status: Int) {
            main.post {
                if (g != gatt || d.uuid != CCCD) return@post
                if (status != BluetoothGatt.GATT_SUCCESS) { retry(tr("subscribe (code $status)", "Anmelden (Code $status)")); return@post }
                step++                                             // disarms the last watchdog
                attempt = 0
                // fast connection interval: telemetry + log + ride lists fit through; the phone asks, not the ESP
                try { g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH) } catch (_: Exception) { }
                setState(State.CONNECTED, tr("Connected (MTU $mtu)", "Verbunden (MTU $mtu)"))
            }
        }
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray) {
            receive(value)
        }

        @Deprecated("Android < 13")
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic) {
            @Suppress("DEPRECATION")
            if (Build.VERSION.SDK_INT < 33) receive(c.value ?: return)
        }

        override fun onCharacteristicWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, status: Int) {
            main.post { writing = false; pump() }
        }
    }

    // Notifications are pieces of lines: collect bytes, hand over complete lines
    private fun receive(value: ByteArray) {
        val lines = ArrayList<String>()
        synchronized(inBuf) {
            for (b in value) {
                if (b == '\n'.code.toByte()) {
                    if (inBuf.size() > 0) lines.add(inBuf.toString(Charsets.UTF_8.name()))
                    inBuf.reset()
                } else if (inBuf.size() < 65536) {
                    inBuf.write(b.toInt())
                }
            }
        }
        if (lines.isNotEmpty()) main.post { lines.forEach(onLine) }
    }

    // ---------------- sending ----------------
    /** Sends one command line; long lines are split into (MTU - 3) byte writes, sent one after another. */
    fun send(line: String): Boolean {
        if (state != State.CONNECTED || rxChar == null) return false
        val bytes = (line + "\n").toByteArray(Charsets.UTF_8)
        val chunk = (mtu - 3).coerceAtLeast(20)
        var i = 0
        while (i < bytes.size) {
            val n = minOf(chunk, bytes.size - i)
            outQ.addLast(bytes.copyOfRange(i, i + n))
            i += n
        }
        pump()
        return true
    }

    private fun pump() {
        if (writing) return
        val g = gatt ?: return
        val c = rxChar ?: return
        val data = outQ.removeFirstOrNull() ?: return
        writing = true
        val ok = if (Build.VERSION.SDK_INT >= 33) {
            g.writeCharacteristic(c, data, BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT) == BluetoothGatt.GATT_SUCCESS
        } else {
            @Suppress("DEPRECATION")
            c.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
            @Suppress("DEPRECATION")
            c.value = data
            @Suppress("DEPRECATION")
            g.writeCharacteristic(c)
        }
        if (!ok) {                       // stack busy: try the same piece again shortly
            outQ.addFirst(data)
            writing = false
            main.postDelayed({ pump() }, 30)
        }
    }
}

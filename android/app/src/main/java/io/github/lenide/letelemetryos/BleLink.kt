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
    fun connect(address: String) {
        stopScan()
        closeGatt()
        wantAddress = address
        val dev: BluetoothDevice = manager?.adapter?.getRemoteDevice(address) ?: return
        setState(State.CONNECTING, tr("Connecting ...", "Verbinde ..."))
        gatt = dev.connectGatt(ctx, false, gattCb, BluetoothDevice.TRANSPORT_LE)
    }

    fun disconnect() {
        wantAddress = null
        closeGatt()
        setState(State.IDLE, tr("Disconnected", "Getrennt"))
    }

    private fun closeGatt() {
        main.removeCallbacksAndMessages(null)
        gatt?.let { try { it.disconnect(); it.close() } catch (_: Exception) { } }
        gatt = null
        rxChar = null
        outQ.clear()
        writing = false
        inBuf.reset()
        mtu = 23
    }

    private val gattCb = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                main.post { g.requestMtu(247) }
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                main.post {
                    val again = wantAddress
                    closeGatt()
                    if (again != null) {
                        setState(State.CONNECTING, tr("Connection lost - reconnecting ...", "Verbindung verloren - verbinde neu ..."))
                        main.postDelayed({ if (wantAddress == again) connect(again) }, 1500)
                    } else {
                        setState(State.IDLE, tr("Disconnected", "Getrennt"))
                    }
                }
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, newMtu: Int, status: Int) {
            mtu = if (status == BluetoothGatt.GATT_SUCCESS) newMtu else 23
            main.post { g.discoverServices() }
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            val svc = g.getService(NUS)
            val tx = svc?.getCharacteristic(TX)
            rxChar = svc?.getCharacteristic(RX)
            if (tx == null || rxChar == null) {
                main.post { setState(State.IDLE, tr("No LeTelemetryOS service found", "Kein LeTelemetryOS-Dienst gefunden")); disconnect() }
                return
            }
            g.setCharacteristicNotification(tx, true)
            val d = tx.getDescriptor(CCCD) ?: return
            if (Build.VERSION.SDK_INT >= 33) {
                g.writeDescriptor(d, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)
            } else {
                @Suppress("DEPRECATION")
                d.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                @Suppress("DEPRECATION")
                g.writeDescriptor(d)
            }
        }

        override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, status: Int) {
            if (d.uuid == CCCD) setState(State.CONNECTED, tr("Connected (MTU $mtu)", "Verbunden (MTU $mtu)"))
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

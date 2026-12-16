package com.example.tricorder

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.BluetoothStatusCodes
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.ParcelUuid
import android.os.SystemClock
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateMapOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import java.util.UUID

data class FoundDevice(
    val name: String,
    val address: String,
    val rssi: Int,
    val device: BluetoothDevice
)

enum class LinkState { IDLE, SCANNING, CONNECTING, CONNECTED, DISCONNECTING, RECONNECTING }

// Scans for the Tricorder, connects, switches on notifications and decodes the data packets. Once it has connected it
// remembers the Tricorder and reconnects by itself whenever the link drops (the Tricorder restarting, going out of range,
// Bluetooth being switched off and on there) and when the app starts, until you press Disconnect.
// The public properties are Compose state: the screens redraw by themselves when they change.
// The app asks for the Bluetooth permissions before calling anything here (see MainActivity), hence the
// SuppressLint for MissingPermission.
@SuppressLint("MissingPermission")
class TricorderBle private constructor(private val appContext: Context) {

    // The Tricorder the app was last connected to, and whether it should keep (re)connecting to it
    private val prefs = appContext.getSharedPreferences("tricorder_link", Context.MODE_PRIVATE)
    var savedName by mutableStateOf(prefs.getString("name", "") ?: "")
        private set
    var savedAddress by mutableStateOf(prefs.getString("address", "") ?: "")
        private set
    private var wantLink = false            // true after a good connection, until the user disconnects
    private var reconnectAttempt = 0        // failed reconnection attempts in a row (sets the pause before the next)

    var linkState by mutableStateOf(LinkState.IDLE)
        private set
    var statusText by mutableStateOf("Ready")
        private set
    var deviceName by mutableStateOf("")
        private set
    var deviceAddress by mutableStateOf("")
        private set
    val found = mutableStateListOf<FoundDevice>()

    var environment by mutableStateOf<EnvironmentData?>(null)
        private set
    var position by mutableStateOf<PositionData?>(null)
        private set
    var deviceInfo by mutableStateOf<DeviceData?>(null)
        private set
    var motion by mutableStateOf<MotionData?>(null)
        private set
    var sound by mutableStateOf<SoundData?>(null)
        private set
    var spectrum by mutableStateOf<SpectrumData?>(null)
        private set
    var light by mutableStateOf<LightData?>(null)               // protocol v16
    var proximity by mutableStateOf<ProximityData?>(null)       // protocol v17
    var survey by mutableStateOf<SurveyData?>(null)             // protocol v18
    var mesh by mutableStateOf<MeshData?>(null)                 // protocol v19
    private val meshAssembler = MeshAssembler()
    var seismo by mutableStateOf<SeismoData?>(null)             // protocol v13
        private set
    // the strongest shake of each of the last 100 packets (5 a second while the Seismometer is open), for the seismograph
    val seismoHistory = mutableStateListOf<Float>()
    // what the data log takes from the seismometer: the strongest shake and the average shaking between two rows
    val seismoLog = SeismoLogAccumulator()

    // The Tricorder's waypoints (protocol v15). The list arrives one entry per packet, round and round, so an entry is null until
    // its packet has come. waypointCount is null until the first packet.
    val waypoints = mutableStateListOf<Waypoint?>()
    var waypointCount by mutableStateOf<Int?>(null)
        private set
    var waypointActive by mutableStateOf(-1)                    // the waypoint being guided to, -1 = none
        private set
    var waypointResultCode by mutableStateOf(0)                 // the result of the last waypoint command ...
        private set
    var waypointResultSerial by mutableStateOf(0)               // ... and a counter that moves each time a new result arrives
        private set
    private var waypointAck: Boolean? = null
    // false when the Tricorder's firmware has no waypoint command channel (older than protocol v15)
    var waypointCommandAvailable by mutableStateOf(false)
        private set

    var fields by mutableStateOf<FieldsData?>(null)
        private set
    var shotStatus by mutableStateOf<ShotStatusData?>(null)
        private set
    var stopwatch by mutableStateOf<StopwatchData?>(null)
        private set
    var countdown by mutableStateOf<CountdownData?>(null)
        private set
    var irReceive by mutableStateOf<IrRxData?>(null)       // protocol v7; null on older firmware
        private set

    // Every frame the IR data view receives while the app is connected, newest last (kept until cleared or the app
    // is closed). The Tricorder reports its latest frame about 5 times a second, so two frames closer together than
    // that show up as one entry with a note.
    val irLog = mutableStateListOf<IrLogEntry>()
    private var irLastCounter = -1

    // When each packet arrived (SystemClock.elapsedRealtime), so that the data log never records an old reading as a new
    // one; and a hook the data logger sets, called each time a position packet arrives (about once a second)
    var envAtMs = 0L
        private set
    var posAtMs = 0L
        private set
    var devAtMs = 0L
        private set
    var motionAtMs = 0L
        private set
    var positionListener: (() -> Unit)? = null

    // SystemClock.elapsedRealtime() when each of these arrived, so the screens can keep a running time ticking
    // smoothly between packets
    var shotStatusAtMs by mutableStateOf(0L)
        private set
    var stopwatchAtMs by mutableStateOf(0L)
        private set
    var countdownAtMs by mutableStateOf(0L)
        private set

    // the shot times (microseconds after the start beep) and the stopwatch laps (milliseconds, total elapsed
    // time at each lap press), rebuilt from the groups of four the Tricorder sends. -1 = not received yet.
    val shotTimesUs = mutableStateListOf<Long>()
    val lapTotalsMs = mutableStateListOf<Long>()

    // the last 30 seconds of the dB level (5 readings a second), for the dB meter's graph
    val soundHistory = mutableStateListOf<Float>()

    // the raw bytes of the latest packets, for the "show raw packets" switch
    var rawEnvironment by mutableStateOf("")
        private set
    var rawPosition by mutableStateOf("")
        private set
    var rawDevice by mutableStateOf("")
        private set
    var rawMotion by mutableStateOf("")
        private set
    var rawSound by mutableStateOf("")
        private set
    var rawSpectrum by mutableStateOf("")
        private set
    val rawExtra = mutableStateMapOf<String, String>()      // FIELDS, SHOT, LIST, STOPWATCH, COUNTDOWN

    // SystemClock.elapsedRealtime() when the last packet arrived (0 = none yet)
    var lastPacketMs by mutableStateOf(0L)
        private set

    // remote control: false when the Tricorder's firmware has no Command characteristic
    var commandAvailable by mutableStateOf(false)
        private set

    // what happened to the last command, in words, for the status readout on the remote screens
    var lastCommandStatus by mutableStateOf("None sent yet")
        private set

    private val mainHandler = Handler(Looper.getMainLooper())
    private var gatt: BluetoothGatt? = null
    private val notifyQueue = ArrayDeque<BluetoothGattCharacteristic>()
    private var commandCharacteristic: BluetoothGattCharacteristic? = null
    private var waypointCommandCharacteristic: BluetoothGattCharacteristic? = null
    private class QueuedCommand(val bytes: ByteArray, val waypoint: Boolean)
    private val commandQueue = ArrayDeque<QueuedCommand>()  // commands waiting to be written, oldest first
    private var commandBusy = false                         // a write is in progress (Android allows one at a time)

    private val adapter: BluetoothAdapter? by lazy {
        (appContext.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager).adapter
    }

    fun isBluetoothOn(): Boolean = adapter?.isEnabled == true

    // ------------------------------------------------------------------ scanning

    private val scanTimeout = Runnable {
        stopScan()
        if (found.isEmpty()) {
            statusText = "Tricorder not found. Is Bluetooth turned on at the Tricorder?"
        }
    }

    private val scanCallback = object : ScanCallback() {
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            handleScanResult(result)
        }

        override fun onBatchScanResults(results: MutableList<ScanResult>) {
            for (r in results) handleScanResult(r)
        }

        override fun onScanFailed(errorCode: Int) {
            mainHandler.post {
                linkState = LinkState.IDLE
                statusText = "Scan failed (error $errorCode)"
            }
        }
    }

    private fun handleScanResult(result: ScanResult) {
        val record = result.scanRecord
        val uuids = record?.serviceUuids
        val hasService = uuids != null && uuids.contains(ParcelUuid(TricorderProtocol.SERVICE_UUID))
        val hasName = record?.deviceName == TricorderProtocol.DEVICE_NAME
        if (!hasService && !hasName) return

        val address = result.device.address
        val name = record?.deviceName ?: result.device.name ?: TricorderProtocol.DEVICE_NAME
        val item = FoundDevice(name, address, result.rssi, result.device)
        val index = found.indexOfFirst { it.address == address }
        if (index >= 0) found[index] = item else found.add(item)
        statusText = "Select your Tricorder"
    }

    fun startScan() {
        val scanner = adapter?.bluetoothLeScanner
        if (scanner == null) {
            statusText = "Bluetooth is off or not available"
            return
        }
        if (linkState == LinkState.SCANNING) return
        if (linkState == LinkState.RECONNECTING) cancelReconnect()          // the user is choosing a Tricorder by hand
        found.clear()
        val settings = ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build()
        scanner.startScan(null, settings, scanCallback)
        linkState = LinkState.SCANNING
        statusText = "Scanning for the Tricorder..."
        mainHandler.postDelayed(scanTimeout, 20000L)
    }

    fun stopScan() {
        mainHandler.removeCallbacks(scanTimeout)
        if (linkState == LinkState.SCANNING) {
            try {
                adapter?.bluetoothLeScanner?.stopScan(scanCallback)
            } catch (e: Exception) {
                // the adapter may have been switched off meanwhile; nothing to stop then
            }
            linkState = LinkState.IDLE
            statusText = if (found.isNotEmpty()) "Select your Tricorder" else "Scan stopped"
        }
    }

    // ------------------------------------------------------------------ connecting

    fun connect(item: FoundDevice) {
        stopScan()
        cancelReconnect()
        clearData()
        clearCommands()
        commandCharacteristic = null
        waypointCommandCharacteristic = null
        commandAvailable = false
        waypointCommandAvailable = false
        lastCommandStatus = "None sent yet"
        deviceName = item.name
        deviceAddress = item.address
        linkState = LinkState.CONNECTING
        statusText = "Connecting to ${item.name}..."
        gatt = item.device.connectGatt(appContext, false, gattCallback, BluetoothDevice.TRANSPORT_LE)
    }

    // 'forget' = the user chose to disconnect: stay disconnected, now and when the app is next started. The app being
    // closed passes false, so that it picks the Tricorder up again next time.
    fun disconnect(forget: Boolean = true) {
        mainHandler.removeCallbacks(scanTimeout)
        mainHandler.removeCallbacks(reconnectRunnable)
        stopScan()
        wantLink = false
        if (forget) prefs.edit().putBoolean("auto", false).apply()
        val g = gatt
        if (g == null) {
            linkState = LinkState.IDLE
            statusText = "Ready"
            return
        }
        linkState = LinkState.DISCONNECTING
        statusText = "Disconnecting..."
        g.disconnect()
        // Normally onConnectionStateChange() reports the disconnection and finishes the job. Some phones never
        // report it, which leaves the link up (the Tricorder keeps showing "LINKED"). So after a moment, close
        // the connection regardless: close() tears the link down at the Bluetooth level.
        mainHandler.postDelayed({
            if (gatt === g) handleDisconnected(g, BluetoothGatt.GATT_SUCCESS)
        }, 600L)
    }

    // Runs on the main thread. Safe to call twice for the same connection.
    private fun handleDisconnected(g: BluetoothGatt, status: Int) {
        try {
            g.close()
        } catch (e: Exception) {
            // already closed
        }
        if (gatt !== g) return                              // a late callback from an older connection
        gatt = null
        clearCommands()
        commandCharacteristic = null
        waypointCommandCharacteristic = null
        commandAvailable = false
        waypointCommandAvailable = false
        val requested = (linkState == LinkState.DISCONNECTING)
        if (!requested && wantLink) {                       // the link was lost: go and get it back
            linkState = LinkState.RECONNECTING
            statusText = "Connection lost - reconnecting..."
            postReconnect(nextReconnectDelayMs())
            return
        }
        linkState = LinkState.IDLE
        statusText = if (requested || status == BluetoothGatt.GATT_SUCCESS) {
            "Disconnected"
        } else {
            "Connection lost (code $status)"
        }
    }

    // ------------------------------------------------------------------ reconnecting

    private val reconnectRunnable = Runnable { startReconnect() }

    // Pauses between failed attempts: 1, 2, 4, 8, 15 s, then every 30 s for as long as it takes
    private fun nextReconnectDelayMs(): Long {
        val pauses = longArrayOf(1000L, 2000L, 4000L, 8000L, 15000L, 30000L)
        val pause = pauses[minOf(reconnectAttempt, pauses.size - 1)]
        reconnectAttempt++
        return pause
    }

    private fun postReconnect(delayMs: Long) {
        mainHandler.removeCallbacks(reconnectRunnable)
        mainHandler.postDelayed(reconnectRunnable, delayMs)
    }

    // Ask Android to connect to the remembered Tricorder as soon as it is in range and advertising. (autoConnect = true
    // keeps the request open for as long as it takes, without scanning and without a timeout.)
    private fun startReconnect() {
        mainHandler.removeCallbacks(reconnectRunnable)
        if (!wantLink || savedAddress.isEmpty()) {
            if (linkState == LinkState.RECONNECTING) linkState = LinkState.IDLE
            return
        }
        val a = adapter
        if (a == null || !a.isEnabled) {                    // Bluetooth is off on the phone: look again in a few seconds
            linkState = LinkState.RECONNECTING
            statusText = "Bluetooth is off on the phone: waiting for it..."
            postReconnect(5000L)
            return
        }
        val device = try {
            a.getRemoteDevice(savedAddress)
        } catch (e: IllegalArgumentException) {
            wantLink = false                                // not a Bluetooth address: forget it
            linkState = LinkState.IDLE
            statusText = "The saved Tricorder address is not valid"
            return
        }
        val old = gatt
        if (old != null) {
            gatt = null
            try {
                old.disconnect()
                old.close()
            } catch (e: Exception) {
                // already closed
            }
        }
        clearData()
        clearCommands()
        commandCharacteristic = null
        waypointCommandCharacteristic = null
        commandAvailable = false
        waypointCommandAvailable = false
        deviceName = savedName
        deviceAddress = savedAddress
        linkState = LinkState.RECONNECTING
        statusText = "Reconnecting to ${savedName.ifEmpty { "the Tricorder" }}..."
        try {
            gatt = device.connectGatt(appContext, true, gattCallback, BluetoothDevice.TRANSPORT_LE)
        } catch (e: SecurityException) {                    // the Bluetooth permission was taken away
            wantLink = false
            linkState = LinkState.IDLE
            statusText = "Bluetooth permission needed"
        }
    }

    // Stop a reconnection that is waiting or pending (the user is connecting another way, or scanning)
    private fun cancelReconnect() {
        mainHandler.removeCallbacks(reconnectRunnable)
        val g = gatt
        if (linkState == LinkState.RECONNECTING && g != null) {
            gatt = null                                     // so that its late callbacks are ignored
            try {
                g.disconnect()
                g.close()
            } catch (e: Exception) {
                // already closed
            }
        }
        if (linkState == LinkState.RECONNECTING) linkState = LinkState.IDLE
        wantLink = false
    }

    // Called by the app once it has the Bluetooth permission: pick up where it left off, if the user did not
    // disconnect on purpose last time
    fun resumeIfWanted() {
        if (linkState != LinkState.IDLE) return
        if (!prefs.getBoolean("auto", false) || savedAddress.isEmpty()) return
        wantLink = true
        reconnectAttempt = 0
        startReconnect()
    }

    // The "Reconnect to <the last Tricorder>" button
    fun reconnectLast() {
        if (linkState != LinkState.IDLE || savedAddress.isEmpty()) return
        wantLink = true
        reconnectAttempt = 0
        startReconnect()
    }

    private fun clearCommands() {
        commandQueue.clear()
        commandBusy = false
    }

    private fun clearData() {
        liveAudio.stop()
        pendingAudioQuality = -1
        mainHandler.removeCallbacks(audioStartTimeout)
        environment = null
        position = null
        deviceInfo = null
        motion = null
        sound = null
        spectrum = null
        light = null
        proximity = null
        survey = null
        mesh = null
        meshAssembler.reset()
        seismo = null
        seismoHistory.clear()
        seismoLog.clear()
        waypoints.clear()
        waypointCount = null
        waypointActive = -1
        waypointResultCode = 0
        waypointAck = null
        soundHistory.clear()
        fields = null
        shotStatus = null
        stopwatch = null
        countdown = null
        irReceive = null
        irLastCounter = -1                                  // (the log itself is kept)
        shotStatusAtMs = 0L
        stopwatchAtMs = 0L
        countdownAtMs = 0L
        shotTimesUs.clear()
        lapTotalsMs.clear()
        rawExtra.clear()
        rawEnvironment = ""
        rawPosition = ""
        rawDevice = ""
        rawMotion = ""
        rawSound = ""
        rawSpectrum = ""
        lastPacketMs = 0L
    }

    private val gattCallback = object : BluetoothGattCallback() {

        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                mtu = 23                                                // until the Bluetooth packet size is negotiated
                g.discoverServices()
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                mainHandler.post { handleDisconnected(g, status) }
            }
        }

        // The Bluetooth packet size (ATT MTU) was negotiated: Android 14 and later ask for it by themselves, and
        // startLiveAudio() asks too. The live audio uses big packets when it is large.
        override fun onMtuChanged(g: BluetoothGatt, newMtu: Int, status: Int) {
            if (status == BluetoothGatt.GATT_SUCCESS) mtu = newMtu
            mainHandler.post { sendPendingAudioStart() }
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            val service = g.getService(TricorderProtocol.SERVICE_UUID)
            if (status != BluetoothGatt.GATT_SUCCESS) {                 // a hiccup: disconnecting lets reconnection try again
                mainHandler.post { statusText = "Service discovery failed (code $status)" }
                g.disconnect()
                return
            }
            if (service == null) {                                      // not a Tricorder: do not keep trying
                mainHandler.post {
                    statusText = "Tricorder service not found on this device"
                    wantLink = false
                }
                g.disconnect()
                return
            }
            notifyQueue.clear()
            commandCharacteristic = service.getCharacteristic(TricorderProtocol.COMMAND_UUID)    // null on older firmware
            waypointCommandCharacteristic = service.getCharacteristic(TricorderProtocol.WAYPOINT_COMMAND_UUID)   // null before protocol v15
            val wanted = listOf(
                TricorderProtocol.ENVIRONMENT_UUID,
                TricorderProtocol.POSITION_UUID,
                TricorderProtocol.DEVICE_UUID,
                TricorderProtocol.MOTION_UUID,
                TricorderProtocol.SOUND_UUID,
                TricorderProtocol.SPECTRUM_UUID,
                TricorderProtocol.FIELDS_UUID,
                TricorderProtocol.SHOT_UUID,
                TricorderProtocol.LIST_UUID,
                TricorderProtocol.STOPWATCH_UUID,
                TricorderProtocol.COUNTDOWN_UUID,
                TricorderProtocol.IR_RECEIVE_UUID,
                TricorderProtocol.AUDIO_UUID,
                TricorderProtocol.SEISMO_UUID,
                TricorderProtocol.WAYPOINTS_UUID,
                TricorderProtocol.LIGHT_UUID,
                TricorderProtocol.PROXIMITY_UUID,
                TricorderProtocol.SURVEY_UUID,
                TricorderProtocol.MESH_UUID
            )
            for (uuid in wanted) {
                val characteristic = service.getCharacteristic(uuid)
                if (characteristic != null) notifyQueue.addLast(characteristic)
            }
            enableNextNotification(g)
        }

        // Android allows only one GATT operation at a time, so notifications are switched on one by one:
        // each finished descriptor write comes back here and starts the next.
        override fun onDescriptorWrite(g: BluetoothGatt, descriptor: BluetoothGattDescriptor, status: Int) {
            enableNextNotification(g)
        }

        // A command write finished: send the next one, if any
        override fun onCharacteristicWrite(g: BluetoothGatt, characteristic: BluetoothGattCharacteristic, status: Int) {
            mainHandler.post {
                commandBusy = false
                lastCommandStatus = if (status == BluetoothGatt.GATT_SUCCESS) {
                    "Delivered to the Tricorder"
                } else {
                    "Write failed (code $status)"
                }
                writeNextCommand()
            }
        }

        // Android 13 and newer call this version ...
        override fun onCharacteristicChanged(
            g: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            value: ByteArray
        ) {
            handleValue(characteristic.uuid, value)
        }

        // ... older versions call this one
        @Suppress("DEPRECATION")
        @Deprecated("Deprecated in Java")
        override fun onCharacteristicChanged(g: BluetoothGatt, characteristic: BluetoothGattCharacteristic) {
            val value = characteristic.value ?: return
            handleValue(characteristic.uuid, value)
        }
    }

    private fun enableNextNotification(g: BluetoothGatt) {
        while (true) {
            val characteristic = notifyQueue.removeFirstOrNull()
            if (characteristic == null) {
                mainHandler.post {
                    commandAvailable = (commandCharacteristic != null)
                    waypointCommandAvailable = (waypointCommandCharacteristic != null)
                    linkState = LinkState.CONNECTED
                    statusText = "Connected"
                    reconnectAttempt = 0
                    wantLink = true
                    if (deviceAddress.isNotEmpty()) {
                        savedAddress = deviceAddress
                        if (deviceName.isNotEmpty()) savedName = deviceName
                        prefs.edit()
                            .putString("address", savedAddress)
                            .putString("name", savedName)
                            .putBoolean("auto", true)
                            .apply()
                    }
                }
                return
            }
            if (requestNotifications(g, characteristic)) return    // wait for onDescriptorWrite()
        }
    }

    @Suppress("DEPRECATION")
    private fun requestNotifications(g: BluetoothGatt, characteristic: BluetoothGattCharacteristic): Boolean {
        g.setCharacteristicNotification(characteristic, true)
        val cccd = characteristic.getDescriptor(CCCD_UUID) ?: return false
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            g.writeDescriptor(cccd, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE) == BluetoothStatusCodes.SUCCESS
        } else {
            cccd.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
            g.writeDescriptor(cccd)
        }
    }

    // Called on a Bluetooth thread: decode there, then hand the result to the main thread
    private fun handleValue(uuid: UUID, value: ByteArray) {
        if (uuid == TricorderProtocol.AUDIO_UUID) {            // 250 a second while streaming: straight to the player, nothing else
            liveAudio.feed(value)
            return
        }
        val hex = value.toHex()
        when (uuid) {
            TricorderProtocol.ENVIRONMENT_UUID -> {
                val parsed = parseEnvironment(value)
                mainHandler.post {
                    if (parsed != null) {
                        environment = parsed
                        envAtMs = SystemClock.elapsedRealtime()
                    }
                    rawEnvironment = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.POSITION_UUID -> {
                val parsed = parsePosition(value)
                mainHandler.post {
                    if (parsed != null) {
                        position = parsed
                        posAtMs = SystemClock.elapsedRealtime()
                    }
                    rawPosition = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                    if (parsed != null) positionListener?.invoke()
                }
            }
            TricorderProtocol.DEVICE_UUID -> {
                val parsed = parseDevice(value)
                mainHandler.post {
                    if (parsed != null) {
                        deviceInfo = parsed
                        devAtMs = SystemClock.elapsedRealtime()
                    }
                    rawDevice = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.MOTION_UUID -> {
                val parsed = parseMotion(value)
                mainHandler.post {
                    if (parsed != null) {
                        motion = parsed
                        motionAtMs = SystemClock.elapsedRealtime()
                    }
                    rawMotion = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.SOUND_UUID -> {
                val parsed = parseSound(value)
                mainHandler.post {
                    if (parsed != null) {
                        sound = parsed
                        if (parsed.live && parsed.valid) {          // only graph real, current readings
                            soundHistory.add(parsed.levelDb.toFloat())
                            while (soundHistory.size > SOUND_HISTORY_MAX) soundHistory.removeAt(0)
                        }
                    }
                    rawSound = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.WAYPOINTS_UUID -> {
                val parsed = parseWaypoint(value)
                mainHandler.post {
                    if (parsed != null) applyWaypointPacket(parsed)
                    rawExtra["WPT"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.MESH_UUID -> {
                mainHandler.post {
                    val parsed = meshAssembler.feed(value)
                    if (parsed != null) mesh = parsed
                    rawExtra["MSH"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.SURVEY_UUID -> {
                mainHandler.post {
                    val parsed = parseSurvey(value, survey)
                    if (parsed != null) survey = parsed
                    rawExtra["SVY"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.PROXIMITY_UUID -> {
                val parsed = parseProximity(value)
                mainHandler.post {
                    if (parsed != null) proximity = parsed
                    rawExtra["PRX"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.LIGHT_UUID -> {
                val parsed = parseLight(value)
                mainHandler.post {
                    if (parsed != null) light = parsed
                    rawExtra["LUX"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.SEISMO_UUID -> {
                val parsed = parseSeismo(value)
                val arrived = SystemClock.elapsedRealtime()
                mainHandler.post {
                    if (parsed != null) {
                        seismo = parsed
                        if (parsed.live && parsed.valid && !parsed.waiting) {     // only real, current readings
                            seismoHistory.add(parsed.peakSincePacketMg.toFloat())
                            while (seismoHistory.size > SEISMO_HISTORY_MAX) seismoHistory.removeAt(0)
                        }
                        // the data log gets the vibration level whichever Tricorder screen is open (the firmware measures in the background)
                        if ((parsed.live || parsed.measuring) && parsed.valid && !parsed.waiting) {
                            seismoLog.add(parsed.rmsMg, parsed.peakSincePacketMg, arrived)
                        }
                    }
                    rawExtra["SEI"] = hex
                    lastPacketMs = arrived
                }
            }
            TricorderProtocol.SPECTRUM_UUID -> {
                val parsed = parseSpectrum(value)
                mainHandler.post {
                    if (parsed != null) spectrum = parsed
                    rawSpectrum = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.FIELDS_UUID -> {
                val parsed = parseFields(value)
                mainHandler.post {
                    if (parsed != null) fields = parsed
                    rawExtra["FLD"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.SHOT_UUID -> {
                val parsed = parseShotStatus(value)
                val arrived = SystemClock.elapsedRealtime()
                mainHandler.post {
                    if (parsed != null) {
                        shotStatus = parsed
                        shotStatusAtMs = arrived
                    }
                    rawExtra["SHT"] = hex
                    lastPacketMs = arrived
                }
            }
            TricorderProtocol.LIST_UUID -> {
                val parsed = parseList(value)
                mainHandler.post {
                    if (parsed != null) {
                        if (parsed.kind == TricorderProtocol.LIST_SHOTS) applyList(shotTimesUs, parsed)
                        else if (parsed.kind == TricorderProtocol.LIST_LAPS) applyList(lapTotalsMs, parsed)
                    }
                    rawExtra["LST"] = hex
                    lastPacketMs = SystemClock.elapsedRealtime()
                }
            }
            TricorderProtocol.STOPWATCH_UUID -> {
                val parsed = parseStopwatch(value)
                val arrived = SystemClock.elapsedRealtime()
                mainHandler.post {
                    if (parsed != null) {
                        stopwatch = parsed
                        stopwatchAtMs = arrived
                    }
                    rawExtra["SWT"] = hex
                    lastPacketMs = arrived
                }
            }
            TricorderProtocol.COUNTDOWN_UUID -> {
                val parsed = parseCountdown(value)
                val arrived = SystemClock.elapsedRealtime()
                mainHandler.post {
                    if (parsed != null) {
                        countdown = parsed
                        countdownAtMs = arrived
                    }
                    rawExtra["CDT"] = hex
                    lastPacketMs = arrived
                }
            }
            TricorderProtocol.IR_RECEIVE_UUID -> {
                val parsed = parseIrReceive(value)
                val arrived = SystemClock.elapsedRealtime()
                mainHandler.post {
                    if (parsed != null) {
                        irReceive = parsed
                        noteIrFrame(parsed)
                    }
                    rawExtra["IRR"] = hex
                    lastPacketMs = arrived
                }
            }
        }
    }

    // ------------------------------------------------------------------ remote control

    // Press one of the Tricorder's buttons (see Buttons). The Tricorder ignores it unless remote control is on there.
    fun sendButton(button: Int, long: Boolean = false) {
        sendCommand(TricorderProtocol.buttonCommand(button, long))
    }

    // Open a screen on the Tricorder (see ScreenIds)
    fun openScreen(screenId: Int) {
        sendCommand(TricorderProtocol.gotoCommand(screenId))
    }

    // A new frame in the IR data view? (the frame counter moved). The first packet after connecting only sets the counter:
    // its frame is old news.
    private fun noteIrFrame(rx: IrRxData) {
        if (irLastCounter < 0) {
            irLastCounter = rx.counter
            return
        }
        if (rx.counter == irLastCounter) return
        val missed = (rx.counter - irLastCounter + 256) % 256 - 1
        irLastCounter = rx.counter
        if (rx.screen == IrRxScreen.DATA && rx.haveFrame) {
            irLog.add(IrLogEntry(System.currentTimeMillis(), rx.protocol ?: IrProtocols.UNKNOWN, rx.bits, rx.value, rx.pulses, rx.counter, missed))
            if (irLog.size > 500) irLog.removeAt(0)
        }
    }

    fun clearIrLog() {
        irLog.clear()
    }

    // Use this time zone on the Tricorder (see TimeZones)
    fun setTimeZone(zone: Int) {
        sendCommand(TricorderProtocol.timeZoneCommand(zone))
    }

    // ---- live microphone (LiveAudio.kt) ----
    val liveAudio = LiveAudioPlayer()
    val audioRecorder = WavRecorder(appContext).also { liveAudio.recorder = it; it.refresh() }

    // The Bluetooth packet size (ATT MTU) of this connection: 23 until something bigger is negotiated. A notification can carry
    // 3 bytes less than this.
    @Volatile var mtu = 23
        private set
    private var pendingAudioQuality = -1                        // a start waiting for the Bluetooth packet size
    private val audioStartTimeout = Runnable { sendPendingAudioStart() }

    // Ask the Tricorder to stream its microphone and play it. Needs remote control switched on at the Tricorder.
    // The Bluetooth packet size is raised first (up to 247), so the sound travels in 244-byte packets instead of 20-byte ones.
    @SuppressLint("MissingPermission")
    fun startLiveAudio(quality: Int) {
        if (linkState != LinkState.CONNECTED || liveAudio.running) return
        liveAudio.start(quality)
        gatt?.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH)       // short connection interval
        if (mtu >= 100) {                                       // already large (Android 14 and later ask for it when they connect)
            sendAudioStart(quality)
            return
        }
        pendingAudioQuality = quality
        val asked = gatt?.requestMtu(247) ?: false
        mainHandler.postDelayed(audioStartTimeout, if (asked) 2000L else 0L)            // if no answer comes: small packets
    }

    // The Bluetooth packet size is known (or the wait ran out): send the start command that was waiting
    private fun sendPendingAudioStart() {
        mainHandler.removeCallbacks(audioStartTimeout)
        val quality = pendingAudioQuality
        if (quality < 0) return
        pendingAudioQuality = -1
        if (!liveAudio.running || linkState != LinkState.CONNECTED) return
        sendAudioStart(quality)
    }

    // Packets of 4 + 8 x size bytes that fit in the Bluetooth packet size: 20 bytes up to 244
    private fun sendAudioStart(quality: Int) {
        val payload = minOf(mtu - 3, 244)
        val size8 = if (payload >= 20) ((payload - 4) / 8).coerceIn(2, 30) else 2
        sendCommand(TricorderProtocol.audioCommand(true, quality, size8))
    }

    @SuppressLint("MissingPermission")
    fun stopLiveAudio() {
        val wasRunning = liveAudio.running
        liveAudio.stop()
        pendingAudioQuality = -1
        mainHandler.removeCallbacks(audioStartTimeout)
        if (wasRunning && linkState == LinkState.CONNECTED) {
            sendCommand(TricorderProtocol.audioCommand(false))
            gatt?.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_BALANCED)
        }
    }

    // Use this compass declination in degrees on the Tricorder (east positive)
    fun setDeclination(degrees: Double) {
        sendCommand(TricorderProtocol.declinationCommand(degrees))
    }

    // Restart the Tricorder. The link drops, and Bluetooth is off again until it is switched on at the Tricorder.
    fun rebootTricorder() {
        sendCommand(TricorderProtocol.rebootCommand())
    }

    // Drive the Tricorder's IR Receive screen: start a clone, open the data view, back to the menu (see IrRxActions)
    fun sendIrReceive(action: Int) {
        sendCommand(TricorderProtocol.irReceiveCommand(action))
    }

    // Make the Tricorder transmit one of its IR Send codes (see IrButtons)
    fun sendIr(code: Int) {
        sendCommand(TricorderProtocol.irCommand(code))
    }

    // ------------------------------------------------------------------ waypoints (protocol v15)

    // One packet of the list. The entries come round and round; when the acknowledgement bit flips, a command has just been
    // carried out and the list is starting again from the first entry, so what is shown is cleared and refills within seconds.
    private fun applyWaypointPacket(p: WaypointPacket) {
        val before = waypointAck
        if (before != null && before != p.ackToggle) {
            for (i in waypoints.indices) waypoints[i] = null
            waypointResultCode = p.resultCode
            waypointResultSerial++
        }
        waypointAck = p.ackToggle
        waypointCount = p.count
        waypointActive = p.activeIndex
        while (waypoints.size < p.count) waypoints.add(null)
        while (waypoints.size > p.count) waypoints.removeAt(waypoints.size - 1)
        val e = p.entry
        if (e != null && p.index >= 0 && p.index < waypoints.size) waypoints[p.index] = e
    }

    // Tell the Tricorder the Waypoints screen is open, so that it sends the list quickly (needs no remote control)
    fun waypointWatch() {
        sendWaypointCommand(TricorderProtocol.waypointWatchCommand(), quiet = true)
    }

    // Tell the Tricorder the Mesh screen is open, so that it sends its messages quickly (needs no remote control)
    fun meshWatch() {
        sendWaypointCommand(TricorderProtocol.meshWatchCommand(), quiet = true)
    }

    // Send a message through the Tricorder's Meshtastic node (needs remote control; the Tricorder splits it into pieces of 17 characters)
    fun sendMeshText(text: String) {
        val pieces = TricorderProtocol.meshTextCommands(text)
        if (pieces.isEmpty()) {
            lastCommandStatus = "Nothing to send"
            return
        }
        for (b in pieces) sendWaypointCommand(b)
    }

    // Send the Tricorder's GPS position as a message (needs remote control)
    fun sendMeshPosition() {
        sendWaypointCommand(TricorderProtocol.meshPositionCommand())
    }

    // Send the Tricorder's Atmospheric reading as a message (needs remote control)
    fun sendMeshAtmo() {
        sendWaypointCommand(TricorderProtocol.meshAtmoCommand())
    }

    // The commands below change the Tricorder's list: they are ignored there unless remote control is on. 'count' is the number
    // of waypoints being shown: the Tricorder refuses the command if its list has changed since.
    fun waypointAdd(lat: Double, lon: Double, name: String) {
        sendWaypointCommand(TricorderProtocol.waypointAddCommand(lat, lon, name))
    }

    fun waypointAddMgrs(zone: Int, band: Char, column: Char, row: Char, easting: Int, northing: Int, name: String) {
        sendWaypointCommand(TricorderProtocol.waypointAddMgrsCommand(zone, band, column, row, easting, northing, name))
    }

    fun waypointDelete(index: Int) {
        sendWaypointCommand(TricorderProtocol.waypointDeleteCommand(index, waypoints.size))
    }

    fun waypointGoTo(index: Int) {
        sendWaypointCommand(TricorderProtocol.waypointGoToCommand(index, waypoints.size))
    }

    fun waypointStop() {
        sendWaypointCommand(TricorderProtocol.waypointStopCommand())
    }

    fun waypointRename(index: Int, name: String) {
        sendWaypointCommand(TricorderProtocol.waypointRenameCommand(index, waypoints.size, name))
    }

    private fun sendWaypointCommand(bytes: ByteArray, quiet: Boolean = false) {
        if (linkState != LinkState.CONNECTED) {
            if (!quiet) lastCommandStatus = "Not connected"
            return
        }
        if (waypointCommandCharacteristic == null) {
            if (!quiet) lastCommandStatus = "No waypoint channel (the Tricorder needs the newer sketch)"
            return
        }
        if (quiet) {
            // keep-alive: never queue more than one behind other writes
            if (commandQueue.any { it.waypoint && it.bytes[0] == bytes[0] }) return
        } else {
            lastCommandStatus = "Sending..."
        }
        commandQueue.addLast(QueuedCommand(bytes, true))
        if (!commandBusy) writeNextCommand()
    }

    private fun sendCommand(bytes: ByteArray) {
        if (linkState != LinkState.CONNECTED) {
            lastCommandStatus = "Not connected"
            return
        }
        if (commandCharacteristic == null) {
            lastCommandStatus = "No command channel"
            return
        }
        lastCommandStatus = "Sending..."
        commandQueue.addLast(QueuedCommand(bytes, false))
        if (!commandBusy) writeNextCommand()
    }

    // Android allows only one GATT operation at a time, so the commands are written one by one: each finished
    // write (onCharacteristicWrite) comes back here for the next. Runs on the main thread.
    private fun writeNextCommand() {
        val g = gatt
        val next = commandQueue.removeFirstOrNull()
        val c = if (next != null && next.waypoint) waypointCommandCharacteristic else commandCharacteristic
        if (g == null || c == null || next == null) {
            commandBusy = false
            return
        }
        commandBusy = true
        if (!startWrite(g, c, next.bytes)) {
            commandBusy = false
            lastCommandStatus = "Android refused the write"
            writeNextCommand()                  // that write couldn't start: drop it and carry on with the next
        }
    }

    @Suppress("DEPRECATION")
    private fun startWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            g.writeCharacteristic(c, value, BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT) == BluetoothStatusCodes.SUCCESS
        } else {
            c.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
            c.value = value
            g.writeCharacteristic(c)
        }
    }

    // Rebuild a list from the groups of four the Tricorder cycles through: make the list the right length, then
    // fill in the four entries this packet carries. Runs on the main thread.
    private fun applyList(target: MutableList<Long>, packet: ListPacket) {
        while (target.size > packet.total) target.removeAt(target.size - 1)
        while (target.size < packet.total) target.add(-1L)
        for (k in packet.values.indices) {
            val index = packet.start + k
            val value = packet.values[k]
            if (value != null && index < packet.total) target[index] = value
        }
    }

    companion object {
        private val CCCD_UUID: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")

        const val SOUND_HISTORY_MAX = 150        // 30 s at 5 readings a second
        const val SEISMO_HISTORY_MAX = 100       // 20 s at 5 packets a second

        @Volatile
        private var instance: TricorderBle? = null

        // One shared instance, so the connection survives the screen being rotated or the activity being recreated
        fun get(context: Context): TricorderBle {
            return instance ?: synchronized(this) {
                instance ?: TricorderBle(context.applicationContext).also { instance = it }
            }
        }
    }
}
package com.example.tricorder

import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.UUID

// The Tricorder BLE protocol, version 4. This file mirrors Tricorder_BLE_Protocol.md: if one changes, change both.

object TricorderProtocol {
    const val DEVICE_NAME = "Tricorder"
    const val PROTOCOL_VERSION = 19

    val SERVICE_UUID: UUID = UUID.fromString("3f5a0000-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val ENVIRONMENT_UUID: UUID = UUID.fromString("3f5a0001-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val POSITION_UUID: UUID = UUID.fromString("3f5a0002-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val DEVICE_UUID: UUID = UUID.fromString("3f5a0003-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val MOTION_UUID: UUID = UUID.fromString("3f5a0004-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val SOUND_UUID: UUID = UUID.fromString("3f5a0005-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val SPECTRUM_UUID: UUID = UUID.fromString("3f5a0006-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val FIELDS_UUID: UUID = UUID.fromString("3f5a0007-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val SHOT_UUID: UUID = UUID.fromString("3f5a0008-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val LIST_UUID: UUID = UUID.fromString("3f5a0009-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val STOPWATCH_UUID: UUID = UUID.fromString("3f5a000a-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val COUNTDOWN_UUID: UUID = UUID.fromString("3f5a000b-7c2b-4e6d-a1b3-5d8e9c0f1a20")
    val IR_RECEIVE_UUID: UUID = UUID.fromString("3f5a000d-7c2b-4e6d-a1b3-5d8e9c0f1a20")   // protocol v7
    val AUDIO_UUID: UUID = UUID.fromString("3f5a000e-7c2b-4e6d-a1b3-5d8e9c0f1a20")        // protocol v10: live microphone, ADPCM packets of 20 to 244 bytes (v12)
    val SEISMO_UUID: UUID = UUID.fromString("3f5a000f-7c2b-4e6d-a1b3-5d8e9c0f1a20")        // protocol v13: seismometer
    val WAYPOINTS_UUID: UUID = UUID.fromString("3f5a0010-7c2b-4e6d-a1b3-5d8e9c0f1a20")     // protocol v15: the waypoint list, one entry per packet
    val PROXIMITY_UUID: UUID = UUID.fromString("3f5a0013-7c2b-4e6d-a1b3-5d8e9c0f1a20")     // protocol v17: proximity meter
    val SURVEY_UUID: UUID = UUID.fromString("3f5a0014-7c2b-4e6d-a1b3-5d8e9c0f1a20")        // protocol v18: GPS survey
    val MESH_UUID: UUID = UUID.fromString("3f5a0015-7c2b-4e6d-a1b3-5d8e9c0f1a20")          // protocol v19: Mesh messages
    val LIGHT_UUID: UUID = UUID.fromString("3f5a0012-7c2b-4e6d-a1b3-5d8e9c0f1a20")         // protocol v16: light meter
    val WAYPOINT_COMMAND_UUID: UUID = UUID.fromString("3f5a0011-7c2b-4e6d-a1b3-5d8e9c0f1a20")   // protocol v15: waypoint commands, write-only
    val COMMAND_UUID: UUID = UUID.fromString("3f5a000c-7c2b-4e6d-a1b3-5d8e9c0f1a20")     // write-only

    const val ENVIRONMENT_LENGTH = 12
    const val POSITION_LENGTH = 20
    const val DEVICE_LENGTH = 20           // protocol v8: ends with the time zone
    const val DEVICE_LENGTH_V6 = 19        // protocol v6 and v7: ends with the 3-byte mask of IR codes that exist
    const val DEVICE_LENGTH_V5 = 16        // a protocol v5 Tricorder sends this much (no mask)
    const val MOTION_LENGTH = 10           // a protocol v8 or older Tricorder sends this much (no declination)
    const val MOTION_LENGTH_V9 = 12        // protocol v9: ends with the declination
    const val SOUND_LENGTH = 10
    const val SPECTRUM_LENGTH = 20
    const val SPECTRUM_BANDS = 16
    const val FIELDS_LENGTH = 12
    const val SHOT_LENGTH = 10
    const val LIST_LENGTH = 19
    const val STOPWATCH_LENGTH = 8
    const val COUNTDOWN_LENGTH = 8
    const val IR_RECEIVE_LENGTH = 19
    const val SEISMO_LENGTH = 12
    const val LIGHT_LENGTH = 20
    const val PROXIMITY_LENGTH = 8
    const val SURVEY_LENGTH = 20
    const val MESH_LENGTH = 20
    const val MESH_TEXT_MAX = 60
    const val COMMAND_LENGTH = 4
    const val WAYPOINT_LENGTH = 20
    const val WAYPOINT_COMMAND_LENGTH = 20
    const val WAYPOINT_MAX = 30           // the Tricorder keeps at most this many
    const val WAYPOINT_NAME_LENGTH = 8

    // command codes (first byte of a command)
    const val COMMAND_BUTTON = 1      // [1, button, 0 = short press / 1 = long press, 0]
    const val COMMAND_GOTO = 2        // [2, screen id (0 = main menu), 0, 0]
    const val COMMAND_TIME_ZONE = 5   // [5, zone (see TimeZones), 0, 0]: set the time zone, as the Time Zone screen does
    const val COMMAND_AUDIO = 8       // [8, 1, quality, size] start the live microphone stream (quality 0 = 8 kHz, 1 = 5.33 kHz, 2 = 4 kHz, 3 = 16 kHz; packets of 4 + 8 x size bytes, size 2 to 30), [8, 0, 0, 0] stop it
    const val COMMAND_DECLINATION = 7 // [7, lo, hi, 0]: set the compass declination, hundredths of a degree as a signed 16-bit number
    const val COMMAND_REBOOT = 6      // [6, 0x52, 0x42, 0x54]: restart the Tricorder (the three bytes are the confirmation)
    const val COMMAND_IR_RECEIVE = 4  // [4, action (see IrRxActions), 0, 0]: drive the IR Receive screen
    const val COMMAND_IR = 3          // [3, code 0-16 (see IrButtons), 0, 0]: send one of the IR Send screen's codes

    // Press one of the Tricorder's buttons, as if you had pressed it yourself
    fun buttonCommand(button: Int, long: Boolean): ByteArray =
        byteArrayOf(COMMAND_BUTTON.toByte(), button.toByte(), (if (long) 1 else 0).toByte(), 0)

    // Open a screen on the Tricorder (see ScreenIds); 0 = the main menu
    fun gotoCommand(screenId: Int): ByteArray =
        byteArrayOf(COMMAND_GOTO.toByte(), screenId.toByte(), 0, 0)

    // Send one of the IR Send screen's seventeen codes (see IrButtons). The Tricorder opens that screen first if it
    // isn't open, then selects the option and presses ENTER, exactly as you would by hand.
    fun irCommand(code: Int): ByteArray =
        byteArrayOf(COMMAND_IR.toByte(), code.toByte(), 0, 0)

    // Use this time zone (see TimeZones). The Tricorder saves it if its flash allows.
    fun timeZoneCommand(zone: Int): ByteArray =
        byteArrayOf(COMMAND_TIME_ZONE.toByte(), zone.toByte(), 0, 0)

    // size8: packets of 4 + 8 x size8 bytes (2 = 20 bytes, the Bluetooth default; 30 = 244 bytes, needs MTU 247)
    fun audioCommand(on: Boolean, quality: Int = 0, size8: Int = 2): ByteArray =
        byteArrayOf(
            COMMAND_AUDIO.toByte(),
            if (on) 1 else 0,
            if (on) quality.coerceIn(0, 3).toByte() else 0,
            if (on) size8.coerceIn(2, 30).toByte() else 0
        )

    // Use this compass declination in degrees (east positive, -45 to 45). The Tricorder saves it if its flash allows.
    fun declinationCommand(degrees: Double): ByteArray {
        val x100 = Math.round(degrees * 100.0).toInt().coerceIn(-4500, 4500)
        return byteArrayOf(COMMAND_DECLINATION.toByte(), (x100 and 0xFF).toByte(), ((x100 shr 8) and 0xFF).toByte(), 0)
    }

    // ---- waypoint commands (protocol v15), written to the Waypoint command characteristic ----
    private fun waypointBytes(code: Int, size: Int): ByteArray {
        val b = ByteArray(size)
        b[0] = code.toByte()
        return b
    }

    private fun putInt32(b: ByteArray, at: Int, v: Int) {
        for (k in 0 until 4) b[at + k] = ((v shr (8 * k)) and 0xFF).toByte()
    }

    private fun putName(b: ByteArray, at: Int, name: String) {
        val clean = cleanWaypointName(name)
        for (k in clean.indices) b[at + k] = clean[k].code.toByte()
    }

    // Add a waypoint at a position (an empty name gives the Tricorder's automatic WPnn)
    fun waypointAddCommand(lat: Double, lon: Double, name: String): ByteArray {
        val b = waypointBytes(1, 18)
        putInt32(b, 2, Math.round(lat * 1e7).toInt())
        putInt32(b, 6, Math.round(lon * 1e7).toInt())
        putName(b, 10, name)
        return b
    }

    // Add a waypoint at an MGRS reference: the Tricorder converts it (and refuses one that does not exist)
    fun waypointAddMgrsCommand(zone: Int, band: Char, column: Char, row: Char, easting: Int, northing: Int, name: String): ByteArray {
        val b = waypointBytes(2, 19)
        b[1] = zone.toByte()
        b[2] = band.code.toByte()
        b[3] = column.code.toByte()
        b[4] = row.code.toByte()
        for (k in 0 until 3) {
            b[5 + k] = ((easting shr (8 * k)) and 0xFF).toByte()
            b[8 + k] = ((northing shr (8 * k)) and 0xFF).toByte()
        }
        putName(b, 11, name)
        return b
    }

    // 'count' is how many waypoints the phone is showing: the Tricorder refuses the command if its list has changed since
    fun waypointDeleteCommand(index: Int, count: Int): ByteArray {
        val b = waypointBytes(3, 3)
        b[1] = index.toByte(); b[2] = count.toByte()
        return b
    }

    fun waypointGoToCommand(index: Int, count: Int): ByteArray {
        val b = waypointBytes(4, 3)
        b[1] = index.toByte(); b[2] = count.toByte()
        return b
    }

    fun waypointStopCommand(): ByteArray = waypointBytes(5, 1)

    fun waypointRenameCommand(index: Int, count: Int, name: String): ByteArray {
        val b = waypointBytes(6, 11)
        b[1] = index.toByte(); b[2] = count.toByte()
        putName(b, 3, name)
        return b
    }

    // "my Waypoints screen is open": makes the Tricorder send the list quickly. Needs no remote control. Say it every few seconds.
    fun waypointWatchCommand(): ByteArray = waypointBytes(7, 1)

    // Mesh messages (protocol v19), on the same characteristic as the waypoint commands.
    // A text goes in pieces of up to 17 characters: [8, piece, pieces, characters...]. Needs remote control.
    fun meshTextCommands(text: String): List<ByteArray> {
        val clean = text.map { if (it.code in 32..126) it else '?' }.joinToString("").trim().take(MESH_TEXT_MAX)
        if (clean.isEmpty()) return emptyList()
        val pieces = clean.chunked(17)
        return pieces.mapIndexed { i, piece ->
            val b = ByteArray(3 + 17)
            b[0] = 8; b[1] = i.toByte(); b[2] = pieces.size.toByte()
            for (k in piece.indices) b[3 + k] = piece[k].code.toByte()
            b
        }
    }

    // Send my position (the Tricorder's GPS fix) as a message. Needs remote control.
    fun meshPositionCommand(): ByteArray = waypointBytes(9, 1)

    // Send the Atmospheric reading (temperature, humidity, dew point, pressure, in the units set on the Tricorder) as a message. Needs remote control.
    fun meshAtmoCommand(): ByteArray = waypointBytes(11, 1)

    // "my Mesh screen is open": makes the Tricorder send its messages quickly. Needs no remote control. Say it every few seconds.
    fun meshWatchCommand(): ByteArray = waypointBytes(10, 1)

    // Restart the Tricorder. The last three bytes spell "RBT": a command without them is ignored, so a stray write
    // can never restart it.
    fun rebootCommand(): ByteArray =
        byteArrayOf(COMMAND_REBOOT.toByte(), 0x52, 0x42, 0x54)

    // Start a clone, open the IR data view, or go back to the IR Receive menu (see IrRxActions). Only works while the
    // Tricorder's IR Receive screen is open; skip, back, cancel and yes / no are ordinary button presses.
    fun irReceiveCommand(action: Int): ByteArray =
        byteArrayOf(COMMAND_IR_RECEIVE.toByte(), action.toByte(), 0, 0)

    // kinds of list in the List packet
    const val LIST_SHOTS = 1          // shot times, microseconds after the start beep
    const val LIST_LAPS = 2           // stopwatch laps, milliseconds (the total elapsed time at each lap press)

    // Lower edge of each spectrum band in Hz, plus the top of the last band (17 numbers for 16 bands)
    val SPECTRUM_EDGES_HZ = doubleArrayOf(
        62.5, 125.0, 187.5, 250.0, 312.5, 437.5, 562.5, 750.0, 1000.0,
        1312.5, 1750.0, 2312.5, 3062.5, 4062.5, 5375.0, 6687.5, 8000.0
    )

    private val screenNames = mapOf(
        0 to "Menu",
        1 to "Navigation",
        2 to "Metal Detector",
        3 to "EMF Meter",
        4 to "Atmospheric",
        5 to "dB Meter",
        6 to "Spectrum",
        7 to "Battery",
        8 to "System Info",
        9 to "Time Zone",
        10 to "Reboot",
        11 to "IR Send",
        12 to "IR Receive",
        13 to "Shot Timer",
        14 to "Stopwatch",
        15 to "Countdown",
        16 to "Bluetooth",
        17 to "Declination",
        18 to "Live Audio",
        19 to "Seismometer",
        20 to "BT Scan",
        21 to "Light Meter",
        22 to "Proximity",
        23 to "GPS Survey",
        24 to "Mesh",
        255 to "Other"
    )

    fun screenName(id: Int): String = screenNames[id] ?: "Unknown ($id)"
}

// null means "the Tricorder has no value for this" (sensor missing, no GPS fix, and so on)

data class EnvironmentData(
    val temperatureC: Double?,
    val humidityPct: Double?,
    val pressureHPa: Double?,
    val uptimeMs: Long
)

data class PositionData(
    val hasFix: Boolean,
    val latitude: Double?,
    val longitude: Double?,
    val altitudeM: Double?,
    val speedMps: Double?,
    val courseDeg: Double?,
    val satellites: Int?,
    val hdop: Double?,
    val fixAgeSec: Int?
)

// The IR Receive packet: what the Tricorder's IR Receive screen is doing
data class IrRxData(
    val screen: Int,               // see IrRxScreen
    val live: Boolean,             // the IR Receive screen is open on the Tricorder
    val clonedSet: Boolean,        // a cloned set (rather than the built-in defaults) is in use
    val saved: Boolean,            // the last save to flash worked
    val haveFlash: Boolean,        // this firmware can save to flash at all
    val haveFrame: Boolean,        // at least one IR frame has been received since power-up
    val prompt: Int,               // clone: the button being asked for, 0-16 (17 = finished)
    val doneKind: Int,             // result screen: 1 complete, 2 nothing recorded, 3 cancelled, 4 defaults restored
    val noteCode: Int,             // see IrRxNotes
    val noteSlot: Int,             // the IR button the note is about
    val dupSlot: Int?,             // the earlier button that has the same code as the one just recorded
    val protocol: Int?,            // see IrProtocols; null = no frame yet
    val bits: Int,
    val value: Long,
    val pulses: Int,
    val counter: Int,              // counts every frame received: a change means a new frame
    val recordedMask: Int          // bit n set = IR button n of the clone being recorded has a code
) {
    fun recorded(slot: Int): Boolean = slot in 0 until IrButtons.COUNT && (recordedMask and (1 shl slot)) != 0
    val recordedCount: Int get() = Integer.bitCount(recordedMask)
}

// One frame received by the Tricorder's IR data view, as logged by the app (see TricorderBle.irLog)
data class IrLogEntry(
    val timeMs: Long,              // phone clock when the update arrived
    val protocol: Int,             // see IrProtocols
    val bits: Int,
    val value: Long,
    val pulses: Int,
    val counter: Int,              // the Tricorder's frame counter at that frame
    val missed: Int                // frames that arrived between two updates and could not be logged
)

// The time of a logged frame, e.g. "10:15:20"
fun irLogTimeText(timeMs: Long): String = SimpleDateFormat("HH:mm:ss", Locale.US).format(Date(timeMs))

// A short description of a logged frame, e.g. "NEC 0xF708FB04" (or "Unknown 29 pulses")
fun irLogSummary(e: IrLogEntry): String =
    if (e.bits > 0) "${IrProtocols.name(e.protocol)} " + String.format(Locale.US, "0x%08X", e.value)
    else "${IrProtocols.name(e.protocol)} ${e.pulses} pulses"

// The suggested name of the saved file, e.g. "tricorder_ir_20261124_101532.txt"
fun irLogFileName(nowMs: Long): String =
    "tricorder_ir_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date(nowMs)) + ".txt"

// The text file: a short header, then one line per frame
fun irLogToText(entries: List<IrLogEntry>, firmware: Double?): String {
    val sb = StringBuilder()
    sb.append("Tricorder IR data\n")
    sb.append("Saved: ").append(SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(Date())).append('\n')
    sb.append("Firmware: ").append(formatFirmware(firmware)).append('\n')
    sb.append("Frames: ").append(entries.size).append("\n\n")
    for ((i, e) in entries.withIndex()) {
        sb.append('#').append(i + 1).append("  ").append(irLogTimeText(e.timeMs)).append("  ")
        sb.append(IrProtocols.name(e.protocol))
        if (e.bits > 0) {
            sb.append("  ").append(e.bits).append(" bit  value ").append(String.format(Locale.US, "0x%08X", e.value))
            if (e.protocol == IrProtocols.NEC || e.protocol == IrProtocols.SAMSUNG) {
                sb.append("  address ").append(String.format(Locale.US, "0x%02X", e.value and 0xFFL))
                sb.append("  command ").append(String.format(Locale.US, "0x%02X", (e.value shr 16) and 0xFFL))
            } else if (e.protocol == IrProtocols.SONY) {
                sb.append("  command ").append(String.format(Locale.US, "0x%02X", e.value and 0x7FL))
                sb.append("  address ").append(String.format(Locale.US, "0x%X", e.value shr 7))
            }
        }
        sb.append("  ").append(e.pulses).append(" pulses")
        if (e.missed > 0) sb.append("  (").append(e.missed).append(" earlier frame(s) arrived between two updates and were not logged)")
        sb.append('\n')
    }
    return sb.toString()
}

data class DeviceData(
    val batteryMv: Int,
    val batteryPct: Int,
    val screenId: Int,
    val uptimeMs: Long,
    val freeBytes: Long,
    val protocolVersion: Int,
    val firmware: Double?,         // e.g. 0.55; null when the Tricorder doesn't report it
    val remoteEnabled: Boolean,    // remote control has been switched on at the Tricorder
    val remoteBusy: Boolean,       // the Tricorder is still carrying out the last remote command
    val remoteHookMissing: Boolean, // remote control is on, but the Tricorder's loop() never applies the commands
    val irMask: Int?,              // bit n set = IR code n has a code on the Tricorder; null = a v5 Tricorder (no mask)
    val timeZone: Int?,            // see TimeZones; null = the Tricorder does not report it (protocol before v8)
    val timeZoneSaved: Boolean     // the time zone in use is saved in the Tricorder's flash
) {
    // Does the Tricorder have a code for this IR key? A v5 Tricorder only ever had the first twelve.
    fun irAvailable(code: Int): Boolean {
        val mask = irMask ?: return code in 0..11
        return code in 0 until IrButtons.COUNT && (mask and (1 shl code)) != 0
    }
}

// Screen ids, as used in the Device packet's "active screen" field and in the GOTO command
object ScreenIds {
    const val NAVIGATION = 1
    const val METAL_DETECTOR = 2
    const val EMF_METER = 3
    const val ATMOSPHERIC = 4
    const val SOUND = 5
    const val SPECTRUM = 6
    const val SHOT_TIMER = 13
    const val STOPWATCH = 14
    const val COUNTDOWN = 15
    const val IR_SEND = 11            // can be opened by GOTO; it sends nothing until an IR command arrives
    const val IR_RECEIVE = 12         // can be opened by GOTO; it only listens
    const val SEISMOMETER = 19        // protocol v13
    const val LIGHT_METER = 21        // protocol v16
    const val PROXIMITY = 22          // protocol v17
    const val SURVEY = 23             // protocol v18
    const val MESH = 24               // protocol v19
}

// The numbers of the options on the Tricorder's IR Send screen (1.PWR ... 12.YT there), as used in the IR command
object IrButtons {
    const val POWER = 0
    const val VOLUME_UP = 1
    const val VOLUME_DOWN = 2
    const val OK = 3
    const val BACK = 4
    const val EXIT = 5
    const val LEFT = 6
    const val RIGHT = 7
    const val DOWN = 8
    const val UP = 9
    const val AMAZON = 10
    const val YOUTUBE = 11
    const val EJECT = 12
    const val PLAY = 13
    const val STOP = 14
    const val PAUSE = 15
    const val MENU = 16
    const val COUNT = 17          // codes 0-16

    // full names, by code number
    val NAMES = arrayOf(
        "Power", "Vol Up", "Vol Down", "OK", "Back", "Exit", "Left", "Right", "Down", "Up",
        "Amazon", "YouTube", "Eject", "Play", "Stop", "Pause", "Menu"
    )

    // the order the Tricorder's clone asks for the buttons (the code numbers themselves never change)
    val CLONE_ORDER = intArrayOf(0, 1, 2, 3, 4, 5, 6, 7, 9, 8, 10, 11, 12, 13, 14, 15, 16)
}

// The time zones the Tricorder offers, by number (the order of its Time Zone screen): the US zones, then the rest of the world
// from west to east (protocol v14; a Tricorder before v14 only knows the first seven)
object TimeZones {
    val NAMES = arrayOf(
        "Eastern (US)",
        "Central (US)",
        "Mountain (US)",
        "Arizona (no DST)",
        "Pacific (US)",
        "Alaska (US)",
        "Hawaii (no DST)",
        "Aleutian Islands (US)",
        "UTC-12  Baker Island",
        "UTC-11  American Samoa, Niue, Midway",
        "UTC-9:30  Marquesas Islands",
        "UTC-6  Mexico, Central America (no DST)",
        "UTC-5  Bogota, Lima, Panama (no DST)",
        "UTC-5  Havana, Cuba",
        "UTC-4  Atlantic: Halifax, Bermuda",
        "UTC-4  Caracas, La Paz, Puerto Rico (no DST)",
        "UTC-4  Santiago, Chile",
        "UTC-3:30  Newfoundland",
        "UTC-3  Brasilia, Buenos Aires (no DST)",
        "UTC-2  Mid-Atlantic, South Georgia",
        "UTC-2  Nuuk, Greenland",
        "UTC-1  Azores",
        "UTC-1  Cape Verde (no DST)",
        "UTC+0  UTC, Reykjavik, Accra (no DST)",
        "UTC+0  London, Dublin, Lisbon",
        "UTC+1  Central Europe: Paris, Berlin, Rome",
        "UTC+1  West Africa: Lagos (no DST)",
        "UTC+2  Eastern Europe: Athens, Kyiv, Helsinki",
        "UTC+2  Cairo, Egypt",
        "UTC+2  South Africa, Kaliningrad (no DST)",
        "UTC+2  Israel",
        "UTC+3  Moscow, Istanbul, Riyadh, Nairobi (no DST)",
        "UTC+3:30  Tehran (no DST)",
        "UTC+4  Dubai, Baku (no DST)",
        "UTC+4:30  Kabul",
        "UTC+5  Karachi, Tashkent, Almaty (no DST)",
        "UTC+5:30  India, Sri Lanka",
        "UTC+5:45  Nepal",
        "UTC+6  Dhaka, Bhutan, Omsk (no DST)",
        "UTC+6:30  Yangon, Myanmar",
        "UTC+7  Bangkok, Jakarta, Hanoi (no DST)",
        "UTC+8  China, Singapore, Perth, Manila (no DST)",
        "UTC+8:45  Eucla, Australia",
        "UTC+9  Tokyo, Seoul (no DST)",
        "UTC+9:30  Darwin (no DST)",
        "UTC+9:30  Adelaide",
        "UTC+10  Brisbane, Port Moresby (no DST)",
        "UTC+10  Sydney, Melbourne, Hobart",
        "UTC+10:30  Lord Howe Island",
        "UTC+11  Solomon Islands, New Caledonia (no DST)",
        "UTC+11  Norfolk Island",
        "UTC+12  Auckland, New Zealand",
        "UTC+12  Fiji, Kamchatka, Marshall Islands (no DST)",
        "UTC+12:45  Chatham Islands",
        "UTC+13  Tonga, Samoa (no DST)",
        "UTC+14  Kiritimati"
    )
}

// What the Tricorder's IR Receive screen is showing (first byte of the IR Receive packet)
object IrRxScreen {
    const val MENU = 0
    const val DATA = 1
    const val CLONE = 2
    const val CONFIRM_CANCEL = 3      // "Discard the new codes?"
    const val CONFIRM_RESTORE = 4     // "Go back to the default codes?"
    const val DONE = 5                // a result: see IrRxData.doneKind
}

// Commands for the IR Receive screen (see TricorderProtocol.irReceiveCommand)
object IrRxActions {
    const val START_CLONE = 1
    const val OPEN_DATA = 2
    const val BACK_TO_MENU = 3
}

// The note under the clone prompt
object IrRxNotes {
    const val NONE = 0
    const val GOT = 1
    const val SKIPPED = 2
    const val REDO = 3
    const val REPEAT = 4
    const val TOO_LONG = 5
}

object IrProtocols {
    const val UNKNOWN = 0
    const val NEC = 1
    const val NEC_REPEAT = 2
    const val SAMSUNG = 3
    const val SONY = 4

    fun name(protocol: Int): String = when (protocol) {
        NEC -> "NEC"
        NEC_REPEAT -> "NEC repeat"
        SAMSUNG -> "Samsung"
        SONY -> "Sony SIRC"
        else -> "Unknown"
    }
}

// The Tricorder's buttons, as used in the BUTTON command
object Buttons {
    const val ENTER = 1
    const val UP = 2
    const val RIGHT = 3
    const val DOWN = 4
    const val LEFT = 5
}

data class MotionData(
    val headingDeg: Double?,       // 0-360, clockwise from north, declination included (as on the Tricorder's screen)
    val pitchDeg: Double?,
    val rollDeg: Double?,
    val fieldUt: Double?,          // calibrated magnetic field strength
    val heldLevel: Boolean,
    val valid: Boolean,            // the Tricorder has produced compass values at least once
    val calibrated: Boolean,
    val live: Boolean,             // the Navigation screen is open on the Tricorder and updating
    val declinationDeg: Double?,   // the compass declination in use (east positive); null = the Tricorder does not report it (protocol before v9)
    val declinationSaved: Boolean  // the declination is saved in the Tricorder's flash
)

data class SoundData(
    val levelDb: Double,           // dB SPL, time-weighted
    val maxDb: Double,
    val leqDb: Double,
    val peakDb: Double,
    val aWeighted: Boolean,        // otherwise flat
    val slow: Boolean,             // otherwise Fast
    val live: Boolean,             // the dB Meter screen is open on the Tricorder
    val valid: Boolean
)

// The proximity meter (protocol v17), from the Tricorder's APDS-9960 sensor. Not a distance in centimetres: the sensor measures how much of its
// own infrared light comes back, which rises as an object gets closer (and is higher for light-coloured objects).
data class ProximityData(
    val sensorFound: Boolean,
    val live: Boolean,                 // the Proximity screen is open on the Tricorder and readings are arriving
    val zeroing: Boolean,              // measuring the empty reading
    val detected: Boolean,
    val touching: Boolean,
    val soundOn: Boolean,
    val blocked: Boolean,              // the empty reading was very high: something is on or very near the sensor
    val hasData: Boolean,              // the screen is open (false = the Tricorder sends zeros)
    val sensitivity: Int,              // 1-5
    val reading: Int,                  // latest raw reading 0-255
    val emptyReading: Int,
    val signal: Int,                   // reading above the empty reading
    val closeness: Int,                // 0-100 while detected
    val beepIntervalMs: Int            // 0 = none, or a steady tone when touching
)

// A message the Tricorder received over its Meshtastic node (protocol v19)
data class MeshMessage(val sender: String, val text: String)

// What the Tricorder holds: up to 8 messages, newest first (a null is a message whose pieces haven't all arrived yet), and the
// result of the last send: 0 none, 1 sent, 2 too soon after the last one, 3 nothing to send, 4 no GPS fix, 5 bad pieces,
// 6 no sensor reading, 7 the Tricorder is not connected to its node yet.
// sendCounter goes up on every send attempt, so the phone can tell a new result from an old one.
data class MeshData(
    val received: Int,                 // messages received since the Tricorder started (low 8 bits)
    val stored: Int,
    val lastResult: Int,
    val sendCounter: Int,
    val nodeReady: Boolean,            // the Tricorder is connected to its Meshtastic node and can send
    val messages: List<MeshMessage?>
)

// The Tricorder sends its messages in 13-byte pieces, cycling through them; this puts them back together
class MeshAssembler {
    private var received = -1
    private var messages: Array<MeshMessage?> = arrayOfNulls(0)
    private val parts = HashMap<Int, Array<ByteArray?>>()

    fun reset() {
        received = -1
        messages = arrayOfNulls(0)
        parts.clear()
    }

    fun feed(data: ByteArray): MeshData? {
        if (data.size < TricorderProtocol.MESH_LENGTH) return null
        if ((data[0].toInt() and 0x01) == 0) return null
        val total = data[1].toInt() and 0xFF
        val stored = (data[2].toInt() and 0xFF).coerceIn(0, 8)
        val slot = (data[3].toInt() and 0xFF) shr 4
        val piece = data[3].toInt() and 0x0F
        val pieces = data[4].toInt() and 0xFF
        if (total != received || messages.size != stored) {
            received = total
            messages = arrayOfNulls(stored)
            parts.clear()
        }
        if (pieces in 1..9 && slot < stored) {
            val arr = parts.getOrPut(slot) { arrayOfNulls(pieces) }
            if (arr.size == pieces && piece < pieces) {
                arr[piece] = data.copyOfRange(7, 20)
                if (arr.all { it != null }) {
                    val all = ByteArray(pieces * 13)
                    for (i in 0 until pieces) System.arraycopy(arr[i]!!, 0, all, i * 13, 13)
                    var z = 0
                    while (z < all.size && all[z].toInt() != 0) z++
                    var e = z + 1
                    while (e < all.size && all[e].toInt() != 0) e++
                    val name = String(all, 0, z, Charsets.US_ASCII)
                    val text = if (z + 1 <= e && z + 1 <= all.size) String(all, z + 1, e - z - 1, Charsets.US_ASCII) else ""
                    messages[slot] = MeshMessage(name, text)
                }
            }
        }
        return MeshData(total, stored, data[5].toInt() and 0xFF, data[6].toInt() and 0xFF, (data[0].toInt() and 0x02) != 0, messages.toList())
    }
}

// A surveyed point (protocol v18): the average of the fixes collected on the Tricorder
data class SurveyPoint(
    val latitude: Double,
    val longitude: Double,
    val altitudeM: Double,
    val spreadM: Double,               // how far the fixes scatter around their average (not the accuracy)
    val fixes: Int,
    val hdop: Double
)

// The GPS survey (protocol v18). The Tricorder sends the live state in every packet and one record (live, point 1, point 2 or the line) per
// packet, so the phone keeps the latest of each in this object (see parseSurvey).
data class SurveyData(
    val hasData: Boolean,              // the Survey screen is open on the Tricorder
    val gpsFix: Boolean,
    val fixGood: Boolean,              // the latest fix counted (False while collecting = weak fix)
    val feet: Boolean,                 // the Tricorder is showing feet
    val mode: Int,                     // 0 start, 1 collecting, 2 result, 3 poor fix
    val point: Int,                    // the point being collected or shown (1 or 2)
    val durationSec: Int,
    val remainingSec: Int,
    val satellites: Int,
    val fixes: Int,                    // fixes counted so far while collecting
    val hdop: Double?,
    val liveSpreadM: Double,
    val point1: SurveyPoint?,
    val point2: SurveyPoint?,
    val distanceM: Double?,
    val trueBearingDeg: Double?,
    val magneticBearingDeg: Double?
)

// The light meter (protocol v16), from the Tricorder's APDS-9960 sensor. Lux with the Tricorder's calibration factor applied.
data class LightData(
    val lux: Double,
    val minLux: Double,                // lowest and highest since the Tricorder's screen was opened or reset
    val maxLux: Double,
    val calibration: Double,           // the factor set with UP / DOWN on the Tricorder (1.00 = none)
    val kelvin: Int,                   // colour temperature, calibrated; 0 = none (too little light, or not white light)
    val clearCounts: Int,              // raw count of the sensor's clear channel (65535 or the range's full scale = saturated)
    val range: Int,                    // 0-8: the sensor's gain / integration range in use (higher = more sensitive)
    val valid: Boolean,                // a reading exists
    val live: Boolean,                 // the Light Meter screen is open on the Tricorder and updating
    val hold: Boolean,                 // the Tricorder's reading is held
    val overRange: Boolean,
    val noSensor: Boolean
) {
    val cctName: String get() = when {
        kelvin <= 0 -> "--"
        kelvin < 2500 -> "CANDLE"
        kelvin < 3500 -> "WARM"
        kelvin < 4500 -> "NEUTRAL"
        kelvin < 5800 -> "DAYLIGHT"
        else -> "COOL"
    }
    val footCandles: Double get() = lux / 10.764
    val scene: String get() = when {
        lux < 1.0 -> "DARK"
        lux < 50.0 -> "DIM"
        lux < 400.0 -> "INDOOR"
        lux < 2000.0 -> "BRIGHT ROOM"
        lux < 10000.0 -> "OVERCAST"
        lux < 50000.0 -> "DAYLIGHT"
        else -> "FULL SUN"
    }
}

// The seismometer (protocol v13). "Shaking" is the acceleration left after gravity is taken away, in any direction, in mg.
data class SeismoData(
    val rmsMg: Double,                 // shaking now: RMS over about the last second
    val peakSincePacketMg: Double,     // the strongest shake since the previous packet
    val peakSessionMg: Double,         // the strongest shake since reset on the Tricorder
    val events: Int,
    val floorMg: Double,               // noise floor
    val rangeIndex: Int,               // 0-7: the Tricorder's seismograph full scale, see SeismoRanges
    val live: Boolean,                 // the Seismometer screen is open on the Tricorder and updating
    val valid: Boolean,
    val eventActive: Boolean,
    val waiting: Boolean,              // getting ready (after start-up or a long pause): the numbers are not meaningful yet
    val measuring: Boolean = true      // the numbers are current, on any screen (flag bit 4; the firmware measures in the background)
) {
    val rangeMg: Double get() = SeismoRanges.mg(rangeIndex)
}

object SeismoRanges {
    val MG = doubleArrayOf(2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0)
    fun mg(index: Int): Double = MG[index.coerceIn(0, MG.size - 1)]
    fun label(index: Int): String {
        val v = mg(index)
        return if (v >= 100.0) String.format(Locale.US, "%.1f g", v / 1000.0) else String.format(Locale.US, "%d mg", v.toInt())
    }
}

data class FieldsData(
    val metalUt: Double?,              // metal detector: field magnitude
    val metalDeviationUt: Double?,     // metal detector: deviation from the baseline
    val metalBaselineUt: Double?,
    val emfUt: Double?,                // EMF meter: field magnitude
    val metalLive: Boolean,
    val metalValid: Boolean,
    val metalDetected: Boolean,
    val emfLive: Boolean,
    val emfValid: Boolean,
    val detectionThresholdUt: Int,
    val emfFullScaleUt: Int
)

// mode: 0 setup, 1 countdown, 2 timing, 3 results
data class ShotStatusData(
    val mode: Int,
    val delaySeconds: Int,
    val sensitivity: Int,
    val countdownSeconds: Int,         // seconds left while counting down
    val shotCount: Int,
    val overflow: Boolean,             // more than 99 sounds
    val live: Boolean,
    val valid: Boolean,
    val elapsedUs: Long                // timing: time since the start beep; results: time of the last shot
)

// One group of up to four entries of a list; a null entry is an empty slot past the end of the list
data class ListPacket(
    val kind: Int,
    val start: Int,
    val total: Int,
    val values: List<Long?>
)

// state: 0 ready, 1 running, 2 stopped
data class StopwatchData(
    val elapsedMs: Long,
    val state: Int,
    val laps: Int,
    val live: Boolean,
    val valid: Boolean
)

// state: 0 setting, 1 running, 2 paused, 3 time up
data class CountdownData(
    val remainingMs: Long,
    val setSeconds: Int,
    val state: Int,
    val live: Boolean,
    val valid: Boolean
)

data class SpectrumData(
    val bands: List<Int>,          // 16 band levels, dB SPL (0 = nothing)
    val peakHz: Int,
    val peakDb: Int,
    val live: Boolean,             // the Spectrum screen is open on the Tricorder and updating
    val valid: Boolean
)

private fun littleEndian(data: ByteArray): ByteBuffer = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN)

private fun u8(bb: ByteBuffer, index: Int): Int = bb.get(index).toInt() and 0xFF
private fun u16(bb: ByteBuffer, index: Int): Int = bb.getShort(index).toInt() and 0xFFFF
private fun u32(bb: ByteBuffer, index: Int): Long = bb.getInt(index).toLong() and 0xFFFFFFFFL

fun parseEnvironment(data: ByteArray): EnvironmentData? {
    if (data.size < TricorderProtocol.ENVIRONMENT_LENGTH) return null
    val bb = littleEndian(data)
    val rawTemperature = bb.getShort(0).toInt()          // signed, 0.01 degC
    val rawHumidity = u16(bb, 2)                         // 0.01 %
    val rawPressure = u32(bb, 4)                         // Pa
    val uptime = u32(bb, 8)                              // ms
    return EnvironmentData(
        temperatureC = if (rawTemperature == -32768) null else rawTemperature / 100.0,
        humidityPct = if (rawHumidity == 0xFFFF) null else rawHumidity / 100.0,
        pressureHPa = if (rawPressure == 0L) null else rawPressure / 100.0,
        uptimeMs = uptime
    )
}

fun parsePosition(data: ByteArray): PositionData? {
    if (data.size < TricorderProtocol.POSITION_LENGTH) return null
    val bb = littleEndian(data)
    val latitudeRaw = bb.getInt(0)                       // signed, 1e-7 degrees
    val longitudeRaw = bb.getInt(4)
    val altitudeRaw = bb.getInt(8)                       // signed, cm
    val speedRaw = u16(bb, 12)                           // cm/s
    val courseRaw = u16(bb, 14)                          // 0.1 degrees
    val satellitesRaw = u8(bb, 16)
    val hdopRaw = u8(bb, 17)                             // 0.1
    val ageRaw = u8(bb, 18)                              // seconds
    val flags = u8(bb, 19)

    val locationValid = (flags and 0x01) != 0
    val altitudeValid = (flags and 0x02) != 0
    val speedValid = (flags and 0x04) != 0
    val courseValid = (flags and 0x08) != 0

    return PositionData(
        hasFix = locationValid,
        latitude = if (locationValid) latitudeRaw / 1e7 else null,
        longitude = if (locationValid) longitudeRaw / 1e7 else null,
        altitudeM = if (altitudeValid) altitudeRaw / 100.0 else null,
        speedMps = if (speedValid && speedRaw != 0xFFFF) speedRaw / 100.0 else null,
        courseDeg = if (courseValid && courseRaw != 0xFFFF) courseRaw / 10.0 else null,
        satellites = if (satellitesRaw == 0xFF) null else satellitesRaw,
        hdop = if (hdopRaw == 0xFF) null else hdopRaw / 10.0,
        fixAgeSec = if (ageRaw == 0xFF) null else ageRaw
    )
}

fun parseDevice(data: ByteArray): DeviceData? {
    if (data.size < 14) return null
    val bb = littleEndian(data)
    val firmwareRaw = if (data.size >= TricorderProtocol.DEVICE_LENGTH_V5) u16(bb, 14) else 0xFFFF
    val irMask = if (data.size >= TricorderProtocol.DEVICE_LENGTH_V6) (u8(bb, 16) or (u8(bb, 17) shl 8) or (u8(bb, 18) shl 16)) else null
    val zoneRaw = if (data.size >= TricorderProtocol.DEVICE_LENGTH) u8(bb, 19) else 255
    return DeviceData(
        batteryMv = u16(bb, 0),
        batteryPct = u8(bb, 2),
        screenId = u8(bb, 3),
        uptimeMs = u32(bb, 4),
        freeBytes = u32(bb, 8),
        protocolVersion = u8(bb, 12),
        firmware = if (firmwareRaw == 0xFFFF) null else firmwareRaw / 1000.0,
        remoteEnabled = (u8(bb, 13) and 0x01) != 0,
        remoteBusy = (u8(bb, 13) and 0x02) != 0,
        remoteHookMissing = (u8(bb, 13) and 0x04) != 0,
        irMask = irMask,
        timeZone = if (zoneRaw in 0 until TimeZones.NAMES.size) zoneRaw else null,
        timeZoneSaved = (u8(bb, 13) and 0x08) != 0
    )
}

fun parseIrReceive(data: ByteArray): IrRxData? {
    if (data.size < TricorderProtocol.IR_RECEIVE_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 1)
    val dup = u8(bb, 6)
    val proto = u8(bb, 7)
    return IrRxData(
        screen = u8(bb, 0),
        live = (flags and 0x01) != 0,
        clonedSet = (flags and 0x02) != 0,
        saved = (flags and 0x04) != 0,
        haveFlash = (flags and 0x08) != 0,
        haveFrame = (flags and 0x10) != 0,
        prompt = u8(bb, 2),
        doneKind = u8(bb, 3),
        noteCode = u8(bb, 4),
        noteSlot = u8(bb, 5),
        dupSlot = if (dup == 255) null else dup,
        protocol = if (proto == 255) null else proto,
        bits = u8(bb, 8),
        value = u32(bb, 9),
        pulses = u16(bb, 13),
        counter = u8(bb, 15),
        recordedMask = u8(bb, 16) or (u8(bb, 17) shl 8) or (u8(bb, 18) shl 16)
    )
}

fun parseMotion(data: ByteArray): MotionData? {
    if (data.size < TricorderProtocol.MOTION_LENGTH) return null
    val bb = littleEndian(data)
    val heading = u16(bb, 0)                              // 0.1 degrees
    val pitch = bb.getShort(2).toInt()                    // signed, 0.1 degrees
    val roll = bb.getShort(4).toInt()
    val field = u16(bb, 6)                                // 0.1 uT
    val flags = u8(bb, 8)
    val declX100 = if (data.size >= TricorderProtocol.MOTION_LENGTH_V9) bb.getShort(10).toInt() else -32768
    val declRaw = if (declX100 == -32768) null else declX100 / 100.0
    return MotionData(
        headingDeg = if (heading == 0xFFFF) null else heading / 10.0,
        pitchDeg = if (pitch == -32768) null else pitch / 10.0,
        rollDeg = if (roll == -32768) null else roll / 10.0,
        fieldUt = if (field == 0xFFFF) null else field / 10.0,
        heldLevel = (flags and 0x01) != 0,
        valid = (flags and 0x02) != 0,
        calibrated = (flags and 0x04) != 0,
        live = (flags and 0x08) != 0,
        declinationDeg = declRaw,
        declinationSaved = data.size >= TricorderProtocol.MOTION_LENGTH_V9 && (u8(bb, 9) and 0x01) != 0
    )
}

fun parseSound(data: ByteArray): SoundData? {
    if (data.size < TricorderProtocol.SOUND_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 8)
    return SoundData(
        levelDb = u16(bb, 0) / 10.0,
        maxDb = u16(bb, 2) / 10.0,
        leqDb = u16(bb, 4) / 10.0,
        peakDb = u16(bb, 6) / 10.0,
        aWeighted = (flags and 0x01) != 0,
        slow = (flags and 0x02) != 0,
        live = (flags and 0x04) != 0,
        valid = (flags and 0x08) != 0
    )
}

// Folds one survey packet into what the phone already knows
fun parseSurvey(data: ByteArray, previous: SurveyData?): SurveyData? {
    if (data.size < TricorderProtocol.SURVEY_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 0)
    val empty = SurveyData(false, false, false, false, 0, 1, 60, 0, 0, 0, null, 0.0, null, null, null, null, null)
    if ((flags and 0x01) == 0) return empty
    val haveP1 = (flags and 0x08) != 0
    val haveP2 = (flags and 0x10) != 0
    val rec = u8(bb, 8)
    val hdopRaw = u8(bb, 7)
    var p1 = if (haveP1) previous?.point1 else null
    var p2 = if (haveP2) previous?.point2 else null
    var dist = if (haveP1 && haveP2) previous?.distanceM else null
    var trueB = if (haveP1 && haveP2) previous?.trueBearingDeg else null
    var magB = if (haveP1 && haveP2) previous?.magneticBearingDeg else null
    var fixes = u8(bb, 6)
    var hdop: Double? = if (hdopRaw == 255) null else hdopRaw / 10.0
    var spread = previous?.liveSpreadM ?: 0.0
    if (rec == 1 || rec == 2) {
        val point = SurveyPoint(
            latitude = bb.getInt(10) / 1e7,
            longitude = bb.getInt(14) / 1e7,
            altitudeM = bb.getShort(18).toInt() / 10.0,
            spreadM = u8(bb, 9) / 10.0,
            fixes = fixes,
            hdop = hdopRaw / 10.0
        )
        if (rec == 1) p1 = point else p2 = point
        // the live fields belong to the live record, so keep the earlier ones
        fixes = previous?.fixes ?: 0
        hdop = previous?.hdop
    } else if (rec == 3) {
        val d = bb.getFloat(10).toDouble()
        dist = if (d.isFinite()) d else null
        trueB = u16(bb, 14) / 10.0
        magB = u16(bb, 16) / 10.0
        fixes = previous?.fixes ?: 0
        hdop = previous?.hdop
    } else {
        spread = u16(bb, 10) / 100.0
    }
    return SurveyData(
        hasData = true,
        gpsFix = (flags and 0x02) != 0,
        fixGood = (flags and 0x04) != 0,
        feet = (flags and 0x20) != 0,
        mode = u8(bb, 1).coerceIn(0, 3),
        point = u8(bb, 2).coerceIn(1, 2),
        durationSec = u8(bb, 3),
        remainingSec = u8(bb, 4),
        satellites = u8(bb, 5),
        fixes = fixes,
        hdop = hdop,
        liveSpreadM = spread,
        point1 = p1, point2 = p2,
        distanceM = dist, trueBearingDeg = trueB, magneticBearingDeg = magB
    )
}

fun parseProximity(data: ByteArray): ProximityData? {
    if (data.size < TricorderProtocol.PROXIMITY_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 0)
    return ProximityData(
        sensorFound = (flags and 0x01) != 0,
        live = (flags and 0x02) != 0,
        zeroing = (flags and 0x04) != 0,
        detected = (flags and 0x08) != 0,
        touching = (flags and 0x10) != 0,
        soundOn = (flags and 0x20) != 0,
        blocked = (flags and 0x40) != 0,
        hasData = (flags and 0x80) != 0,
        sensitivity = u8(bb, 1).coerceIn(1, 5),
        reading = u8(bb, 2),
        emptyReading = u8(bb, 3),
        signal = u8(bb, 4),
        closeness = u8(bb, 5).coerceIn(0, 100),
        beepIntervalMs = u16(bb, 6)
    )
}

fun parseLight(data: ByteArray): LightData? {
    if (data.size < TricorderProtocol.LIGHT_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 0)
    return LightData(
        lux = bb.getFloat(2).toDouble().takeIf { it.isFinite() && it >= 0.0 } ?: 0.0,
        minLux = bb.getFloat(6).toDouble().takeIf { it.isFinite() && it >= 0.0 } ?: 0.0,
        maxLux = bb.getFloat(10).toDouble().takeIf { it.isFinite() && it >= 0.0 } ?: 0.0,
        calibration = u16(bb, 14) / 1000.0,
        clearCounts = u16(bb, 16),
        kelvin = u16(bb, 18),
        range = u8(bb, 1).coerceIn(0, 8),
        valid = (flags and 0x01) != 0,
        live = (flags and 0x02) != 0,
        hold = (flags and 0x04) != 0,
        overRange = (flags and 0x08) != 0,
        noSensor = (flags and 0x10) != 0
    )
}

fun parseSeismo(data: ByteArray): SeismoData? {
    if (data.size < TricorderProtocol.SEISMO_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 0)
    return SeismoData(
        rmsMg = u16(bb, 2) / 100.0,
        peakSincePacketMg = u16(bb, 4) / 10.0,
        peakSessionMg = u16(bb, 6) / 10.0,
        events = u16(bb, 8),
        floorMg = u16(bb, 10) / 100.0,
        rangeIndex = u8(bb, 1).coerceIn(0, SeismoRanges.MG.size - 1),
        live = (flags and 0x02) != 0,
        valid = (flags and 0x01) != 0,
        eventActive = (flags and 0x04) != 0,
        waiting = (flags and 0x08) != 0,
        measuring = (flags and 0x10) != 0
    )
}

fun parseSpectrum(data: ByteArray): SpectrumData? {
    if (data.size < TricorderProtocol.SPECTRUM_LENGTH) return null
    val bb = littleEndian(data)
    val bands = ArrayList<Int>()
    for (i in 0 until TricorderProtocol.SPECTRUM_BANDS) bands.add(u8(bb, i))
    val flags = u8(bb, 19)
    return SpectrumData(
        bands = bands,
        peakHz = u16(bb, 16),
        peakDb = u8(bb, 18),
        live = (flags and 0x01) != 0,
        valid = (flags and 0x02) != 0
    )
}

fun parseFields(data: ByteArray): FieldsData? {
    if (data.size < TricorderProtocol.FIELDS_LENGTH) return null
    val bb = littleEndian(data)
    val metal = u16(bb, 0)                                 // 0.1 uT, 0xFFFF = no reading
    val deviation = u16(bb, 2)
    val baseline = u16(bb, 4)
    val emf = u16(bb, 6)
    val flags = u8(bb, 8)
    return FieldsData(
        metalUt = if (metal == 0xFFFF) null else metal / 10.0,
        metalDeviationUt = if (deviation == 0xFFFF) null else deviation / 10.0,
        metalBaselineUt = if (baseline == 0xFFFF) null else baseline / 10.0,
        emfUt = if (emf == 0xFFFF) null else emf / 10.0,
        metalLive = (flags and 0x01) != 0,
        metalValid = (flags and 0x02) != 0,
        metalDetected = (flags and 0x04) != 0,
        emfLive = (flags and 0x08) != 0,
        emfValid = (flags and 0x10) != 0,
        detectionThresholdUt = u8(bb, 10),
        emfFullScaleUt = u8(bb, 11)
    )
}

fun parseShotStatus(data: ByteArray): ShotStatusData? {
    if (data.size < TricorderProtocol.SHOT_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 5)
    return ShotStatusData(
        mode = u8(bb, 0),
        delaySeconds = u8(bb, 1),
        sensitivity = u8(bb, 2),
        countdownSeconds = u8(bb, 3),
        shotCount = u8(bb, 4),
        overflow = (flags and 0x01) != 0,
        live = (flags and 0x02) != 0,
        valid = (flags and 0x04) != 0,
        elapsedUs = u32(bb, 6)
    )
}

fun parseList(data: ByteArray): ListPacket? {
    if (data.size < TricorderProtocol.LIST_LENGTH) return null
    val bb = littleEndian(data)
    val values = ArrayList<Long?>()
    for (k in 0 until 4) {
        val v = u32(bb, 3 + 4 * k)
        values.add(if (v == 0xFFFFFFFFL) null else v)
    }
    return ListPacket(kind = u8(bb, 0), start = u8(bb, 1), total = u8(bb, 2), values = values)
}

fun parseStopwatch(data: ByteArray): StopwatchData? {
    if (data.size < TricorderProtocol.STOPWATCH_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 6)
    return StopwatchData(
        elapsedMs = u32(bb, 0),
        state = u8(bb, 4),
        laps = u8(bb, 5),
        live = (flags and 0x01) != 0,
        valid = (flags and 0x02) != 0
    )
}

fun parseCountdown(data: ByteArray): CountdownData? {
    if (data.size < TricorderProtocol.COUNTDOWN_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 7)
    return CountdownData(
        remainingMs = u32(bb, 0),
        setSeconds = u16(bb, 4),
        state = u8(bb, 6),
        live = (flags and 0x01) != 0,
        valid = (flags and 0x02) != 0
    )
}

fun ByteArray.toHex(): String = joinToString(" ") { "%02x".format(it.toInt() and 0xFF) }


// ---------------------------------------------------------------------------------------- waypoints (protocol v15)

// The same rule as the Tricorder's: capitals, digits and  space - _ . /  only, at most 8 characters, no spaces at the ends
fun cleanWaypointName(text: String): String {
    val sb = StringBuilder()
    for (ch in text.uppercase()) {
        if (sb.length >= TricorderProtocol.WAYPOINT_NAME_LENGTH) break
        val ok = ch in 'A'..'Z' || ch in '0'..'9' || ch == ' ' || ch == '-' || ch == '_' || ch == '.' || ch == '/'
        if (!ok) continue
        if (sb.isEmpty() && ch == ' ') continue
        sb.append(ch)
    }
    return sb.toString().trimEnd()
}

data class Waypoint(val name: String, val latitude: Double, val longitude: Double)

// What the Tricorder says about the last waypoint command (the result code in the Waypoints packet)
object WaypointResults {
    const val OK = 1
    fun text(code: Int): String = when (code) {
        1 -> "Done"
        2 -> "The Tricorder's list is full (30)"
        3 -> "Not a position the Tricorder accepts (out of range, or an MGRS reference that does not exist)"
        4 -> "The list changed on the Tricorder: look again and retry"
        5 -> "That name has nothing usable in it"
        6 -> "The Tricorder did not understand the command"
        else -> "No answer yet"
    }
}

// One packet of the waypoint list: the list is sent one entry at a time, round and round (20 bytes).
data class WaypointPacket(
    val count: Int,                // how many waypoints the Tricorder has
    val index: Int,                // the entry in this packet, -1 if the list is empty
    val activeIndex: Int,          // the waypoint being guided to, -1 = none
    val entry: Waypoint?,          // null if the list is empty
    val ackToggle: Boolean,        // flips with every command the Tricorder has carried out (or refused)
    val resultCode: Int            // the result of the last command, see WaypointResults
)

fun parseWaypoint(data: ByteArray): WaypointPacket? {
    if (data.size < TricorderProtocol.WAYPOINT_LENGTH) return null
    val bb = littleEndian(data)
    val flags = u8(bb, 0)
    val count = u8(bb, 1)
    val index = u8(bb, 2)
    val active = u8(bb, 3)
    if (count > TricorderProtocol.WAYPOINT_MAX) return null
    var entry: Waypoint? = null
    if (count > 0 && index < count) {
        val lat = bb.getInt(4) / 1e7
        val lon = bb.getInt(8) / 1e7
        val sb = StringBuilder()
        for (k in 0 until TricorderProtocol.WAYPOINT_NAME_LENGTH) {
            val c = u8(bb, 12 + k)
            if (c == 0) break
            sb.append(c.toChar())
        }
        entry = Waypoint(sb.toString(), lat, lon)
    }
    return WaypointPacket(
        count = count,
        index = if (entry == null) -1 else index,
        activeIndex = if (active < count) active else -1,
        entry = entry,
        ackToggle = (flags and 0x08) != 0,
        resultCode = (flags shr 4) and 0x0F
    )
}
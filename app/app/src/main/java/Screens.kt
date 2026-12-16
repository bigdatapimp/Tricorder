package com.example.tricorder

import android.bluetooth.BluetoothAdapter
import android.content.Intent
import android.net.Uri
import android.os.SystemClock
import android.provider.Settings
import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import androidx.core.content.ContextCompat
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.delay
import java.util.Locale

// ---------------------------------------------------------------------------------------- the menu tree
// It follows the Tricorder's own menus. An item with route = null isn't available in the app yet (greyed out).

data class MenuItem(val title: String, val route: String?)
data class MenuCategory(val id: String, val title: String, val color: Color, val items: List<MenuItem>)

val MenuTree = listOf(
    MenuCategory(
        "geo", "Geological", LcarsOrange,
        listOf(MenuItem("Metal Detector", "mdet"), MenuItem("EMF Meter", "emf"), MenuItem("Navigation", "pos"), MenuItem("Seismometer", "seis"), MenuItem("Waypoints", "wpt"), MenuItem("GPS Survey", "svy"))
    ),
    MenuCategory(
        "env", "Environmental", LcarsPeach,
        listOf(MenuItem("Atmospheric", "atmo"), MenuItem("dB Meter", "snd"), MenuItem("Spectrum", "spc"), MenuItem("Light Meter", "lux"), MenuItem("Live Audio", "mic"))
    ),
    MenuCategory(
        "comms", "Communications", LcarsLilac,
        listOf(
            MenuItem("Bluetooth", "connect"), MenuItem("Remote Pad", "rpad"),
            MenuItem("IR Send", "irs"), MenuItem("IR Receive", "irr"), MenuItem("Mesh", "msh")
        )
    ),
    MenuCategory(
        "utl", "Utility", LcarsSalmon,
        listOf(MenuItem("Shot Timer", "shot"), MenuItem("Stopwatch", "sw"), MenuItem("Countdown", "cd"), MenuItem("Proximity", "prx"), MenuItem("Data Log", "log"))
    ),
    MenuCategory(
        "sys", "System", LcarsBlue,
        listOf(MenuItem("System Info", "dev"), MenuItem("Time Zone", "tz"), MenuItem("Declination", "decl"), MenuItem("Reboot", "reboot"))
    )
)

fun titleForRoute(route: String): String {
    if (route == "main") return "Tricorder"
    if (route.startsWith("cat:")) {
        val id = route.removePrefix("cat:")
        return MenuTree.firstOrNull { it.id == id }?.title ?: "Tricorder"
    }
    return when (route) {
        "pos" -> "Navigation"
        "atmo" -> "Atmospheric"
        "snd" -> "dB Meter"
        "spc" -> "Spectrum"
        "lux" -> "Light Meter"
        "prx" -> "Proximity"
        "mic" -> "Live Audio"
        "mdet" -> "Metal Detector"
        "seis" -> "Seismometer"
        "wpt" -> "Waypoints"
        "svy" -> "GPS Survey"
        "msh" -> "Mesh"
        "emf" -> "EMF Meter"
        "shot" -> "Shot Timer"
        "sw" -> "Stopwatch"
        "cd" -> "Countdown"
        "dev" -> "System Info"
        "connect" -> "Bluetooth"
        "rpad" -> "Remote Pad"
        "irs" -> "IR Send"
        "irr" -> "IR Receive"
        "irc" -> "Remote Clone"
        "log" -> "Data Log"
        "tz" -> "Time Zone"
        "decl" -> "Declination"
        "reboot" -> "Reboot"
        "ird" -> "IR Data"
        else -> "Tricorder"
    }
}

// a little decoration in the LCARS manner
fun lcarsCode(seed: Int): String = "${47 + seed * 13}-${3000 + seed * 417}"

// ---------------------------------------------------------------------------------------- main menu

@Composable
fun MainMenuScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    Column(modifier = Modifier.fillMaxSize()) {
        Column(
            modifier = Modifier.weight(1f).verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            for ((index, category) in MenuTree.withIndex()) {
                LcarsButton(
                    label = category.title,
                    color = category.color,
                    code = lcarsCode(index)
                ) { onNavigate("cat:" + category.id) }
            }
        }
        DevicePanel(ble)
    }
}

// the Tricorder's system readout, pinned to the bottom of the main screen
@Composable
fun DevicePanel(ble: TricorderBle) {
    val connected = ble.linkState == LinkState.CONNECTED
    val dev = ble.deviceInfo
    Column(modifier = Modifier.fillMaxWidth().padding(top = 6.dp)) {
        LcarsSectionHeader("Tricorder status", LcarsBlue)
        if (!connected) {
            LcarsNote("No link to the tricorder", LcarsAlert)
        } else if (dev == null) {
            LcarsNote("Awaiting data...")
        } else {
            LcarsReadout("Battery", "${dev.batteryPct} %   ${fmt(dev.batteryMv / 1000.0, 2)} V")
            LcarsSegmentBar(dev.batteryPct, batteryColor(dev.batteryPct))
            LcarsReadout("Active screen", TricorderProtocol.screenName(dev.screenId))
            LcarsReadout("Uptime", formatDuration(dev.uptimeMs))
            LcarsReadout("Free memory", "${dev.freeBytes / 1024} KB")
            LcarsReadout("Firmware", formatFirmware(dev.firmware))
        }
    }
}

// The nRF52840's RAM, the 100 % of the Tricorder's free-memory bar (it shows the largest free block)
const val SYS_RAM_BYTES = 262144L

// Green above 40 %, yellow above 20 %, otherwise red: the same limits as the Tricorder's System Info screen
fun memoryColor(percent: Int): Color {
    return if (percent > 40) LcarsOk else if (percent > 20) LcarsGold else LcarsAlert
}

fun batteryColor(percent: Int): Color {
    return if (percent >= 50) LcarsOk else if (percent >= 20) LcarsGold else LcarsAlert
}

// ---------------------------------------------------------------------------------------- category menu

@Composable
fun CategoryScreen(categoryId: String, onNavigate: (String) -> Unit) {
    val category = MenuTree.firstOrNull { it.id == categoryId } ?: return
    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        for ((index, item) in category.items.withIndex()) {
            val route = item.route
            LcarsButton(
                label = item.title,
                color = category.color,
                enabled = route != null,
                code = if (route == null) "COMING SOON" else lcarsCode(index + 5)
            ) {
                if (route != null) onNavigate(route)
            }
        }
    }
}

// ---------------------------------------------------------------------------------------- readout screens

@Composable
fun NoLinkNotice(onNavigate: (String) -> Unit) {
    val ble = TricorderBle.get(LocalContext.current)
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        if (ble.linkState == LinkState.RECONNECTING) {
            LcarsNote("No link to the tricorder: reconnecting by itself", LcarsGold)
            LcarsNote(ble.statusText, LcarsLilac)
            LcarsNote("This needs Bluetooth switched on at the Tricorder (COMMS > Bluetooth).", LcarsLilac)
            LcarsButton(label = "Stop reconnecting", color = LcarsSalmon) { ble.disconnect() }
        } else {
            LcarsNote("No link to the tricorder", LcarsAlert)
            LcarsButton(label = "Connect", color = LcarsBlue) { onNavigate("connect") }
        }
    }
}

@Composable
fun AtmosphericScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    val env = ble.environment
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    if (env == null) {
        LcarsNote("Awaiting data...")
        return
    }
    val t = env.temperatureC
    val h = env.humidityPct
    val p = env.pressureHPa
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Temperature", LcarsPeach, compact = true)
        if (t == null) {
            LcarsReadout("Temperature", "--")
        } else {
            TemperatureBar("Temperature", t)
        }
        if (t != null && h != null && h > 0.0) {
            TemperatureBar("Dew point", dewPointC(t, h))
        }
        LcarsSectionHeader("Humidity", LcarsLilac, compact = true)
        if (h == null) {
            LcarsReadout("Humidity", "--")
        } else {
            LcarsHeatReading("Humidity", "${fmt(h, 1)} %", scaleFraction(h, 0.0, 100.0), "0 %", "100 %", reversed = true)
        }
        LcarsSectionHeader("Pressure", LcarsOrange, compact = true)
        if (p == null) {
            LcarsReadout("Pressure", "--")
        } else {
            LcarsHeatReading(
                "Pressure", "${fmt(p, 1)} hPa   ${fmt(p * INHG_PER_HPA, 2)} inHg",
                scaleFraction(p, PRESSURE_LOW_HPA, PRESSURE_HIGH_HPA),
                "${fmt(PRESSURE_LOW_HPA, 0)} hPa  ${fmt(PRESSURE_LOW_HPA * INHG_PER_HPA, 2)} inHg",
                "${fmt(PRESSURE_HIGH_HPA, 0)} hPa  ${fmt(PRESSURE_HIGH_HPA * INHG_PER_HPA, 2)} inHg"
            )
        }
        if (h != null && h > 0.0) {
            AtmoIconBlock(h, t, p)
        }
    }
}

// the ends of the blue-to-red scales on the Atmospheric screen
const val TEMP_LOW_C = -10.0
const val TEMP_HIGH_C = 45.0
const val PRESSURE_LOW_HPA = 970.0
const val PRESSURE_HIGH_HPA = 1050.0

private fun celsiusToF(c: Double): Double = c * 9.0 / 5.0 + 32.0

// A temperature in both units with its blue (cold) to red (hot) bar
@Composable
fun TemperatureBar(label: String, tempC: Double) {
    LcarsHeatReading(
        label, "${fmt(tempC, 1)} °C   ${fmt(celsiusToF(tempC), 1)} °F",
        scaleFraction(tempC, TEMP_LOW_C, TEMP_HIGH_C),
        "${fmt(TEMP_LOW_C, 0)} °C  ${fmt(celsiusToF(TEMP_LOW_C), 0)} °F",
        "${fmt(TEMP_HIGH_C, 0)} °C  ${fmt(celsiusToF(TEMP_HIGH_C), 0)} °F"
    )
}

// "LIVE" or a hint on how to make the Tricorder send this data
@Composable
fun LiveNote(live: Boolean, hint: String) {
    if (live) {
        LcarsNote("Live", LcarsOk)
    } else {
        LcarsNote("Not live - $hint", LcarsGold)
    }
}

// Why remote control can't be used right now. 'code' is a line of the sketch to show exactly as written.
class RemoteProblem(val message: String, val code: String?)

fun remoteProblem(ble: TricorderBle): RemoteProblem? {
    if (!ble.commandAvailable) {
        return RemoteProblem(
            "The Tricorder isn't offering remote control. Either its firmware is out of date, or Android is using an old " +
                    "list of the Tricorder's services: switch the phone's Bluetooth off and on, then connect again.",
            null
        )
    }
    val dev = ble.deviceInfo ?: return RemoteProblem("Waiting for the Tricorder's status...", null)
    if (!dev.remoteEnabled) {
        return RemoteProblem("Remote control is off. On the Tricorder: COMMS > Bluetooth, then press RIGHT.", null)
    }
    if (dev.remoteHookMissing) {
        return RemoteProblem(
            "The Tricorder receives the commands but never carries them out. Add the line below to loop() in the " +
                    "sketch, on the line right after the one that sets pressType.",
            "pressType = remoteApply(pressType, button);"
        )
    }
    return null
}

@Composable
fun RemoteProblemNote(problem: RemoteProblem) {
    LcarsNote(problem.message, LcarsLilac)
    if (problem.code != null) {
        Text(
            problem.code,
            color = LcarsPeach,
            fontSize = 13.sp,
            fontFamily = FontFamily.Monospace,
            modifier = Modifier.padding(bottom = 6.dp)
        )
    }
}

// The remote control's vital signs: each line says whether that link in the chain is working
@Composable
fun RemoteStatus(ble: TricorderBle) {
    val dev = ble.deviceInfo
    LcarsReadout("Command channel", if (ble.commandAvailable) "OK" else "MISSING")
    LcarsReadout("Remote control", if (dev == null) "--" else if (dev.remoteEnabled) "ON" else "off")
    LcarsReadout(
        "Commands applied",
        if (dev == null || !dev.remoteEnabled) "--" else if (dev.remoteHookMissing) "NO - see below" else "OK"
    )
    LcarsReadout("Tricorder busy", if (dev == null) "--" else if (dev.remoteBusy) "yes" else "no")
    LcarsReadout("Last command", ble.lastCommandStatus)
}

// Shown when a screen has no data: a button that opens the matching screen on the Tricorder, if remote control works
@Composable
fun OpenOnTricorder(ble: TricorderBle, screenId: Int) {
    val problem = remoteProblem(ble)
    if (problem != null) {
        RemoteProblemNote(problem)
    } else {
        LcarsButton(label = "Open on tricorder", color = LcarsBlue, compact = true) { ble.openScreen(screenId) }
    }
}

// The "Remote control" section of a screen: the controls while the screen is open on the Tricorder, otherwise a
// button to open it, or an explanation if remote control can't be used
@Composable
fun RemoteControls(ble: TricorderBle, live: Boolean, screenId: Int, content: @Composable ColumnScope.() -> Unit) {
    LcarsSectionHeader("Remote control", LcarsBlue)
    val problem = remoteProblem(ble)
    if (problem != null) {
        RemoteProblemNote(problem)
        return
    }
    if (!live) {
        LcarsButton(label = "Open on tricorder", color = LcarsBlue, compact = true) { ble.openScreen(screenId) }
        return
    }
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        content()
    }
}

@Composable
fun NavigationScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    val context = LocalContext.current
    var coordMode by rememberSaveable { mutableStateOf(CoordFormat.DECIMAL) }     // like RIGHT on the Tricorder
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val motion = ble.motion
    val pos = ble.position
    val lat = pos?.latitude
    val lon = pos?.longitude
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        // ---------------- compass
        LcarsSectionHeader("Compass", LcarsOrange)
        if (motion == null || !motion.valid) {
            LcarsNote("No compass data yet - open Navigation on the Tricorder (Geological menu)", LcarsGold)
        } else {
            LiveNote(motion.live, "open Navigation on the Tricorder")
            CompassDial(headingDeg = motion.headingDeg, active = motion.live)
            val heading = motion.headingDeg
            LcarsReadout("Heading", if (heading == null) "--" else "${fmt(heading, 0)}° ${cardinal(heading)}")
            val pitch = motion.pitchDeg
            val roll = motion.rollDeg
            LcarsReadout("Pitch", if (pitch == null) "--" else "${fmt(pitch, 1)}°")
            LcarsReadout("Roll", if (roll == null) "--" else "${fmt(roll, 1)}°")
            val field = motion.fieldUt
            LcarsReadout("Field strength", if (field == null) "--" else "${fmt(field, 1)} µT")
            LcarsReadout("Held level", if (motion.heldLevel) "YES" else "TILTED")
            if (!motion.calibrated) {
                LcarsNote("Compass not calibrated - hold ENTER on the Tricorder's Navigation screen", LcarsGold)
            }
        }

        // ---------------- position
        LcarsSectionHeader("Position", LcarsOrange)
        if (pos == null) {
            LcarsNote("Awaiting data...")
        } else if (!pos.hasFix || lat == null || lon == null) {
            LcarsNote("No GPS fix yet", LcarsGold)
            LcarsReadout("Satellites", pos.satellites?.toString() ?: "--")
        } else {
            LcarsButton(label = "Coordinates: ${CoordFormat.NAMES[coordMode]}", color = LcarsPeach, compact = true) {
                coordMode = CoordFormat.next(coordMode)
            }
            for ((label, value) in coordinateRows(lat, lon, coordMode)) {
                LcarsReadout(label, value)
            }
            val alt = pos.altitudeM
            LcarsReadout("Altitude", if (alt == null) "--" else "${fmt(alt, 1)} m   ${fmt(alt * 3.28084, 0)} ft")

            LcarsSectionHeader("Motion", LcarsPeach)
            val mps = pos.speedMps
            LcarsReadout("Speed mph", if (mps == null) "--" else fmt(mps * 2.236936, 1))
            LcarsReadout("Speed km/h", if (mps == null) "--" else fmt(mps * 3.6, 1))
            LcarsReadout("Speed knots", if (mps == null) "--" else fmt(mps * 1.943844, 1))
            val course = pos.courseDeg
            LcarsReadout("Course", if (course == null) "--" else "${fmt(course, 1)}°")

            LcarsSectionHeader("Receiver", LcarsLilac)
            LcarsReadout("Satellites", pos.satellites?.toString() ?: "--")
            LcarsReadout("HDOP", pos.hdop?.let { fmt(it, 1) } ?: "--")
            LcarsReadout("Fix age", pos.fixAgeSec?.let { "$it s" } ?: "--")

            Spacer(modifier = Modifier.height(10.dp))
            LcarsButton(label = "Open in maps", color = LcarsBlue, compact = true) {
                val uri = Uri.parse("geo:${fmt(lat, 6)},${fmt(lon, 6)}?q=${fmt(lat, 6)},${fmt(lon, 6)}(Tricorder)")
                try {
                    context.startActivity(Intent(Intent.ACTION_VIEW, uri))
                } catch (e: Exception) {
                    // no maps app installed
                }
            }
        }

        RemoteControls(ble, motion?.live == true, ScreenIds.NAVIGATION) {
            LcarsButton(label = "Calibrate compass", color = LcarsOrange, compact = true) {
                ble.sendButton(Buttons.ENTER, true)
            }
            Text(
                "ROTATE THE TRICORDER THROUGH EVERY DIRECTION FOR 15 SECONDS",
                color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp
            )
        }
    }
}

@Composable
fun SoundScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val snd = ble.sound
    if (snd == null || !snd.valid) {
        LcarsNote("No sound data yet - open dB Meter on the Tricorder (Environmental menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.SOUND)
        return
    }
    val numberColor = if (snd.live) LcarsPeach else LcarsPeach.copy(alpha = 0.5f)
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Sound level", LcarsPeach)
        LiveNote(snd.live, "open dB Meter on the Tricorder")
        Row(verticalAlignment = Alignment.Bottom) {
            Text(
                fmt(snd.levelDb, 1),
                color = numberColor,
                fontSize = 64.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace
            )
            Spacer(modifier = Modifier.width(10.dp))
            Column(modifier = Modifier.padding(bottom = 10.dp)) {
                Text(if (snd.aWeighted) "dBA" else "dB", color = LcarsLilac, fontSize = 22.sp, fontWeight = FontWeight.Bold)
                Text(if (snd.slow) "SLOW" else "FAST", color = LcarsLilac, fontSize = 14.sp, letterSpacing = 1.sp)
            }
        }
        LcarsLevelBar(
            value = snd.levelDb, min = 30.0, max = 120.0, marker = snd.maxDb,
            yellowAt = 70.0, redAt = 85.0, active = snd.live
        )
        LcarsLevelScale(listOf("30", "60", "90", "120"))

        LcarsSectionHeader("Statistics", LcarsLilac)
        LcarsReadout("Max", "${fmt(snd.maxDb, 1)} dB")
        LcarsReadout("Average (Leq)", "${fmt(snd.leqDb, 1)} dB")
        LcarsReadout("Peak", "${fmt(snd.peakDb, 1)} dB")

        LcarsSectionHeader("Last 30 seconds", LcarsBlue)
        LevelHistory(
            values = ble.soundHistory, minDb = 30f, maxDb = 120f,
            capacity = TricorderBle.SOUND_HISTORY_MAX
        )
        Text(
            "ON THE TRICORDER:  UP = A / FLAT   DOWN = FAST / SLOW   RIGHT = RESET",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, snd.live, ScreenIds.SOUND) {
            KeyRow {
                LcarsKey("A / Flat", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
                LcarsKey("Fast / Slow", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
            }
            KeyRow {
                LcarsKey("Reset max", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
            }
            KeyRow {
                LcarsKey("Cal -1 dB", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN, true) }
                LcarsKey("Cal +1 dB", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.UP, true) }
            }
        }
    }
}

@Composable
fun SpectrumScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val spc = ble.spectrum
    if (spc == null || !spc.valid) {
        LcarsNote("No spectrum data yet - open Spectrum on the Tricorder (Environmental menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.SPECTRUM)
        return
    }
    val edges = TricorderProtocol.SPECTRUM_EDGES_HZ
    val loudest = spc.bands.indices.maxByOrNull { spc.bands[it] }
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Spectrum", LcarsPeach)
        LiveNote(spc.live, "open Spectrum on the Tricorder")
        SpectrumBars(bands = spc.bands, active = spc.live)
        SpectrumLabels()

        LcarsSectionHeader("Strongest", LcarsOrange)
        LcarsReadout("Frequency", if (spc.peakHz <= 0) "--" else "${spc.peakHz} Hz")
        LcarsReadout("Level", if (spc.peakDb <= 0) "--" else "${spc.peakDb} dB")
        if (loudest != null && spc.bands[loudest] > 0) {
            LcarsReadout("Loudest band", "${fmt(edges[loudest], 0)}-${fmt(edges[loudest + 1], 0)} Hz")
            LcarsReadout("Band level", "${spc.bands[loudest]} dB")
        }
        Text(
            "BAR HEIGHT = LEVEL OF THE LOUDEST FREQUENCY IN EACH BAND, FLAT-WEIGHTED DB, 30 TO 110",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, spc.live, ScreenIds.SPECTRUM) {
            KeyRow {
                LcarsKey("Gain -5 dB", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                LcarsKey("Gain +5 dB", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
            }
        }
    }
}

@Composable
fun MetalDetectorScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val f = ble.fields
    if (f == null || !f.metalValid) {
        LcarsNote("No metal detector data yet - open Metal Detector on the Tricorder (Geological menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.METAL_DETECTOR)
        return
    }
    val threshold = f.detectionThresholdUt.toDouble()
    val deviation = f.metalDeviationUt ?: 0.0
    val field = f.metalUt
    val baseline = f.metalBaselineUt
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Metal detector", LcarsOrange)
        LiveNote(f.metalLive, "open Metal Detector on the Tricorder")
        LcarsBanner(
            text = if (f.metalDetected) "Metal detected" else "No metal",
            color = if (f.metalDetected) LcarsAlert else LcarsOk,
            active = f.metalLive
        )
        Spacer(modifier = Modifier.height(8.dp))
        LcarsReadout("Field", if (field == null) "--" else "${fmt(field, 1)} µT")
        LcarsReadout("Baseline", if (baseline == null) "--" else "${fmt(baseline, 1)} µT")
        LcarsReadout("Deviation", "${fmt(deviation, 1)} µT")
        LcarsReadout("Threshold", "${f.detectionThresholdUt} µT")
        Spacer(modifier = Modifier.height(8.dp))
        LcarsLevelBar(
            value = deviation, min = 0.0, max = 200.0, marker = threshold,
            yellowAt = threshold / 2.0, redAt = threshold, active = f.metalLive
        )
        LcarsLevelScale(listOf("0", "50", "100", "150", "200"))
        Text(
            "ON THE TRICORDER: HOLD ENTER TO RECALIBRATE THE BASELINE - KEEP AWAY FROM METAL",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, f.metalLive, ScreenIds.METAL_DETECTOR) {
            LcarsButton(label = "Recalibrate baseline", color = LcarsOrange, compact = true) {
                ble.sendButton(Buttons.ENTER, true)
            }
            Text(
                "TAKES ABOUT 10 SECONDS - KEEP THE TRICORDER AWAY FROM METAL",
                color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp
            )
        }
    }
}

@Composable
fun EmfMeterScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val f = ble.fields
    if (f == null || !f.emfValid) {
        LcarsNote("No EMF data yet - open EMF Meter on the Tricorder (Geological menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.EMF_METER)
        return
    }
    val emf = f.emfUt
    val full = f.emfFullScaleUt.coerceAtLeast(1).toDouble()
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("EMF meter", LcarsOrange)
        LiveNote(f.emfLive, "open EMF Meter on the Tricorder")
        BigReadout(
            if (emf == null) "--" else "${fmt(emf, 1)} µT",
            if (f.emfLive) LcarsPeach else LcarsPeach.copy(alpha = 0.5f)
        )
        LcarsLevelBar(
            value = emf ?: 0.0, min = 0.0, max = full, marker = null,
            yellowAt = full * 0.4, redAt = full * 0.7, active = f.emfLive
        )
        LcarsLevelScale(listOf("0", fmt(full / 2.0, 0), fmt(full, 0) + " µT"))
        Text(
            "THE EARTH'S OWN FIELD IS ABOUT 25 TO 65 µT. ELECTRONICS, MAGNETS AND IRON MAKE IT READ HIGHER.",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        if (!f.emfLive) {
            OpenOnTricorder(ble, ScreenIds.EMF_METER)
        }
    }
}

@Composable
fun ShotTimerScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val st = ble.shotStatus
    if (st == null || !st.valid) {
        LcarsNote("No shot timer data yet - open Shot Timer on the Tricorder (Utility menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.SHOT_TIMER)
        return
    }
    val now = rememberClock(50L)
    val live = st.live && (now - ble.shotStatusAtMs) < 2500L
    val times = ble.shotTimesUs
    val numberColor = if (live) LcarsPeach else LcarsPeach.copy(alpha = 0.5f)
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Shot timer", LcarsSalmon)
        LiveNote(live, "open Shot Timer on the Tricorder")

        if (st.mode == 0) {
            BigReadout("READY", if (live) LcarsOk else LcarsOk.copy(alpha = 0.5f))
            LcarsReadout("Countdown", "${st.delaySeconds} s")
            LcarsReadout("Sensitivity", "${st.sensitivity} / 8")
        } else if (st.mode == 1) {
            BigReadout("${st.countdownSeconds}", if (live) LcarsGold else LcarsGold.copy(alpha = 0.5f))
            LcarsNote("Get ready - the beep starts the timer", LcarsGold)
        } else if (st.mode == 2) {
            // keep the running time moving between packets
            val extraUs = if (live) (now - ble.shotStatusAtMs) * 1000L else 0L
            BigReadout("${formatSecondsUs(st.elapsedUs + extraUs)} s", numberColor)
            LcarsNote("Timing - press ENTER on the Tricorder to stop", LcarsGold)
        } else {
            BigReadout("${formatSecondsUs(st.elapsedUs)} s", numberColor)
            LcarsNote("Total time = the time of the last shot", LcarsLilac)
        }

        LcarsSectionHeader("Shots", LcarsPeach)
        LcarsReadout("Registered", "${st.shotCount}${if (st.overflow) "+" else ""}")
        if (times.isEmpty()) {
            LcarsNote(if (st.mode == 3) "No shots registered" else "Waiting for the first shot...", LcarsLilac)
        } else {
            for (i in times.indices) {
                val t = times[i]
                val previous = if (i > 0) times[i - 1] else 0L
                if (t < 0L || previous < 0L) {
                    LcarsReadout("#${i + 1}", "--")
                } else {
                    LcarsReadout("#${i + 1}   ${formatSecondsUs(t)} s", "split ${formatSecondsUs(t - previous)} s")
                }
            }
            val last = times[times.size - 1]
            if (last >= 0L) {
                LcarsSectionHeader("Summary", LcarsLilac)
                LcarsReadout("Total", "${formatSecondsUs(last)} s")
                LcarsReadout("Average split", "${formatSecondsUs(last / times.size)} s")
            }
        }

        RemoteControls(ble, live, ScreenIds.SHOT_TIMER) {
            if (st.mode == 0) {
                KeyRow {
                    LcarsKey("Delay -", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                    LcarsKey("Delay +", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
                }
                KeyRow {
                    LcarsKey("Sens -", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                    LcarsKey("Sens +", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
                }
                KeyRow {
                    LcarsKey("Start", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                }
            } else if (st.mode == 1) {
                KeyRow {
                    LcarsKey("Cancel", LcarsSalmon, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                }
            } else if (st.mode == 2) {
                KeyRow {
                    LcarsKey("Stop", LcarsAlert, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                }
            } else {
                KeyRow {
                    LcarsKey("New run", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                    LcarsKey("Setup", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                }
            }
        }
    }
}

@Composable
fun StopwatchScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val sw = ble.stopwatch
    if (sw == null || !sw.valid) {
        LcarsNote("No stopwatch data yet - open Stopwatch on the Tricorder (Utility menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.STOPWATCH)
        return
    }
    val now = rememberClock(50L)
    val live = sw.live && (now - ble.stopwatchAtMs) < 2500L
    val elapsed = if (sw.state == 1 && live) sw.elapsedMs + (now - ble.stopwatchAtMs) else sw.elapsedMs
    val laps = ble.lapTotalsMs
    val stateText = if (sw.state == 1) "RUNNING" else if (sw.state == 2) "STOPPED" else "READY"
    val stateColor = if (sw.state == 1) LcarsOk else if (sw.state == 2) LcarsAlert else LcarsLilac
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Stopwatch", LcarsSalmon)
        LiveNote(live, "open Stopwatch on the Tricorder")
        BigReadout(formatClockMs(elapsed), if (live) LcarsPeach else LcarsPeach.copy(alpha = 0.5f))
        Text(stateText, color = stateColor, fontSize = 16.sp, fontWeight = FontWeight.Bold, letterSpacing = 2.sp)

        LcarsSectionHeader("Laps", LcarsPeach)
        if (laps.isEmpty()) {
            LcarsNote("No laps", LcarsLilac)
        } else {
            for (i in laps.indices) {
                val total = laps[i]
                val previous = if (i > 0) laps[i - 1] else 0L
                if (total < 0L || previous < 0L) {
                    LcarsReadout("L${i + 1}", "--")
                } else {
                    LcarsReadout("L${i + 1}   ${formatClockMs(total - previous)}", formatClockMs(total))
                }
            }
        }
        Text(
            "ON THE TRICORDER:  ENTER = START / STOP   RIGHT = LAP   DOWN = RESET",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, live, ScreenIds.STOPWATCH) {
            KeyRow {
                LcarsKey(
                    if (sw.state == 1) "Stop" else "Start",
                    if (sw.state == 1) LcarsAlert else LcarsOk,
                    Modifier.weight(1f)
                ) { ble.sendButton(Buttons.ENTER) }
                LcarsKey("Lap", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
            }
            KeyRow {
                LcarsKey("Reset", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
            }
        }
    }
}

@Composable
fun CountdownScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val cd = ble.countdown
    if (cd == null || !cd.valid) {
        LcarsNote("No countdown data yet - open Countdown on the Tricorder (Utility menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.COUNTDOWN)
        return
    }
    val now = rememberClock(50L)
    val live = cd.live && (now - ble.countdownAtMs) < 2500L
    val remaining = if (cd.state == 1 && live) {
        val left = cd.remainingMs - (now - ble.countdownAtMs)
        if (left > 0L) left else 0L
    } else {
        cd.remainingMs
    }
    val stateText = if (cd.state == 1) "RUNNING" else if (cd.state == 2) "PAUSED" else if (cd.state == 3) "TIME UP" else "SET"
    val color = if (cd.state == 3) LcarsAlert else if (cd.state == 2) LcarsGold else LcarsPeach
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Countdown", LcarsSalmon)
        LiveNote(live, "open Countdown on the Tricorder")
        BigReadout(formatCountdown(remaining), if (live) color else color.copy(alpha = 0.5f))
        Text(stateText, color = color, fontSize = 16.sp, fontWeight = FontWeight.Bold, letterSpacing = 2.sp)
        LcarsSectionHeader("Setting", LcarsLilac)
        LcarsReadout("Set time", formatCountdown(cd.setSeconds * 1000L))
        Text(
            "ON THE TRICORDER:  UP / DOWN = CHANGE   LEFT / RIGHT = MIN / SEC   ENTER = START / PAUSE",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, live, ScreenIds.COUNTDOWN) {
            if (cd.state == 0) {
                KeyRow {
                    LcarsKey("Minutes", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                    LcarsKey("Seconds", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
                }
                KeyRow {
                    LcarsKey("-", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                    LcarsKey("+", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
                }
                KeyRow {
                    LcarsKey("Start", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                }
            } else if (cd.state == 1) {
                KeyRow {
                    LcarsKey("Pause", LcarsGold, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                    LcarsKey("Cancel", LcarsSalmon, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                }
            } else if (cd.state == 2) {
                KeyRow {
                    LcarsKey("Resume", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                    LcarsKey("Reset", LcarsSalmon, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                }
            } else {
                KeyRow {
                    LcarsKey("Stop alarm", LcarsAlert, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                }
            }
        }
    }
}

@Composable
fun RemotePadScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val dev = ble.deviceInfo
    val problem = remoteProblem(ble)
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Remote pad", LcarsBlue)
        LcarsReadout("Tricorder screen", if (dev == null) "--" else TricorderProtocol.screenName(dev.screenId))
        RemoteStatus(ble)
        if (problem != null) {
            Spacer(modifier = Modifier.height(4.dp))
            RemoteProblemNote(problem)
        } else {
            // the screens where the phone's buttons are limited
            val screen = dev?.screenId
            if (screen == 9 || screen == 10 || screen == 11 || screen == 12) {
                LcarsNote("This Tricorder screen only accepts BACK from the phone - use Back or Main menu", LcarsGold)
            } else if (screen == 16) {
                LcarsNote("On the Bluetooth screen the phone can press UP, DOWN and BACK, not ENTER or RIGHT", LcarsGold)
            }
            Spacer(modifier = Modifier.height(8.dp))
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                KeyRow {
                    Spacer(modifier = Modifier.weight(1f))
                    LcarsKey("Up", LcarsOrange, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
                    Spacer(modifier = Modifier.weight(1f))
                }
                KeyRow {
                    LcarsKey("Left", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                    LcarsKey("Enter", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                    LcarsKey("Right", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
                }
                KeyRow {
                    Spacer(modifier = Modifier.weight(1f))
                    LcarsKey("Down", LcarsOrange, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                    Spacer(modifier = Modifier.weight(1f))
                }
                KeyRow {
                    LcarsKey("Long enter", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER, true) }
                    LcarsKey("Back (long left)", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT, true) }
                }
                KeyRow {
                    LcarsKey("Main menu", LcarsBlue, Modifier.weight(1f)) { ble.openScreen(0) }
                }
            }
            Text(
                "THE REMOTE PAD CANNOT OPERATE THE REBOOT, TIME ZONE, DECLINATION, LIVE AUDIO OR IR SEND SCREENS (EACH HAS ITS OWN SCREEN IN THE APP)",
                color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
                modifier = Modifier.padding(top = 8.dp)
            )
        }
    }
}

// ---------------------------------------------------------------------------------------- IR Send: a TV remote

// A handheld-remote layout with one key for each of the seventeen options on the Tricorder's IR Send screen.
// Every key sends its IR code from the Tricorder's IR LED. A key whose code the Tricorder does not have (skipped when
// a remote was cloned, or Eject / Play / Stop / Pause / Menu before anything was cloned) is greyed out.
@Composable
fun IrSendScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val dev = ble.deviceInfo
    val problem = remoteProblem(ble)
    // no Device packet yet: show every key as usable rather than greying everything out
    val has: (Int) -> Boolean = { code -> dev?.irAvailable(code) ?: true }
    val anyMissing = dev != null && (0 until IrButtons.COUNT).any { !dev.irAvailable(it) }
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("IR remote", LcarsBlue)
        if (problem != null) {
            RemoteProblemNote(problem)
        } else {
            LcarsNote("Point the Tricorder at the TV: each key is sent from the Tricorder's IR LED", LcarsLilac)
            LcarsRemoteBody {
                // power and eject
                KeyRow {
                    LcarsRemoteKey("Power", LcarsAlert, Modifier.weight(1f), enabled = has(IrButtons.POWER)) { ble.sendIr(IrButtons.POWER) }
                    LcarsRemoteKey("Eject", LcarsGold, Modifier.weight(1f), enabled = has(IrButtons.EJECT)) { ble.sendIr(IrButtons.EJECT) }
                }

                // streaming apps
                KeyRow {
                    LcarsRemoteKey("Amazon", LcarsOrange, Modifier.weight(1f), enabled = has(IrButtons.AMAZON)) { ble.sendIr(IrButtons.AMAZON) }
                    LcarsRemoteKey("YouTube", LcarsSalmon, Modifier.weight(1f), enabled = has(IrButtons.YOUTUBE)) { ble.sendIr(IrButtons.YOUTUBE) }
                }

                // direction pad with OK in the middle
                Spacer(modifier = Modifier.height(4.dp))
                KeyRow {
                    Spacer(modifier = Modifier.weight(1f))
                    LcarsRemoteKey("Up", LcarsPeach, Modifier.weight(1f), enabled = has(IrButtons.UP)) { ble.sendIr(IrButtons.UP) }
                    Spacer(modifier = Modifier.weight(1f))
                }
                KeyRow {
                    LcarsRemoteKey("Left", LcarsPeach, Modifier.weight(1f), enabled = has(IrButtons.LEFT)) { ble.sendIr(IrButtons.LEFT) }
                    LcarsRemoteKey("OK", LcarsOk, Modifier.weight(1f), enabled = has(IrButtons.OK)) { ble.sendIr(IrButtons.OK) }
                    LcarsRemoteKey("Right", LcarsPeach, Modifier.weight(1f), enabled = has(IrButtons.RIGHT)) { ble.sendIr(IrButtons.RIGHT) }
                }
                KeyRow {
                    Spacer(modifier = Modifier.weight(1f))
                    LcarsRemoteKey("Down", LcarsPeach, Modifier.weight(1f), enabled = has(IrButtons.DOWN)) { ble.sendIr(IrButtons.DOWN) }
                    Spacer(modifier = Modifier.weight(1f))
                }

                // back, menu and exit
                Spacer(modifier = Modifier.height(4.dp))
                KeyRow {
                    LcarsRemoteKey("Back", LcarsBlue, Modifier.weight(1f), enabled = has(IrButtons.BACK)) { ble.sendIr(IrButtons.BACK) }
                    LcarsRemoteKey("Menu", LcarsLilac, Modifier.weight(1f), enabled = has(IrButtons.MENU)) { ble.sendIr(IrButtons.MENU) }
                    LcarsRemoteKey("Exit", LcarsGold, Modifier.weight(1f), enabled = has(IrButtons.EXIT)) { ble.sendIr(IrButtons.EXIT) }
                }

                // volume
                KeyRow {
                    LcarsRemoteKey("Vol -", LcarsLilac, Modifier.weight(1f), enabled = has(IrButtons.VOLUME_DOWN)) { ble.sendIr(IrButtons.VOLUME_DOWN) }
                    LcarsRemoteKey("Vol +", LcarsLilac, Modifier.weight(1f), enabled = has(IrButtons.VOLUME_UP)) { ble.sendIr(IrButtons.VOLUME_UP) }
                }

                // transport
                Spacer(modifier = Modifier.height(4.dp))
                KeyRow {
                    LcarsRemoteKey("Play", LcarsOk, Modifier.weight(1f), enabled = has(IrButtons.PLAY)) { ble.sendIr(IrButtons.PLAY) }
                    LcarsRemoteKey("Pause", LcarsOrange, Modifier.weight(1f), enabled = has(IrButtons.PAUSE)) { ble.sendIr(IrButtons.PAUSE) }
                    LcarsRemoteKey("Stop", LcarsAlert, Modifier.weight(1f), enabled = has(IrButtons.STOP)) { ble.sendIr(IrButtons.STOP) }
                }
            }
            Spacer(modifier = Modifier.height(10.dp))
            if (anyMissing) {
                LcarsNote("Greyed keys have no code on the Tricorder. Record them with COMMS > IR Receive > Clone remote", LcarsLilac)
            }
            LcarsReadout("Tricorder screen", if (dev == null) "--" else TricorderProtocol.screenName(dev.screenId))
            LcarsReadout("Last command", ble.lastCommandStatus)
            if (dev != null && dev.screenId != ScreenIds.IR_SEND) {
                LcarsNote("The first key opens the IR Send screen on the Tricorder (about a second); after that each key sends at once", LcarsLilac)
            }
        }
    }
}

// ---------------------------------------------------------------------------------------- IR Receive
// The same two options as on the Tricorder: Remote clone and IR data receive. The phone opens the Tricorder's IR Receive
// screen and operates it with the buttons you would press yourself, and shows what the Tricorder is doing. Cloned codes
// are used by IR Send (Return, then open IR Send).

private fun hex32(v: Long): String = String.format(Locale.US, "0x%08X", v)

// What the last frame was, e.g. "NEC 32 bit 0xF708FB04, 67 pulses"
fun irFrameText(rx: IrRxData): String {
    val proto = rx.protocol ?: return "no frame yet"
    val bitsPart = if (rx.bits > 0) " ${rx.bits} bit ${hex32(rx.value)}" else ""
    return "${IrProtocols.name(proto)}$bitsPart, ${rx.pulses} pulses"
}

// The note under the clone prompt, in words
fun irRxNoteText(rx: IrRxData): String? {
    val name = IrButtons.NAMES.getOrNull(rx.noteSlot) ?: "?"
    return when (rx.noteCode) {
        IrRxNotes.GOT -> "Got $name"
        IrRxNotes.SKIPPED -> "Skipped $name"
        IrRxNotes.REDO -> "Redo $name"
        IrRxNotes.REPEAT -> "That was only a repeat frame (the button was held). Press the button once, briefly."
        IrRxNotes.TOO_LONG -> "That signal was too long. Try again."
        else -> null
    }
}

// Shared by the two sub-screens: needs a link and remote control, opens the Tricorder's IR Receive screen by itself
// (once), then shows the content with the latest IR Receive packet.
@Composable
private fun IrReceiveGate(ble: TricorderBle, onNavigate: (String) -> Unit, content: @Composable (IrRxData) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val problem = remoteProblem(ble)
    if (problem != null) {
        RemoteProblemNote(problem)
        return
    }
    val rx = ble.irReceive
    if (rx == null) {
        LcarsNote("This Tricorder does not report IR Receive. Update it to firmware 0.6 or later.", LcarsLilac)
        return
    }
    val dev = ble.deviceInfo
    val onScreen = dev != null && dev.screenId == ScreenIds.IR_RECEIVE
    var asked by remember { mutableStateOf(false) }
    LaunchedEffect(onScreen) {
        if (!onScreen && !asked) {
            asked = true
            ble.openScreen(ScreenIds.IR_RECEIVE)
        }
    }
    if (!onScreen) {
        Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
            LcarsNote("Opening IR Receive on the Tricorder...", LcarsLilac)
            LcarsNote("If nothing happens, the Tricorder may be busy with a clone or a question on another screen.", LcarsGold)
            LcarsButton(label = "Open IR Receive on the Tricorder", color = LcarsBlue) { ble.openScreen(ScreenIds.IR_RECEIVE) }
        }
        return
    }
    content(rx)
}

@Composable
fun IrReceiveScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val dev = ble.deviceInfo
    val rx = ble.irReceive
    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        LcarsSectionHeader("IR Receive", LcarsLilac)
        LcarsButton(label = "Remote clone", color = LcarsLilac, code = lcarsCode(7)) { onNavigate("irc") }
        LcarsButton(label = "IR data receive", color = LcarsPeach, code = lcarsCode(8)) { onNavigate("ird") }
        Spacer(modifier = Modifier.height(4.dp))
        if (dev != null) {
            val mask = dev.irMask
            val count = if (mask == null) 12 else Integer.bitCount(mask)
            LcarsReadout("IR Send codes", "$count of ${IrButtons.COUNT} assigned")
        }
        if (rx != null) LcarsReadout("Codes in use", if (rx.clonedSet) "Cloned" else "Default")
        LcarsNote("Cloned codes are used by IR Send: press Return, then open IR Send", LcarsGold)
    }
}

@Composable
fun IrCloneScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    IrReceiveGate(ble, onNavigate) { rx ->
        Column(
            modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            LcarsSectionHeader("Remote clone", LcarsLilac)
            when (rx.screen) {
                IrRxScreen.MENU -> {
                    LcarsNote("Point the remote you want to copy at the Tricorder's IR receiver. The Tricorder asks for the buttons one at a time.", LcarsLilac)
                    LcarsButton(label = "Start clone", color = LcarsOk) { ble.sendIrReceive(IrRxActions.START_CLONE) }
                }
                IrRxScreen.CLONE -> {
                    val index = rx.prompt.coerceIn(0, IrButtons.COUNT - 1)
                    val slot = IrButtons.CLONE_ORDER[index]
                    LcarsReadout("Button ${index + 1} of ${IrButtons.COUNT}", IrButtons.NAMES[slot].uppercase())
                    LcarsNote("Press that button on the remote, once, briefly.", LcarsLilac)
                    val note = irRxNoteText(rx)
                    if (note != null) LcarsNote(note, LcarsOk)
                    if (rx.haveFrame) LcarsReadout("Last frame", irFrameText(rx))
                    val dup = rx.dupSlot
                    if (dup != null) LcarsNote("Same code as ${IrButtons.NAMES.getOrNull(dup) ?: "?"}. If that is wrong, press Back and record it again.", LcarsAlert)
                    KeyRow {
                        LcarsRemoteKey("Back", LcarsBlue, Modifier.weight(1f), enabled = rx.prompt > 0) { ble.sendButton(Buttons.UP) }
                        LcarsRemoteKey("Skip", LcarsGold, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
                        LcarsRemoteKey("Cancel", LcarsAlert, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                    }
                    Spacer(modifier = Modifier.height(4.dp))
                    LcarsSectionHeader("Progress", LcarsLilac)
                    for (pos in 0 until IrButtons.COUNT) {
                        val s = IrButtons.CLONE_ORDER[pos]
                        val state = when {
                            pos < rx.prompt -> if (rx.recorded(s)) "recorded" else "skipped"
                            pos == rx.prompt -> "<< press this one"
                            else -> "waiting"
                        }
                        LcarsReadout(IrButtons.NAMES[s], state)
                    }
                }
                IrRxScreen.CONFIRM_CANCEL -> {
                    LcarsNote("Discard the new codes? The codes in use stay as they were.", LcarsAlert)
                    KeyRow {
                        LcarsRemoteKey("Yes, discard", LcarsAlert, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                        LcarsRemoteKey("No, continue", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                    }
                }
                IrRxScreen.CONFIRM_RESTORE -> {
                    LcarsNote("The Tricorder is asking whether to go back to the built-in default codes.", LcarsGold)
                    KeyRow {
                        LcarsRemoteKey("Yes", LcarsAlert, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                        LcarsRemoteKey("No", LcarsOk, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                    }
                }
                IrRxScreen.DONE -> {
                    when (rx.doneKind) {
                        1 -> {
                            val n = rx.recordedCount
                            LcarsNote("Clone complete: $n recorded, ${IrButtons.COUNT - n} skipped.", LcarsOk)
                            if (rx.saved) {
                                LcarsNote("Saved in the Tricorder's flash: the codes are still there after power-off.", LcarsOk)
                            } else {
                                LcarsNote(
                                    if (rx.haveFlash) "NOT saved: the codes are lost at power-off." else "This firmware cannot save to flash: the codes are lost at power-off.",
                                    LcarsAlert
                                )
                            }
                            LcarsNote("To use them: press Return until the Communications menu, then open IR Send. Skipped buttons are greyed out there.", LcarsGold)
                        }
                        2 -> LcarsNote("Nothing was recorded (every button was skipped). The codes in use are unchanged.", LcarsGold)
                        3 -> LcarsNote("Clone cancelled. The new codes were discarded and the codes in use are unchanged.", LcarsGold)
                        else -> LcarsNote("The built-in default codes are in use again." + (if (rx.saved) "" else " (The saved set is still in flash.)"), LcarsGold)
                    }
                    LcarsButton(label = "OK", color = LcarsBlue) { ble.sendIrReceive(IrRxActions.BACK_TO_MENU) }
                }
                else -> {
                    LcarsNote("The Tricorder is showing received IR data.", LcarsLilac)
                    LcarsButton(label = "Back to the IR Receive menu", color = LcarsBlue) { ble.sendIrReceive(IrRxActions.BACK_TO_MENU) }
                }
            }
        }
    }
}

@Composable
fun IrDataScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    IrReceiveGate(ble, onNavigate) { rx ->
        var opened by remember { mutableStateOf(false) }
        LaunchedEffect(rx.screen) {
            if (rx.screen == IrRxScreen.MENU && !opened) {
                opened = true
                ble.sendIrReceive(IrRxActions.OPEN_DATA)
            }
        }
        // Saving: Android's own "save file" screen asks where to put it, so no storage permission is needed
        val context = LocalContext.current
        var saveStatus by remember { mutableStateOf("") }
        val saver = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument()) { uri ->
            if (uri != null) {
                val text = irLogToText(ble.irLog.toList(), ble.deviceInfo?.firmware)
                val count = ble.irLog.size
                saveStatus = try {
                    val out = context.contentResolver.openOutputStream(uri)
                    if (out == null) {
                        "Could not open the file"
                    } else {
                        out.use { it.write(text.toByteArray(Charsets.UTF_8)) }
                        "Saved $count frame(s) to the file you chose"
                    }
                } catch (e: Exception) {
                    "Could not save: ${e.message}"
                }
            }
        }
        Column(
            modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            LcarsSectionHeader("IR data receive", LcarsPeach)
            when (rx.screen) {
                IrRxScreen.DATA -> {
                    if (!rx.haveFrame) {
                        LcarsNote("Point a remote at the Tricorder's IR receiver and press a button...", LcarsLilac)
                    } else {
                        val proto = rx.protocol ?: IrProtocols.UNKNOWN
                        LcarsReadout("Protocol", IrProtocols.name(proto))
                        if (rx.bits > 0) {
                            LcarsReadout("Bits", rx.bits.toString())
                            LcarsReadout("Value", hex32(rx.value))
                        }
                        if (proto == IrProtocols.NEC || proto == IrProtocols.SAMSUNG) {
                            LcarsReadout("Address", String.format(Locale.US, "0x%02X", rx.value and 0xFFL))
                            LcarsReadout("Command", String.format(Locale.US, "0x%02X", (rx.value shr 16) and 0xFFL))
                        } else if (proto == IrProtocols.SONY) {
                            LcarsReadout("Command", String.format(Locale.US, "0x%02X", rx.value and 0x7FL))
                            LcarsReadout("Address", String.format(Locale.US, "0x%X", rx.value shr 7))
                        }
                        LcarsReadout("Pulses", rx.pulses.toString())
                        LcarsReadout("Frames received", rx.counter.toString())
                    }
                    LcarsButton(label = "Back to the IR Receive menu", color = LcarsBlue) { ble.sendIrReceive(IrRxActions.BACK_TO_MENU) }
                }
                IrRxScreen.MENU -> LcarsNote("Opening the data view on the Tricorder...", LcarsLilac)
                else -> LcarsNote("The Tricorder is busy with a clone or a question. Finish or cancel it on the Remote clone screen first.", LcarsGold)
            }

            // the frames received while this screen was open, and saving them
            val log = ble.irLog.toList()
            Spacer(modifier = Modifier.height(4.dp))
            LcarsSectionHeader("Received this session (${log.size})", LcarsPeach)
            if (log.isEmpty()) {
                LcarsNote("Every frame received here is listed and can be saved to a text file on the phone.", LcarsLilac)
            } else {
                val first = maxOf(0, log.size - 15)
                for (i in log.size - 1 downTo first) {
                    val e = log[i]
                    LcarsReadout("#${i + 1}  ${irLogTimeText(e.timeMs)}", irLogSummary(e))
                }
                if (first > 0) LcarsNote("The ${first} older frames are in the saved file.", LcarsLilac)
            }
            KeyRow {
                LcarsRemoteKey("Save to file", LcarsOk, Modifier.weight(1f), enabled = log.isNotEmpty()) {
                    saver.launch(irLogFileName(System.currentTimeMillis()))
                }
                LcarsRemoteKey("Clear list", LcarsGold, Modifier.weight(1f), enabled = log.isNotEmpty()) {
                    ble.clearIrLog()
                    saveStatus = ""
                }
            }
            if (saveStatus.isNotEmpty()) LcarsNote(saveStatus, LcarsOk)
        }
    }
}

// ---------------------------------------------------------------------------------------- Data Log

// "2026-11-24 10:15:32" from a recording's file name (tricorder_log_20261124_101532.csv)
fun logSessionTitle(fileName: String): String {
    val raw = fileName.removePrefix("tricorder_log_").removeSuffix(".csv")
    return if (raw.length == 15 && raw[8] == '_') {
        raw.substring(0, 4) + "-" + raw.substring(4, 6) + "-" + raw.substring(6, 8) + " " +
                raw.substring(9, 11) + ":" + raw.substring(11, 13) + ":" + raw.substring(13, 15)
    } else {
        raw
    }
}

private val LOG_INTERVALS = intArrayOf(1, 2, 5, 10, 30, 60, 300)
private val LOG_INTERVAL_LABELS = arrayOf("1 s", "2 s", "5 s", "10 s", "30 s", "1 min", "5 min")

// Records the Tricorder's readings (GPS position, temperature, humidity, pressure, battery, compass heading when it is
// on) every few seconds into a file on the phone, with the screen off if need be, and saves recordings as CSV or GPX.
@Composable
fun DataLogScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    val context = LocalContext.current
    val rec = remember { LogRecorder.get(context) }
    LaunchedEffect(Unit) { rec.refreshSessions() }
    var pending by remember { mutableStateOf<Pair<String, Boolean>?>(null) }      // which recording to save, and as GPX?
    var status by remember { mutableStateOf("") }
    var confirmDelete by remember { mutableStateOf<String?>(null) }
    // Android's own "save file" screen asks where to put it, so no storage permission is needed
    val saver = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument()) { uri ->
        val p = pending
        pending = null
        if (uri != null && p != null) {
            status = "Saving..."
            if (p.second) rec.exportGpx(p.first, uri) { status = it } else rec.exportCsv(p.first, uri) { status = it }
        }
    }
    // ask Android to start the service; if that is refused or ignored, the reason is shown on the screen
    val beginService = {
        rec.message = ""
        val problem = LogService.start(context, rec.intervalSec)
        if (problem != null) {
            rec.message = problem
        } else {
            rec.expectStart()
        }
    }
    // the notification is what keeps the log running with the screen off; without the permission it only stays hidden
    val notificationLauncher = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) {
        beginService()
    }
    val startLogging = {
        if (Build.VERSION.SDK_INT >= 33 &&
            ContextCompat.checkSelfPermission(context, Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED
        ) {
            notificationLauncher.launch(Manifest.permission.POST_NOTIFICATIONS)
        } else {
            beginService()
        }
    }

    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        LcarsSectionHeader("Data log", LcarsOrange)
        if (rec.running) {
            LcarsReadout("State", "RECORDING")
            LcarsReadout("Rows", rec.sampleCount.toString())
            LcarsReadout("Every", "${rec.intervalSec} s")
            LcarsReadout("File", rec.currentFile)
            if (rec.lastSampleAtMs > 0L) LcarsReadout("Last row", irLogTimeText(rec.lastSampleAtMs))
            if (ble.linkState != LinkState.CONNECTED) {
                LcarsNote("Waiting for the Tricorder: nothing is recorded while the link is down, and it carries on by itself when the link is back.", LcarsGold)
            } else {
                LcarsNote("Recording continues with the screen off. A notification shows while it runs.", LcarsLilac)
            }
            LcarsButton(label = "Stop recording", color = LcarsAlert) { LogService.stop(context) }
        } else {
            LcarsReadout("State", "STOPPED")
            LcarsNote("Choose how often to record, then start. Each row holds the GPS position, temperature, humidity, pressure and battery.", LcarsLilac)
            KeyRow {
                for (i in 0..3) {
                    LcarsRemoteKey(LOG_INTERVAL_LABELS[i], if (rec.intervalSec == LOG_INTERVALS[i]) LcarsOk else LcarsBlue, Modifier.weight(1f)) {
                        rec.intervalSec = LOG_INTERVALS[i]
                    }
                }
            }
            KeyRow {
                for (i in 4..6) {
                    LcarsRemoteKey(LOG_INTERVAL_LABELS[i], if (rec.intervalSec == LOG_INTERVALS[i]) LcarsOk else LcarsBlue, Modifier.weight(1f)) {
                        rec.intervalSec = LOG_INTERVALS[i]
                    }
                }
            }
            LcarsButton(label = "Start recording", color = LcarsOk) { startLogging() }
            if (rec.message.isNotEmpty()) LcarsNote(rec.message, LcarsAlert)
            if (ble.linkState != LinkState.CONNECTED) {
                LcarsNote("No link to the Tricorder yet: the log starts empty and fills in once it connects.", LcarsGold)
            }
        }

        Spacer(modifier = Modifier.height(4.dp))
        LcarsSectionHeader("Recordings", LcarsOrange)
        if (rec.sessions.isEmpty()) {
            LcarsNote("No recordings yet.", LcarsLilac)
        }
        for (s in rec.sessions.take(10)) {
            LcarsReadout(
                logSessionTitle(s.name) + if (s.recording) " (recording)" else "",
                if (s.recording) "${rec.sampleCount} rows so far" else "${s.rows} rows  ${s.bytes / 1024} KB"
            )
            KeyRow {
                LcarsRemoteKey("CSV", LcarsBlue, Modifier.weight(1f)) {
                    pending = Pair(s.name, false)
                    saver.launch(s.name)
                }
                LcarsRemoteKey("GPX", LcarsOk, Modifier.weight(1f), enabled = s.rowsWithPosition > 0) {
                    pending = Pair(s.name, true)
                    saver.launch(LogFormat.baseName(s.name) + ".gpx")
                }
                LcarsRemoteKey(if (confirmDelete == s.name) "Sure?" else "Delete", LcarsAlert, Modifier.weight(1f), enabled = !s.recording) {
                    if (confirmDelete == s.name) {
                        rec.delete(s.name)
                        confirmDelete = null
                    } else {
                        confirmDelete = s.name
                    }
                }
            }
            KeyRow {
                LcarsRemoteKey("Share CSV", LcarsPeach, Modifier.weight(1f)) {
                    rec.share(context, s.name, false) { status = it }
                }
                LcarsRemoteKey("Share GPX", LcarsPeach, Modifier.weight(1f), enabled = s.rowsWithPosition > 0) {
                    rec.share(context, s.name, true) { status = it }
                }
            }
        }
        if (rec.sessions.size > 10) LcarsNote("${rec.sessions.size - 10} older recordings are not listed.", LcarsLilac)
        if (status.isNotEmpty()) LcarsNote(status, LcarsOk)
        LcarsNote("CSV has every reading. GPX is the track (rows with a GPS position) for mapping programs; GPX is greyed out for a recording with no position. Share sends a copy to another app (mail, messages, Drive).", LcarsLilac)
    }
}

// ---------------------------------------------------------------------------------------- Time Zone

// The zone the Tricorder uses for the GPS clock on its colour screen (the US zones first, then the rest of the world from west to
// east; daylight saving is automatic).
// Tapping a zone sends it, exactly as ENTER does on the Tricorder's own Time Zone screen.
@Composable
fun TimeZoneScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val problem = remoteProblem(ble)
    val dev = ble.deviceInfo
    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        LcarsSectionHeader("Time zone", LcarsBlue)
        if (problem != null) {
            RemoteProblemNote(problem)
        } else {
            LcarsNote("The zone the Tricorder uses for its GPS clock. Daylight saving is automatic. Tap a zone to use it: the US zones come first, then the rest of the world from west to east.", LcarsLilac)
            val current = dev?.timeZone
            for (i in TimeZones.NAMES.indices) {
                LcarsButton(
                    label = TimeZones.NAMES[i],
                    color = if (i == current) LcarsOk else LcarsBlue,
                    code = if (i == current) "IN USE" else ""
                ) { ble.setTimeZone(i) }
            }
            if (dev != null) {
                if (current == null) {
                    LcarsNote("This Tricorder does not report its time zone (it needs firmware 0.6 or later). A tap may do nothing.", LcarsGold)
                } else if (dev.timeZoneSaved) {
                    LcarsNote("Saved in the Tricorder's flash: the zone is kept after power-off.", LcarsOk)
                } else {
                    LcarsNote("NOT saved: after a restart the Tricorder goes back to its default zone.", LcarsAlert)
                }
            }
            LcarsReadout("Last command", ble.lastCommandStatus)
        }
    }
}

// ---------------------------------------------------------------------------------------- Reboot

// Restarts the Tricorder, after asking. The Tricorder only obeys a reboot command that carries three confirmation
// bytes, so nothing else can restart it by accident.
@Composable
fun RebootScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    var confirming by remember { mutableStateOf(false) }
    var sent by remember { mutableStateOf(false) }
    var linkDropped by remember { mutableStateOf(false) }
    // after the restart the link drops and comes back by itself: then this screen is ready for the next time
    LaunchedEffect(ble.linkState) {
        if (sent && ble.linkState != LinkState.CONNECTED) linkDropped = true
        if (sent && linkDropped && ble.linkState == LinkState.CONNECTED) {
            sent = false
            linkDropped = false
            confirming = false
        }
    }
    if (ble.linkState != LinkState.CONNECTED && !sent) {
        NoLinkNotice(onNavigate)
        return
    }
    val problem = remoteProblem(ble)
    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        LcarsSectionHeader("Reboot", LcarsAlert)
        if (sent) {
            LcarsNote("Reboot command sent. The Tricorder restarts and the link drops.", LcarsGold)
            LcarsNote("It runs its start-up sequence, including the metal detector calibration: keep it away from metal for a few seconds.", LcarsLilac)
            LcarsNote("After a restart Bluetooth and remote control are off. Switch Bluetooth on again at the Tricorder (COMMS > Bluetooth), and the app reconnects by itself. Remote control needs RIGHT on that screen again.", LcarsLilac)
            if (ble.linkState == LinkState.RECONNECTING) LcarsNote(ble.statusText, LcarsGold)
            LcarsButton(label = "Connection screen", color = LcarsBlue) { onNavigate("connect") }
        } else if (problem != null) {
            RemoteProblemNote(problem)
        } else if (!confirming) {
            LcarsNote("Restart the Tricorder. It runs its start-up sequence again.", LcarsLilac)
            LcarsButton(label = "Reboot the Tricorder", color = LcarsAlert) { confirming = true }
        } else {
            LcarsNote("Restart the Tricorder now?", LcarsAlert)
            KeyRow {
                LcarsRemoteKey("Yes, reboot", LcarsAlert, Modifier.weight(1f)) {
                    ble.rebootTricorder()
                    sent = true
                    confirming = false
                }
                LcarsRemoteKey("Cancel", LcarsOk, Modifier.weight(1f)) { confirming = false }
            }
        }
    }
}

@Composable
fun SystemInfoScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    var showRaw by remember { mutableStateOf(false) }
    val dev = ble.deviceInfo
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    if (dev == null) {
        LcarsNote("Awaiting data...")
        return
    }
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Power", LcarsGold)
        LcarsReadout("Battery", "${dev.batteryPct} %")
        LcarsReadout("Voltage", "${fmt(dev.batteryMv / 1000.0, 2)} V")
        LcarsSegmentBar(dev.batteryPct, batteryColor(dev.batteryPct))

        LcarsSectionHeader("Tricorder", LcarsBlue)
        LcarsReadout("Active screen", TricorderProtocol.screenName(dev.screenId))
        LcarsReadout("Uptime", formatDuration(dev.uptimeMs))
        val memPct = (dev.freeBytes * 100L / SYS_RAM_BYTES).toInt().coerceIn(0, 100)
        LcarsReadout("Free memory", "${dev.freeBytes / 1024} KB of ${SYS_RAM_BYTES / 1024} KB   $memPct %")
        LcarsSegmentBar(memPct, memoryColor(memPct))
        LcarsReadout("Firmware", formatFirmware(dev.firmware))
        LcarsReadout("Protocol", "v${dev.protocolVersion}")
        if (dev.protocolVersion != TricorderProtocol.PROTOCOL_VERSION) {
            LcarsNote("This app expects protocol v${TricorderProtocol.PROTOCOL_VERSION}", LcarsGold)
        }

        LcarsSectionHeader("Link", LcarsLilac)
        LcarsReadout("Name", ble.deviceName.ifEmpty { "Tricorder" })
        LcarsReadout("Address", ble.deviceAddress.ifEmpty { "--" })
        LcarsReadout("Remote control", if (dev.remoteEnabled) "ON" else "off")

        Spacer(modifier = Modifier.height(10.dp))
        LcarsButton(
            label = if (showRaw) "Hide raw packets" else "Show raw packets",
            color = LcarsPeach,
            compact = true
        ) { showRaw = !showRaw }
        if (showRaw) {
            RawLine("ENV", ble.rawEnvironment)
            RawLine("POS", ble.rawPosition)
            RawLine("DEV", ble.rawDevice)
            RawLine("MOT", ble.rawMotion)
            RawLine("SND", ble.rawSound)
            RawLine("SPC", ble.rawSpectrum)
            for ((name, hexText) in ble.rawExtra) {
                RawLine(name, hexText)
            }
        }
    }
}

@Composable
fun RawLine(label: String, hex: String) {
    Text(
        "$label  ${if (hex.isEmpty()) "-" else hex}",
        color = LcarsLilac,
        fontSize = 11.sp,
        fontFamily = FontFamily.Monospace,
        modifier = Modifier.padding(top = 4.dp)
    )
}

// ---------------------------------------------------------------------------------------- connection

@Composable
fun ConnectionScreen(ble: TricorderBle) {
    val enableBluetooth = rememberLauncherForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) {
        if (ble.isBluetoothOn()) ble.startScan()
    }

    Column(modifier = Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
        LcarsNote(ble.statusText)

        if (ble.linkState == LinkState.SCANNING) {
            LcarsButton(label = "Stop scanning", color = LcarsSalmon) { ble.stopScan() }
        } else if (ble.linkState == LinkState.CONNECTING || ble.linkState == LinkState.DISCONNECTING) {
            LcarsButton(label = "Cancel", color = LcarsSalmon) { ble.disconnect() }
        } else if (ble.linkState == LinkState.CONNECTED) {
            LcarsButton(label = "Disconnect", color = LcarsSalmon) { ble.disconnect() }
        } else if (ble.linkState == LinkState.RECONNECTING) {
            LcarsButton(label = "Stop reconnecting", color = LcarsSalmon) { ble.disconnect() }
        } else {
            if (ble.savedAddress.isNotEmpty()) {
                LcarsButton(label = "Reconnect to ${ble.savedName.ifEmpty { "the Tricorder" }}", color = LcarsOk) { ble.reconnectLast() }
            }
            LcarsButton(label = "Scan for tricorder", color = LcarsBlue) {
                if (ble.isBluetoothOn()) {
                    ble.startScan()
                } else {
                    enableBluetooth.launch(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE))
                }
            }
        }

        Text(
            "ON THE TRICORDER: COMMS > BLUETOOTH > ENTER",
            color = LcarsLilac,
            fontSize = 12.sp,
            letterSpacing = 1.sp
        )

        LazyColumn(modifier = Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            items(ble.found) { item ->
                LcarsButton(
                    label = item.name,
                    color = LcarsPeach,
                    code = "${item.rssi} dBm"
                ) { ble.connect(item) }
            }
        }
    }
}

@Composable
fun PermissionScreen(onRequest: () -> Unit) {
    val context = LocalContext.current
    Column(modifier = Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
        LcarsNote("Bluetooth permission required", LcarsGold)
        Text(
            "Android calls it \"Nearby devices\". It is only used to find and talk to your Tricorder.",
            color = LcarsPeach,
            fontSize = 14.sp
        )
        Spacer(modifier = Modifier.height(8.dp))
        LcarsButton(label = "Grant permission", color = LcarsBlue) { onRequest() }
        LcarsButton(label = "App settings", color = LcarsLilac, compact = true) {
            val intent = Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS)
            intent.data = Uri.fromParts("package", context.packageName, null)
            context.startActivity(intent)
        }
        Text(
            "If the permission dialog no longer appears, allow \"Nearby devices\" in the app settings.",
            color = LcarsLilac,
            fontSize = 12.sp
        )
    }
}

// ---------------------------------------------------------------------------------------- helpers

const val INHG_PER_HPA = 0.02953

fun fmt(value: Double, decimals: Int): String = String.format(Locale.US, "%.${decimals}f", value)

// Magnus formula, the same one the Tricorder's Atmospheric screen uses
fun dewPointC(tempC: Double, humidityPct: Double): Double {
    val alpha = Math.log(humidityPct / 100.0) + (17.27 * tempC) / (237.7 + tempC)
    return (237.7 * alpha) / (17.27 - alpha)
}

// Altitude from pressure in the standard atmosphere (reference 1013.25 hPa)
fun pressureAltitudeM(pressureHPa: Double): Double {
    return 44330.0 * (1.0 - Math.pow(pressureHPa / 1013.25, 1.0 / 5.255))
}

// A clock that ticks every 'intervalMs', so a running time can keep moving between the packets that update it
@Composable
fun rememberClock(intervalMs: Long): Long {
    var now by remember { mutableStateOf(SystemClock.elapsedRealtime()) }
    LaunchedEffect(Unit) {
        while (true) {
            delay(intervalMs)
            now = SystemClock.elapsedRealtime()
        }
    }
    return now
}

// microseconds -> "12.34" (seconds, two decimals)
fun formatSecondsUs(us: Long): String = fmt(us / 1000000.0, 2)

// milliseconds -> "MM:SS.hh", or "H:MM:SS" from one hour up (the same as the Tricorder's stopwatch)
fun formatClockMs(ms: Long): String {
    val totalSeconds = ms / 1000
    val hours = totalSeconds / 3600
    val minutes = (totalSeconds / 60) % 60
    val seconds = totalSeconds % 60
    val hundredths = (ms % 1000) / 10
    return if (hours == 0L) {
        String.format(Locale.US, "%02d:%02d.%02d", minutes, seconds, hundredths)
    } else {
        String.format(Locale.US, "%d:%02d:%02d", hours, minutes, seconds)
    }
}

// milliseconds -> "MM:SS", rounded up so a countdown shows 00:01 until the very end
fun formatCountdown(ms: Long): String {
    val total = (ms + 999) / 1000
    return String.format(Locale.US, "%02d:%02d", total / 60, total % 60)
}

// 0.55 -> "v0.55", 1.0 -> "v1.00", 0.555 -> "v0.555"  (at least two decimals, no useless trailing zeros)
fun formatFirmware(version: Double?): String {
    if (version == null) return "--"
    var text = fmt(version, 3)
    while (text.endsWith("0") && text.substringAfter('.').length > 2) {
        text = text.dropLast(1)
    }
    return "v$text"
}

fun formatDuration(ms: Long): String {
    val totalSeconds = ms / 1000
    val days = totalSeconds / 86400
    val hours = (totalSeconds / 3600) % 24
    val minutes = (totalSeconds / 60) % 60
    val seconds = totalSeconds % 60
    val clock = String.format(Locale.US, "%02d:%02d:%02d", hours, minutes, seconds)
    return if (days > 0) "${days}d $clock" else clock
}
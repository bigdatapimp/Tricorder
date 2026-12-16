package com.example.tricorder

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.pm.PackageManager
import android.location.Location
import android.location.LocationManager
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.BasicTextField
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.SolidColor
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.KeyboardCapitalization
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import kotlinx.coroutines.delay
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

// ---------------------------------------------------------------------------------------- Waypoints
//
// The Tricorder's waypoints (GEO > WAYPOINTS on the Tricorder, Waypoints.ino): the list with each one's distance and direction
// from where the Tricorder is, guidance to the active one, and everything the Tricorder's five buttons make awkward: typing a position
// in decimal degrees or MGRS, naming waypoints, deleting them, and saving THIS PHONE's position as a waypoint.
// Changing the list needs remote control to be on at the Tricorder (COMMS > Bluetooth, RIGHT), like every command; looking at it does not.
// The Tricorder converts and checks MGRS references itself: one that does not exist comes back as an error.

private const val EARTH_R = 6371008.8

// Great-circle distance in metres (the same haversine as the Tricorder)
fun waypointDistanceM(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
    val p1 = Math.toRadians(lat1)
    val p2 = Math.toRadians(lat2)
    val dp = p2 - p1
    val dl = Math.toRadians(lon2 - lon1)
    val a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2)
    return 2.0 * EARTH_R * asin(sqrt(a.coerceIn(0.0, 1.0)))
}

// Initial true bearing from the first position to the second, 0 to 360 degrees clockwise from north
fun waypointBearingDeg(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
    val p1 = Math.toRadians(lat1)
    val p2 = Math.toRadians(lat2)
    val dl = Math.toRadians(lon2 - lon1)
    val y = sin(dl) * cos(p2)
    val x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)
    var b = Math.toDegrees(atan2(y, x))
    while (b < 0.0) b += 360.0
    while (b >= 360.0) b -= 360.0
    return b
}

// How far to turn from 'heading' to face 'bearing': -180 to 180, positive = to the right
fun waypointTurnDeg(bearing: Double, heading: Double): Double {
    var d = bearing - heading
    while (d > 180.0) d -= 360.0
    while (d <= -180.0) d += 360.0
    return d
}

// "850 ft (259 m)", "2.3 mi (3.7 km)"
fun waypointDistanceText(m: Double): String {
    val ft = m * 3.28084
    val imperial = if (ft < 1000.0) "${Math.round(ft)} ft" else if (ft < 5280.0 * 99.95) fmt(ft / 5280.0, 1) + " mi" else "${Math.round(ft / 5280.0)} mi"
    val metric = if (m < 1000.0) "${Math.round(m)} m" else if (m < 99950.0) fmt(m / 1000.0, 1) + " km" else "${Math.round(m / 1000.0)} km"
    return "$imperial ($metric)"
}

// An MGRS reference typed as text: "16S EG 12345 67890", with or without spaces. Fewer digits mean a coarser square (4 digits
// each = 10 m), taken as its south-west corner. Null if it is not that shape.
class TypedMgrs(val zone: Int, val band: Char, val column: Char, val row: Char, val easting: Int, val northing: Int)

fun parseTypedMgrs(text: String): TypedMgrs? {
    val t = text.uppercase().filter { !it.isWhitespace() }
    val m = Regex("^(\\d{1,2})([C-HJ-NP-X])([A-HJ-NP-Z])([A-HJ-NP-V])(\\d{0,10})$").find(t) ?: return null
    val zone = m.groupValues[1].toInt()
    val digits = m.groupValues[5]
    if (digits.length % 2 != 0) return null
    val half = digits.length / 2
    val e = digits.substring(0, half).padEnd(5, '0').toInt()
    val n = digits.substring(half).padEnd(5, '0').toInt()
    if (zone < 1 || zone > 60) return null
    return TypedMgrs(zone, m.groupValues[2][0], m.groupValues[3][0], m.groupValues[4][0], e, n)
}

// What may be typed into a name field: capitals, digits and  space - _ . /  only, at most 8 characters. (Spaces at the ends are only
// dropped when the name is sent, so that a space between two words can be typed.)
private fun waypointNameInput(text: String): String =
    text.uppercase().filter { it in 'A'..'Z' || it in '0'..'9' || it == ' ' || it == '-' || it == '_' || it == '.' || it == '/' }
        .take(TricorderProtocol.WAYPOINT_NAME_LENGTH)

@Composable
private fun WaypointField(
    label: String,
    value: String,
    onChange: (String) -> Unit,
    keyboardType: KeyboardType,
    capitalize: Boolean = false,
    valid: Boolean = true,
    modifier: Modifier = Modifier
) {
    Column(modifier = modifier) {
        Text(label.uppercase(), color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp)
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .border(2.dp, if (valid) LcarsPeach else LcarsAlert, RoundedCornerShape(6.dp))
                .background(Color.Black)
                .padding(horizontal = 12.dp, vertical = 10.dp)
        ) {
            BasicTextField(
                value = value,
                onValueChange = onChange,
                singleLine = true,
                textStyle = TextStyle(color = LcarsPeach, fontSize = 20.sp, fontFamily = FontFamily.Monospace),
                cursorBrush = SolidColor(LcarsPeach),
                keyboardOptions = KeyboardOptions(
                    keyboardType = keyboardType,
                    capitalization = if (capitalize) KeyboardCapitalization.Characters else KeyboardCapitalization.None
                ),
                modifier = Modifier.fillMaxWidth()
            )
        }
    }
}

@Composable
fun WaypointsScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val context = LocalContext.current

    // while this screen is open the Tricorder sends the list quickly
    LaunchedEffect(ble.linkState) {
        while (true) {
            ble.waypointWatch()
            delay(4000)
        }
    }

    var addMode by rememberSaveable { mutableStateOf(0) }                 // 0 decimal degrees, 1 MGRS
    var latText by rememberSaveable { mutableStateOf("") }
    var lonText by rememberSaveable { mutableStateOf("") }
    var mgrsText by rememberSaveable { mutableStateOf("") }
    var nameText by rememberSaveable { mutableStateOf("") }
    var renaming by rememberSaveable { mutableStateOf(-1) }
    var renameText by rememberSaveable { mutableStateOf("") }
    var confirmDelete by rememberSaveable { mutableStateOf(-1) }
    var note by remember { mutableStateOf<String?>(null) }                // a message of the phone's own (location trouble)

    val problem = remoteProblem(ble)
    val canEdit = ble.waypointCommandAvailable && problem == null
    val pos = ble.position
    val here = if (pos != null && pos.hasFix && pos.latitude != null && pos.longitude != null) Pair(pos.latitude, pos.longitude) else null
    val waypoints = ble.waypoints
    val activeIndex = ble.waypointActive
    val motion = ble.motion

    // ---- this phone's own position -> a new waypoint
    @SuppressLint("MissingPermission")
    fun sendPhonePosition() {
        val lm = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        val provider = when {
            lm.isProviderEnabled(LocationManager.GPS_PROVIDER) -> LocationManager.GPS_PROVIDER
            lm.isProviderEnabled(LocationManager.NETWORK_PROVIDER) -> LocationManager.NETWORK_PROVIDER
            else -> null
        }
        if (provider == null) {
            note = "Location is switched off on this phone"
            return
        }
        val use = { loc: Location ->
            ble.waypointAdd(loc.latitude, loc.longitude, nameText)
            note = "Sent this phone's position (accurate to about ${Math.round(loc.accuracy)} m)"
            nameText = ""
        }
        note = "Getting this phone's position..."
        val fallback = {
            val last = lm.getLastKnownLocation(provider)
            if (last != null) {
                use(last)
            } else {
                note = "This phone could not find its position"
            }
        }
        if (android.os.Build.VERSION.SDK_INT >= 30) {
            lm.getCurrentLocation(
                provider, null, ContextCompat.getMainExecutor(context),
                java.util.function.Consumer<Location?> { loc ->
                    if (loc != null) {
                        use(loc)
                    } else {
                        fallback()
                    }
                }
            )
        } else {
            fallback()
        }
    }
    val permissionLauncher = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
        if (granted) sendPhonePosition() else note = "Location permission was refused"
    }

    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        if (!ble.waypointCommandAvailable) {
            LcarsNote("This Tricorder does not have the waypoint channel: it needs the newer sketch (protocol 15). Switch the phone's Bluetooth off and on and connect again if you have just updated it.", LcarsGold)
        } else if (problem != null) {
            RemoteProblemNote(problem)
            LcarsNote("You can look at the list, but adding, renaming, deleting and starting guidance need remote control.", LcarsGold)
        }

        // ---------------- guidance
        LcarsSectionHeader("Guidance", LcarsOrange)
        val active = if (activeIndex >= 0 && activeIndex < waypoints.size) waypoints[activeIndex] else null
        if (activeIndex < 0) {
            LcarsNote("Not guiding to a waypoint. Choose GO on one below.", LcarsLilac)
        } else if (active == null) {
            LcarsNote("Waiting for the waypoint...", LcarsGold)
        } else {
            LcarsReadout("Going to", active.name)
            if (here == null) {
                LcarsNote("The Tricorder has no GPS fix, so there is no distance yet", LcarsGold)
            } else {
                val d = waypointDistanceM(here.first, here.second, active.latitude, active.longitude)
                val b = waypointBearingDeg(here.first, here.second, active.latitude, active.longitude)
                LcarsReadout("Distance", waypointDistanceText(d))
                LcarsReadout("Bearing", "${fmt(b, 0)}° ${cardinal(b)}")
                val heading = motion?.headingDeg
                if (motion != null && motion.live && heading != null) {
                    val t = waypointTurnDeg(b, heading)
                    LcarsReadout("Turn", if (abs(t) < 5.0) "STRAIGHT AHEAD" else (if (t > 0) "RIGHT " else "LEFT ") + fmt(abs(t), 0) + "°")
                } else {
                    LcarsNote("Open Navigation on the Tricorder for the turn to make", LcarsLilac)
                }
                if (d <= 10.0) LcarsNote("Arrived", LcarsOk)
            }
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                LcarsButton("Show on the Tricorder", LcarsBlue, compact = true) { ble.openScreen(ScreenIds.NAVIGATION) }
                LcarsButton("Stop guiding", LcarsSalmon, enabled = canEdit, compact = true) { ble.waypointStop() }
            }
        }

        // ---------------- the answer to the last command
        if (ble.waypointResultSerial > 0) {
            val ok = ble.waypointResultCode == WaypointResults.OK
            LcarsNote("Last command: " + WaypointResults.text(ble.waypointResultCode), if (ok) LcarsOk else LcarsAlert)
        }
        val n = note
        if (n != null) LcarsNote(n, LcarsLilac)

        // ---------------- the list
        val count = ble.waypointCount
        LcarsSectionHeader("Waypoints" + if (count != null) " ($count of ${TricorderProtocol.WAYPOINT_MAX})" else "", LcarsBlue)
        if (count == null) {
            LcarsNote("Waiting for the list...", LcarsGold)
        } else if (count == 0) {
            LcarsNote("No waypoints yet. Add one below, or use SAVE HERE on the Tricorder.", LcarsLilac)
        }
        for (i in waypoints.indices) {
            val w = waypoints[i]
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .border(2.dp, if (i == activeIndex) LcarsOk else LcarsDim, RoundedCornerShape(10.dp))
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                if (w == null) {
                    Text("...", color = LcarsLilac, fontSize = 16.sp)
                } else {
                    LcarsReadout((if (i == activeIndex) "► " else "") + w.name, if (here == null) "" else waypointDistanceText(waypointDistanceM(here.first, here.second, w.latitude, w.longitude)))
                    val mgrs = mgrsFromLatLon(w.latitude, w.longitude)
                    Text(
                        fmt(w.latitude, 5) + ", " + fmt(w.longitude, 5) + (if (mgrs != null) "   " + formatMgrs(mgrs) else ""),
                        color = LcarsPeach, fontSize = 12.sp, fontFamily = FontFamily.Monospace
                    )
                    if (here != null) {
                        val b = waypointBearingDeg(here.first, here.second, w.latitude, w.longitude)
                        Text("${fmt(b, 0)}° ${cardinal(b)} from the Tricorder", color = LcarsLilac, fontSize = 12.sp)
                    }
                    if (renaming == i) {
                        WaypointField("New name (up to 8 characters)", renameText, { renameText = waypointNameInput(it) }, KeyboardType.Ascii, capitalize = true)
                        KeyRow {
                            LcarsKey("Save name", LcarsOk, Modifier.weight(1f)) {
                                if (renameText.isNotBlank()) ble.waypointRename(i, renameText)
                                renaming = -1
                            }
                            LcarsKey("Cancel", LcarsBlue, Modifier.weight(1f)) { renaming = -1 }
                        }
                    } else if (confirmDelete == i) {
                        LcarsNote("Delete ${w.name}?", LcarsAlert)
                        KeyRow {
                            LcarsKey("Yes, delete", LcarsAlert, Modifier.weight(1f)) {
                                ble.waypointDelete(i)
                                confirmDelete = -1
                            }
                            LcarsKey("No", LcarsBlue, Modifier.weight(1f)) { confirmDelete = -1 }
                        }
                    } else {
                        KeyRow {
                            LcarsKey("Go", if (canEdit) LcarsOk else LcarsDim, Modifier.weight(1f)) {
                                if (canEdit) {
                                    ble.waypointGoTo(i)
                                    ble.openScreen(ScreenIds.NAVIGATION)
                                }
                            }
                            LcarsKey("Rename", if (canEdit) LcarsGold else LcarsDim, Modifier.weight(1f)) {
                                if (canEdit) {
                                    renaming = i
                                    renameText = w.name
                                    confirmDelete = -1
                                }
                            }
                            LcarsKey("Delete", if (canEdit) LcarsSalmon else LcarsDim, Modifier.weight(1f)) {
                                if (canEdit) {
                                    confirmDelete = i
                                    renaming = -1
                                }
                            }
                        }
                    }
                }
            }
        }

        // ---------------- add one
        LcarsSectionHeader("Add a waypoint", LcarsPeach)
        KeyRow {
            LcarsKey("Decimal degrees", if (addMode == 0) LcarsOrange else LcarsDim, Modifier.weight(1f)) { addMode = 0 }
            LcarsKey("MGRS", if (addMode == 1) LcarsOrange else LcarsDim, Modifier.weight(1f)) { addMode = 1 }
        }
        val lat = latText.trim().replace(',', '.').toDoubleOrNull()
        val lon = lonText.trim().replace(',', '.').toDoubleOrNull()
        val latOk = latText.isBlank() || (lat != null && lat >= -90.0 && lat <= 90.0)
        val lonOk = lonText.isBlank() || (lon != null && lon >= -180.0 && lon <= 180.0)
        val typedMgrs = parseTypedMgrs(mgrsText)
        val mgrsOk = mgrsText.isBlank() || typedMgrs != null
        if (addMode == 0) {
            WaypointField("Latitude (north positive)", latText, { latText = it.filter { c -> c.isDigit() || c == '.' || c == ',' || c == '-' || c == '+' }.take(12) }, KeyboardType.Decimal, valid = latOk)
            WaypointField("Longitude (east positive, west negative)", lonText, { lonText = it.filter { c -> c.isDigit() || c == '.' || c == ',' || c == '-' || c == '+' }.take(13) }, KeyboardType.Decimal, valid = lonOk)
        } else {
            WaypointField("MGRS, e.g. 16S EG 12345 67890", mgrsText, { mgrsText = it.filter { c -> c.isLetterOrDigit() || c == ' ' }.take(24) }, KeyboardType.Ascii, capitalize = true, valid = mgrsOk)
            LcarsNote("Fewer digits are fine: 16S EG 1234 6789 is a 10 m square. The Tricorder checks that the grid square exists.", LcarsLilac)
        }
        WaypointField("Name (optional, up to 8 characters)", nameText, { nameText = waypointNameInput(it) }, KeyboardType.Ascii, capitalize = true)
        val canAdd = canEdit && (if (addMode == 0) (lat != null && lon != null && latOk && lonOk) else (typedMgrs != null))
        LcarsButton("Add to the Tricorder", LcarsOk, enabled = canAdd) {
            if (addMode == 0) {
                if (lat != null && lon != null) ble.waypointAdd(lat, lon, nameText)
            } else if (typedMgrs != null) {
                ble.waypointAddMgrs(typedMgrs.zone, typedMgrs.band, typedMgrs.column, typedMgrs.row, typedMgrs.easting, typedMgrs.northing, nameText)
            }
            nameText = ""
        }
        LcarsButton("Save this phone's position", LcarsBlue, enabled = canEdit) {
            val granted = ContextCompat.checkSelfPermission(context, Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED
            if (granted) sendPhonePosition() else permissionLauncher.launch(Manifest.permission.ACCESS_FINE_LOCATION)
        }
        LcarsNote("The phone's position is the phone's own GPS or network location, not the Tricorder's. To store the Tricorder's position use SAVE HERE on the Tricorder.", LcarsLilac)
        LcarsReadout("Last command", ble.lastCommandStatus)
    }
}
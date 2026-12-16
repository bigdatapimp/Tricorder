package com.example.tricorder

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

// "250 ft", "1.2 mi" or "75 m", "1.2 km" (one unit; the Tricorder's feet/metres setting picks which)
fun surveyLengthText(m: Double, feet: Boolean): String {
    val v = m.coerceAtLeast(0.0)
    if (feet) {
        val ft = v * 3.28084
        return when {
            ft < 10.0 -> fmt(ft, 1) + " ft"
            ft < 1000.0 -> "${Math.round(ft)} ft"
            ft < 5280.0 * 99.95 -> fmt(ft / 5280.0, 1) + " mi"
            else -> "${Math.round(ft / 5280.0)} mi"
        }
    }
    return when {
        v < 10.0 -> fmt(v, 1) + " m"
        v < 1000.0 -> "${Math.round(v)} m"
        v < 99950.0 -> fmt(v / 1000.0, 1) + " km"
        else -> "${Math.round(v / 1000.0)} km"
    }
}

@Composable
private fun SurveyPointRows(title: String, p: SurveyPoint, feet: Boolean, format: Int) {
    LcarsSectionHeader(title, LcarsOrange)
    for ((label, value) in coordinateRows(p.latitude, p.longitude, format)) LcarsReadout(label, value)
    LcarsReadout("Altitude", surveyLengthText(p.altitudeM, feet))
    LcarsReadout("Spread of fixes", surveyLengthText(p.spreadM, feet))
    LcarsReadout("Fixes averaged", "${p.fixes}")
    LcarsReadout("Mean HDOP", fmt(p.hdop, 1))
}

@Composable
fun SurveyScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    var format by rememberSaveable { mutableIntStateOf(CoordFormat.DECIMAL) }
    val sv = ble.survey
    if (sv == null || !sv.hasData) {
        LcarsNote("No survey yet - open GPS Survey on the Tricorder (Geological menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.SURVEY)
        return
    }
    val feet = sv.feet
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("GPS Survey", LcarsOrange)
        LiveNote(true, "open GPS Survey on the Tricorder")

        when (sv.mode) {
            1 -> {
                BigReadout("${sv.remainingSec} s", if (sv.fixGood) LcarsGold else LcarsAlert)
                Text("POINT ${sv.point} - SECONDS LEFT", color = LcarsLilac, fontSize = 12.sp, letterSpacing = 2.sp)
                LcarsBanner(if (sv.fixGood) "COLLECTING" else "WEAK FIX", if (sv.fixGood) LcarsGold else LcarsAlert, true)
                val total = sv.durationSec.coerceAtLeast(1)
                LcarsLevelBar(
                    value = (total - sv.remainingSec).toDouble(), min = 0.0, max = total.toDouble(), marker = null,
                    yellowAt = total * 2.0, redAt = total * 3.0, active = true
                )
                LcarsReadout("Fixes counted", "${sv.fixes}")
                LcarsReadout("Satellites", "${sv.satellites}")
                LcarsReadout("HDOP", sv.hdop?.let { fmt(it, 1) } ?: "--")
                LcarsReadout("Spread so far", if (sv.fixes > 0) surveyLengthText(sv.liveSpreadM, feet) else "--")
            }
            3 -> {
                LcarsBanner("POOR FIX", LcarsAlert, true)
                LcarsNote("Too few good fixes were collected - move to open sky and try again", LcarsAlert)
            }
            2 -> {
                LcarsBanner(if (sv.point == 2) "TWO POINTS" else "POINT 1", LcarsOk, true)
            }
            else -> {
                LcarsBanner(if (sv.gpsFix) "GPS READY" else "NO FIX", if (sv.gpsFix) LcarsOk else LcarsAlert, true)
                LcarsReadout("Satellites", "${sv.satellites}")
                LcarsReadout("HDOP", sv.hdop?.let { fmt(it, 1) } ?: "--")
                LcarsReadout("Collect for", "${sv.durationSec} s")
            }
        }

        val d = sv.distanceM
        if (sv.point1 != null && sv.point2 != null && d != null) {
            LcarsSectionHeader("Line from point 1 to point 2", LcarsPeach)
            BigReadout(surveyLengthText(d, feet), LcarsPeach)
            LcarsReadout("Other unit", surveyLengthText(d, !feet))
            LcarsReadout("True bearing", sv.trueBearingDeg?.let { fmt(it, 1) + "°" } ?: "--")
            LcarsReadout("Magnetic bearing", sv.magneticBearingDeg?.let { fmt(it, 1) + "°" } ?: "--")
        }
        sv.point1?.let { SurveyPointRows("Point 1", it, feet, format) }
        sv.point2?.let { SurveyPointRows("Point 2", it, feet, format) }
        if (sv.point1 != null) {
            LcarsKey("Format: " + CoordFormat.NAMES[format], LcarsLilac, Modifier.padding(top = 8.dp)) { format = CoordFormat.next(format) }
        }
        Text(
            "THE SPREAD SHOWS HOW MUCH THE FIXES JITTER, NOT HOW ACCURATE THE POINT IS: THE REAL ERROR OF A SINGLE POINT IS USUALLY TWO OR THREE TIMES THAT. " +
                    "THE DISTANCE AND BEARING BETWEEN TWO NEARBY POINTS ARE BETTER THAN THE POSITIONS THEMSELVES.",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, true, ScreenIds.SURVEY) {
            when (sv.mode) {
                0 -> {
                    KeyRow {
                        LcarsKey("Time -", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                        LcarsKey("Time +", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
                    }
                    KeyRow { LcarsKey("Measure point 1", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) } }
                }
                1 -> KeyRow { LcarsKey("Cancel", LcarsAlert, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) } }
                3 -> KeyRow {
                    LcarsKey("Retry", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                    LcarsKey("Back", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                }
                else -> {
                    if (sv.point == 2) {
                        KeyRow { LcarsKey("Show next page", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) } }
                        KeyRow { LcarsKey("New survey", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) } }
                    } else {
                        KeyRow {
                            LcarsKey("Measure point 2", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                            LcarsKey("Finish", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
                        }
                    }
                }
            }
            if (sv.mode == 2) KeyRow { LcarsKey("Feet / metres", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) } }
        }
    }
}
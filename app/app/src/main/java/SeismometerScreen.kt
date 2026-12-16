package com.example.tricorder

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

// ---------------------------------------------------------------------------------------- Seismometer

// How hard the Tricorder is being shaken (protocol v13, see Seismometer.ino on the Tricorder). The numbers come from the
// Tricorder's accelerometer with gravity taken away, so it does not matter which way it is lying. It is a sensitive vibration
// meter, not a calibrated seismometer: its own noise is about 1 mg. The Data Log records the strongest and the average
// shaking with every row, whichever screen is open on the Tricorder.
@Composable
fun SeismometerScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val s = ble.seismo
    if (s == null || !s.valid) {
        LcarsNote("No seismometer data yet - open Seismometer on the Tricorder (Geological menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.SEISMOMETER)
        return
    }
    val color = when {
        !s.live -> LcarsPeach.copy(alpha = 0.5f)
        s.eventActive -> LcarsAlert
        else -> LcarsPeach
    }
    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        LcarsSectionHeader("Shaking", LcarsOrange)
        LiveNote(s.live, "open Seismometer on the Tricorder")
        if (s.live && s.waiting) {
            LcarsNote("Getting ready: keep the Tricorder still for a few seconds.", LcarsGold)
        }
        Row(verticalAlignment = Alignment.Bottom) {
            Text(
                fmt(s.rmsMg, if (s.rmsMg < 100.0) 1 else 0),
                color = color,
                fontSize = 64.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace
            )
            Spacer(modifier = Modifier.width(10.dp))
            Column(modifier = Modifier.padding(bottom = 10.dp)) {
                Text("mg", color = LcarsLilac, fontSize = 22.sp, fontWeight = FontWeight.Bold)
                Text(
                    if (!s.live) "NOT LIVE" else if (s.eventActive) "EVENT" else "QUIET",
                    color = if (s.eventActive && s.live) LcarsAlert else LcarsLilac,
                    fontSize = 14.sp, letterSpacing = 1.sp
                )
            }
        }

        LcarsSectionHeader("Seismograph", LcarsBlue, compact = true)
        SeismoTrace(values = ble.seismoHistory, rangeMg = s.rangeMg, capacity = TricorderBle.SEISMO_HISTORY_MAX, active = s.live)
        Text(
            "Full scale  +/- ${SeismoRanges.label(s.rangeIndex)}   (last 20 seconds, the strongest shake of each fifth of a second)",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp
        )

        LcarsSectionHeader("Readings", LcarsLilac)
        LcarsReadout("Strongest since reset", "${fmt(s.peakSessionMg, 1)} mg")
        LcarsReadout("Events", s.events.toString())
        LcarsReadout("Noise floor", "${fmt(s.floorMg, 2)} mg")
        LcarsReadout("Sensitivity (full scale)", SeismoRanges.label(s.rangeIndex))
        LcarsNote(
            "An event is a quarter second shaken more than 5 times the noise floor (and at least 5 mg). Keep the Tricorder " +
                    "still on a firm surface: moving or tilting it is read as shaking. The Data Log records the strongest and " +
                    "average shaking for each row, whichever screen is open on the Tricorder (it measures in the background).",
            LcarsLilac
        )

        RemoteControls(ble, s.live, ScreenIds.SEISMOMETER) {
            KeyRow {
                LcarsKey("More sensitive", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
                LcarsKey("Less sensitive", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
            }
            KeyRow {
                LcarsKey("Reset", LcarsLilac, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
                LcarsKey("Settle again", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER, true) }
            }
        }
    }
}

// The seismograph: one mirrored line for every packet, drawn from the centre line up and down, the newest on the right.
// Blue below half of the full scale, gold from half, red from 85 %, like the Tricorder's own screen.
@Composable
fun SeismoTrace(values: List<Float>, rangeMg: Double, capacity: Int, active: Boolean) {
    Canvas(modifier = Modifier.fillMaxWidth().height(130.dp)) {
        drawRect(color = LcarsDim.copy(alpha = 0.5f))
        val mid = size.height / 2f
        for (g in listOf(0.5f, 1.0f)) {                       // guide lines at half and full scale, both sides
            val dy = (size.height / 2f) * g
            drawLine(color = LcarsDim, start = Offset(0f, mid - dy + 1f), end = Offset(size.width, mid - dy + 1f), strokeWidth = 1.dp.toPx())
            drawLine(color = LcarsDim, start = Offset(0f, mid + dy - 1f), end = Offset(size.width, mid + dy - 1f), strokeWidth = 1.dp.toPx())
        }
        drawLine(color = LcarsBlue.copy(alpha = 0.4f), start = Offset(0f, mid), end = Offset(size.width, mid), strokeWidth = 1.dp.toPx())
        val step = size.width / capacity.coerceAtLeast(1)
        val skipped = capacity - values.size
        val fade = if (active) 1f else 0.4f
        for (i in values.indices) {
            val f = (values[i] / rangeMg.toFloat()).coerceIn(0f, 1f)
            val h = f * (size.height / 2f - 1f)
            val c = if (f >= 0.85f) LcarsAlert else if (f >= 0.5f) LcarsGold else LcarsBlue
            val x = (skipped + i + 0.5f) * step
            drawLine(
                color = c.copy(alpha = fade),
                start = Offset(x, mid - h), end = Offset(x, mid + h),
                strokeWidth = (step * 0.8f).coerceAtLeast(1f)
            )
        }
    }
}
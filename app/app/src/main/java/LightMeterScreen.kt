package com.example.tricorder

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.log10

// The lux text: 2 decimals under 1, 1 under 10, none above (like the Tricorder)
fun luxText(v: Double): String = when {
    v < 1.0 -> fmt(v.coerceAtLeast(0.0), 2)
    v < 10.0 -> fmt(v, 1)
    v < 1_000_000.0 -> fmt(v, 0)
    else -> "OVER"
}

// Position on the log scale used by the bar: 0.1 lux at the left end, 100000 lux at the right
private fun luxLog(v: Double): Double = if (v <= 0.1) -1.0 else log10(v)

@Composable
fun LightMeterScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val lm = ble.light
    if (lm == null || !lm.valid) {
        LcarsNote(
            if (lm != null && lm.noSensor) "The Tricorder cannot find its light sensor"
            else "No light reading yet - open Light Meter on the Tricorder (Environmental menu)",
            LcarsGold
        )
        OpenOnTricorder(ble, ScreenIds.LIGHT_METER)
        return
    }
    val color: Color = when {
        lm.lux < 1.0 -> LcarsBlue
        lm.lux < 400.0 -> LcarsLilac
        lm.lux < 2000.0 -> LcarsOk
        lm.lux < 10000.0 -> LcarsGold
        else -> LcarsOrange
    }
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Light", LcarsPeach)
        LiveNote(lm.live, "open Light Meter on the Tricorder")
        if (lm.hold) LcarsNote("Reading held on the Tricorder", LcarsGold)
        BigReadout(if (lm.overRange) "OVER" else luxText(lm.lux), color)
        Text("LUX", color = LcarsLilac, fontSize = 12.sp, letterSpacing = 2.sp)
        LcarsBanner(lm.scene, color, lm.live)
        LcarsLevelBar(
            value = luxLog(lm.lux), min = -1.0, max = 5.0, marker = null,
            yellowAt = 3.3, redAt = 4.7, active = lm.live
        )
        LcarsLevelScale(listOf("0.1", "1", "10", "100", "1K", "10K", "100K"))

        LcarsSectionHeader("Readings", LcarsOrange)
        LcarsReadout("Colour temperature", if (lm.kelvin <= 0) "--" else "${lm.kelvin} K  ${lm.cctName}")
        LcarsReadout("Foot-candles", luxText(lm.footCandles))
        LcarsReadout("Lowest", luxText(lm.minLux))
        LcarsReadout("Highest", luxText(lm.maxLux))
        LcarsReadout("Calibration", "x" + fmt(lm.calibration, 2))
        LcarsReadout("Sensor range", "${lm.range + 1} of 9")
        Text(
            "COLOUR TEMPERATURE IS ONLY MEANINGFUL FOR WHITE LIGHT. THE SENSOR IS NOT COSINE-CORRECTED AND SEES COLOUR DIFFERENTLY FROM YOUR EYE: EXPECT ABOUT 1.5X ACCURACY. " +
                    "COMPARE WITH A REFERENCE METER AND TRIM THE CALIBRATION WITH UP / DOWN.",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, lm.live, ScreenIds.LIGHT_METER) {
            KeyRow {
                LcarsKey("Cal -2%", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                LcarsKey("Cal +2%", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
            }
            KeyRow {
                LcarsKey("Hold", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                LcarsKey("Lux / FC", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
                LcarsKey("Reset", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.LEFT) }
            }
        }
    }
}
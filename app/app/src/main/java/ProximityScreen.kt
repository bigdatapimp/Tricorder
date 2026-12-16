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

@Composable
fun ProximityScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val px = ble.proximity
    if (px == null || !px.hasData) {
        LcarsNote("No proximity reading yet - open Proximity on the Tricorder (Utility menu)", LcarsGold)
        OpenOnTricorder(ble, ScreenIds.PROXIMITY)
        return
    }
    if (!px.sensorFound) {
        LcarsNote("The Tricorder cannot find its proximity sensor", LcarsAlert)
        return
    }
    val word = when {
        px.zeroing -> "KEEP CLEAR"
        px.touching -> "TOUCHING"
        px.detected -> "OBJECT"
        else -> "CLEAR"
    }
    val color: Color = when {
        px.zeroing -> LcarsGold
        px.touching -> LcarsAlert
        px.detected -> LcarsGold
        else -> LcarsOk
    }
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Proximity", LcarsSalmon)
        LiveNote(px.live, "open Proximity on the Tricorder")
        if (px.blocked) LcarsNote("The empty reading was very high - clear the sensor and press Re-zero", LcarsAlert)
        BigReadout(if (px.zeroing) "--" else "${px.signal}", color)
        Text("SIGNAL ABOVE THE EMPTY READING", color = LcarsLilac, fontSize = 12.sp, letterSpacing = 2.sp)
        LcarsBanner(word, color, px.live)
        LcarsLevelBar(
            value = if (px.detected) px.signal.toDouble() else 0.0, min = 0.0, max = 255.0, marker = null,
            yellowAt = 85.0, redAt = 210.0, active = px.live
        )
        LcarsLevelScale(listOf("FAR", "", "NEAR", "", "TOUCH"))

        LcarsSectionHeader("Readings", LcarsOrange)
        LcarsReadout(
            "Beeping",
            when {
                !px.detected -> "no object"
                px.touching -> "steady tone"
                px.beepIntervalMs > 0 -> "every " + fmt(px.beepIntervalMs / 1000.0, 1) + " s"
                else -> "--"
            }
        )
        LcarsReadout("Closeness", if (px.detected) "${px.closeness} %" else "--")
        LcarsReadout("Latest reading", "${px.reading}")
        LcarsReadout("Empty reading", "${px.emptyReading}")
        LcarsReadout("Sensitivity", "${px.sensitivity} of 5")
        LcarsReadout("Sound", if (px.soundOn) "on" else "off")
        Text(
            "THE SENSOR MEASURES HOW MUCH OF ITS OWN INFRARED LIGHT COMES BACK, SO IT IS NOT A DISTANCE IN CENTIMETRES: " +
                    "LIGHT-COLOURED OBJECTS READ HIGHER THAN DARK ONES. RANGE IS ABOUT 10 CM.",
            color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
            modifier = Modifier.padding(top = 8.dp)
        )

        RemoteControls(ble, px.live, ScreenIds.PROXIMITY) {
            KeyRow {
                LcarsKey("Sens -", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.DOWN) }
                LcarsKey("Sens +", LcarsPeach, Modifier.weight(1f)) { ble.sendButton(Buttons.UP) }
            }
            KeyRow {
                LcarsKey(if (px.soundOn) "Sound off" else "Sound on", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.ENTER) }
                LcarsKey("Re-zero", LcarsBlue, Modifier.weight(1f)) { ble.sendButton(Buttons.RIGHT) }
            }
        }
    }
}
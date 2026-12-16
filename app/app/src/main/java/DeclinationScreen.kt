package com.example.tricorder

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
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
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.SolidColor
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

// ---------------------------------------------------------------------------------------- Declination

// The compass declination the Tricorder adds to its magnetic heading (east positive, west negative), in degrees.
// Type a value or step it with the buttons, then press Set: the Tricorder uses it and saves it, exactly as ENTER does on its
// own Declination screen.
const val DECLINATION_LIMIT = 45.0

// 3.44 -> "3.44", 3.5 -> "3.5", -12.0 -> "-12", 0.001 -> "0"
fun declinationText(v: Double): String {
    if (Math.abs(v) < 0.005) return "0"
    return fmt(v, 2).trimEnd('0').trimEnd('.')
}

// "+3.4 E", "-12.5 W", "0.0"
fun declinationLabel(v: Double): String {
    if (Math.abs(v) < 0.05) return "0.0"
    return (if (v < 0) "-" else "+") + fmt(Math.abs(v), 1) + " " + (if (v < 0) "W" else "E")
}

@Composable
fun DeclinationScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    val problem = remoteProblem(ble)
    val motion = ble.motion
    val current = motion?.declinationDeg
    // null = the field has not been touched, so it shows the value in use
    var typed by rememberSaveable { mutableStateOf<String?>(null) }
    val shown = typed ?: (if (current == null) "" else declinationText(current))
    val value = shown.trim().replace(',', '.').toDoubleOrNull()
    val valid = value != null && value >= -DECLINATION_LIMIT && value <= DECLINATION_LIMIT

    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        LcarsSectionHeader("Declination", LcarsBlue)
        if (problem != null) {
            RemoteProblemNote(problem)
        } else {
            LcarsNote(
                "The angle between magnetic north and true north where you are. East is positive, west is negative. " +
                        "The Tricorder adds it to the compass heading.",
                LcarsLilac
            )
            LcarsReadout("In use on Tricorder", if (current == null) "--" else declinationLabel(current))

            LcarsSectionHeader("Set", LcarsOrange, compact = true)
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .border(2.dp, if (valid || shown.isEmpty()) LcarsPeach else LcarsAlert, RoundedCornerShape(6.dp))
                    .background(Color.Black)
                    .padding(horizontal = 14.dp, vertical = 12.dp)
            ) {
                BasicTextField(
                    value = shown,
                    onValueChange = { typed = it.filter { c -> c.isDigit() || c == '.' || c == ',' || c == '-' || c == '+' }.take(8) },
                    singleLine = true,
                    textStyle = TextStyle(color = LcarsPeach, fontSize = 26.sp, fontFamily = FontFamily.Monospace),
                    cursorBrush = SolidColor(LcarsPeach),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                    modifier = Modifier.fillMaxWidth()
                )
            }
            Text(
                "DEGREES: -${DECLINATION_LIMIT.toInt()} TO +${DECLINATION_LIMIT.toInt()}",
                color = if (valid || shown.isEmpty()) LcarsLilac else LcarsAlert,
                fontSize = 11.sp, letterSpacing = 1.sp
            )

            // step the value
            val base = value ?: current ?: 0.0
            val step = { d: Double ->
                val next = (Math.round((base + d) * 10.0) / 10.0).coerceIn(-DECLINATION_LIMIT, DECLINATION_LIMIT)
                typed = declinationText(next)
            }
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                LcarsButton("-1", LcarsBlue, Modifier.weight(1f), compact = true) { step(-1.0) }
                LcarsButton("-0.1", LcarsBlue, Modifier.weight(1f), compact = true) { step(-0.1) }
                LcarsButton("+0.1", LcarsBlue, Modifier.weight(1f), compact = true) { step(0.1) }
                LcarsButton("+1", LcarsBlue, Modifier.weight(1f), compact = true) { step(1.0) }
            }

            LcarsButton("Set on Tricorder", LcarsOk, enabled = valid) {
                if (value != null) {
                    ble.setDeclination(value)
                    typed = null
                }
            }

            if (motion != null) {
                if (current == null) {
                    LcarsNote("This Tricorder does not report its declination (it needs the newer sketch). A tap may do nothing.", LcarsGold)
                } else if (motion.declinationSaved) {
                    LcarsNote("Saved in the Tricorder's flash: the value is kept after power-off.", LcarsOk)
                } else {
                    LcarsNote("NOT saved: after a restart the Tricorder goes back to the DECLINATION in its sketch.", LcarsAlert)
                }
            }
            LcarsReadout("Last command", ble.lastCommandStatus)
        }
    }
}
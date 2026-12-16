package com.example.tricorder

import androidx.compose.foundation.background
import androidx.compose.foundation.border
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
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardCapitalization
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.delay

private val meshCanned = listOf("OK", "NEED HELP", "ALL CLEAR", "AT THE POINT", "ON MY WAY", "RETURNING", "CALL ME", "WAIT")

private fun meshResultText(code: Int): String = when (code) {
    1 -> "sent"
    2 -> "not sent: too soon after the last one"
    3 -> "not sent: nothing to send"
    4 -> "not sent: the Tricorder has no GPS fix"
    5 -> "not sent: the message arrived in a bad order, try again"
    6 -> "not sent: the Tricorder has no sensor reading"
    7 -> "not sent: the Tricorder is not connected to its mesh node yet"
    else -> "none yet"
}

@Composable
fun MeshScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    if (ble.linkState != LinkState.CONNECTED) {
        NoLinkNotice(onNavigate)
        return
    }
    var text by rememberSaveable { mutableStateOf("") }

    // while this screen is open the Tricorder sends its messages quickly
    LaunchedEffect(ble.linkState) {
        while (true) {
            ble.meshWatch()
            delay(4000)
        }
    }

    val mesh = ble.mesh
    Column(modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        LcarsSectionHeader("Mesh messages", LcarsLilac)
        if (mesh == null) {
            LcarsNote("Waiting for the Tricorder's messages... (they need the newer sketch, protocol 19)", LcarsGold)
        } else if (mesh.stored == 0) {
            LcarsNote("No messages received since the Tricorder started", LcarsGold)
        } else {
            for (m in mesh.messages) {
                if (m == null) {
                    Text("RECEIVING...", color = LcarsDim, fontSize = 12.sp, letterSpacing = 1.sp, modifier = Modifier.padding(top = 8.dp))
                } else {
                    Text(
                        if (m.sender.isEmpty()) "UNKNOWN" else m.sender.uppercase(),
                        color = LcarsOrange, fontSize = 12.sp, letterSpacing = 2.sp,
                        modifier = Modifier.padding(top = 10.dp)
                    )
                    Text(m.text, color = LcarsPeach, fontSize = 17.sp)
                }
            }
            Text(
                "THE TRICORDER KEEPS THE LAST 8 MESSAGES. THEY ARE LOST WHEN IT IS SWITCHED OFF.",
                color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp,
                modifier = Modifier.padding(top = 10.dp)
            )
        }

        LcarsSectionHeader("Send a message", LcarsBlue)
        val problem = remoteProblem(ble)
        if (problem != null) {
            RemoteProblemNote(problem)
        } else if (!ble.waypointCommandAvailable) {
            LcarsNote("The Tricorder needs the newer sketch to send messages (protocol 19)", LcarsLilac)
        } else {
            Text("MESSAGE (${text.length}/${TricorderProtocol.MESH_TEXT_MAX})", color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp)
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .border(2.dp, LcarsPeach, RoundedCornerShape(6.dp))
                    .background(Color.Black)
                    .padding(horizontal = 12.dp, vertical = 10.dp)
            ) {
                BasicTextField(
                    value = text,
                    onValueChange = { text = it.filter { c -> c.code in 32..126 }.take(TricorderProtocol.MESH_TEXT_MAX) },
                    textStyle = TextStyle(color = LcarsPeach, fontSize = 18.sp, fontFamily = FontFamily.Monospace),
                    cursorBrush = SolidColor(LcarsPeach),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Text, capitalization = KeyboardCapitalization.Sentences),
                    modifier = Modifier.fillMaxWidth()
                )
            }
            KeyRow {
                LcarsKey("Send", LcarsBlue, Modifier.weight(1f)) {
                    if (text.isNotBlank()) {
                        ble.sendMeshText(text)
                        text = ""
                    }
                }
                LcarsKey("My position", LcarsPeach, Modifier.weight(1f)) { ble.sendMeshPosition() }
            }
            KeyRow {
                LcarsKey("Atmo reading", LcarsPeach, Modifier.weight(1f)) { ble.sendMeshAtmo() }
            }
            Text("QUICK MESSAGES", color = LcarsLilac, fontSize = 11.sp, letterSpacing = 1.sp, modifier = Modifier.padding(top = 8.dp))
            for (pair in meshCanned.chunked(2)) {
                KeyRow {
                    for (c in pair) LcarsKey(c, LcarsLilac, Modifier.weight(1f)) { ble.sendMeshText(c) }
                }
            }
            LcarsReadout("Mesh node", if (mesh == null) "--" else if (mesh.nodeReady) "connected" else "connecting...")
            LcarsReadout("Last send", if (mesh == null) "none yet" else meshResultText(mesh.lastResult))
            LcarsReadout("Last command", ble.lastCommandStatus)
        }
    }
}
package com.example.tricorder

import android.os.SystemClock
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import kotlinx.coroutines.delay

// ---------------------------------------------------------------------------------------- Live Audio

// Hear the Tricorder's microphone on the phone. The Tricorder compresses it (8 kHz is telephone quality) and sends it over
// Bluetooth; it opens its own LIVE AUDIO screen while it does. Needs remote control switched on at the Tricorder.
@Composable
fun LiveAudioScreen(ble: TricorderBle, onNavigate: (String) -> Unit) {
    val recorder = ble.audioRecorder
    LaunchedEffect(Unit) { recorder.refresh() }
    if (ble.linkState != LinkState.CONNECTED) {
        // no link: nothing to listen to, but earlier recordings can still be played, shared or deleted
        Column(
            modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            NoLinkNotice(onNavigate)
            AudioRecordingsSection(recorder)
        }
        return
    }
    val player = ble.liveAudio
    val problem = remoteProblem(ble)
    // a heartbeat so the counters redraw while the sound plays (they are plain numbers the player updates; LaunchedEffect(tick) below reads it)
    var tick by remember { mutableIntStateOf(0) }
    LaunchedEffect(Unit) {
        while (true) {
            delay(400)
            tick++
        }
    }
    // leaving this screen stops the sound and tells the Tricorder to close its microphone screen
    DisposableEffect(Unit) {
        onDispose { ble.stopLiveAudio() }
    }
    val running = player.running
    val screenId = ble.deviceInfo?.screenId
    val onAir = screenId == 18
    // the Tricorder left its LIVE AUDIO screen (LEFT pressed there, say): stop playing as well
    LaunchedEffect(tick) {
        if (player.running && !onAir && screenId != null && SystemClock.elapsedRealtime() - player.startedAtMs > 5000) {
            ble.stopLiveAudio()
        }
    }

    var quality by rememberSaveable { mutableIntStateOf(0) }       // 0 = 8 kHz, 1 = 5.33 kHz, 2 = 4 kHz, 3 = 16 kHz
    // the packets the Tricorder will be asked for, from the Bluetooth packet size that is negotiated (see TricorderBle.startLiveAudio)
    val payload = minOf(ble.mtu - 3, 244)
    val packetLen = if (payload >= 20) 4 + 8 * ((payload - 4) / 8).coerceIn(2, 30) else 20
    val samplesPerPacket = 2 * (packetLen - 4)
    fun packetsNeeded(rate: Int) = (rate + samplesPerPacket - 1) / samplesPerPacket
    var saveRecording by rememberSaveable { mutableStateOf(true) }   // start a recording together with Listen
    val shown = player.received > 0 || running                        // the numbers stay on the screen after Stop

    Column(
        modifier = Modifier.fillMaxSize().verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        LcarsSectionHeader("Live audio", LcarsBlue)
        if (problem != null) {
            RemoteProblemNote(problem)
        } else {
            LcarsNote(
                "Listen to the Tricorder's microphone, with a short delay. Higher quality needs more packets a second: pick the " +
                        "highest one that arrives without many lost packets. The phone asks for the biggest Bluetooth packets it can " +
                        "get when you press Listen. The Tricorder shows MIC LIVE on its screens while it is sending.",
                LcarsLilac
            )
            LcarsReadout(
                "State",
                if (!running) "STOPPED" else if (onAir) "LISTENING" else "STARTING..."
            )
            if (!running) {
                KeyRow {
                    for (i in ImaAdpcm.RATES.indices) {
                        LcarsRemoteKey(ImaAdpcm.RATE_NAMES[i], if (quality == i) LcarsOk else LcarsBlue, Modifier.weight(1f)) {
                            quality = i
                        }
                    }
                }
                LcarsNote(
                    "Packets of $packetLen bytes now (Bluetooth packet size ${ble.mtu}). Packets a second needed: " +
                            "16 kHz ${packetsNeeded(16000)}, 8 kHz ${packetsNeeded(8000)}, 5.3 kHz ${packetsNeeded(5333)}, 4 kHz ${packetsNeeded(4000)}.",
                    LcarsLilac
                )
                KeyRow {
                    LcarsRemoteKey("Record: ON", if (saveRecording) LcarsOk else LcarsBlue, Modifier.weight(1f)) { saveRecording = true }
                    LcarsRemoteKey("Record: OFF", if (!saveRecording) LcarsOk else LcarsBlue, Modifier.weight(1f)) { saveRecording = false }
                }
                LcarsButton(label = "Listen", color = LcarsOk) {
                    ble.startLiveAudio(quality)
                    if (saveRecording && player.running) recorder.start(player.sampleRate)
                }
            } else {
                LcarsReadout("Quality", ImaAdpcm.RATE_NAMES[ImaAdpcm.RATES.indexOf(player.sampleRate).coerceAtLeast(0)])
                if (recorder.recording) {
                    LcarsReadout("Recording", "${recorder.seconds / 60}:${fmt2(recorder.seconds % 60)}  (${recorder.fileName})")
                    LcarsButton(label = "Stop recording", color = LcarsGold) { recorder.stop() }
                } else {
                    LcarsButton(label = "Start recording", color = LcarsGold) { recorder.start(player.sampleRate) }
                }
                LcarsButton(label = "Stop listening", color = LcarsAlert) { ble.stopLiveAudio() }
            }
            if (recorder.message.isNotEmpty()) LcarsNote(recorder.message, LcarsGold)
            if (shown) {
                LcarsSectionHeader(if (running) "Link" else "Last listen", LcarsOrange, compact = true)
                LcarsReadout("Packet size", if (player.packetBytes > 0) "${player.packetBytes} bytes" else "-")
                LcarsReadout("Packets a second", player.packetsPerSecond.toString())
                LcarsReadout("Packets received", player.received.toString())
                val total = player.received + player.lost
                val pct = if (total > 0) player.lost * 100.0 / total else 0.0
                LcarsReadout("Lost on the way", "${player.lost}  (${fmt(pct, 0)} %)")
                LcarsReadout("Speaker ran dry", player.underruns.toString())
                if (running) LcarsHeatBar(player.level)
                if (running && player.received == 0 && SystemClock.elapsedRealtime() - player.startedAtMs > 3000) {
                    LcarsNote(
                        "Nothing has arrived yet. The Tricorder needs the newer sketch (protocol 12) with the MicStream tab.",
                        LcarsGold
                    )
                }
                if (player.received > 100 && pct > 10.0) {
                    LcarsNote("Many packets are being lost: choose a lower quality, or stay closer to the Tricorder.", LcarsGold)
                }
                if (running && player.received > 20 && player.packetBytes in 1..20) {
                    LcarsNote(
                        "The Tricorder is sending small 20-byte packets, so the link may not keep up at 8 kHz. The bigger Bluetooth " +
                                "packet size was not agreed: the Tricorder sketch needs ATT.setMaxMtu(247) (Bluetooth.ino, protocol 12).",
                        LcarsGold
                    )
                }
            }
            LcarsReadout("Last command", ble.lastCommandStatus)
        }
        AudioRecordingsSection(recorder)
    }
}

private fun fmt2(n: Int): String = if (n < 10) "0$n" else n.toString()

// The saved recordings (WAV files in the app's own folder): play in the phone's player, share, or delete (asks first)
@Composable
fun AudioRecordingsSection(recorder: WavRecorder) {
    val context = LocalContext.current
    var note by remember { mutableStateOf("") }
    var confirm by remember { mutableStateOf("") }
    // keep the list fresh while a recording is being written (its size grows)
    LaunchedEffect(recorder.recording) {
        if (!recorder.recording) recorder.refresh()
    }
    LcarsSectionHeader("Saved recordings", LcarsOrange, compact = true)
    if (recorder.files.isEmpty()) {
        LcarsNote("No recordings yet. Switch \"Record\" on and press Listen, or press Start recording while listening.", LcarsLilac)
    }
    for (r in recorder.files.take(20)) {
        val live = recorder.recording && r.name == recorder.fileName
        LcarsReadout(r.name.removePrefix("tricorder_audio_").removeSuffix(".wav"),
            if (live) "RECORDING" else "${r.seconds / 60}:${fmt2(r.seconds % 60)}  ${(r.bytes + 512) / 1024} KB")
        if (!live) {
            if (confirm == r.name) {
                KeyRow {
                    LcarsRemoteKey("Delete it", LcarsAlert, Modifier.weight(1f)) {
                        confirm = ""
                        note = if (recorder.delete(r.name)) "Deleted ${r.name}" else "Could not delete ${r.name}"
                    }
                    LcarsRemoteKey("Keep", LcarsBlue, Modifier.weight(1f)) { confirm = "" }
                }
            } else {
                KeyRow {
                    LcarsRemoteKey("Play", LcarsOk, Modifier.weight(1f), keyHeight = 40.dp) {
                        recorder.share(context, r.name, false) { note = it }
                    }
                    LcarsRemoteKey("Share", LcarsBlue, Modifier.weight(1f), keyHeight = 40.dp) {
                        recorder.share(context, r.name, true) { note = it }
                    }
                    LcarsRemoteKey("Delete", LcarsSalmon, Modifier.weight(1f), keyHeight = 40.dp) { confirm = r.name }
                }
            }
        }
    }
    if (recorder.files.size > 20) LcarsNote("${recorder.files.size - 20} older recordings are not listed.", LcarsLilac)
    if (note.isNotEmpty()) LcarsNote(note, LcarsLilac)
}
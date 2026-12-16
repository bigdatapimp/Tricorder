package com.example.tricorder

import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioTrack
import android.os.Build
import android.os.SystemClock
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

// Live sound from the Tricorder's microphone (protocol v12, see Tricorder_BLE_Protocol.md and MicStream.ino).
// The Tricorder sends mono sound (8 kHz, 5.33 kHz or 4 kHz, the phone chooses) as IMA ADPCM, 4 bits a sample, in packets of
// 20 to 244 bytes (as big as the Bluetooth packet size allows):
//   byte 0 sequence number   bytes 1-2 predictor (int16, little endian)   byte 3 step index (0-88)
//   bytes 4-end: 2 samples a byte, 4 bits each, low nibble first
// Every packet carries the decoder state, so a lost packet only loses its own sound (4 ms in 20 bytes, 60 ms in 244 at 8 kHz).

object ImaAdpcm {
    const val PACKET_LENGTH = 20                // the shortest packet; the longest is 244
    const val MAX_PACKET_LENGTH = 244
    const val MAX_SAMPLES_PER_PACKET = 2 * (MAX_PACKET_LENGTH - 4)

    // How many samples a packet of this length holds
    fun samplesIn(length: Int): Int = 2 * (length - 4)

    // The qualities the phone can ask for (the command's quality byte is the index): sample rate, name
    val RATES = intArrayOf(8000, 5333, 4000, 16000)
    val RATE_NAMES = arrayOf("8 kHz", "5.3 kHz", "4 kHz", "16 kHz")

    private val STEP = intArrayOf(
        7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130,
        143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282,
        1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
        9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
    )
    private val INDEX = intArrayOf(-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8)

    // The sequence number of a packet, or -1 if it is not a packet
    fun sequence(packet: ByteArray): Int = if (packet.size < PACKET_LENGTH) -1 else packet[0].toInt() and 0xFF

    // Decode one packet into 'out' (samplesIn(packet.size) samples). False if the packet is too short or too long, 'out' is too
    // small, or its header is out of range.
    fun decodePacket(packet: ByteArray, out: ShortArray): Boolean {
        if (packet.size < PACKET_LENGTH || packet.size > MAX_PACKET_LENGTH || out.size < samplesIn(packet.size)) return false
        var pred = ((packet[1].toInt() and 0xFF) or (packet[2].toInt() shl 8)).toShort().toInt()
        var idx = packet[3].toInt() and 0xFF
        if (idx > 88) return false
        for (i in 0 until samplesIn(packet.size)) {
            val b = packet[4 + i / 2].toInt() and 0xFF
            val code = if (i % 2 == 0) (b and 0x0F) else ((b shr 4) and 0x0F)
            val step = STEP[idx]
            var vp = step shr 3
            if ((code and 4) != 0) vp += step
            if ((code and 2) != 0) vp += step shr 1
            if ((code and 1) != 0) vp += step shr 2
            pred += if ((code and 8) != 0) -vp else vp
            pred = pred.coerceIn(-32768, 32767)
            idx = (idx + INDEX[code]).coerceIn(0, 88)
            out[i] = pred.toShort()
        }
        return true
    }
}

// Plays the packets as they arrive. feed() is called on a Bluetooth thread; a second thread writes to the speaker.
class LiveAudioPlayer {
    private val queue = LinkedBlockingQueue<ShortArray>()      // decoded packets (one array each; 32 to 480 samples)
    private val queuedSamples = AtomicInteger(0)                // samples waiting in the queue

    @Volatile private var thread: Thread? = null
    @Volatile var received = 0
        private set
    @Volatile var lost = 0                                      // packets the Tricorder or the link dropped (gaps in the sequence)
        private set
    @Volatile var underruns = 0                                 // times the speaker ran out of sound
        private set
    @Volatile var skipped = 0                                   // packets thrown away here to keep the delay down
        private set
    @Volatile var level = 0f                                    // 0 to 1, loudness of the last packet
        private set
    @Volatile var startedAtMs = 0L
        private set
    @Volatile var packetsPerSecond = 0                          // measured over the last second or so: how many the link really carries
        private set
    @Volatile var sampleRate = ImaAdpcm.RATES[0]
        private set
    @Volatile var packetBytes = 0                               // length of the last packet: shows whether the big packets are in use
        private set
    var recorder: WavRecorder? = null                           // set by TricorderBle: saves the sound as a WAV file when switched on (AudioRecorder.kt)
    private var lastSeq = -1
    private var rateAtMs = 0L
    private var rateCount = 0

    val running: Boolean get() = thread != null

    // quality: 0 = 8 kHz, 1 = 5.33 kHz, 2 = 4 kHz (what the Tricorder is asked to send)
    fun start(quality: Int) {
        if (thread != null) return
        sampleRate = ImaAdpcm.RATES[quality.coerceIn(0, ImaAdpcm.RATES.size - 1)]
        packetsPerSecond = 0
        rateAtMs = 0L
        rateCount = 0
        queue.clear()
        queuedSamples.set(0)
        packetBytes = 0
        received = 0
        lost = 0
        underruns = 0
        skipped = 0
        level = 0f
        lastSeq = -1
        startedAtMs = SystemClock.elapsedRealtime()
        val t = Thread { playLoop() }
        t.name = "TricorderAudio"
        t.isDaemon = true
        thread = t                                      // set before it starts: the loop checks it is still the current thread
        t.start()
    }

    fun stop() {
        val t = thread ?: return
        thread = null
        recorder?.stop()                                // the recording ends with the listening
        t.interrupt()
    }

    // One notification from the Audio characteristic (a Bluetooth thread)
    fun feed(packet: ByteArray) {
        if (thread == null) return
        val seq = ImaAdpcm.sequence(packet)
        if (seq < 0) return
        val pcm = ShortArray(ImaAdpcm.samplesIn(packet.size))
        if (!ImaAdpcm.decodePacket(packet, pcm)) return
        packetBytes = packet.size
        var gapPackets = 0
        if (lastSeq >= 0) {
            val gap = (seq - lastSeq - 1) and 0xFF
            if (gap in 1..127) { lost += gap; gapPackets = gap }
        }
        recorder?.add(pcm, gapPackets * pcm.size)                // lost packets become silence, so the file has the real length
        lastSeq = seq
        received++
        val now = SystemClock.elapsedRealtime()
        if (rateAtMs == 0L) {
            rateAtMs = now
            rateCount = received
        } else if (now - rateAtMs >= 1000) {
            packetsPerSecond = ((received - rateCount) * 1000L / (now - rateAtMs)).toInt()
            rateAtMs = now
            rateCount = received
        }
        var peak = 0
        for (s in pcm) peak = maxOf(peak, Math.abs(s.toInt()))
        level = (peak / 16000f).coerceIn(0f, 1f)
        queue.add(pcm)
        queuedSamples.addAndGet(pcm.size)
        // if the phone's clock runs a little slower than the Tricorder's the delay would creep up: keep about 400 ms at most
        val maxSamples = sampleRate * MAX_QUEUED_MS / 1000
        while (queuedSamples.get() > maxSamples) {
            val old = queue.poll() ?: break
            queuedSamples.addAndGet(-old.size)
            skipped++
        }
    }

    private fun playLoop() {
        val minBuffer = AudioTrack.getMinBufferSize(sampleRate, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT)
        val track = try {
            AudioTrack.Builder()
                .setAudioAttributes(
                    AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_MEDIA)
                        .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH)
                        .build()
                )
                .setAudioFormat(
                    AudioFormat.Builder()
                        .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                        .setSampleRate(sampleRate)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_MONO)
                        .build()
                )
                .setBufferSizeInBytes(maxOf(minBuffer, sampleRate / 2 * 2))      // 0.5 s
                .setTransferMode(AudioTrack.MODE_STREAM)
                .build()
        } catch (e: Exception) {
            if (thread === Thread.currentThread()) thread = null
            return
        }
        try {
            // collect about 150 ms before the first sound, so the first packets do not play out as soon as they arrive
            val prebuffer = sampleRate * PREBUFFER_MS / 1000
            val waitStart = SystemClock.elapsedRealtime()
            while (thread === Thread.currentThread() && queuedSamples.get() < prebuffer && SystemClock.elapsedRealtime() - waitStart < 1500) {
                Thread.sleep(10)
            }
            track.play()
            var lastUnderruns = 0
            val chunk = ShortArray(ImaAdpcm.MAX_SAMPLES_PER_PACKET * 4)
            while (thread === Thread.currentThread()) {
                val first = queue.poll(200, TimeUnit.MILLISECONDS) ?: continue
                queuedSamples.addAndGet(-first.size)
                System.arraycopy(first, 0, chunk, 0, first.size)
                var n = first.size
                while (true) {                                  // add the packets already waiting, as many as fit
                    val next = queue.peek() ?: break
                    if (n + next.size > chunk.size) break
                    queue.poll()
                    queuedSamples.addAndGet(-next.size)
                    System.arraycopy(next, 0, chunk, n, next.size)
                    n += next.size
                }
                track.write(chunk, 0, n)                       // waits while the speaker's buffer is full
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
                    val u = track.underrunCount
                    if (u > lastUnderruns) {
                        underruns += u - lastUnderruns
                        lastUnderruns = u
                    }
                }
            }
        } catch (e: InterruptedException) {
            // stop() was called
        } finally {
            try {
                track.stop()
            } catch (e: Exception) {
            }
            track.release()
        }
    }

    companion object {
        private const val PREBUFFER_MS = 150              // sound collected before the first sample plays
        private const val MAX_QUEUED_MS = 400             // more than this waiting and the oldest is thrown away
    }
}
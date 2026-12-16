package com.example.tricorder

import android.app.Activity
import android.content.ClipData
import android.content.Context
import android.content.Intent
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import androidx.compose.runtime.mutableStateListOf
import androidx.core.content.FileProvider
import java.io.File
import java.io.RandomAccessFile
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.LinkedBlockingQueue

// Saves the Tricorder's microphone sound on the phone as a WAV file (16 bits, mono, at the quality that was chosen: 4 to 16 kHz).
// LiveAudioPlayer.feed() hands every decoded packet to add(); a packet lost on the way becomes silence of the same length, so the
// recording is as long as the real time and sounds line up. The files are in the app's own folder (recordings) and are listed on
// the Live Audio screen to share, open in the phone's player or delete.

data class AudioRecording(val name: String, val bytes: Long, val seconds: Int)

class WavRecorder(private val appContext: Context) {
    @Volatile var recording = false
        private set
    @Volatile var fileName = ""                       // the file being written (or the last one)
        private set
    @Volatile var samplesWritten = 0L                 // queued so far
        private set
    @Volatile var rate = 8000
        private set
    @Volatile var message = ""

    val files = mutableStateListOf<AudioRecording>()

    @Volatile private var queue = LinkedBlockingQueue<ShortArray>()        // a new one for every recording
    private val handler = Handler(Looper.getMainLooper())
    private val END = ShortArray(0)                   // marks the end of the recording in the queue

    private fun dir(): File {
        val d = File(appContext.filesDir, "recordings")
        d.mkdirs()
        return d
    }

    val seconds: Int get() = if (rate > 0) (samplesWritten / rate).toInt() else 0

    // Start a new file at this sample rate. False if one is already being written or the file could not be created.
    fun start(sampleRate: Int): Boolean {
        if (recording) return false
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        val f = File(dir(), "tricorder_audio_$stamp.wav")
        val raf = try {
            RandomAccessFile(f, "rw").also { it.setLength(0); it.write(header(sampleRate, 0)) }
        } catch (e: Exception) {
            message = "Could not create the file: ${e.message}"
            return false
        }
        val q = LinkedBlockingQueue<ShortArray>()
        queue = q
        rate = sampleRate
        samplesWritten = 0L
        fileName = f.name
        message = ""
        recording = true
        val t = Thread { writeLoop(raf, f, q, sampleRate) }
        t.name = "TricorderWav"
        t.isDaemon = true
        t.start()
        return true
    }

    // Called with every decoded packet while recording (a Bluetooth thread). 'silence' = samples to add first for lost packets.
    fun add(pcm: ShortArray, silence: Int) {
        if (!recording) return
        if (samplesWritten > MAX_SAMPLES) {            // about 3 hours at 8 kHz: stop rather than fill the phone
            stop()
            message = "The recording reached its size limit and was stopped."
            return
        }
        if (silence > 0) {
            queue.add(ShortArray(minOf(silence, rate * 5)))
            samplesWritten += minOf(silence, rate * 5)
        }
        queue.add(pcm)
        samplesWritten += pcm.size
    }

    // End the recording: what is queued is written, the header is completed and the list is refreshed
    fun stop() {
        if (!recording) return
        recording = false
        queue.add(END)
    }

    private fun writeLoop(raf: RandomAccessFile, f: File, q: LinkedBlockingQueue<ShortArray>, sampleRate: Int) {
        var written = 0L
        var error: String? = null
        try {
            val bb = ByteBuffer.allocate(8192).order(ByteOrder.LITTLE_ENDIAN)
            while (true) {
                val a = q.take()
                if (a === END) break
                var i = 0
                while (i < a.size) {
                    bb.clear()
                    val n = minOf(a.size - i, bb.capacity() / 2)
                    for (k in 0 until n) bb.putShort(a[i + k])
                    raf.write(bb.array(), 0, n * 2)
                    i += n
                    written += n * 2L
                }
            }
        } catch (e: Exception) {
            error = "Writing stopped: ${e.message}"
            if (queue === q) recording = false
        } finally {
            try {
                raf.seek(0)
                raf.write(header(sampleRate, written))
                raf.close()
            } catch (e: Exception) {
            }
        }
        val problem: String? = error
        handler.post {
            if (problem != null) message = problem
            if (written == 0L) f.delete()
            refresh()
        }
    }

    // Re-read the list of files (newest first)
    fun refresh() {
        val list = (dir().listFiles { x -> x.name.endsWith(".wav") } ?: emptyArray())
            .sortedByDescending { it.name }
            .map { AudioRecording(it.name, it.length(), (maxOf(0L, it.length() - 44) / 2 / rateOf(it)).toInt()) }
        files.clear()
        files.addAll(list)
    }

    // The sample rate stored in a file's header (the playing time comes from it)
    private fun rateOf(f: File): Long {
        return try {
            RandomAccessFile(f, "r").use { r ->
                val b = ByteArray(4)
                r.seek(24)
                r.readFully(b)
                val v = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN).int.toLong()
                if (v in 1000L..48000L) v else 8000L
            }
        } catch (e: Exception) {
            8000L
        }
    }

    fun delete(name: String): Boolean {
        if (recording && name == fileName) return false
        val ok = File(dir(), name).delete()
        refresh()
        return ok
    }

    // Share (send = true: the share sheet) or open (send = false: the phone's own player) a recording. A copy goes in the cache
    // folder "share" and is handed over through the FileProvider declared in AndroidManifest.xml (res/xml/file_paths.xml).
    fun share(context: Context, name: String, send: Boolean, done: (String) -> Unit) {
        Thread {
            var copy: File? = null
            val result = try {
                val d = File(appContext.cacheDir, "share")
                d.mkdirs()
                d.listFiles()?.forEach { if (it.name.endsWith(".wav")) it.delete() }
                val c = File(d, name)
                File(dir(), name).copyTo(c, overwrite = true)
                copy = c
                null
            } catch (e: Exception) {
                "Could not prepare the file: ${e.message}"
            }
            handler.post {
                val c = copy
                if (result != null || c == null) {
                    done(result ?: "Could not prepare the file")
                } else {
                    try {
                        val uri = FileProvider.getUriForFile(appContext, appContext.packageName + ".fileprovider", c)
                        val intent = if (send) {
                            Intent(Intent.ACTION_SEND).apply {
                                type = "audio/wav"
                                putExtra(Intent.EXTRA_STREAM, uri)
                                putExtra(Intent.EXTRA_SUBJECT, c.name)
                                clipData = ClipData.newRawUri(c.name, uri)
                                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                            }.let { Intent.createChooser(it, "Share " + c.name) }
                        } else {
                            Intent(Intent.ACTION_VIEW).apply {
                                setDataAndType(uri, "audio/wav")
                                clipData = ClipData.newRawUri(c.name, uri)
                                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                            }
                        }
                        if (context !is Activity) intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
                        context.startActivity(intent)
                        done("")
                    } catch (e: Exception) {
                        done(
                            if (send) "Could not share: ${e.javaClass.simpleName}: ${e.message}"
                            else "No app on this phone could play the file. Use Share instead."
                        )
                    }
                }
            }
        }.start()
    }

    companion object {
        private const val MAX_SAMPLES = 90_000_000L        // 180 MB of 16-bit sound

        // The 44-byte WAV header: PCM, 1 channel, 16 bits, for 'dataBytes' bytes of sound
        fun header(sampleRate: Int, dataBytes: Long): ByteArray {
            val b = ByteBuffer.allocate(44).order(ByteOrder.LITTLE_ENDIAN)
            b.put("RIFF".toByteArray(Charsets.US_ASCII))
            b.putInt((36 + dataBytes).toInt())
            b.put("WAVE".toByteArray(Charsets.US_ASCII))
            b.put("fmt ".toByteArray(Charsets.US_ASCII))
            b.putInt(16)
            b.putShort(1)                                  // PCM
            b.putShort(1)                                  // mono
            b.putInt(sampleRate)
            b.putInt(sampleRate * 2)                       // bytes a second
            b.putShort(2)                                  // bytes a sample
            b.putShort(16)
            b.put("data".toByteArray(Charsets.US_ASCII))
            b.putInt(dataBytes.toInt())
            return b.array()
        }
    }
}
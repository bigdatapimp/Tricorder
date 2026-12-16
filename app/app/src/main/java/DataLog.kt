package com.example.tricorder

import android.app.Activity
import android.content.ClipData
import android.content.Context
import android.content.Intent
import android.net.Uri
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.core.content.FileProvider
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.io.IOException
import java.io.OutputStreamWriter
import java.text.ParseException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.TimeZone

// Data logging: while the Tricorder is connected the app records a row of readings every few seconds into a CSV file
// (kept inside the app), and can save any recording to a place you choose as CSV, or as a GPX track for mapping
// programs. A foreground service (LogService) keeps the app and its Bluetooth link running with the screen off.

// One row of the log: everything the Tricorder reported at that moment. A reading that was not available (no GPS fix, a
// stale or missing packet) is null and left empty in the file.
data class LogRow(
    val timeMs: Long,                 // phone clock, milliseconds since 1970 (UTC)
    val latitude: Double?,
    val longitude: Double?,
    val altitudeM: Double?,
    val speedMps: Double?,
    val courseDeg: Double?,
    val satellites: Int?,
    val hdop: Double?,
    val fixAgeSec: Int?,
    val temperatureC: Double?,
    val humidityPct: Double?,
    val pressureHPa: Double?,
    val batteryPct: Int?,
    val headingDeg: Double?,          // compass heading: only while the Navigation screen is open on the Tricorder
    val seismoPeakMg: Double? = null, // strongest shake since the previous row, mg: only while the Seismometer screen is open
    val seismoRmsMg: Double? = null   // average shaking over the same time (RMS), mg
) {
    val hasPosition: Boolean get() = latitude != null && longitude != null
}

// A recording kept inside the app
data class LogSession(
    val name: String,                 // file name, e.g. tricorder_log_20261124_101532.csv
    val rows: Int,
    val rowsWithPosition: Int,
    val bytes: Long,
    val modifiedMs: Long,
    val recording: Boolean
)

object LogFormat {
    const val COLUMNS = 16
    const val COLUMNS_V1 = 14                     // recordings made before the seismometer columns existed
    const val HEADER = "time_utc,latitude,longitude,altitude_m,speed_mps,course_deg,satellites,hdop,fix_age_s," +
            "temperature_c,humidity_pct,pressure_hpa,battery_pct,heading_deg,seismic_peak_mg,seismic_rms_mg"
    const val STALE_MS = 5000L                    // a packet older than this is not used for a row
    const val SAMPLE_SLACK_MS = 100L              // packets arrive about once a second; this keeps a 5 s log at 5 s, not 6 s

    private const val TIME_PATTERN = "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"

    private fun timeFormat(): SimpleDateFormat {
        val f = SimpleDateFormat(TIME_PATTERN, Locale.US)
        f.timeZone = TimeZone.getTimeZone("UTC")
        f.isLenient = false
        return f
    }

    // e.g. 2026-11-24T19:15:32.250Z (UTC, to the millisecond)
    fun timeText(ms: Long): String = timeFormat().format(Date(ms))

    private fun num(v: Double?, decimals: Int): String =
        if (v == null || v.isNaN() || v.isInfinite()) "" else String.format(Locale.US, "%." + decimals + "f", v)

    private fun whole(v: Int?): String = v?.toString() ?: ""

    fun csvRow(r: LogRow): String = listOf(
        timeText(r.timeMs), num(r.latitude, 6), num(r.longitude, 6), num(r.altitudeM, 1), num(r.speedMps, 2),
        num(r.courseDeg, 1), whole(r.satellites), num(r.hdop, 1), whole(r.fixAgeSec), num(r.temperatureC, 2),
        num(r.humidityPct, 1), num(r.pressureHPa, 2), whole(r.batteryPct), num(r.headingDeg, 1),
        num(r.seismoPeakMg, 1), num(r.seismoRmsMg, 2)
    ).joinToString(",")

    // The rows of a CSV file. The header, blank lines and any line that is not a whole row (the last line of a file cut
    // short when the app was killed while writing) are skipped.
    fun parseRows(lines: List<String>): List<LogRow> {
        val f = timeFormat()
        val out = ArrayList<LogRow>()
        for (line in lines) {
            if (line.isBlank() || line.startsWith("time_utc")) continue
            val c = line.split(",")
            if (c.size != COLUMNS && c.size != COLUMNS_V1) continue         // 14 columns: an older recording
            val t = try {
                f.parse(c[0])?.time
            } catch (e: ParseException) {
                null
            } ?: continue
            out.add(
                LogRow(
                    t, c[1].toDoubleOrNull(), c[2].toDoubleOrNull(), c[3].toDoubleOrNull(), c[4].toDoubleOrNull(),
                    c[5].toDoubleOrNull(), c[6].toIntOrNull(), c[7].toDoubleOrNull(), c[8].toIntOrNull(),
                    c[9].toDoubleOrNull(), c[10].toDoubleOrNull(), c[11].toDoubleOrNull(), c[12].toIntOrNull(),
                    c[13].toDoubleOrNull(),
                    if (c.size == COLUMNS) c[14].toDoubleOrNull() else null,
                    if (c.size == COLUMNS) c[15].toDoubleOrNull() else null
                )
            )
        }
        return out
    }

    // Is it time for another row? (lastElapsed = 0 means nothing has been written yet)
    fun shouldSample(lastElapsedMs: Long, nowElapsedMs: Long, intervalSec: Int): Boolean =
        lastElapsedMs == 0L || nowElapsedMs - lastElapsedMs >= intervalSec * 1000L - SAMPLE_SLACK_MS

    // Build a row from what the app currently knows. Each packet comes with the time it arrived: one older than
    // STALE_MS is not used, so a dropped link never leaves old numbers in the log as if they were new. The compass
    // heading is only used while the Tricorder is producing it (its Navigation screen is open).
    fun makeRow(
        nowWallMs: Long, nowElapsedMs: Long,
        pos: PositionData?, posAtMs: Long,
        env: EnvironmentData?, envAtMs: Long,
        dev: DeviceData?, devAtMs: Long,
        motion: MotionData?, motionAtMs: Long,
        seismoPeakMg: Double? = null, seismoRmsMg: Double? = null     // from SeismoLogAccumulator.take()
    ): LogRow {
        val p = if (pos != null && nowElapsedMs - posAtMs <= STALE_MS) pos else null
        val e = if (env != null && nowElapsedMs - envAtMs <= STALE_MS) env else null
        val d = if (dev != null && nowElapsedMs - devAtMs <= STALE_MS) dev else null
        val m = if (motion != null && motion.live && motion.valid && nowElapsedMs - motionAtMs <= STALE_MS) motion else null
        val fix = p != null && p.hasFix
        return LogRow(
            nowWallMs,
            if (fix) p?.latitude else null, if (fix) p?.longitude else null, p?.altitudeM, p?.speedMps, p?.courseDeg,
            p?.satellites, p?.hdop, p?.fixAgeSec,
            e?.temperatureC, e?.humidityPct, e?.pressureHPa, d?.batteryPct, m?.headingDeg,
            seismoPeakMg, seismoRmsMg
        )
    }

    // ---------------------------------------------------------------- GPX

    private fun esc(s: String): String =
        s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\"", "&quot;").replace("'", "&apos;")

    // A pause longer than this starts a new track segment (so a gap in the log is not drawn as a straight line):
    // five times the usual step between rows, and at least a minute
    fun gapLimitMs(rows: List<LogRow>): Long {
        val steps = ArrayList<Long>()
        for (i in 1 until rows.size) {
            val d = rows[i].timeMs - rows[i - 1].timeMs
            if (d > 0) steps.add(d)
        }
        if (steps.isEmpty()) return 60000L
        steps.sort()
        val median = steps[steps.size / 2]
        return maxOf(60000L, 5L * median)
    }

    // The recording as a GPX 1.1 track. Only rows with a position become track points; the temperature goes in the
    // Garmin track-point extension (atemp), the other readings in a "tri" extension that programs may ignore.
    fun toGpx(rows: List<LogRow>, name: String): String {
        val sb = StringBuilder()
        writeGpx(rows, name, sb)
        return sb.toString()
    }

    // The same, written piece by piece to 'sb' (a file writer for a long recording, so that nothing big is held in memory)
    fun writeGpx(rows: List<LogRow>, name: String, sb: Appendable) {
        val pts = rows.filter { it.hasPosition }
        val limit = gapLimitMs(rows)
        sb.append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n")
        sb.append("<gpx version=\"1.1\" creator=\"Tricorder\" xmlns=\"http://www.topografix.com/GPX/1/1\" ")
        sb.append("xmlns:gpxtpx=\"http://www.garmin.com/xmlschemas/TrackPointExtension/v1\" xmlns:tri=\"urn:tricorder:gpx:1\">\n")
        sb.append("  <metadata>\n    <name>").append(esc(name)).append("</name>\n")
        if (pts.isNotEmpty()) sb.append("    <time>").append(timeText(pts.first().timeMs)).append("</time>\n")
        sb.append("  </metadata>\n  <trk>\n    <name>").append(esc(name)).append("</name>\n")
        var open = false
        var prev = 0L
        for (p in pts) {
            if (!open || p.timeMs - prev > limit) {
                if (open) sb.append("    </trkseg>\n")
                sb.append("    <trkseg>\n")
                open = true
            }
            prev = p.timeMs
            sb.append("      <trkpt lat=\"").append(num(p.latitude, 6)).append("\" lon=\"").append(num(p.longitude, 6)).append("\">\n")
            if (p.altitudeM != null) sb.append("        <ele>").append(num(p.altitudeM, 1)).append("</ele>\n")
            sb.append("        <time>").append(timeText(p.timeMs)).append("</time>\n")
            if (p.satellites != null && p.satellites >= 0) sb.append("        <sat>").append(p.satellites.toString()).append("</sat>\n")
            if (p.hdop != null) sb.append("        <hdop>").append(num(p.hdop, 1)).append("</hdop>\n")
            val ext = StringBuilder()
            if (p.temperatureC != null) {
                ext.append("          <gpxtpx:TrackPointExtension><gpxtpx:atemp>").append(num(p.temperatureC, 2))
                    .append("</gpxtpx:atemp></gpxtpx:TrackPointExtension>\n")
            }
            if (p.humidityPct != null) ext.append("          <tri:humidity>").append(num(p.humidityPct, 1)).append("</tri:humidity>\n")
            if (p.pressureHPa != null) ext.append("          <tri:pressure>").append(num(p.pressureHPa, 2)).append("</tri:pressure>\n")
            if (p.speedMps != null) ext.append("          <tri:speed>").append(num(p.speedMps, 2)).append("</tri:speed>\n")
            if (p.courseDeg != null) ext.append("          <tri:course>").append(num(p.courseDeg, 1)).append("</tri:course>\n")
            if (p.headingDeg != null) ext.append("          <tri:heading>").append(num(p.headingDeg, 1)).append("</tri:heading>\n")
            if (p.seismoPeakMg != null) ext.append("          <tri:seismic_peak>").append(num(p.seismoPeakMg, 1)).append("</tri:seismic_peak>\n")
            if (p.seismoRmsMg != null) ext.append("          <tri:seismic_rms>").append(num(p.seismoRmsMg, 2)).append("</tri:seismic_rms>\n")
            if (p.batteryPct != null) ext.append("          <tri:battery>").append(p.batteryPct.toString()).append("</tri:battery>\n")
            if (ext.isNotEmpty()) sb.append("        <extensions>\n").append(ext.toString()).append("        </extensions>\n")
            sb.append("      </trkpt>\n")
        }
        if (open) sb.append("    </trkseg>\n")
        sb.append("  </trk>\n</gpx>\n")
    }

    // ---------------------------------------------------------------- file names

    // e.g. tricorder_log_20261124_101532.csv (the phone's local time)
    fun sessionFileName(nowMs: Long): String =
        "tricorder_log_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date(nowMs)) + ".csv"

    fun baseName(fileName: String): String = fileName.removeSuffix(".csv")
}

// Collects the seismometer's packets between two rows of the log: the strongest shake, and the average shaking (RMS of the
// packets' "shaking now"). take() gives both and starts over; it gives nothing if no live packet came since the last row, or
// the latest one is older than LogFormat.STALE_MS (Bluetooth was off or the Tricorder paused), so a row never carries old numbers.
class SeismoLogAccumulator {
    private var peak = 0.0
    private var sumSq = 0.0
    private var count = 0
    private var lastAtMs = 0L

    fun add(rmsMg: Double, peakMg: Double, nowElapsedMs: Long) {
        if (peakMg > peak) peak = peakMg
        sumSq += rmsMg * rmsMg
        count++
        lastAtMs = nowElapsedMs
    }

    fun take(nowElapsedMs: Long): Pair<Double, Double>? {
        val fresh = count > 0 && nowElapsedMs - lastAtMs <= LogFormat.STALE_MS
        val result = if (fresh) Pair(peak, Math.sqrt(sumSq / count)) else null
        clear()
        return result
    }

    fun clear() {
        peak = 0.0
        sumSq = 0.0
        count = 0
        lastAtMs = 0L
    }
}

// Set by the main activity so that the logging service knows whether anyone is looking at the app
object AppState {
    @Volatile
    var activityAlive = false
}

// Owns the recording: the open file, the interval, and the list of recordings. The logging service starts and stops it.
class LogRecorder private constructor(private val appContext: Context) {

    private val prefs = appContext.getSharedPreferences("tricorder_log", Context.MODE_PRIVATE)

    var running by mutableStateOf(false)
        private set
    var intervalSec by mutableStateOf(prefs.getInt("interval", 5))
    var sampleCount by mutableStateOf(0)
        private set
    var startedAtMs by mutableStateOf(0L)
        private set
    var lastSampleAtMs by mutableStateOf(0L)
        private set
    var currentFile by mutableStateOf("")
        private set
    var message by mutableStateOf("")
    val sessions = mutableStateListOf<LogSession>()

    // called after every row (the service updates its notification)
    var onSample: ((Int) -> Unit)? = null

    private var writer: BufferedWriter? = null
    private var lastSampleElapsed = 0L
    private val mainHandler = Handler(Looper.getMainLooper())
    private var scanning = false
    private var rescan = false

    private fun logDir(): File {
        val dir = File(appContext.filesDir, "logs")
        dir.mkdirs()
        return dir
    }

    // Called right after the service was asked to start. If it has not reported in a few seconds, say so on the screen
    // instead of leaving the user looking at a button that did nothing.
    fun expectStart() {
        mainHandler.postDelayed({
            if (!running && message.isEmpty()) {
                message = "The log service did not start. Check that the <service> block and the permissions from " +
                        "Data_Log_Setup.md are in AndroidManifest.xml, and the app's notification and battery settings."
            }
        }, 4000L)
    }

    // Start a new recording (does nothing if one is already running). False if the file could not be opened.
    fun start(sec: Int): Boolean {
        if (running) return true
        intervalSec = sec
        prefs.edit().putInt("interval", sec).apply()
        val name = LogFormat.sessionFileName(System.currentTimeMillis())
        try {
            val f = File(logDir(), name)
            val fresh = !f.exists()
            val w = BufferedWriter(FileWriter(f, true))
            if (fresh) {
                w.write(LogFormat.HEADER)
                w.newLine()
                w.flush()
            }
            writer = w
        } catch (e: IOException) {
            message = "Could not start the log: ${e.message}"
            return false
        }
        currentFile = name
        sampleCount = 0
        lastSampleElapsed = 0L
        lastSampleAtMs = 0L
        startedAtMs = System.currentTimeMillis()
        message = ""
        running = true
        TricorderBle.get(appContext).positionListener = { onPosition() }
        refreshSessions()
        return true
    }

    fun stop() {
        TricorderBle.get(appContext).positionListener = null
        try {
            writer?.close()
        } catch (e: IOException) {
            // nothing more to do
        }
        writer = null
        running = false
        refreshSessions()
    }

    // Called by the BLE class each time a position packet arrives (about once a second)
    private fun onPosition() {
        if (!running) return
        val now = SystemClock.elapsedRealtime()
        if (!LogFormat.shouldSample(lastSampleElapsed, now, intervalSec)) return
        val ble = TricorderBle.get(appContext)
        if (ble.linkState != LinkState.CONNECTED) return
        val seismo = ble.seismoLog.take(now)
        val row = LogFormat.makeRow(
            System.currentTimeMillis(), now,
            ble.position, ble.posAtMs, ble.environment, ble.envAtMs, ble.deviceInfo, ble.devAtMs, ble.motion, ble.motionAtMs,
            seismo?.first, seismo?.second
        )
        val w = writer ?: return
        try {
            w.write(LogFormat.csvRow(row))
            w.newLine()
            w.flush()
        } catch (e: IOException) {
            message = "Writing the log failed: ${e.message}"
            stop()
            return
        }
        lastSampleElapsed = now
        lastSampleAtMs = row.timeMs
        sampleCount++
        onSample?.invoke(sampleCount)
    }

    // ---------------------------------------------------------------- the recordings

    // Reading every recording to count its rows can take a moment, so it is done on another thread
    fun refreshSessions() {
        if (scanning) {                      // one is running: look again when it is done, so a new file is not missed
            rescan = true
            return
        }
        scanning = true
        Thread {
            val list = scanSessions()
            mainHandler.post {
                sessions.clear()
                sessions.addAll(list)
                scanning = false
                if (rescan) {
                    rescan = false
                    refreshSessions()
                }
            }
        }.start()
    }

    private fun scanSessions(): List<LogSession> {
        val files = logDir().listFiles { f -> f.isFile && f.name.endsWith(".csv") } ?: emptyArray()
        return files.sortedByDescending { it.name }.take(50).map { f ->
            var rows = 0
            var withPos = 0
            try {
                f.forEachLine { line ->
                    if (line.isNotBlank() && !line.startsWith("time_utc")) {
                        rows++
                        val c = line.split(",")
                        if (c.size > 2 && c[1].isNotEmpty() && c[2].isNotEmpty()) withPos++
                    }
                }
            } catch (e: IOException) {
                // an unreadable file shows as empty
            }
            LogSession(f.name, rows, withPos, f.length(), f.lastModified(), running && f.name == currentFile)
        }
    }

    private fun readRows(name: String): List<LogRow> =
        try {
            LogFormat.parseRows(File(logDir(), name).readLines())
        } catch (e: IOException) {
            emptyList()
        }

    // Copy a recording to the place the user chose; 'done' gets a message for the screen (on the main thread)
    fun exportCsv(name: String, uri: Uri, done: (String) -> Unit) {
        Thread {
            val result = try {
                appContext.contentResolver.openOutputStream(uri)?.use { out ->
                    File(logDir(), name).inputStream().use { it.copyTo(out) }
                }
                "Saved $name"
            } catch (e: Exception) {
                "Could not save: ${e.message}"
            }
            mainHandler.post { done(result) }
        }.start()
    }

    // Convert a recording to a GPX track and write it to the place the user chose
    fun exportGpx(name: String, uri: Uri, done: (String) -> Unit) {
        Thread {
            val result = try {
                val rows = readRows(name)
                appContext.contentResolver.openOutputStream(uri)?.use { out ->
                    val w = BufferedWriter(OutputStreamWriter(out, Charsets.UTF_8))
                    LogFormat.writeGpx(rows, LogFormat.baseName(name), w)
                    w.flush()
                }
                "Saved ${rows.count { it.hasPosition }} track points as GPX"
            } catch (e: Exception) {
                "Could not save: ${e.message}"
            }
            mainHandler.post { done(result) }
        }.start()
    }

    // Hand a recording to Android's share sheet (mail, messages, Drive, ...). A copy goes into the app's cache folder and is shared
    // through the FileProvider declared in AndroidManifest.xml (see Data_Log_Setup.md); 'done' gets a message for the screen.
    fun share(context: Context, name: String, gpx: Boolean, done: (String) -> Unit) {
        Thread {
            var file: File? = null
            val result = try {
                val dir = File(appContext.cacheDir, "share")
                dir.mkdirs()
                dir.listFiles()?.forEach { it.delete() }          // earlier shared copies are no longer needed
                if (gpx) {
                    val rows = readRows(name)
                    val f = File(dir, LogFormat.baseName(name) + ".gpx")
                    f.bufferedWriter(Charsets.UTF_8).use { LogFormat.writeGpx(rows, LogFormat.baseName(name), it) }
                    file = f
                } else {
                    val f = File(dir, name)
                    File(logDir(), name).copyTo(f, overwrite = true)
                    file = f
                }
                null
            } catch (e: Exception) {
                "Could not prepare the file: ${e.message}"
            }
            mainHandler.post {
                val f = file
                if (result != null || f == null) {
                    done(result ?: "Could not prepare the file")
                } else {
                    try {
                        val uri = FileProvider.getUriForFile(appContext, appContext.packageName + ".fileprovider", f)
                        val send = Intent(Intent.ACTION_SEND).apply {
                            type = if (gpx) "application/gpx+xml" else "text/csv"
                            putExtra(Intent.EXTRA_STREAM, uri)
                            putExtra(Intent.EXTRA_SUBJECT, f.name)
                            clipData = ClipData.newRawUri(f.name, uri)
                            addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                        }
                        val chooser = Intent.createChooser(send, "Share " + f.name)
                        if (context !is Activity) chooser.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
                        context.startActivity(chooser)
                        done("")
                    } catch (e: Exception) {
                        done("Could not share: ${e.javaClass.simpleName}: ${e.message}. Is the <provider> block from Data_Log_Setup.md in AndroidManifest.xml?")
                    }
                }
            }
        }.start()
    }

    fun delete(name: String): Boolean {
        if (running && name == currentFile) return false
        val ok = File(logDir(), name).delete()
        refreshSessions()
        return ok
    }

    companion object {
        @Volatile
        private var instance: LogRecorder? = null

        fun get(context: Context): LogRecorder =
            instance ?: synchronized(this) {
                instance ?: LogRecorder(context.applicationContext).also { instance = it }
            }
    }
}
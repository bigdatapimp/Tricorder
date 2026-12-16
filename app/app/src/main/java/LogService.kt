package com.example.tricorder

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.os.Build
import android.os.IBinder
import android.os.SystemClock
import androidx.core.app.NotificationCompat

// The foreground service that keeps the data log (and the app's Bluetooth link to the Tricorder) running while the screen
// is off or the app is in the background. Android requires it to show a notification for as long as it runs.
class LogService : Service() {

    private var lastNotifyMs = 0L

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {                 // the Stop button on the notification
            LogRecorder.get(this).stop()
            stopForeground(STOP_FOREGROUND_REMOVE)
            stopSelf()
            return START_NOT_STICKY
        }
        val sec = intent?.getIntExtra(EXTRA_INTERVAL, 5) ?: 5
        createChannel()
        val note = buildNotification("Starting...")
        if (Build.VERSION.SDK_INT >= 29) {
            startForeground(NOTIFICATION_ID, note, ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE)
        } else {
            startForeground(NOTIFICATION_ID, note)
        }
        val rec = LogRecorder.get(this)
        rec.onSample = { count -> updateNotification(count, sec) }
        if (!rec.start(sec)) {
            stopForeground(STOP_FOREGROUND_REMOVE)
            stopSelf()
            return START_NOT_STICKY
        }
        updateNotification(0, sec)
        return START_NOT_STICKY
    }

    override fun onDestroy() {
        val rec = LogRecorder.get(this)
        rec.onSample = null
        rec.stop()
        // if the app itself was closed while it was logging, nothing needs the Bluetooth link any more
        if (!AppState.activityAlive) TricorderBle.get(this).disconnect(forget = false)
        super.onDestroy()
    }

    private fun updateNotification(count: Int, sec: Int) {
        val now = SystemClock.elapsedRealtime()
        if (count > 0 && now - lastNotifyMs < 10000L) return      // at most every 10 s
        lastNotifyMs = now
        val linked = TricorderBle.get(this).linkState == LinkState.CONNECTED
        val text = if (linked) "Recording every $sec s: $count samples" else "Waiting for the Tricorder... ($count samples)"
        val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        nm.notify(NOTIFICATION_ID, buildNotification(text))
    }

    private fun buildNotification(text: String): Notification {
        val open = PendingIntent.getActivity(
            this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE or PendingIntent.FLAG_UPDATE_CURRENT
        )
        val stop = PendingIntent.getService(
            this, 1, Intent(this, LogService::class.java).setAction(ACTION_STOP), PendingIntent.FLAG_IMMUTABLE
        )
        return NotificationCompat.Builder(this, CHANNEL_ID)
            .setSmallIcon(android.R.drawable.stat_sys_data_bluetooth)
            .setContentTitle("Tricorder data log")
            .setContentText(text)
            .setOngoing(true)
            .setOnlyAlertOnce(true)
            .setContentIntent(open)
            .addAction(0, "Stop", stop)
            .build()
    }

    private fun createChannel() {
        if (Build.VERSION.SDK_INT >= 26) {
            val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
            nm.createNotificationChannel(NotificationChannel(CHANNEL_ID, "Data log", NotificationManager.IMPORTANCE_LOW))
        }
    }

    companion object {
        const val CHANNEL_ID = "tricorder_log"
        const val NOTIFICATION_ID = 61
        const val EXTRA_INTERVAL = "interval_s"
        const val ACTION_STOP = "com.example.tricorder.STOP_LOG"

        // Ask Android to start the service. Returns null if the request was accepted, otherwise a message saying why not.
        // (Android ignores a request for a service that is not declared in AndroidManifest.xml without any error, so
        // the answer of startForegroundService is checked: it is null when the service was not found.)
        fun start(context: Context, intervalSec: Int): String? {
            val intent = Intent(context, LogService::class.java).putExtra(EXTRA_INTERVAL, intervalSec)
            return try {
                val started = if (Build.VERSION.SDK_INT >= 26) context.startForegroundService(intent) else context.startService(intent)
                if (started == null) {
                    "Android did not find the log service. Add the <service> block from Data_Log_Setup.md to AndroidManifest.xml " +
                            "(inside <application>), then rebuild the app."
                } else {
                    null
                }
            } catch (e: Exception) {
                "Could not start the log service: " + e.javaClass.simpleName + ": " + e.message
            }
        }

        fun stop(context: Context) {
            context.stopService(Intent(context, LogService::class.java))
        }
    }
}
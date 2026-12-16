package com.example.tricorder

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.core.content.ContextCompat
import androidx.core.view.WindowCompat

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        AppState.activityAlive = true

        // black system bars with light icons, to match the black LCARS screen
        window.statusBarColor = android.graphics.Color.BLACK
        window.navigationBarColor = android.graphics.Color.BLACK
        val insets = WindowCompat.getInsetsController(window, window.decorView)
        insets.isAppearanceLightStatusBars = false
        insets.isAppearanceLightNavigationBars = false

        val ble = TricorderBle.get(this)
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                Surface(modifier = Modifier.fillMaxSize(), color = Color.Black, contentColor = LcarsPeach) {
                    TricorderApp(ble)
                }
            }
        }
    }

    override fun onDestroy() {
        // keep the connection through rotation / recreation, but drop it when the app is really closed. (Closing the app is
        // not a decision to stay disconnected. And while the data log is recording the link stays up: the log service
        // drops it when the recording ends, if the app is still closed by then.)
        if (isFinishing) {
            AppState.activityAlive = false
            if (!LogRecorder.get(this).running) TricorderBle.get(this).disconnect(forget = false)
        }
        super.onDestroy()
    }
}

// ---------------------------------------------------------------------------------------- permissions

fun requiredPermissions(): Array<String> {
    return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
    } else {
        arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)     // older Android needs location to scan for BLE
    }
}

fun hasBlePermissions(context: Context): Boolean {
    return requiredPermissions().all {
        ContextCompat.checkSelfPermission(context, it) == PackageManager.PERMISSION_GRANTED
    }
}

// ---------------------------------------------------------------------------------------- app

@Composable
fun TricorderApp(ble: TricorderBle) {
    val context = LocalContext.current

    var permissionsGranted by remember { mutableStateOf(hasBlePermissions(context)) }
    val permissionLauncher = rememberLauncherForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) {
        permissionsGranted = hasBlePermissions(context)
    }

    // Navigation: a stack of screen names kept in one comma-separated string, so it survives rotation.
    // "main" is the home menu; "cat:xxx" a category; "pos", "atmo", "snd", "spc", "lux" (Light Meter), "prx" (Proximity), "svy" (GPS Survey), "msh" (Mesh), "mdet", "emf", "seis" (Seismometer), "wpt" (Waypoints), "shot", "sw", "cd", "rpad", "irs", "irr" (IR Receive, with "irc" remote clone and "ird" IR data below it), "log" (Data Log), "tz" (Time Zone), "decl" (Declination), "reboot", "dev" and "connect" are the detail screens.
    var stack by rememberSaveable { mutableStateOf("main") }
    val route = stack.substringAfterLast(",")
    val canGoBack = stack.contains(",")
    val navigate: (String) -> Unit = { target ->
        if (target != route) stack = "$stack,$target"
    }
    val goBack: () -> Unit = {
        if (stack.contains(",")) stack = stack.substringBeforeLast(",")
    }
    BackHandler(enabled = canGoBack) { goBack() }

    // once a connection is made from the connection screen, go back to the home menu
    LaunchedEffect(ble.linkState) {
        if (ble.linkState == LinkState.CONNECTED && route == "connect") stack = "main"
    }

    // with the permission in hand, pick up the Tricorder from last time (unless the user disconnected on purpose)
    LaunchedEffect(permissionsGranted) {
        if (permissionsGranted) ble.resumeIfWanted()
    }

    val connected = ble.linkState == LinkState.CONNECTED
    val reconnecting = ble.linkState == LinkState.RECONNECTING

    Box(modifier = Modifier.fillMaxSize().safeDrawingPadding()) {
        LcarsFrame(
            title = titleForRoute(route),
            status = if (connected) "LINK ACTIVE" else if (reconnecting) "RECONNECTING" else "LINK DOWN",
            statusColor = if (connected) LcarsOk else if (reconnecting) LcarsGold else LcarsAlert,
            action = {
                if (permissionsGranted && route != "connect") {
                    if (connected) {
                        LcarsPill("Disconnect", LcarsSalmon) { ble.disconnect() }
                    } else if (reconnecting) {
                        LcarsPill("Stop", LcarsSalmon) { ble.disconnect() }
                    } else {
                        LcarsPill("Connect", LcarsBlue) { navigate("connect") }
                    }
                }
            },
            content = {
                Column(modifier = Modifier.fillMaxSize()) {
                    Box(modifier = Modifier.weight(1f).fillMaxWidth()) {
                        if (!permissionsGranted) {
                            PermissionScreen(onRequest = { permissionLauncher.launch(requiredPermissions()) })
                        } else if (route.startsWith("cat:")) {
                            CategoryScreen(route.removePrefix("cat:"), navigate)
                        } else if (route == "pos") {
                            NavigationScreen(ble, navigate)
                        } else if (route == "atmo") {
                            AtmosphericScreen(ble, navigate)
                        } else if (route == "snd") {
                            SoundScreen(ble, navigate)
                        } else if (route == "spc") {
                            SpectrumScreen(ble, navigate)
                        } else if (route == "msh") {
                            MeshScreen(ble, navigate)
                        } else if (route == "svy") {
                            SurveyScreen(ble, navigate)
                        } else if (route == "prx") {
                            ProximityScreen(ble, navigate)
                        } else if (route == "lux") {
                            LightMeterScreen(ble, navigate)
                        } else if (route == "mdet") {
                            MetalDetectorScreen(ble, navigate)
                        } else if (route == "emf") {
                            EmfMeterScreen(ble, navigate)
                        } else if (route == "seis") {
                            SeismometerScreen(ble, navigate)
                        } else if (route == "wpt") {
                            WaypointsScreen(ble, navigate)
                        } else if (route == "shot") {
                            ShotTimerScreen(ble, navigate)
                        } else if (route == "sw") {
                            StopwatchScreen(ble, navigate)
                        } else if (route == "cd") {
                            CountdownScreen(ble, navigate)
                        } else if (route == "rpad") {
                            RemotePadScreen(ble, navigate)
                        } else if (route == "irs") {
                            IrSendScreen(ble, navigate)
                        } else if (route == "irr") {
                            IrReceiveScreen(ble, navigate)
                        } else if (route == "irc") {
                            IrCloneScreen(ble, navigate)
                        } else if (route == "ird") {
                            IrDataScreen(ble, navigate)
                        } else if (route == "log") {
                            DataLogScreen(ble, navigate)
                        } else if (route == "tz") {
                            TimeZoneScreen(ble, navigate)
                        } else if (route == "mic") {
                            LiveAudioScreen(ble, navigate)
                        } else if (route == "decl") {
                            DeclinationScreen(ble, navigate)
                        } else if (route == "reboot") {
                            RebootScreen(ble, navigate)
                        } else if (route == "dev") {
                            SystemInfoScreen(ble, navigate)
                        } else if (route == "connect") {
                            ConnectionScreen(ble)
                        } else {
                            MainMenuScreen(ble, navigate)
                        }
                    }
                    if (route != "main" && permissionsGranted) {
                        Spacer(modifier = Modifier.height(8.dp))
                        LcarsButton(label = "Return", color = LcarsGold, compact = true) { goBack() }
                    }
                }
            }
        )
    }
}
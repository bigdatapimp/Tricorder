package com.example.tricorder

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

// Drawing code for the compass, dB meter and spectrum screens, in the LCARS colours.

// 16-point compass name for a heading in degrees
fun cardinal(deg: Double): String {
    val names = arrayOf("N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW")
    val index = ((deg / 22.5) + 0.5).toInt() % 16
    return names[index]
}

// A compass dial with north at the top and a needle pointing the way the Tricorder is facing, like its own screen.
// 'active' = live data; otherwise the dial is drawn dimmed (last known reading).
@Composable
fun CompassDial(headingDeg: Double?, active: Boolean) {
    val ring = if (active) LcarsLilac else LcarsLilac.copy(alpha = 0.35f)
    val needle = if (active) LcarsOrange else LcarsOrange.copy(alpha = 0.35f)
    Box(modifier = Modifier.fillMaxWidth().height(232.dp), contentAlignment = Alignment.Center) {
        Box(modifier = Modifier.size(216.dp)) {
            Canvas(modifier = Modifier.fillMaxSize()) {
                val c = center
                val radius = size.minDimension / 2f - 4.dp.toPx()
                drawCircle(color = ring, radius = radius, center = c, style = Stroke(width = 3.dp.toPx()))

                // tick marks every 10 degrees, longer every 30
                for (i in 0 until 36) {
                    val angle = Math.toRadians(i * 10.0)
                    val sinA = Math.sin(angle).toFloat()
                    val cosA = Math.cos(angle).toFloat()
                    val length = if (i % 3 == 0) 14.dp.toPx() else 7.dp.toPx()
                    drawLine(
                        color = ring,
                        start = Offset(c.x + (radius - length) * sinA, c.y - (radius - length) * cosA),
                        end = Offset(c.x + radius * sinA, c.y - radius * cosA),
                        strokeWidth = 2.dp.toPx()
                    )
                }

                // the needle, drawn pointing up and then turned to the heading
                if (headingDeg != null) {
                    rotate(degrees = headingDeg.toFloat(), pivot = c) {
                        val path = Path()
                        path.moveTo(c.x, c.y - radius + 30.dp.toPx())
                        path.lineTo(c.x - 13.dp.toPx(), c.y + 10.dp.toPx())
                        path.lineTo(c.x, c.y + 2.dp.toPx())
                        path.lineTo(c.x + 13.dp.toPx(), c.y + 10.dp.toPx())
                        path.close()
                        drawPath(path, needle)
                    }
                }
            }
            Text(
                "N", color = LcarsOrange, fontWeight = FontWeight.Bold, fontSize = 18.sp,
                modifier = Modifier.align(Alignment.TopCenter).padding(top = 22.dp)
            )
            Text(
                "S", color = LcarsLilac, fontWeight = FontWeight.Bold, fontSize = 16.sp,
                modifier = Modifier.align(Alignment.BottomCenter).padding(bottom = 22.dp)
            )
            Text(
                "W", color = LcarsLilac, fontWeight = FontWeight.Bold, fontSize = 16.sp,
                modifier = Modifier.align(Alignment.CenterStart).padding(start = 24.dp)
            )
            Text(
                "E", color = LcarsLilac, fontWeight = FontWeight.Bold, fontSize = 16.sp,
                modifier = Modifier.align(Alignment.CenterEnd).padding(end = 24.dp)
            )
        }
    }
}

// A horizontal level bar in green / yellow / red zones (like the Tricorder's own dB bar), with a white marker
@Composable
fun LcarsLevelBar(value: Double, min: Double, max: Double, marker: Double?, yellowAt: Double, redAt: Double, active: Boolean) {
    Canvas(modifier = Modifier.fillMaxWidth().height(24.dp)) {
        val w = size.width
        val h = size.height
        fun pos(v: Double): Float = (((v - min) / (max - min)).coerceIn(0.0, 1.0) * w).toFloat()
        val fade = if (active) 1f else 0.4f

        drawRect(color = LcarsDim, topLeft = Offset(0f, 0f), size = Size(w, h))
        val fillEnd = pos(value)
        val yellowX = pos(yellowAt)
        val redX = pos(redAt)
        drawRect(color = LcarsOk.copy(alpha = fade), topLeft = Offset(0f, 0f), size = Size(minOf(fillEnd, yellowX), h))
        if (fillEnd > yellowX) {
            drawRect(
                color = LcarsGold.copy(alpha = fade),
                topLeft = Offset(yellowX, 0f),
                size = Size(minOf(fillEnd, redX) - yellowX, h)
            )
        }
        if (fillEnd > redX) {
            drawRect(color = LcarsAlert.copy(alpha = fade), topLeft = Offset(redX, 0f), size = Size(fillEnd - redX, h))
        }
        if (marker != null) {
            drawRect(color = Color.White, topLeft = Offset(pos(marker) - 1.5f, 0f), size = Size(3f, h))
        }
    }
}

// scale labels under a level bar
@Composable
fun LcarsLevelScale(labels: List<String>) {
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = androidx.compose.foundation.layout.Arrangement.SpaceBetween) {
        for (label in labels) {
            Text(label, color = LcarsLilac, fontSize = 10.sp)
        }
    }
}

// A line graph of recent dB readings, newest on the right
@Composable
fun LevelHistory(values: List<Float>, minDb: Float, maxDb: Float, capacity: Int) {
    Canvas(modifier = Modifier.fillMaxWidth().height(90.dp)) {
        drawRect(color = LcarsDim.copy(alpha = 0.5f))
        for (g in 1..3) {
            val y = size.height * g / 4f
            drawLine(color = LcarsDim, start = Offset(0f, y), end = Offset(size.width, y), strokeWidth = 1.dp.toPx())
        }
        if (values.size >= 2) {
            val path = Path()
            val step = size.width / (capacity - 1).coerceAtLeast(1)
            val skipped = capacity - values.size
            for (i in values.indices) {
                val x = (skipped + i) * step
                val fraction = ((values[i] - minDb) / (maxDb - minDb)).coerceIn(0f, 1f)
                val y = size.height - fraction * size.height
                if (i == 0) path.moveTo(x, y) else path.lineTo(x, y)
            }
            drawPath(path, color = LcarsPeach, style = Stroke(width = 2.dp.toPx()))
        }
    }
}

// 16 vertical bars, one per spectrum band, in the same green / yellow / red zones as the Tricorder's own screen
@Composable
fun SpectrumBars(bands: List<Int>, active: Boolean) {
    Canvas(modifier = Modifier.fillMaxWidth().height(190.dp)) {
        val count = bands.size
        val gap = 4.dp.toPx()
        val barWidth = (size.width - gap * (count - 1)) / count
        val fade = if (active) 1f else 0.4f
        drawRect(color = LcarsDim.copy(alpha = 0.35f))
        for (i in 0 until count) {
            val db = bands[i]
            val fraction = ((db - SPECTRUM_FLOOR_DB) / (SPECTRUM_CEILING_DB - SPECTRUM_FLOOR_DB)).coerceIn(0f, 1f)
            val barHeight = size.height * fraction
            val color = if (db >= 85) LcarsAlert else if (db >= 70) LcarsGold else LcarsOk
            drawRect(
                color = color.copy(alpha = fade),
                topLeft = Offset(i * (barWidth + gap), size.height - barHeight),
                size = Size(barWidth, barHeight)
            )
        }
    }
}

// the dB range the spectrum bars cover
const val SPECTRUM_FLOOR_DB = 30f
const val SPECTRUM_CEILING_DB = 110f

// frequency labels under the spectrum bars (the lower edge of the band, in Hz, shown at its bar)
@Composable
fun SpectrumLabels() {
    val labels = mapOf(0 to "60", 3 to "250", 8 to "1k", 12 to "4k", 15 to "8k")
    Row(modifier = Modifier.fillMaxWidth()) {
        for (i in 0 until TricorderProtocol.SPECTRUM_BANDS) {
            Box(modifier = Modifier.weight(1f)) {
                val label = labels[i]
                if (label != null) {
                    Text(label, color = LcarsLilac, fontSize = 10.sp, maxLines = 1, softWrap = false)
                }
            }
        }
    }
}

// A big monospaced number or word, for the main reading of a screen
@Composable
fun BigReadout(text: String, color: Color) {
    Text(
        text,
        color = color,
        fontSize = 52.sp,
        fontWeight = FontWeight.Bold,
        fontFamily = FontFamily.Monospace,
        maxLines = 1,
        modifier = Modifier.padding(vertical = 4.dp)
    )
}

// A wide coloured status bar with black capitals, e.g. METAL DETECTED
@Composable
fun LcarsBanner(text: String, color: Color, active: Boolean) {
    val fill = if (active) color else color.copy(alpha = 0.4f)
    Box(
        modifier = Modifier
            .fillMaxWidth()
            .height(60.dp)
            .clip(RoundedCornerShape(topStart = 6.dp, topEnd = 30.dp, bottomEnd = 30.dp, bottomStart = 6.dp))
            .background(fill),
        contentAlignment = Alignment.Center
    ) {
        Text(text.uppercase(), color = Color.Black, fontSize = 24.sp, fontWeight = FontWeight.Bold, letterSpacing = 2.sp)
    }
}
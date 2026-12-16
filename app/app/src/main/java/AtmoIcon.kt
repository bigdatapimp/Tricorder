package com.example.tricorder

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathOperation
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.translate
import androidx.compose.ui.unit.dp

// The sun-to-cloud icon of the Tricorder's Atmospheric screen. The score and the stage edges are the same as in the sketch
// (atmoCloudScore / atmoCloudStage in Atmosperic.ino), so the phone and the device always show the same icon.

// 0.0 (clear) to 1.0 (overcast): humidity 40% (30% to 100%), dew point close to the temperature 40% (12 degrees C apart down
// to 0), falling pressure 20% (1025 hPa down to 995 hPa). A missing dew point or pressure counts as nothing.
fun atmoCloudScore(humidityPct: Double, tempC: Double?, pressureHPa: Double?): Double {
    val h = ((humidityPct - 30.0) / 70.0).coerceIn(0.0, 1.0)
    var d = 0.0
    if (tempC != null && humidityPct > 0.0) {
        val dew = dewPointC(tempC, humidityPct)
        if (!dew.isNaN() && !dew.isInfinite()) d = (1.0 - (tempC - dew) / 12.0).coerceIn(0.0, 1.0)
    }
    var p = 0.0
    if (pressureHPa != null && pressureHPa > 0.0) p = ((1025.0 - pressureHPa) / 30.0).coerceIn(0.0, 1.0)
    return 0.4 * h + 0.4 * d + 0.2 * p
}

// 0 sun, 1 sun behind a cloud, 2 cloud 9/16 solid, 3 cloud 12/16 solid, 4 solid cloud
fun atmoCloudStage(score: Double): Int = when {
    score < 0.30 -> 0
    score < 0.51 -> 1
    score < 0.71 -> 2
    score < 0.88 -> 3
    else -> 4
}

// The shapes use the sketch's coordinates, in a slot of 62 x 32 units that is scaled to fit
private const val SLOT_W = 62f
private const val SLOT_H = 32f

private fun DrawScope.circle(path: Path, s: Float, cx: Float, cy: Float, r: Float) {
    path.addOval(Rect(Offset((cx - r) * s, (cy - r) * s), Offset((cx + r) * s, (cy + r) * s)))
}

// A cloud of three circles on a flat base (the sketch's big cloud, or the small one that goes in front of the sun)
private fun DrawScope.cloudPath(s: Float, small: Boolean): Path {
    val ox = if (small) 18f else 0f
    val oy = if (small) 9f else 0f
    val c = if (small) listOf(Triple(10f, 15f, 6f), Triple(22f, 10f, 9f), Triple(33f, 14f, 7f)) else
        listOf(Triple(13f, 19f, 9f), Triple(31f, 12f, 12f), Triple(49f, 17f, 10f))
    val base = if (small) Rect(Offset((ox + 10f) * s, (oy + 15f) * s), Offset((ox + 33f) * s, (oy + 21f + 1f) * s))
    else Rect(Offset(13f * s, 19f * s), Offset(49f * s, 29f * s))
    var result = Path()
    result.addRect(base)
    for (t in c) {
        val circ = Path()
        circle(circ, s, ox + t.first, oy + t.second, t.third)
        val merged = Path()
        merged.op(result, circ, PathOperation.Union)
        result = merged
    }
    return result
}

private fun DrawScope.drawSunShape(s: Float, cx: Float, cy: Float, r: Float, rayFrom: Float, rayTo: Float, color: Color) {
    drawCircle(color, radius = r * s, center = Offset(cx * s, cy * s))
    for (k in 0 until 8) {
        val a = Math.toRadians(45.0 * k)
        val dx = Math.cos(a).toFloat()
        val dy = Math.sin(a).toFloat()
        val w = if (k % 2 == 0) 2.2f * s else 1.4f * s
        drawLine(
            color,
            Offset((cx + rayFrom * dx) * s, (cy + rayFrom * dy) * s),
            Offset((cx + rayTo * dx) * s, (cy + rayTo * dy) * s),
            strokeWidth = w,
            cap = StrokeCap.Round
        )
    }
}

// The icon for a stage (0 to 4), drawn to fill its box
@Composable
fun AtmoIcon(stage: Int, modifier: Modifier = Modifier) {
    Canvas(modifier = modifier) {
        val s = minOf(size.width / SLOT_W, size.height / SLOT_H)
        val left = (size.width - SLOT_W * s) / 2f
        val top = (size.height - SLOT_H * s) / 2f
        val outline = Stroke(width = 1.6f * s)
        val sunColor = LcarsGold
        val cloudColor = LcarsBlue
        translate(left, top) {
            when (stage) {
                0 -> drawSunShape(s, 27f, 15f, 8f, 11f, 15f, sunColor)
                1 -> {
                    drawSunShape(s, 16f, 14f, 6f, 9f, 12f, sunColor)
                    val cloud = cloudPath(s, small = true)
                    drawPath(cloud, Color.Black)              // nothing of the sun shows through the cloud
                    drawPath(cloud, cloudColor, style = outline)
                }
                else -> {
                    val level = when (stage) { 2 -> 9f; 3 -> 12f; else -> 16f } / 16f
                    val cloud = cloudPath(s, small = false)
                    drawPath(cloud, cloudColor.copy(alpha = level))
                    drawPath(cloud, cloudColor, style = outline)
                }
            }
        }
    }
}

// The icon, centred
@Composable
fun AtmoIconBlock(humidityPct: Double, tempC: Double?, pressureHPa: Double?) {
    val stage = atmoCloudStage(atmoCloudScore(humidityPct, tempC, pressureHPa))
    Row(
        modifier = Modifier.fillMaxWidth().padding(top = 12.dp),
        horizontalArrangement = Arrangement.Center
    ) {
        AtmoIcon(stage, Modifier.width(186.dp).height(96.dp))
    }
}
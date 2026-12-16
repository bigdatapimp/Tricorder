package com.example.tricorder

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

// A small "LCARS" (Star Trek computer display) look: black background, a coloured elbow and bars,
// pill-shaped buttons with black capital letters, and peach / lilac readouts.

// ---------------------------------------------------------------------------------------- palette
val LcarsOrange = Color(0xFFFF9900)
val LcarsPeach = Color(0xFFFFCC99)
val LcarsLilac = Color(0xFFCC99CC)
val LcarsBlue = Color(0xFF9999FF)
val LcarsSalmon = Color(0xFFCC6666)
val LcarsGold = Color(0xFFFFCC66)
val LcarsOk = Color(0xFF66DDAA)        // "link active"
val LcarsAlert = Color(0xFFFF5544)     // "link down"
val LcarsDim = Color(0xFF333333)

// ---------------------------------------------------------------------------------------- frame sizes
private val SideWidth = 44.dp          // the vertical bar down the left edge
private val BarThickness = 28.dp       // the horizontal bar across the top
private val HeaderHeight = 96.dp
private val ElbowWidth = 124.dp
private val ElbowOuterRadius = 48.dp
private val ElbowInnerRadius = 20.dp

// The elbow: a vertical bar and a horizontal bar joined by a big rounded outside corner and a small
// concave inside corner, drawn as one shape.
@Composable
fun LcarsElbow(modifier: Modifier, color: Color) {
    Canvas(modifier = modifier) {
        val side = SideWidth.toPx()
        val bar = BarThickness.toPx()
        val outer = ElbowOuterRadius.toPx()
        val inner = ElbowInnerRadius.toPx()
        val w = size.width
        val h = size.height
        val path = Path()
        path.moveTo(0f, h)
        path.lineTo(0f, outer)
        path.arcTo(Rect(0f, 0f, 2f * outer, 2f * outer), 180f, 90f, false)          // rounded outside corner
        path.lineTo(w, 0f)
        path.lineTo(w, bar)
        path.lineTo(side + inner, bar)
        path.arcTo(Rect(side, bar, side + 2f * inner, bar + 2f * inner), 270f, -90f, false)   // concave inside corner
        path.lineTo(side, h)
        path.close()
        drawPath(path, color)
    }
}

// The whole screen frame: elbow + coloured bars + title + link status at the top, a segmented bar down the
// left side, and the screen's own content in the remaining space. 'action' is a small button at the top right.
@Composable
fun LcarsFrame(
    title: String,
    status: String,
    statusColor: Color,
    action: @Composable () -> Unit,
    content: @Composable () -> Unit
) {
    Column(modifier = Modifier.fillMaxSize().background(Color.Black)) {
        Box(modifier = Modifier.fillMaxWidth().height(HeaderHeight)) {
            LcarsElbow(modifier = Modifier.width(ElbowWidth).fillMaxHeight(), color = LcarsOrange)

            // the rest of the top bar, in three pieces with the last one rounded off
            Row(
                modifier = Modifier.padding(start = ElbowWidth + 4.dp).fillMaxWidth().height(BarThickness),
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Box(modifier = Modifier.weight(3f).fillMaxHeight().background(LcarsPeach))
                Box(modifier = Modifier.weight(1f).fillMaxHeight().background(LcarsLilac))
                Box(
                    modifier = Modifier.weight(0.6f).fillMaxHeight()
                        .background(LcarsBlue, RoundedCornerShape(topEnd = 14.dp, bottomEnd = 14.dp))
                )
            }

            // title and link status on the left, action button on the right
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(start = SideWidth + 26.dp, end = 10.dp, top = BarThickness + 6.dp),
                verticalAlignment = Alignment.CenterVertically
            ) {
                Column(modifier = Modifier.weight(1f)) {
                    Text(
                        title.uppercase(),
                        color = LcarsPeach,
                        fontSize = 24.sp,
                        fontWeight = FontWeight.Bold,
                        letterSpacing = 1.sp,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis
                    )
                    Text(
                        status,
                        color = statusColor,
                        fontSize = 14.sp,
                        fontWeight = FontWeight.Medium,
                        letterSpacing = 2.sp
                    )
                }
                action()
            }
        }

        Spacer(modifier = Modifier.height(4.dp))

        Row(modifier = Modifier.weight(1f).fillMaxWidth()) {
            // the segmented bar down the left edge, lined up under the elbow
            Column(
                modifier = Modifier.width(SideWidth).fillMaxHeight(),
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Box(modifier = Modifier.fillMaxWidth().weight(2f).background(LcarsLilac))
                Box(modifier = Modifier.fillMaxWidth().height(24.dp).background(LcarsPeach))
                Box(modifier = Modifier.fillMaxWidth().weight(3f).background(LcarsOrange))
                Box(modifier = Modifier.fillMaxWidth().height(40.dp).background(LcarsBlue))
                Box(
                    modifier = Modifier.fillMaxWidth().weight(1f)
                        .background(LcarsSalmon, RoundedCornerShape(bottomStart = 22.dp))
                )
            }
            Box(
                modifier = Modifier
                    .weight(1f)
                    .fillMaxHeight()
                    .padding(start = 14.dp, end = 10.dp, top = 4.dp, bottom = 8.dp)
            ) {
                content()
            }
        }
    }
}

// ---------------------------------------------------------------------------------------- controls

// A menu button: flat on the left, rounded on the right, black capitals. A greyed-out one is "not available yet".
@Composable
fun LcarsButton(
    label: String,
    color: Color,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    code: String = "",
    compact: Boolean = false,
    onClick: () -> Unit
) {
    val shape = RoundedCornerShape(topStart = 6.dp, topEnd = 30.dp, bottomEnd = 30.dp, bottomStart = 6.dp)
    val fill = if (enabled) color else color.copy(alpha = 0.22f)
    val textColor = if (enabled) Color.Black else color.copy(alpha = 0.7f)
    Box(
        modifier = modifier
            .fillMaxWidth()
            .height(if (compact) 44.dp else 58.dp)
            .clip(shape)
            .background(fill)
            .clickable(enabled = enabled, onClick = onClick)
            .padding(horizontal = 18.dp),
        contentAlignment = Alignment.CenterStart
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text(code, color = textColor.copy(alpha = 0.75f), fontSize = 12.sp, letterSpacing = 1.sp)
            Text(
                label.uppercase(),
                color = textColor,
                fontSize = if (compact) 16.sp else 20.sp,
                fontWeight = FontWeight.Bold,
                letterSpacing = 1.sp,
                maxLines = 1
            )
        }
    }
}

// A small pill-shaped button (used in the header)
@Composable
fun LcarsPill(label: String, color: Color, onClick: () -> Unit) {
    Box(
        modifier = Modifier
            .height(34.dp)
            .clip(RoundedCornerShape(17.dp))
            .background(color)
            .clickable(onClick = onClick)
            .padding(horizontal = 16.dp),
        contentAlignment = Alignment.Center
    ) {
        Text(
            label.uppercase(),
            color = Color.Black,
            fontSize = 13.sp,
            fontWeight = FontWeight.Bold,
            letterSpacing = 1.sp
        )
    }
}

// ---------------------------------------------------------------------------------------- readouts

// A coloured bar with a capitals heading, rounded at its left end
@Composable
fun LcarsSectionHeader(title: String, color: Color, compact: Boolean = false) {
    Box(
        modifier = Modifier
            .fillMaxWidth()
            .padding(top = if (compact) 5.dp else 10.dp, bottom = if (compact) 2.dp else 4.dp)
            .height(if (compact) 22.dp else 26.dp)
            .clip(RoundedCornerShape(topStart = 13.dp, bottomStart = 13.dp))
            .background(color),
        contentAlignment = Alignment.CenterStart
    ) {
        Text(
            title.uppercase(),
            color = Color.Black,
            fontSize = 14.sp,
            fontWeight = FontWeight.Bold,
            letterSpacing = 1.sp,
            modifier = Modifier.padding(start = 14.dp)
        )
    }
}

// label on the left (lilac), value on the right (peach)
@Composable
fun LcarsReadout(label: String, value: String) {
    Row(
        modifier = Modifier.fillMaxWidth().padding(vertical = 3.dp),
        verticalAlignment = Alignment.CenterVertically
    ) {
        Text(
            label.uppercase(),
            color = LcarsLilac,
            fontSize = 13.sp,
            letterSpacing = 1.sp,
            modifier = Modifier.weight(1f)
        )
        Text(value, color = LcarsPeach, fontSize = 17.sp, fontFamily = FontFamily.Monospace)
    }
}

// ten segments, filled according to a percentage
@Composable
fun LcarsSegmentBar(percent: Int, color: Color) {
    val filled = (percent.coerceIn(0, 100) + 5) / 10
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(3.dp)) {
        for (i in 0 until 10) {
            Box(
                modifier = Modifier
                    .weight(1f)
                    .height(14.dp)
                    .background(if (i < filled) color else LcarsDim)
            )
        }
    }
}

// ---------------------------------------------------------------------------- blue (cold / low) to red (hot / high)

val LcarsCold = Color(0xFF3D7BFF)
val LcarsMild = Color(0xFF9B5BE8)
val LcarsHot = Color(0xFFFF4538)

private fun mixColor(a: Color, b: Color, t: Float): Color =
    Color(a.red + (b.red - a.red) * t, a.green + (b.green - a.green) * t, a.blue + (b.blue - a.blue) * t, 1f)

// The colour at a point along the scale: 0 = blue, 0.5 = violet, 1 = red
fun heatColor(position: Float): Color {
    val p = position.coerceIn(0f, 1f)
    return if (p < 0.5f) mixColor(LcarsCold, LcarsMild, p * 2f) else mixColor(LcarsMild, LcarsHot, (p - 0.5f) * 2f)
}

// Where a value sits between the two ends of a scale, 0.0 to 1.0
fun scaleFraction(value: Double, low: Double, high: Double): Float =
    ((value - low) / (high - low)).coerceIn(0.0, 1.0).toFloat()

// A row of LCARS segments, each one a step further along the blue-to-red scale; the segments up to 'fraction' are lit
@Composable
fun LcarsHeatBar(fraction: Float, segments: Int = 24, reversed: Boolean = false) {
    val lit = Math.round(fraction.coerceIn(0f, 1f) * segments)
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(2.dp)) {
        for (i in 0 until segments) {
            val pos = i.toFloat() / (segments - 1).toFloat()
            val c = heatColor(if (reversed) 1f - pos else pos)
            Box(
                modifier = Modifier
                    .weight(1f)
                    .height(12.dp)
                    .background(if (i < lit) c else c.copy(alpha = 0.16f))
            )
        }
    }
}

// A reading with its bar, and the two ends of the scale under the bar
@Composable
fun LcarsHeatReading(
    label: String, valueText: String, fraction: Float, lowText: String, highText: String, reversed: Boolean = false
) {
    LcarsReadout(label, valueText)
    LcarsHeatBar(fraction, reversed = reversed)
    Row(
        modifier = Modifier.fillMaxWidth().padding(top = 1.dp, bottom = 2.dp),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        Text(lowText, color = LcarsLilac, fontSize = 10.sp, letterSpacing = 1.sp)
        Text(highText, color = LcarsLilac, fontSize = 10.sp, letterSpacing = 1.sp)
    }
}

@Composable
fun LcarsNote(text: String, color: Color = LcarsGold) {
    Text(
        text.uppercase(),
        color = color,
        fontSize = 14.sp,
        letterSpacing = 1.sp,
        modifier = Modifier.padding(vertical = 6.dp)
    )
}

// A compact pill-shaped key, used in rows of remote-control buttons (give it Modifier.weight(1f) to share the row)
@Composable
fun LcarsKey(label: String, color: Color, modifier: Modifier = Modifier, onClick: () -> Unit) {
    Box(
        modifier = modifier
            .height(46.dp)
            .clip(RoundedCornerShape(23.dp))
            .background(color)
            .clickable(onClick = onClick),
        contentAlignment = Alignment.Center
    ) {
        Text(
            label.uppercase(),
            color = Color.Black,
            fontSize = 14.sp,
            fontWeight = FontWeight.Bold,
            letterSpacing = 1.sp,
            maxLines = 1
        )
    }
}

@Composable
fun KeyRow(content: @Composable RowScope.() -> Unit) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
        content = content
    )
}

// A key for the TV-remote style screens: a taller pill that gives a short buzz when pressed.
// With enabled = false it is greyed out and does nothing (the Tricorder has no code for it).
@Composable
fun LcarsRemoteKey(
    label: String,
    color: Color,
    modifier: Modifier = Modifier,
    keyHeight: Dp = 52.dp,
    enabled: Boolean = true,
    onClick: () -> Unit
) {
    val haptic = LocalHapticFeedback.current
    val shape = RoundedCornerShape(keyHeight / 2)
    Box(
        modifier = (if (enabled) {
            modifier
                .height(keyHeight)
                .clip(shape)
                .background(color)
                .clickable {
                    haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    onClick()
                }
        } else {
            modifier
                .height(keyHeight)
                .clip(shape)
                .background(Color(0xFF26262F))
        }),
        contentAlignment = Alignment.Center
    ) {
        Text(
            label.uppercase(),
            color = if (enabled) Color.Black else Color(0xFF6B6B78),
            fontSize = 14.sp,
            fontWeight = FontWeight.Bold,
            letterSpacing = 1.sp,
            maxLines = 1
        )
    }
}

// The body of a handheld remote: a dark rounded case with the infra-red window at the top
@Composable
fun LcarsRemoteBody(content: @Composable ColumnScope.() -> Unit) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(36.dp))
            .background(Color(0xFF14141C))
            .padding(horizontal = 14.dp, vertical = 16.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        Box(
            modifier = Modifier
                .width(64.dp)
                .height(8.dp)
                .clip(RoundedCornerShape(4.dp))
                .background(Color(0xFF5A1E1E))
        )
        content()
    }
}
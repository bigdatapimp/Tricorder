package com.example.tricorder

import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.asinh
import kotlin.math.atan2
import kotlin.math.atanh
import kotlin.math.cos
import kotlin.math.cosh
import kotlin.math.floor
import kotlin.math.sin
import kotlin.math.sinh
import kotlin.math.sqrt
import kotlin.math.tan

// The coordinate formats of the Tricorder's Navigation screen, in the order its RIGHT button cycles them
object CoordFormat {
    const val DECIMAL = 0
    const val DMS = 1
    const val MGRS = 2
    const val COUNT = 3
    val NAMES = arrayOf("Decimal degrees", "Degrees, minutes, seconds", "MGRS")

    fun next(mode: Int): Int = (mode + 1) % COUNT
}

// A military grid reference to 1 m, e.g. 16S EG 12345 67890 (the same conversion as the Tricorder's MGRS.ino)
class MgrsRef(
    val zone: Int,            // UTM zone 1-60
    val band: Char,           // latitude band C-X
    val column: Char,         // 100 km square letters
    val row: Char,
    val easting: Long,        // metres inside the 100 km square, 0-99999
    val northing: Long
)

private const val DEG2RAD = 0.017453292519943295
private const val MGRS_BANDS = "CDEFGHJKLMNPQRSTUVWX"
private const val MGRS_ROWS = "ABCDEFGHJKLMNPQRSTUV"
private val MGRS_COLUMN_SETS = arrayOf("ABCDEFGH", "JKLMNPQR", "STUVWXYZ")

// UTM zone number for a position, including the Norway (32V) and Svalbard (31X, 33X, 35X, 37X) exceptions
fun utmZoneFor(lat: Double, lonIn: Double): Int {
    var lon = lonIn
    while (lon >= 180.0) lon -= 360.0
    while (lon < -180.0) lon += 360.0
    var zone = floor((lon + 180.0) / 6.0).toInt() + 1
    if (zone < 1) zone = 1
    if (zone > 60) zone = 60

    if (lat >= 56.0 && lat < 64.0 && lon >= 3.0 && lon < 12.0) zone = 32     // southwest Norway
    if (lat >= 72.0) {                                                        // Svalbard
        if (lon >= 0.0 && lon < 9.0) zone = 31
        else if (lon >= 9.0 && lon < 21.0) zone = 33
        else if (lon >= 21.0 && lon < 33.0) zone = 35
        else if (lon >= 33.0 && lon < 42.0) zone = 37
    }
    return zone
}

// Latitude / longitude -> UTM easting and northing in metres, in the given zone (Kruger series, 6th order)
fun utmFromLatLon(lat: Double, lon: Double, zone: Int): DoubleArray {
    val a = 6378137.0                              // WGS84 semi-major axis
    val f = 1.0 / 298.257223563                    // WGS84 flattening
    val k0 = 0.9996                                // UTM scale factor on the central meridian

    val e = sqrt(f * (2.0 - f))                    // eccentricity
    val n = f / (2.0 - f)                          // third flattening
    val n2 = n * n
    val n3 = n2 * n
    val n4 = n3 * n
    val n5 = n4 * n
    val n6 = n5 * n

    val lon0 = ((zone - 1) * 6 - 180 + 3) * DEG2RAD         // central meridian of the zone
    val phi = lat * DEG2RAD
    var lam = lon * DEG2RAD - lon0
    while (lam > PI) lam -= 2.0 * PI
    while (lam < -PI) lam += 2.0 * PI

    val cosL = cos(lam)
    val sinL = sin(lam)
    val tau = tan(phi)
    val sigma = sinh(e * atanh(e * tau / sqrt(1.0 + tau * tau)))
    val tauP = tau * sqrt(1.0 + sigma * sigma) - sigma * sqrt(1.0 + tau * tau)
    val xiP = atan2(tauP, cosL)
    val etaP = asinh(sinL / sqrt(tauP * tauP + cosL * cosL))

    val bigA = a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0)

    val alpha = DoubleArray(7)
    alpha[1] = n / 2.0 - 2.0 * n2 / 3.0 + 5.0 * n3 / 16.0 + 41.0 * n4 / 180.0 - 127.0 * n5 / 288.0 + 7891.0 * n6 / 37800.0
    alpha[2] = 13.0 * n2 / 48.0 - 3.0 * n3 / 5.0 + 557.0 * n4 / 1440.0 + 281.0 * n5 / 630.0 - 1983433.0 * n6 / 1935360.0
    alpha[3] = 61.0 * n3 / 240.0 - 103.0 * n4 / 140.0 + 15061.0 * n5 / 26880.0 + 167603.0 * n6 / 181440.0
    alpha[4] = 49561.0 * n4 / 161280.0 - 179.0 * n5 / 168.0 + 6601661.0 * n6 / 7257600.0
    alpha[5] = 34729.0 * n5 / 80640.0 - 3418889.0 * n6 / 1995840.0
    alpha[6] = 212378941.0 * n6 / 319334400.0

    var xi = xiP
    var eta = etaP
    for (j in 1..6) {
        xi += alpha[j] * sin(2.0 * j * xiP) * cosh(2.0 * j * etaP)
        eta += alpha[j] * cos(2.0 * j * xiP) * sinh(2.0 * j * etaP)
    }

    val easting = 500000.0 + k0 * bigA * eta
    var northing = k0 * bigA * xi
    if (lat < 0.0) northing += 10000000.0
    return doubleArrayOf(easting, northing)
}

// Latitude / longitude -> MGRS. Null outside 80 S .. 84 N (the polar caps use another system) or if not a number.
fun mgrsFromLatLon(lat: Double, lonIn: Double): MgrsRef? {
    if (!(lat >= -80.0 && lat <= 84.0)) return null          // also rejects NaN
    if (!(lonIn >= -540.0 && lonIn <= 540.0)) return null
    var lon = lonIn
    while (lon >= 180.0) lon -= 360.0
    while (lon < -180.0) lon += 360.0

    val z = utmZoneFor(lat, lon)
    val en = utmFromLatLon(lat, lon, z)
    val eInt = floor(en[0]).toLong()                         // MGRS truncates
    val nInt = floor(en[1]).toLong()

    // latitude band: 8 degree bands from 80 S, letters skip I and O; the last band (X) is 12 degrees
    var bandIdx = floor((lat + 80.0) / 8.0).toInt()
    if (bandIdx > 19) bandIdx = 19
    if (bandIdx < 0) bandIdx = 0

    // 100 km column letter: the lettering repeats every 3 zones
    val colIdx = (eInt / 100000L).toInt() - 1
    if (colIdx < 0 || colIdx > 7) return null

    // 100 km row letter: A..V (no I, O), repeating every 2000 km, shifted by 5 letters in even zones
    var rowIdx = ((nInt / 100000L) % 20L).toInt()
    if (z % 2 == 0) rowIdx = (rowIdx + 5) % 20

    return MgrsRef(
        z, MGRS_BANDS[bandIdx], MGRS_COLUMN_SETS[(z - 1) % 3][colIdx], MGRS_ROWS[rowIdx],
        eInt % 100000L, nInt % 100000L
    )
}

// "36°12'34.5"N": degrees, minutes and seconds to 0.1, like the Tricorder. (Unlike the Tricorder, 59.96 seconds
// rounds up into the next minute instead of showing 60.0.)
fun formatDms(value: Double, positive: Char, negative: Char): String {
    val dir = if (value < 0.0) negative else positive
    val a = abs(value)
    var deg = floor(a).toInt()
    val minFull = (a - deg) * 60.0
    var min = floor(minFull).toInt()
    var tenths = Math.round((minFull - min) * 600.0).toInt()       // seconds in tenths, 0..600
    if (tenths >= 600) {
        tenths = 0
        min += 1
    }
    if (min >= 60) {
        min = 0
        deg += 1
    }
    return String.format(Locale.US, "%d°%d'%d.%d\"%c", deg, min, tenths / 10, tenths % 10, dir)
}

fun formatMgrs(m: MgrsRef): String =
    String.format(Locale.US, "%d%c %c%c %05d %05d", m.zone, m.band, m.column, m.row, m.easting, m.northing)

// The position in the chosen format, as label / value pairs for the Navigation screen
fun coordinateRows(lat: Double, lon: Double, mode: Int): List<Pair<String, String>> {
    if (mode == CoordFormat.DMS) {
        return listOf("Latitude" to formatDms(lat, 'N', 'S'), "Longitude" to formatDms(lon, 'E', 'W'))
    }
    if (mode == CoordFormat.MGRS) {
        val m = mgrsFromLatLon(lat, lon) ?: return listOf("MGRS" to "n/a (polar)")
        return listOf(
            "MGRS grid" to "${m.zone}${m.band} ${m.column}${m.row}",
            "Easting  Northing" to String.format(Locale.US, "%05d  %05d", m.easting, m.northing)
        )
    }
    return listOf(
        "Latitude" to String.format(Locale.US, "%.6f", lat),
        "Longitude" to String.format(Locale.US, "%.6f", lon)
    )
}
// ------------- Waypoints ---------------
//
// GEO > WAYPOINTS keeps a list of up to 30 positions and guides you to one of them.
//
//   The list        + SAVE HERE       stores the position the GPS shows now as the next waypoint (WP01, WP02, ...)
//                   + ENTER COORDS    types a position in: as decimal degrees or as an MGRS grid reference
//                   - STOP NAV        (only while guiding) stops the guidance
//                   WP01 ...          the stored waypoints, each with its distance and direction from where you are now.
//                                     A "\x10" in front marks the one you are being guided to. ENTER opens GO TO / INFO / DELETE.
//   Guidance        GO TO opens the Navigation screen on its WPT page (long RIGHT cycles DEC, DMS, MGRS and WPT): the name,
//                   the distance, the true bearing to it, how far to turn (L or R), and a time estimate from your speed. On the
//                   colour screen a green dot on the compass ring marks the bearing of the waypoint: turn until the needle
//                   points at it. Within WP_ARRIVE_M metres it beeps once and says ARRIVED.
//   Controls        UP / DOWN move      ENTER choose      LEFT (short) back one step      LEFT (long) leave
//   Typing a position   UP / DOWN change the character under the cursor (a digit, N/S or E/W, a letter), RIGHT / LEFT move the
//                   cursor, ENTER stores it. The editor starts from where you are, so a nearby point needs only a few changes.
//                   Decimal degrees: N 36.12345 / W 086.78901 (5 decimals, about 1 m).
//                   MGRS: 16S EG 12345 67890 (zone, band, 100 km square, easting, northing, to 1 m). A reference that does not
//                   exist (a wrong band for that square, a column letter the zone does not have) is refused.
//
// The phone app (Waypoints screen) shows the list, adds (decimal degrees, MGRS, or the phone's own position), renames and deletes
// waypoints, and starts / stops the guidance. The Bluetooth side is Bluetooth.ino (protocol v15); what a command does is wpPhoneCommand()
// below. Like every command from the phone, they are ignored unless remote control is switched on at the Tricorder.
//
// The list is kept in flash (mbed's key-value store, like the Time Zone and Declination settings), together with which waypoint
// is active, so it is still there after power-off. If this core has no such store the list works until the next reboot.
//
// Distances and bearings are great-circle (haversine), bearings are TRUE bearings, the same as the heading on the Navigation screen.
//
// Needs, in the main sketch:   State enum: WAYPOINTS     setup(): waypointsLoad();     loop(): case WAYPOINTS: Waypoints(pressType); break;
//
// (No custom struct types in function signatures on purpose, see MGRS.ino.)

#if defined(__has_include)
  #if __has_include("kvstore_global_api.h")
    #include "kvstore_global_api.h"
    #define WP_HAVE_KV 1
  #endif
#endif

#define WP_MAX         30
#define WP_NAME_LEN    8
#define WP_ARRIVE_M    10.0          // closer than this is "arrived" (GPS is good to a few metres)
#define WP_FIX_AGE_MS  3000UL        // a position older than this is not used
#define WP_KV_KEY      "/kv/wpts"
#define WP_REC_VERSION 1
#define WP_REC_BYTES   18            // per waypoint in flash: seq 2, lat 4, lon 4, name 8
#define WP_HDR_BYTES   6             // version, count, next seq (2), active seq (2)

// ----------------------- the maths (no display code in this block) -----------------------
// ---- WP GEO BEGIN ----
#define WP_EARTH_R 6371008.8            // mean earth radius, metres

// Great-circle distance in metres between two positions in degrees (haversine)
double wpDistanceM(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * MGRS_DEG2RAD, p2 = lat2 * MGRS_DEG2RAD;
  double dp = p2 - p1, dl = (lon2 - lon1) * MGRS_DEG2RAD;
  double s1 = sin(dp * 0.5), s2 = sin(dl * 0.5);
  double a = s1 * s1 + cos(p1) * cos(p2) * s2 * s2;
  if (a > 1.0) a = 1.0;
  return 2.0 * WP_EARTH_R * asin(sqrt(a));
}

// Initial true bearing (0 = north, clockwise) from the first position to the second, 0 to 359.99 degrees
double wpBearingDeg(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * MGRS_DEG2RAD, p2 = lat2 * MGRS_DEG2RAD;
  double dl = (lon2 - lon1) * MGRS_DEG2RAD;
  double y = sin(dl) * cos(p2);
  double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  double b = atan2(y, x) / MGRS_DEG2RAD;
  while (b < 0.0) b += 360.0;
  while (b >= 360.0) b -= 360.0;
  return b;
}

// How far to turn from 'heading' to face 'bearing': -180 .. +180, positive = turn right (clockwise)
double wpTurnDeg(double bearing, double heading) {
  double d = bearing - heading;
  while (d > 180.0) d -= 360.0;
  while (d <= -180.0) d += 360.0;
  return d;
}

// UTM easting/northing (metres, with the false easting/northing) in 'zone' -> latitude/longitude in degrees.
// 'south' is true for the southern hemisphere. The inverse of utmFromLatLon() in MGRS.ino (Kruger series to 6th order).
void utmToLatLon(double easting, double northing, int zone, bool south, double* lat, double* lon) {
  const double a  = 6378137.0;
  const double f  = 1.0 / 298.257223563;
  const double k0 = 0.9996;
  const double e  = sqrt(f * (2.0 - f));
  const double n  = f / (2.0 - f);
  const double n2 = n * n, n3 = n2 * n, n4 = n3 * n, n5 = n4 * n, n6 = n5 * n;
  double A = a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0);

  double beta[7];
  beta[1] = n / 2.0 - 2.0 * n2 / 3.0 + 37.0 * n3 / 96.0 - n4 / 360.0 - 81.0 * n5 / 512.0 + 96199.0 * n6 / 604800.0;
  beta[2] = n2 / 48.0 + n3 / 15.0 - 437.0 * n4 / 1440.0 + 46.0 * n5 / 105.0 - 1118711.0 * n6 / 3870720.0;
  beta[3] = 17.0 * n3 / 480.0 - 37.0 * n4 / 840.0 - 209.0 * n5 / 4480.0 + 5569.0 * n6 / 90720.0;
  beta[4] = 4397.0 * n4 / 161280.0 - 11.0 * n5 / 504.0 - 830251.0 * n6 / 7257600.0;
  beta[5] = 4583.0 * n5 / 161280.0 - 108847.0 * n6 / 3991680.0;
  beta[6] = 20648693.0 * n6 / 638668800.0;

  double N = northing - (south ? 10000000.0 : 0.0);
  double xi  = N / (k0 * A);
  double eta = (easting - 500000.0) / (k0 * A);
  double xiP = xi, etaP = eta;
  for (int j = 1; j <= 6; j++) {
    xiP  -= beta[j] * sin(2.0 * j * xi) * cosh(2.0 * j * eta);
    etaP -= beta[j] * cos(2.0 * j * xi) * sinh(2.0 * j * eta);
  }
  double chi = asin(sin(xiP) / cosh(etaP));
  double tauP = tan(chi);
  double tau = tauP;                                      // Newton's method for tan(latitude)
  for (int i = 0; i < 8; i++) {
    double sq = sqrt(1.0 + tau * tau);
    double sigma = sinh(e * atanh(e * tau / sq));
    double tauPi = tau * sqrt(1.0 + sigma * sigma) - sigma * sq;
    double dtau = (tauP - tauPi) / sqrt(1.0 + tauPi * tauPi) * (1.0 + (1.0 - e * e) * tau * tau) / ((1.0 - e * e) * sq);
    tau += dtau;
    if (fabs(dtau) < 1e-13) break;
  }
  double lam = atan2(sinh(etaP), cos(xiP));
  double lon0 = ((zone - 1) * 6 - 180 + 3) * MGRS_DEG2RAD;
  *lat = atan(tau) / MGRS_DEG2RAD;
  *lon = (lon0 + lam) / MGRS_DEG2RAD;
}

// An MGRS reference -> the latitude/longitude of the middle of its 1 m square. Returns false if there is no such place.
//   zone 1..60, band C..X, colLetter / rowLetter the 100 km square, easting / northing 0..99999 (metres)
// Checked by converting the result back: it must give exactly the same reference, so a wrong band for the square (or a
// 100 km column letter that does not exist in that zone) is refused.
bool mgrsToLatLon(int zone, char band, char colLetter, char rowLetter, long easting, long northing, double* lat, double* lon) {
  if (zone < 1 || zone > 60) return false;
  if (easting < 0 || easting > 99999L || northing < 0 || northing > 99999L) return false;
  const char* bands = "CDEFGHJKLMNPQRSTUVWX";
  const char* colSets[3] = {"ABCDEFGH", "JKLMNPQR", "STUVWXYZ"};
  const char* rows = "ABCDEFGHJKLMNPQRSTUV";
  const char* bp = (band != '\0') ? strchr(bands, band) : NULL;
  if (bp == NULL) return false;
  int bandIdx = (int)(bp - bands);
  const char* cp = (colLetter != '\0') ? strchr(colSets[(zone - 1) % 3], colLetter) : NULL;
  if (cp == NULL) return false;
  int colIdx = (int)(cp - colSets[(zone - 1) % 3]);
  const char* rp = (rowLetter != '\0') ? strchr(rows, rowLetter) : NULL;
  if (rp == NULL) return false;
  int rowIdx = (int)(rp - rows);
  if (zone % 2 == 0) rowIdx = (rowIdx + 15) % 20;                 // undo the shift of 5 in the even zones

  double E = (double)(colIdx + 1) * 100000.0 + (double)easting + 0.5;
  double southLat = -80.0 + 8.0 * bandIdx;                        // the band's southern edge, on the zone's central meridian
  double e0, n0;
  utmFromLatLon(southLat, (double)((zone - 1) * 6 - 180 + 3), zone, &e0, &n0);
  double nMin = floor(n0 / 100000.0) * 100000.0;                  // start of the 100 km square that holds it
  double N = (double)rowIdx * 100000.0 + (double)northing + 0.5;
  while (N < nMin) N += 2000000.0;                                // the letters repeat every 2 000 km: the band picks the right one
  while (N - 2000000.0 >= nMin) N -= 2000000.0;

  bool south = bandIdx < 10;                                      // bands C..M are south of the equator
  double la, lo;
  utmToLatLon(E, N, zone, south, &la, &lo);
  if (!(la >= -80.0 && la <= 84.0)) return false;

  int z2; char b2, c2, r2; long e2, n2;                           // must come back as the same reference
  if (!mgrsFromLatLon(la, lo, &z2, &b2, &c2, &r2, &e2, &n2)) return false;
  if (z2 != zone || b2 != band || c2 != colLetter || r2 != rowLetter || e2 != easting || n2 != northing) return false;
  *lat = la;
  *lon = lo;
  return true;
}
// ---- WP GEO END ----

// ----------------------- the list in memory and in flash (no display code in this block) -----------------------
// ---- WP STORE BEGIN ----
int      wpCount = 0;
uint16_t wpSeq[WP_MAX];                       // a number that never changes for a waypoint (the name WPnn comes from it)
int32_t  wpLat[WP_MAX];                       // degrees x 10 000 000
int32_t  wpLon[WP_MAX];
char     wpName[WP_MAX][WP_NAME_LEN + 1];
uint16_t wpNextSeq = 1;
uint16_t wpActiveSeq = 0;                     // the waypoint being guided to (0 = none)
bool     wpSavedOk = false;                   // the list in memory is the one in flash

double wpLatDeg(int i) { return wpLat[i] / 1e7; }
double wpLonDeg(int i) { return wpLon[i] / 1e7; }

int wpActiveIndex() {
  if (wpActiveSeq == 0) return -1;
  for (int i = 0; i < wpCount; i++) if (wpSeq[i] == wpActiveSeq) return i;
  return -1;
}
bool wpActive() { return wpActiveIndex() >= 0; }

// Add a waypoint at a position in degrees. Returns its index, or -1 if the list is full or the position is not valid.
int wpAdd(double latDeg, double lonDeg) {
  if (wpCount >= WP_MAX) return -1;
  if (!(latDeg >= -90.0 && latDeg <= 90.0 && lonDeg >= -180.0 && lonDeg <= 180.0)) return -1;
  int i = wpCount++;
  wpSeq[i] = wpNextSeq;
  if (wpNextSeq >= 65535U) wpNextSeq = 1; else wpNextSeq++;
  wpLat[i] = (int32_t)lround(latDeg * 1e7);
  wpLon[i] = (int32_t)lround(lonDeg * 1e7);
  snprintf(wpName[i], sizeof(wpName[i]), "WP%02u", (unsigned)(wpSeq[i]));
  return i;
}

void wpRemove(int index) {
  if (index < 0 || index >= wpCount) return;
  if (wpSeq[index] == wpActiveSeq) wpActiveSeq = 0;
  for (int i = index; i < wpCount - 1; i++) {
    wpSeq[i] = wpSeq[i + 1];
    wpLat[i] = wpLat[i + 1];
    wpLon[i] = wpLon[i + 1];
    memcpy(wpName[i], wpName[i + 1], sizeof(wpName[i]));
  }
  wpCount--;
}

// The list as bytes (little-endian). Returns the length.
int wpSerialize(uint8_t* b) {
  int p = 0;
  b[p++] = WP_REC_VERSION;
  b[p++] = (uint8_t)wpCount;
  b[p++] = wpNextSeq & 0xFF;   b[p++] = wpNextSeq >> 8;
  b[p++] = wpActiveSeq & 0xFF; b[p++] = wpActiveSeq >> 8;
  for (int i = 0; i < wpCount; i++) {
    b[p++] = wpSeq[i] & 0xFF; b[p++] = wpSeq[i] >> 8;
    uint32_t la = (uint32_t)wpLat[i], lo = (uint32_t)wpLon[i];
    for (int k = 0; k < 4; k++) b[p++] = (la >> (8 * k)) & 0xFF;
    for (int k = 0; k < 4; k++) b[p++] = (lo >> (8 * k)) & 0xFF;
    for (int k = 0; k < WP_NAME_LEN; k++) b[p++] = (uint8_t)wpName[i][k];
  }
  return p;
}

// Replace the list with the one in 'b'. False (list left empty) if it is not a valid list.
bool wpDeserialize(const uint8_t* b, int len) {
  wpCount = 0; wpNextSeq = 1; wpActiveSeq = 0;
  if (len < WP_HDR_BYTES || b[0] != WP_REC_VERSION) return false;
  int count = b[1];
  if (count > WP_MAX || len != WP_HDR_BYTES + count * WP_REC_BYTES) return false;
  uint16_t nextSeq = (uint16_t)(b[2] | (b[3] << 8));
  uint16_t activeSeq = (uint16_t)(b[4] | (b[5] << 8));
  int p = WP_HDR_BYTES;
  for (int i = 0; i < count; i++) {
    wpSeq[i] = (uint16_t)(b[p] | (b[p + 1] << 8)); p += 2;
    uint32_t la = 0, lo = 0;
    for (int k = 0; k < 4; k++) la |= (uint32_t)b[p++] << (8 * k);
    for (int k = 0; k < 4; k++) lo |= (uint32_t)b[p++] << (8 * k);
    wpLat[i] = (int32_t)la; wpLon[i] = (int32_t)lo;
    for (int k = 0; k < WP_NAME_LEN; k++) wpName[i][k] = (char)b[p++];
    wpName[i][WP_NAME_LEN] = '\0';
    if (wpSeq[i] == 0 || wpLat[i] < -900000000L || wpLat[i] > 900000000L || wpLon[i] < -1800000000L || wpLon[i] > 1800000000L) {
      wpCount = 0; return false;
    }
  }
  wpCount = count;
  wpNextSeq = (nextSeq == 0) ? 1 : nextSeq;
  wpActiveSeq = activeSeq;
  if (wpActiveIndex() < 0) wpActiveSeq = 0;
  return true;
}

// A distance for a short line of text: 3 characters for the number and the unit, at most 6 in all
// (999ft 12.3mi 123mi 999m 99.9km 123km), in feet and miles or metres and kilometres as chosen on the Navigation screen
void wpDistText(double m, bool feet, char* out, size_t n) {
  if (feet) {
    double ft = m * 3.28084;
    if (ft < 1000.0)            snprintf(out, n, "%dft", (int)(ft + 0.5));
    else if (ft < 5280.0 * 99.95) snprintf(out, n, "%.1fmi", ft / 5280.0);
    else                        snprintf(out, n, "%dmi", (int)(ft / 5280.0 + 0.5));
  } else {
    if (m < 1000.0)             snprintf(out, n, "%dm", (int)(m + 0.5));
    else if (m < 99950.0)       snprintf(out, n, "%.1fkm", m / 1000.0);
    else                        snprintf(out, n, "%dkm", (int)(m / 1000.0 + 0.5));
  }
}

// How long to get there at this speed: "45s", "12min", "3h05m", "--" if (nearly) standing still
void wpEtaText(double distM, double speedMps, char* out, size_t n) {
  if (!(speedMps >= 0.5) || !(distM >= 0.0)) { snprintf(out, n, "--"); return; }
  long s = (long)(distM / speedMps + 0.5);
  if (s < 60)            snprintf(out, n, "%lds", s);
  else if (s < 3600)     snprintf(out, n, "%ldmin", (s + 30) / 60);
  else if (s < 100L * 3600L) snprintf(out, n, "%ldh%02ldm", s / 3600, (s % 3600) / 60);
  else                   snprintf(out, n, "--");
}

// ---- typing a position: decimal degrees ----
//   N 36.12345   (latitude: N or S, two digits, five decimals)      W 086.78901   (longitude: E or W, three digits, five decimals)
bool    wpEdLatS = false, wpEdLonW = false;
uint8_t wpEdLat[7], wpEdLon[8];

void wpEdDdFrom(double lat, double lon) {
  wpEdLatS = lat < 0.0;
  wpEdLonW = lon < 0.0;
  long v = lround(fabs(lat) * 1e5);
  if (v > 9000000L) v = 9000000L;
  for (int i = 6; i >= 0; i--) { wpEdLat[i] = (uint8_t)(v % 10); v /= 10; }
  v = lround(fabs(lon) * 1e5);
  if (v > 18000000L) v = 18000000L;
  for (int i = 7; i >= 0; i--) { wpEdLon[i] = (uint8_t)(v % 10); v /= 10; }
}

// The typed position in degrees; false if the latitude is over 90 or the longitude over 180
bool wpEdDdTo(double* lat, double* lon) {
  long a = 0, o = 0;
  for (int i = 0; i < 7; i++) a = a * 10 + wpEdLat[i];
  for (int i = 0; i < 8; i++) o = o * 10 + wpEdLon[i];
  if (a > 9000000L || o > 18000000L) return false;
  *lat = (wpEdLatS ? -1.0 : 1.0) * a / 1e5;
  *lon = (wpEdLonW ? -1.0 : 1.0) * o / 1e5;
  return true;
}

void wpEdLatText(char* out) {                     // 10 characters + 0
  snprintf(out, 11, "%c %d%d.%d%d%d%d%d", wpEdLatS ? 'S' : 'N', wpEdLat[0], wpEdLat[1], wpEdLat[2], wpEdLat[3], wpEdLat[4], wpEdLat[5], wpEdLat[6]);
}
void wpEdLonText(char* out) {                     // 11 characters + 0
  snprintf(out, 12, "%c %d%d%d.%d%d%d%d%d", wpEdLonW ? 'W' : 'E', wpEdLon[0], wpEdLon[1], wpEdLon[2], wpEdLon[3], wpEdLon[4], wpEdLon[5], wpEdLon[6], wpEdLon[7]);
}

// ---- typing a position: MGRS ----
//   16S EG 12345 67890
const char* const WP_BANDS = "CDEFGHJKLMNPQRSTUVWX";          // 20
const char* const WP_COLS  = "ABCDEFGHJKLMNPQRSTUVWXYZ";      // 24
const char* const WP_ROWS  = "ABCDEFGHJKLMNPQRSTUV";          // 20
uint8_t wpEdZ[2];
int     wpEdBand = 0, wpEdCol = 0, wpEdRow = 0;
uint8_t wpEdE[5], wpEdN[5];

// Start from a position (the GPS fix) if it has an MGRS reference, otherwise from an empty one
void wpEdMgrsFrom(bool have, double lat, double lon) {
  int z = 1; char b = 'C', c = 'A', r = 'A'; long e = 0, n = 0;
  if (have && mgrsFromLatLon(lat, lon, &z, &b, &c, &r, &e, &n)) {
    // use it
  } else { z = 1; b = 'C'; c = 'A'; r = 'A'; e = 0; n = 0; }
  wpEdZ[0] = (uint8_t)(z / 10); wpEdZ[1] = (uint8_t)(z % 10);
  const char* p;
  p = strchr(WP_BANDS, b); wpEdBand = p ? (int)(p - WP_BANDS) : 0;
  p = strchr(WP_COLS, c);  wpEdCol  = p ? (int)(p - WP_COLS) : 0;
  p = strchr(WP_ROWS, r);  wpEdRow  = p ? (int)(p - WP_ROWS) : 0;
  for (int i = 4; i >= 0; i--) { wpEdE[i] = (uint8_t)(e % 10); e /= 10; }
  for (int i = 4; i >= 0; i--) { wpEdN[i] = (uint8_t)(n % 10); n /= 10; }
}

// The typed reference in degrees; false if there is no such place
bool wpEdMgrsTo(double* lat, double* lon) {
  long e = 0, n = 0;
  for (int i = 0; i < 5; i++) { e = e * 10 + wpEdE[i]; n = n * 10 + wpEdN[i]; }
  return mgrsToLatLon(wpEdZ[0] * 10 + wpEdZ[1], WP_BANDS[wpEdBand], WP_COLS[wpEdCol], WP_ROWS[wpEdRow], e, n, lat, lon);
}

void wpEdMgrsText(char* out) {                    // 18 characters + 0
  snprintf(out, 19, "%d%d%c %c%c %d%d%d%d%d %d%d%d%d%d", wpEdZ[0], wpEdZ[1], WP_BANDS[wpEdBand], WP_COLS[wpEdCol], WP_ROWS[wpEdRow],
           wpEdE[0], wpEdE[1], wpEdE[2], wpEdE[3], wpEdE[4], wpEdN[0], wpEdN[1], wpEdN[2], wpEdN[3], wpEdN[4]);
}

// Where each cursor position sits in that text
const uint8_t WP_MGRS_CHAR[15] = {0, 1, 2, 4, 5, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17};

// Change the item under the cursor one step (dir = +1 or -1). 'pos' counts through the whole editor: 0..16 for decimal
// degrees (0 N/S, 1-7 latitude digits, 8 E/W, 9-16 longitude digits), 0..14 for MGRS (0-1 zone, 2 band, 3-4 the 100 km square,
// 5-9 easting, 10-14 northing).
int wpWrap(int v, int dir, int count) { v += dir; if (v < 0) v = count - 1; if (v >= count) v = 0; return v; }
void wpEdStepDd(int pos, int dir) {
  if (pos == 0) wpEdLatS = !wpEdLatS;
  else if (pos <= 7) wpEdLat[pos - 1] = (uint8_t)wpWrap(wpEdLat[pos - 1], dir, 10);
  else if (pos == 8) wpEdLonW = !wpEdLonW;
  else wpEdLon[pos - 9] = (uint8_t)wpWrap(wpEdLon[pos - 9], dir, 10);
}
void wpEdStepMgrs(int pos, int dir) {
  if (pos < 2) wpEdZ[pos] = (uint8_t)wpWrap(wpEdZ[pos], dir, 10);
  else if (pos == 2) wpEdBand = wpWrap(wpEdBand, dir, 20);
  else if (pos == 3) wpEdCol = wpWrap(wpEdCol, dir, 24);
  else if (pos == 4) wpEdRow = wpWrap(wpEdRow, dir, 20);
  else if (pos < 10) wpEdE[pos - 5] = (uint8_t)wpWrap(wpEdE[pos - 5], dir, 10);
  else wpEdN[pos - 10] = (uint8_t)wpWrap(wpEdN[pos - 10], dir, 10);
}
// Where the cursor character sits in the latitude text, the longitude text and the MGRS text; -1 if the position is not in that line
int wpEdLatChar(int pos) { if (pos == 0) return 0; if (pos > 7) return -1; int d = pos - 1; return d < 2 ? 2 + d : 3 + d; }
int wpEdLonChar(int pos) { if (pos == 8) return 0; if (pos < 9) return -1; int d = pos - 9; return d < 3 ? 2 + d : 3 + d; }
// ---- WP STORE END ----

// ----------------------- flash -----------------------
unsigned long wpRevision = 0;           // counts every change of the list (the phone restarts its list when it moves)

bool wpSave() {
  wpRevision++;
#ifdef WP_HAVE_KV
  uint8_t buf[WP_HDR_BYTES + WP_MAX * WP_REC_BYTES];
  int n = wpSerialize(buf);
  int r = kv_set(WP_KV_KEY, buf, n, 0);
  if (r != 0) {
    Serial.print(F("Waypoints save failed, code "));
    Serial.println(r);
    wpSavedOk = false;
    return false;
  }
  wpSavedOk = true;
  return true;
#else
  wpSavedOk = false;
  return false;
#endif
}

// Call once from setup(): restores the saved list if there is one
void waypointsLoad() {
  wpCount = 0; wpNextSeq = 1; wpActiveSeq = 0;
  wpSavedOk = false;
#ifdef WP_HAVE_KV
  uint8_t buf[WP_HDR_BYTES + WP_MAX * WP_REC_BYTES];
  size_t actual = 0;
  int r = kv_get(WP_KV_KEY, buf, sizeof(buf), &actual);
  if (r == 0 && wpDeserialize(buf, (int)actual)) {
    wpSavedOk = true;
    Serial.print(F("Waypoints restored: "));
    Serial.println(wpCount);
  } else {
    wpCount = 0; wpNextSeq = 1; wpActiveSeq = 0;
    Serial.println(F("No saved waypoints"));
  }
#else
  Serial.println(F("Waypoint saving not available on this core: the list is lost at power-off"));
#endif
}

// ----------------------- the position now, and the guidance -----------------------
bool wpHaveFix() {
  return gps.location.isValid() && gps.location.age() < WP_FIX_AGE_MS;
}

bool   wpGuideOk = false;               // distance and bearing below are current
double wpGuideDistM = 0.0, wpGuideBrg = 0.0;
bool   wpArrivedFlag = false;

// Called by the Navigation screen about once a second. Works out the distance and the true bearing to the active waypoint,
// and beeps once on arrival.
bool wpGuideUpdate() {
  int a = wpActiveIndex();
  if (a < 0 || !wpHaveFix()) { wpGuideOk = false; return false; }
  double lat = gps.location.lat(), lon = gps.location.lng();
  wpGuideDistM = wpDistanceM(lat, lon, wpLatDeg(a), wpLonDeg(a));
  wpGuideBrg = wpBearingDeg(lat, lon, wpLatDeg(a), wpLonDeg(a));
  wpGuideOk = true;
  if (wpGuideDistM <= WP_ARRIVE_M) {
    if (!wpArrivedFlag) {
      wpArrivedFlag = true;
      playTone(988, 120);
      playTone(1319, 250);
    }
  } else if (wpGuideDistM > 2.0 * WP_ARRIVE_M) {
    wpArrivedFlag = false;
  }
  return true;
}
bool   wpGuideValid() { return wpGuideOk && wpActive(); }
double wpGuideDistance() { return wpGuideDistM; }
double wpGuideBearing() { return wpGuideBrg; }
bool   wpGuideArrived() { return wpArrivedFlag && wpGuideOk; }

// The text for the units the Navigation screen is using (feet/miles or metres/kilometres)
void wpGuideDistText(char* out, size_t n) { wpDistText(wpGuideDistM, useFeet, out, n); }

// The OLED part of the Navigation screen's WPT page: rows 0 to 3 and the time estimate next to the LVL block
void wpOledGuide() {
  int a = wpActiveIndex();
  char v[24];
  if (a < 0) {
    lcoOutline(9, 18, 118, 8, "NO WAYPOINT");
    return;
  }
  navOledLabel(0, "WPT");
  display.print(wpName[a]);
  if (!wpGuideOk) {
    lcoOutline(9, 30, 118, 8, "NO GPS FIX");
    return;
  }
  navOledLabel(1, "DIST");
  wpDistText(wpGuideDistM, useFeet, v, sizeof(v));
  display.print(v);
  if (wpArrivedFlag) {
    lcoBlock(40, 11, "ARRIVED", true);
  } else {
    navOledLabel(2, "BRG");
    int b = (int)(wpGuideBrg + 0.5) % 360;
    snprintf(v, sizeof(v), "%03d%c %s", b, (char)247, navCardinal(b));
    display.print(v);
    navOledLabel(3, "TURN");
    bool headingOk = (millis() - telMotionMs) < 1500UL;
    if (!headingOk) {
      display.print("--");
    } else {
      double t = wpTurnDeg(wpGuideBrg, telHeading);
      if (fabs(t) < 5.0) snprintf(v, sizeof(v), "AHEAD");
      else snprintf(v, sizeof(v), "%c %d%c", t > 0 ? 'R' : 'L', (int)(fabs(t) + 0.5), (char)247);
      display.print(v);
    }
  }
  wpEtaText(wpGuideDistM, gps.speed.isValid() ? gps.speed.mps() : 0.0, v, sizeof(v));
  char line[24];
  snprintf(line, sizeof(line), "ETA %s", v);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(43, 55);
  display.print(line);
}

// ----------------------- the phone (Bluetooth.ino calls these) -----------------------
// ---- WP PHONE BEGIN ----
// Start guiding to a waypoint (the Navigation screen's WPT page shows it)
void wpActivate(int index) {
  wpActiveSeq = wpSeq[index];
  wpArrivedFlag = false;
  wpGuideOk = false;
  wpSave();
  coordFormat = 3;
}

// A name from raw bytes: upper case, only A-Z 0-9 space - _ . / and at most 8 characters, no spaces at the ends.
// False if nothing is left.
bool wpCleanName(const uint8_t* raw, int n, char* out) {
  int k = 0;
  for (int i = 0; i < n && i < WP_NAME_LEN; i++) {
    char c = (char)raw[i];
    if (c == '\0') break;
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    bool ok = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '-' || c == '_' || c == '.' || c == '/';
    if (!ok) continue;
    if (k == 0 && c == ' ') continue;
    out[k++] = c;
  }
  while (k > 0 && out[k - 1] == ' ') k--;
  out[k] = '\0';
  return k > 0;
}

// What the phone is told about the last command it sent: the result code, and a bit that flips with every command so that the
// same result twice in a row is still noticed
#define WPR_NONE      0
#define WPR_OK        1
#define WPR_FULL      2        // the list is full (30)
#define WPR_BAD_POS   3        // not a position (out of range, or an MGRS reference that does not exist)
#define WPR_BAD_INDEX 4        // no such waypoint (the list changed since the phone looked)
#define WPR_BAD_NAME  5        // nothing usable left of the name
#define WPR_UNKNOWN   6
uint8_t wpLastResult = WPR_NONE;
bool    wpAckToggle = false;

// One entry of the list as the 20-byte Waypoints packet (see Tricorder_BLE_Protocol.md):
//   0 flags: bit0 always 1, bit1 a waypoint is active, bit2 THIS one is the active one, bit3 acknowledgement toggle, bits4-7 result of the last command
//   1 how many waypoints there are      2 this entry's number (255 if the list is empty)       3 the active one's number (255 = none)
//   4-7 latitude, int32 degrees x 10 000 000     8-11 longitude, the same      12-19 the name, 8 characters, padded with zeros
void wpPacket(int index, uint8_t* p) {
  memset(p, 0, 20);
  int a = wpActiveIndex();
  bool have = (index >= 0 && index < wpCount);
  p[0] = 0x01;
  if (a >= 0) p[0] |= 0x02;
  if (have && index == a) p[0] |= 0x04;
  if (wpAckToggle) p[0] |= 0x08;
  p[0] |= (uint8_t)(wpLastResult << 4);
  p[1] = (uint8_t)wpCount;
  p[2] = have ? (uint8_t)index : 255;
  p[3] = (a >= 0) ? (uint8_t)a : 255;
  if (!have) return;
  uint32_t la = (uint32_t)wpLat[index], lo = (uint32_t)wpLon[index];
  for (int k = 0; k < 4; k++) { p[4 + k] = (la >> (8 * k)) & 0xFF; p[8 + k] = (lo >> (8 * k)) & 0xFF; }
  for (int k = 0; k < WP_NAME_LEN; k++) p[12 + k] = (uint8_t)wpName[index][k];
}

// The entries one after the other, so that a phone that is watching has the whole list within a few seconds. The cycle starts
// again from the first entry whenever the list changes.
void wpStreamPacket(uint8_t* p) {
  static unsigned long seenRevision = 0xFFFFFFFFUL;
  static int next = 0;
  if (wpRevision != seenRevision) { seenRevision = wpRevision; next = 0; }
  if (next >= wpCount) next = 0;
  wpPacket(wpCount > 0 ? next : -1, p);
  next++;
}

// A command written by the phone. Returns the result code (also what the next packets say).
//   [1, 0, lat int32 x4, lon int32 x4, name x8]                 add a waypoint at a position (degrees x 10 000 000, little endian)
//   [2, zone, band, col, row, E x3, N x3, name x8]               add a waypoint at an MGRS reference (E and N 0 to 99999, little endian)
//   [3, index, count]   delete       [4, index, count]   start guiding to it       [5]   stop guiding
//   [6, index, count, name x8]   rename
// 'count' is how many waypoints the phone saw: if the list has changed since (a button on the Tricorder), the command is refused.
// An empty name on an add gives the usual WPnn.
int wpPhoneCommand(const uint8_t* c, int n) {
  int result = WPR_UNKNOWN;
  char nm[WP_NAME_LEN + 1];
  nm[0] = '\0';
  int code = (n > 0) ? c[0] : 0;
  if ((code == 1 && n >= 18) || (code == 2 && n >= 19)) {
    double lat = 0.0, lon = 0.0;
    bool ok;
    int nameAt;
    if (code == 1) {
      int32_t la = (int32_t)((uint32_t)c[2] | ((uint32_t)c[3] << 8) | ((uint32_t)c[4] << 16) | ((uint32_t)c[5] << 24));
      int32_t lo = (int32_t)((uint32_t)c[6] | ((uint32_t)c[7] << 8) | ((uint32_t)c[8] << 16) | ((uint32_t)c[9] << 24));
      ok = (la >= -900000000L && la <= 900000000L && lo >= -1800000000L && lo <= 1800000000L);
      lat = la / 1e7; lon = lo / 1e7;
      nameAt = 10;
    } else {
      char band = (char)c[2], col = (char)c[3], row = (char)c[4];
      if (band >= 'a' && band <= 'z') band = (char)(band - 32);
      if (col >= 'a' && col <= 'z') col = (char)(col - 32);
      if (row >= 'a' && row <= 'z') row = (char)(row - 32);
      long e = (long)c[5] | ((long)c[6] << 8) | ((long)c[7] << 16);
      long nn = (long)c[8] | ((long)c[9] << 8) | ((long)c[10] << 16);
      ok = mgrsToLatLon(c[1], band, col, row, e, nn, &lat, &lon);
      nameAt = 11;
    }
    if (!ok) result = WPR_BAD_POS;
    else if (wpCount >= WP_MAX) result = WPR_FULL;
    else {
      int i = wpAdd(lat, lon);
      if (i < 0) result = WPR_BAD_POS;
      else {
        if (wpCleanName(c + nameAt, n - nameAt, nm)) { memset(wpName[i], 0, sizeof(wpName[i])); strncpy(wpName[i], nm, WP_NAME_LEN); }
        wpSave();
        result = WPR_OK;
      }
    }
  } else if ((code == 3 || code == 4) && n >= 3) {
    int i = c[1];
    if (i >= wpCount || c[2] != wpCount) result = WPR_BAD_INDEX;
    else {
      if (code == 3) { wpRemove(i); wpSave(); }
      else wpActivate(i);
      result = WPR_OK;
    }
  } else if (code == 5) {
    wpActiveSeq = 0;
    wpSave();
    result = WPR_OK;
  } else if (code == 6 && n >= 4) {
    int i = c[1];
    if (i >= wpCount || c[2] != wpCount) result = WPR_BAD_INDEX;
    else if (!wpCleanName(c + 3, n - 3, nm)) result = WPR_BAD_NAME;
    else { memset(wpName[i], 0, sizeof(wpName[i])); strncpy(wpName[i], nm, WP_NAME_LEN); wpSave(); result = WPR_OK; }
  }
  wpLastResult = (uint8_t)result;
  wpAckToggle = !wpAckToggle;
  return result;
}
// ---- WP PHONE END ----

// ----------------------- the screen -----------------------
#define WPM_LIST      0
#define WPM_ACTION    1
#define WPM_INFO      2
#define WPM_CONFIRM   3
#define WPM_NEWFMT    4
#define WPM_EDIT_DD   5
#define WPM_EDIT_MGRS 6
#define WPM_MSG       7

int  wpMode = WPM_LIST;
int  wpCur = 0;                 // cursor in the list (specials first, then the waypoints)
int  wpTop = 0;                 // first row shown
int  wpSel = 0;                 // the waypoint an action menu / info / delete is about
int  wpActCur = 0;              // GO TO / INFO / DELETE
int  wpFmtCur = 0;              // DEC DEG / MGRS
int  wpEdPos = 0;
char wpMsg[16];
int  wpMsgNext = WPM_LIST;
unsigned long wpMsgUntil = 0;
bool wpDirty = true;
unsigned long wpDrawMs = 0;

const char* const wpActNames[3] = {"GO TO", "INFO", "DELETE"};
const char* const wpFmtNames[2] = {"DECIMAL DEGREES", "MGRS GRID"};

// the entries above the waypoints in the list
int wpSpecials() { return wpActive() ? 3 : 2; }
int wpListCount() { return wpSpecials() + wpCount; }

void wpClampCursor() {
  int n = wpListCount();
  if (wpCur >= n) wpCur = n - 1;
  if (wpCur < 0) wpCur = 0;
}

void wpShowMsg(const char* text, int next) {
  strncpy(wpMsg, text, sizeof(wpMsg) - 1);
  wpMsg[sizeof(wpMsg) - 1] = '\0';
  wpMsgNext = next;
  wpMsgUntil = millis() + 1600UL;
  wpMode = WPM_MSG;
  wpDirty = true;
}

// The phone changed the list (Bluetooth.ino): keep the cursors and the screen in step
void wpAfterPhoneChange() {
  wpClampCursor();
  if ((wpMode == WPM_ACTION || wpMode == WPM_INFO || wpMode == WPM_CONFIRM) && wpSel >= wpCount) wpMode = WPM_LIST;
  wpDirty = true;
}

// ---- what the colour screen shows (the panel in Helpers.ino): the selected item as a block ----
int wpPanelCount() {
  switch (wpMode) {
    case WPM_LIST:    return wpListCount();
    case WPM_ACTION:  return 3;
    case WPM_NEWFMT:  return 2;
    default:          return 1;
  }
}
int wpPanelIndex() {
  switch (wpMode) {
    case WPM_LIST:    return wpCur;
    case WPM_ACTION:  return wpActCur;
    case WPM_NEWFMT:  return wpFmtCur;
    default:          return 0;
  }
}
const char* wpPanelText() {
  switch (wpMode) {
    case WPM_LIST: {
      int sp = wpSpecials();
      if (wpCur == 0) return "SAVE HERE";
      if (wpCur == 1) return "ENTER COORDS";
      if (wpCur < sp) return "STOP NAV";
      int k = wpCur - sp;
      return (k >= 0 && k < wpCount) ? wpName[k] : "";
    }
    case WPM_ACTION:  return wpActNames[wpActCur];
    case WPM_INFO:    return (wpSel >= 0 && wpSel < wpCount) ? wpName[wpSel] : "";
    case WPM_CONFIRM: return "DELETE?";
    case WPM_NEWFMT:  return wpFmtCur == 0 ? "DEC DEG" : "MGRS";
    case WPM_EDIT_DD: return "TYPE DEC DEG";
    case WPM_EDIT_MGRS: return "TYPE MGRS";
    default:          return wpMsg;
  }
}
// green when this is the waypoint being guided to
bool wpPanelHighlight() {
  int sp = wpSpecials();
  if (wpMode == WPM_LIST && wpCur >= sp) return wpSeq[wpCur - sp] == wpActiveSeq && wpActiveSeq != 0;
  if (wpMode == WPM_ACTION && wpSel >= 0 && wpSel < wpCount) return wpSeq[wpSel] == wpActiveSeq && wpActiveSeq != 0;
  return false;
}

// ---- actions ----
void wpSaveHere() {
  if (!wpHaveFix()) { wpShowMsg("NO GPS FIX", WPM_LIST); return; }
  int i = wpAdd(gps.location.lat(), gps.location.lng());
  if (i < 0) { wpShowMsg("LIST FULL", WPM_LIST); return; }
  wpSave();
  playTone(880, 80);
  wpCur = wpSpecials() + i;
  char m[16];
  snprintf(m, sizeof(m), "SAVED %s", wpName[i]);
  wpShowMsg(m, WPM_LIST);
}

void wpStartEdit(int fmt) {
  bool have = wpHaveFix();
  double lat = have ? gps.location.lat() : 0.0, lon = have ? gps.location.lng() : 0.0;
  wpEdPos = 0;
  if (fmt == 0) { wpEdDdFrom(lat, lon); wpMode = WPM_EDIT_DD; }
  else          { wpEdMgrsFrom(have, lat, lon); wpMode = WPM_EDIT_MGRS; }
  wpDirty = true;
}

void wpAcceptEdit() {
  double lat, lon;
  bool ok = (wpMode == WPM_EDIT_DD) ? wpEdDdTo(&lat, &lon) : wpEdMgrsTo(&lat, &lon);
  if (!ok) { wpShowMsg(wpMode == WPM_EDIT_DD ? "BAD LAT/LON" : "NOT A GRID", wpMode); return; }
  int i = wpAdd(lat, lon);
  if (i < 0) { wpShowMsg("LIST FULL", WPM_LIST); return; }
  wpSave();
  playTone(880, 80);
  wpCur = wpSpecials() + i;
  char m[16];
  snprintf(m, sizeof(m), "SAVED %s", wpName[i]);
  wpShowMsg(m, WPM_LIST);
}

void wpGoTo(int index) {
  wpActivate(index);
  tft.fillScreen(BLACK);
  currentState = NAVIGATION;
}

void wpHandleShort(int button) {
  int up = (button == 2), down = (button == 4), enter = (button == 1), right = (button == 3), left = (button == 5);
  wpDirty = true;
  switch (wpMode) {
    case WPM_LIST: {
      int n = wpListCount();
      if (up) wpCur = (wpCur - 1 + n) % n;
      else if (down) wpCur = (wpCur + 1) % n;
      else if (enter) {
        int sp = wpSpecials();
        if (wpCur == 0) wpSaveHere();
        else if (wpCur == 1) { wpFmtCur = 0; wpMode = WPM_NEWFMT; }
        else if (wpCur < sp) { wpActiveSeq = 0; wpSave(); wpClampCursor(); }
        else { wpSel = wpCur - sp; wpActCur = 0; wpMode = WPM_ACTION; }
      }
      break;
    }
    case WPM_ACTION:
      if (up) wpActCur = (wpActCur + 2) % 3;
      else if (down) wpActCur = (wpActCur + 1) % 3;
      else if (left) wpMode = WPM_LIST;
      else if (enter) {
        if (wpActCur == 0) wpGoTo(wpSel);
        else if (wpActCur == 1) wpMode = WPM_INFO;
        else wpMode = WPM_CONFIRM;
      }
      break;
    case WPM_INFO:
      wpMode = WPM_ACTION;
      break;
    case WPM_CONFIRM:
      if (enter) {
        wpRemove(wpSel);
        wpSave();
        wpClampCursor();
        wpMode = WPM_LIST;
      } else if (left) wpMode = WPM_ACTION;
      break;
    case WPM_NEWFMT:
      if (up || down) wpFmtCur = 1 - wpFmtCur;
      else if (left) wpMode = WPM_LIST;
      else if (enter) wpStartEdit(wpFmtCur);
      break;
    case WPM_EDIT_DD:
    case WPM_EDIT_MGRS: {
      int last = (wpMode == WPM_EDIT_DD) ? 16 : 14;
      if (up || down) {
        if (wpMode == WPM_EDIT_DD) wpEdStepDd(wpEdPos, up ? 1 : -1);
        else wpEdStepMgrs(wpEdPos, up ? 1 : -1);
      }
      else if (right) { if (wpEdPos < last) wpEdPos++; }
      else if (left) { if (wpEdPos > 0) wpEdPos--; else wpMode = WPM_NEWFMT; }
      else if (enter) wpAcceptEdit();
      break;
    }
    default:                          // a message: any button skips it
      wpMode = wpMsgNext;
      break;
  }
}

// ---- the OLED ----
// One line of a list: the name and, with a fix, how far and in which direction it is
void wpListRowText(int i, char* out, size_t n) {
  int sp = wpSpecials();
  if (i == 0) { snprintf(out, n, "+ SAVE HERE"); return; }
  if (i == 1) { snprintf(out, n, "+ ENTER COORDS"); return; }
  if (i < sp) { snprintf(out, n, "- STOP NAVIGATING"); return; }
  int k = i - sp;
  char mark = (wpActiveSeq != 0 && wpSeq[k] == wpActiveSeq) ? (char)16 : ' ';
  if (wpHaveFix()) {
    char d[12];
    double lat = gps.location.lat(), lon = gps.location.lng();
    wpDistText(wpDistanceM(lat, lon, wpLatDeg(k), wpLonDeg(k)), useFeet, d, sizeof(d));
    int b = (int)(wpBearingDeg(lat, lon, wpLatDeg(k), wpLonDeg(k)) + 0.5) % 360;
    snprintf(out, n, "%c%-6s %s %s", mark, wpName[k], d, navCardinal(b));
  } else {
    snprintf(out, n, "%c%s", mark, wpName[k]);
  }
}

// A line of text with the character at 'cursorIdx' shown inverted (white block, black character)
void wpDrawEditable(int x, int y, const char* text, int cursorIdx) {
  display.setTextSize(1);
  for (int i = 0; text[i] != '\0'; i++) {
    int cx = x + 6 * i;
    if (i == cursorIdx) {
      display.fillRect(cx - 1, y - 1, 7, 9, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
    } else {
      display.setTextColor(SSD1306_WHITE);
    }
    display.setCursor(cx, y);
    display.write(text[i]);
  }
}

void wpDrawOled() {
  char buf[32], tag[8];
  display.clearDisplay();
  snprintf(tag, sizeof(tag), "%d/%d", wpCount, WP_MAX);
  lcoFrame("WAYPOINTS", (wpMode == WPM_LIST) ? tag : NULL);

  switch (wpMode) {
    case WPM_LIST: {
      int n = wpListCount();
      if (wpCur < wpTop) wpTop = wpCur;
      if (wpCur >= wpTop + 5) wpTop = wpCur - 4;
      if (wpTop > n - 5) wpTop = n - 5;
      if (wpTop < 0) wpTop = 0;
      for (int r = 0; r < 5 && wpTop + r < n; r++) {
        int i = wpTop + r;
        int y = LCO_CONTENT_Y + 9 * r;
        wpListRowText(i, buf, sizeof(buf));
        buf[19] = '\0';
        bool sel = (i == wpCur);
        if (sel) display.fillRoundRect(LCO_CONTENT_X, y, 118, 8, 2, SSD1306_WHITE);
        display.setTextSize(1);
        display.setTextColor(sel ? SSD1306_BLACK : SSD1306_WHITE);
        display.setCursor(LCO_CONTENT_X + 3, y);
        display.print(buf);
      }
      if (wpCount == 0) lcoTextAt(LCO_CONTENT_X + 3, LCO_CONTENT_Y + 9 * 3, "NO WAYPOINTS YET", 19);
      break;
    }
    case WPM_ACTION: {
      lcoRow(0, "WPT", wpName[wpSel]);
      for (int i = 0; i < 3; i++) {
        int y = LCO_CONTENT_Y + 14 + i * 10;
        if (i == wpActCur) display.fillRoundRect(LCO_CONTENT_X, y, 118, 9, 3, SSD1306_WHITE);
        else               display.drawRoundRect(LCO_CONTENT_X, y, 118, 9, 3, SSD1306_WHITE);
        display.setTextColor(i == wpActCur ? SSD1306_BLACK : SSD1306_WHITE);
        display.setCursor(LCO_CONTENT_X + 6, y + 1);
        display.print(wpActNames[i]);
      }
      break;
    }
    case WPM_INFO: {
      int k = wpSel;
      lcoRow(0, "WPT", wpName[k]);
      snprintf(buf, sizeof(buf), "%.5f", wpLatDeg(k));
      lcoRow(1, "LAT", buf);
      snprintf(buf, sizeof(buf), "%.5f", wpLonDeg(k));
      lcoRow(2, "LON", buf);
      int z; char b, c, r; long e, n;
      if (mgrsFromLatLon(wpLatDeg(k), wpLonDeg(k), &z, &b, &c, &r, &e, &n)) snprintf(buf, sizeof(buf), "%d%c %c%c %05ld %05ld", z, b, c, r, e, n);
      else snprintf(buf, sizeof(buf), "NO MGRS (POLAR)");
      lcoText(3, buf);
      if (wpHaveFix()) {
        char d[12];
        double lat = gps.location.lat(), lon = gps.location.lng();
        wpDistText(wpDistanceM(lat, lon, wpLatDeg(k), wpLonDeg(k)), useFeet, d, sizeof(d));
        int bb = (int)(wpBearingDeg(lat, lon, wpLatDeg(k), wpLonDeg(k)) + 0.5) % 360;
        snprintf(buf, sizeof(buf), "%s  %03d%c %s", d, bb, (char)247, navCardinal(bb));
        lcoText(4, buf);
      }
      break;
    }
    case WPM_CONFIRM:
      lcoRow(0, "WPT", wpName[wpSel]);
      lcoBlock(30, 12, "DELETE THIS?", true);
      lcoTextAt(LCO_CONTENT_X, 48, "ENTER=YES  LEFT=NO", 19);
      break;
    case WPM_NEWFMT:
      lcoText(0, "ENTER A POSITION AS");
      for (int i = 0; i < 2; i++) {
        int y = LCO_CONTENT_Y + 14 + i * 12;
        if (i == wpFmtCur) display.fillRoundRect(LCO_CONTENT_X, y, 118, 11, 3, SSD1306_WHITE);
        else               display.drawRoundRect(LCO_CONTENT_X, y, 118, 11, 3, SSD1306_WHITE);
        display.setTextColor(i == wpFmtCur ? SSD1306_BLACK : SSD1306_WHITE);
        display.setCursor(LCO_CONTENT_X + 6, y + 2);
        display.print(wpFmtNames[i]);
      }
      break;
    case WPM_EDIT_DD: {
      navOledLabel(0, "LAT");
      wpEdLatText(buf);
      wpDrawEditable(43, 18, buf, wpEdLatChar(wpEdPos));
      navOledLabel(1, "LON");
      wpEdLonText(buf);
      wpDrawEditable(43, 27, buf, wpEdLonChar(wpEdPos));
      lcoTextAt(LCO_CONTENT_X, 42, "UP/DN=SET  L/R=MOVE", 19);
      lcoTextAt(LCO_CONTENT_X, 51, "ENT=OK  HOLD L=EXIT", 19);
      break;
    }
    case WPM_EDIT_MGRS: {
      lcoText(0, "MGRS GRID REFERENCE");
      wpEdMgrsText(buf);
      wpDrawEditable(LCO_CONTENT_X + 4, 31, buf, WP_MGRS_CHAR[wpEdPos]);
      lcoTextAt(LCO_CONTENT_X, 42, "UP/DN=SET  L/R=MOVE", 19);
      lcoTextAt(LCO_CONTENT_X, 51, "ENT=OK  HOLD L=EXIT", 19);
      break;
    }
    default:
      lcoBlock(30, 14, wpMsg, true);
      break;
  }
  display.display();
}

void Waypoints(int pressType) {
  static bool started = false;
  if (!started) {
    started = true;
    wpMode = WPM_LIST;
    wpClampCursor();
    wpDirty = true;
    wpDrawMs = 0;
  }

  if (pressType == LONG_PRESS && lastButton == 5) {              // long LEFT: leave
    started = false;
    tft.fillScreen(BLACK);
    currentState = GEO_MENU;
    return;
  }

  displayGPSClock();                                             // the colour screen: the panel with the selected item

  if (pressType == SHORT_PRESS) {
    wpHandleShort(lastButton);
    if (currentState != WAYPOINTS) { started = false; return; }   // GO TO moved on to the Navigation screen
  }

  unsigned long now = millis();
  if (wpMode == WPM_MSG && now >= wpMsgUntil) { wpMode = wpMsgNext; wpDirty = true; }
  if (wpMode == WPM_LIST || wpMode == WPM_INFO || wpMode == WPM_ACTION) {   // distances change while you move
    if (now - wpDrawMs >= 1000UL) wpDirty = true;
  }
  if (wpDirty) {
    wpDirty = false;
    wpDrawMs = now;
    wpDrawOled();
  }
}

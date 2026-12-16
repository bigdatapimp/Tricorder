// ------------- GPS Survey (GEO > SURVEY) ---------------
//
// Measures a point (or the distance and bearing between two points) with the Tricorder's GPS.
//
//   1  Set the Tricorder down on the point and open SURVEY. UP / DOWN choose how long to collect: 30, 60 or 90 seconds.
//   2  ENTER starts. The GPS fixes (one a second) are averaged. Fixes with too few satellites, a poor HDOP or an
//      impossible jump are left out, and the screen says WEAK FIX while that is happening. At the end the colour screen
//      shows POINT 1: position, altitude, and the SPREAD of the fixes.
//   3  ENTER measures a second point (move the Tricorder to it first); LEFT ends here instead, with only the first point.
//      LEFT while a point is being collected cancels it (the first point is kept).
//   4  After the second point the screen shows DISTANCE (straight line) and the bearing from point 1 to point 2, true and
//      magnetic. RIGHT steps through LINE / P1 / P2.
//
//   long RIGHT   position format: decimal, degrees-minutes-seconds, MGRS (the same setting as the Navigation screen)
//   DOWN         feet or metres (the same setting as the Navigation screen)          long LEFT   leave
//
// ACCURACY: a normal GPS is good to a few metres. Averaging for a minute smooths out the jitter, but not the slow drift that
// every reading shares, so the real error is usually two or three times the SPREAD shown. Altitude is worse still (5 to 10 m).
// For two points close together much of that drift is the same at both, so the distance and bearing between them are better
// than the positions themselves.
//
// Needs, in the main sketch:   State enum: SURVEY      loop(): case SURVEY: Survey(pressType); break;

#define SV_MIN_SATS      5
#define SV_MAX_HDOP      2.5
#define SV_MIN_SAMPLES   10          // fewer good fixes than this and the point is rejected
#define SV_SAMPLE_GAP_MS 800UL       // at most one fix is taken per this time (the GPS may report the same fix twice)
#define SV_BEEP_HZ       2000
#define SV_DEG_M         111194.93   // metres per degree of latitude
#define SV_RAD           0.017453292519943295

// ---- the maths and the text (no hardware code; tested on a computer) ----
// SV BEGIN
const int svDurations[3] = {30, 60, 90};

int svDurationSec(int idx) {
  if (idx < 0) idx = 0;
  if (idx > 2) idx = 2;
  return svDurations[idx];
}

// The running average. Positions are kept as metres north and east of the first fix, so nothing is lost to the limited
// precision of a float sum.
int    svN = 0, svNAlt = 0;
double svLat0 = 0.0, svLon0 = 0.0;
double svSumN = 0.0, svSumE = 0.0, svSumNN = 0.0, svSumEE = 0.0, svSumAlt = 0.0, svSumHdop = 0.0;

void svAccReset() {
  svN = 0; svNAlt = 0;
  svLat0 = 0.0; svLon0 = 0.0;
  svSumN = svSumE = svSumNN = svSumEE = svSumAlt = svSumHdop = 0.0;
}

double svMetersPerDegLon() { return SV_DEG_M * cos(svLat0 * SV_RAD); }

// A fix more than 30 m from the average so far (once there are 5) is a glitch, not a position
bool svAccAccepts(double lat, double lon) {
  if (svN < 5) return true;
  double dN = (lat - svLat0) * SV_DEG_M - svSumN / svN;
  double dE = (lon - svLon0) * svMetersPerDegLon() - svSumE / svN;
  return (dN * dN + dE * dE) <= 900.0;
}

void svAccAdd(double lat, double lon, bool altOk, double alt, double hdop) {
  if (svN == 0) { svLat0 = lat; svLon0 = lon; }
  double dN = (lat - svLat0) * SV_DEG_M;
  double dE = (lon - svLon0) * svMetersPerDegLon();
  svSumN += dN; svSumE += dE; svSumNN += dN * dN; svSumEE += dE * dE;
  svSumHdop += hdop;
  if (altOk) { svSumAlt += alt; svNAlt++; }
  svN++;
}

double svAccLat() { return svN > 0 ? svLat0 + (svSumN / svN) / SV_DEG_M : 0.0; }
double svAccLon() { return svN > 0 ? svLon0 + (svSumE / svN) / svMetersPerDegLon() : 0.0; }
double svAccAlt() { return svNAlt > 0 ? svSumAlt / svNAlt : 0.0; }
double svAccHdop() { return svN > 0 ? svSumHdop / svN : 0.0; }

// How far the fixes scatter around their average (root of the north and east variances), metres
double svAccSpread() {
  if (svN < 2) return 0.0;
  double vN = (svSumNN - svSumN * svSumN / svN) / (svN - 1);
  double vE = (svSumEE - svSumE * svSumE / svN) / (svN - 1);
  if (vN < 0.0) vN = 0.0;
  if (vE < 0.0) vE = 0.0;
  return sqrt(vN + vE);
}

// Is this fix good enough to count? 0 = yes, 1 = no fix, 2 = too few satellites, 3 = HDOP too high
int svSampleReason(bool valid, long ageMs, int sats, bool hdopValid, double hdop) {
  if (!valid || ageMs > 2000L) return 1;
  if (sats < SV_MIN_SATS) return 2;
  if (!hdopValid || hdop > SV_MAX_HDOP) return 3;
  return 0;
}

double svNorm360(double d) {
  while (d < 0.0) d += 360.0;
  while (d >= 360.0) d -= 360.0;
  return d;
}

// The magnetic bearing for a true one: the declination is east positive, so magnetic = true - declination
double svMagBearing(double trueDeg, double declinationDeg) {
  return svNorm360(trueDeg - declinationDeg);
}

// A latitude or longitude as text. fmt 0 = decimal degrees ("N 36.60512"), 1 = degrees minutes seconds (36d36'18.4"N)
void svAngleText(double v, bool isLat, int fmt, char* out, size_t n) {
  char hemi = isLat ? (v < 0.0 ? 'S' : 'N') : (v < 0.0 ? 'W' : 'E');
  double a = fabs(v);
  if (fmt == 1) {
    long t = (long)(a * 36000.0 + 0.5);                 // tenths of an arc second
    long d = t / 36000L, m = (t % 36000L) / 600L, s10 = t % 600L;
    snprintf(out, n, "%ld%c%ld'%ld.%ld\"%c", d, (char)247, m, s10 / 10, s10 % 10, hemi);
  } else {
    snprintf(out, n, "%c %.5f", hemi, a);
  }
}

// A length as short text: one decimal under 10, none above, then kilometres or miles
void svLenText(double m, bool feet, char* out, size_t n) {
  if (m < 0.0) m = 0.0;
  if (feet) {
    double ft = m * 3.28084;
    if (ft < 10.0) snprintf(out, n, "%.1fft", ft);
    else if (ft < 1000.0) snprintf(out, n, "%dft", (int)(ft + 0.5));
    else if (ft < 5280.0 * 99.95) snprintf(out, n, "%.1fmi", ft / 5280.0);
    else snprintf(out, n, "%dmi", (int)(ft / 5280.0 + 0.5));
  } else {
    if (m < 10.0) snprintf(out, n, "%.1fm", m);
    else if (m < 1000.0) snprintf(out, n, "%dm", (int)(m + 0.5));
    else if (m < 99950.0) snprintf(out, n, "%.1fkm", m / 1000.0);
    else snprintf(out, n, "%dkm", (int)(m / 1000.0 + 0.5));
  }
}

// An altitude as short text, like 645ft
void svAltText(double m, bool feet, char* out, size_t n) {
  if (feet) snprintf(out, n, "%dft", (int)lround(m * 3.28084));
  else snprintf(out, n, "%dm", (int)lround(m));
}
// SV END

// ---- state ----
#define SVM_IDLE   0
#define SVM_GATHER 1
#define SVM_RESULT 2
#define SVM_FAIL   3

bool  svStarted = false;
int   svMode = SVM_IDLE;
int   svPoint = 1;                   // the point being collected (1 or 2)
int   svDurIdx = 1;                  // 0 = 30 s, 1 = 60 s, 2 = 90 s
int   svPage = 0;                    // in the final result: 0 = LINE, 1 = P1, 2 = P2
int   svReason = 0;                  // why the latest fix was left out (0 = it counted)
unsigned long svStartMs = 0, svLastSampleMs = 0, svMsgUntilMs = 0;
unsigned long svOledMs = 0, svTftMs = 0, svBeepOffMs = 0;
bool  svBeepOn = false;
bool  svHave[2] = {false, false};
double svLatV[2], svLonV[2], svAltV[2], svSprV[2], svHdopV[2];
int   svCountV[2];
double svDistM = 0.0, svBrgTrue = 0.0;

int svCoordFmt() { return (coordFormat >= 0 && coordFormat <= 2) ? coordFormat : 0; }

void svBeep(unsigned long ms) {
  tone(BEEPER_PIN, SV_BEEP_HZ);
  svBeepOn = true;
  svBeepOffMs = millis() + ms;
}

void svStartGather(int point) {
  svPoint = point;
  svAccReset();
  svStartMs = millis();
  svLastSampleMs = svStartMs - SV_SAMPLE_GAP_MS;
  svReason = 0;
  svMode = SVM_GATHER;
  svBeep(120UL);
}

void svStoreResult() {
  int k = svPoint - 1;
  svHave[k] = true;
  svLatV[k] = svAccLat();
  svLonV[k] = svAccLon();
  svAltV[k] = svAccAlt();
  svSprV[k] = svAccSpread();
  svHdopV[k] = svAccHdop();
  svCountV[k] = svN;
  if (k == 1) {
    svDistM = wpDistanceM(svLatV[0], svLonV[0], svLatV[1], svLonV[1]);
    svBrgTrue = wpBearingDeg(svLatV[0], svLonV[0], svLatV[1], svLonV[1]);
    svPage = 0;
  } else {
    svPage = 1;
  }
}

// Collects the fixes and ends the collection when the time is up
void svGatherStep(unsigned long now) {
  if (gps.location.isUpdated() && (now - svLastSampleMs) >= SV_SAMPLE_GAP_MS) {
    svLastSampleMs = now;
    bool valid = gps.location.isValid();
    long age = (long)gps.location.age();
    double la = gps.location.lat(), lo = gps.location.lng();
    int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    bool hv = gps.hdop.isValid();
    double hd = hv ? gps.hdop.hdop() : 99.0;
    int r = svSampleReason(valid, age, sats, hv, hd);
    if (r == 0 && !svAccAccepts(la, lo)) r = 4;
    svReason = r;
    if (r == 0) {
      bool ao = gps.altitude.isValid();
      svAccAdd(la, lo, ao, ao ? gps.altitude.meters() : 0.0, hd);
    }
  } else if (gps.location.age() > 3000UL) {
    svReason = 1;
  }
  if ((now - svStartMs) >= (unsigned long)svDurationSec(svDurIdx) * 1000UL) {
    if (svN >= SV_MIN_SAMPLES) {
      svStoreResult();
      svMode = SVM_RESULT;
      svBeep(400UL);
    } else {
      svMode = SVM_FAIL;
      svBeep(150UL);
    }
  }
}

// ---- the text of a point, for both screens ----
// Two lines for the position: decimal / DMS give latitude and longitude, MGRS gives the grid square and the numbers
void svPositionLines(double lat, double lon, char* l1, size_t n1, char* l2, size_t n2) {
  int fmt = svCoordFmt();
  if (fmt == 2) {
    int z = 1; char b = 'C', c = 'A', r = 'A'; long e = 0, n = 0;
    if (mgrsFromLatLon(lat, lon, &z, &b, &c, &r, &e, &n)) {
      snprintf(l1, n1, "%d%c %c%c", z, b, c, r);
      snprintf(l2, n2, "%05ld %05ld", e, n);
    } else {
      snprintf(l1, n1, "n/a (polar)");
      l2[0] = '\0';
    }
  } else {
    svAngleText(lat, true, fmt, l1, n1);
    svAngleText(lon, false, fmt, l2, n2);
  }
}

int svRemainingSec(unsigned long now) {
  long left = (long)((unsigned long)svDurationSec(svDurIdx) * 1000UL) - (long)(now - svStartMs);
  if (left < 0) left = 0;
  return (int)((left + 999L) / 1000L);
}

int svProgressSegments(unsigned long now, int segs) {
  unsigned long total = (unsigned long)svDurationSec(svDurIdx) * 1000UL;
  unsigned long el = now - svStartMs;
  if (el > total) el = total;
  return (int)((el * (unsigned long)segs) / total);
}

// ---- the OLED ----
void svOledPoint(int k, bool final) {
  char l1[24], l2[24], t[24], u[16];
  bool ft = useFeet;
  svPositionLines(svLatV[k], svLonV[k], l1, sizeof(l1), l2, sizeof(l2));
  lcoText(0, l1);
  lcoText(1, l2);
  svAltText(svAltV[k], ft, u, sizeof(u));
  snprintf(t, sizeof(t), "ALT %s", u);
  lcoText(2, t);
  svLenText(svSprV[k], ft, u, sizeof(u));
  snprintf(t, sizeof(t), "SPREAD %s N%d", u, svCountV[k]);
  lcoText(3, t);
  if (final) lcoText(4, "RT=PAGE ENTER=NEW");
  else lcoText(4, "ENTER=P2  LEFT=END");
}

void svDrawOled(unsigned long now) {
  display.clearDisplay();
  char t[28], u[16], v[16];
  bool ft = useFeet;
  if (svMode == SVM_IDLE) {
    lcoFrame("SURVEY", "POINT");
    bool fix = wpHaveFix();
    if (fix) {
      if (gps.hdop.isValid()) snprintf(u, sizeof(u), "%.1f", gps.hdop.hdop()); else snprintf(u, sizeof(u), "--");
      snprintf(t, sizeof(t), "SATS %d  HDOP %s", gps.satellites.isValid() ? (int)gps.satellites.value() : 0, u);
      lcoText(0, t);
    } else {
      lcoText(0, "WAITING FOR GPS FIX");
    }
    lcoText(1, "SET IT ON THE POINT");
    snprintf(t, sizeof(t), "TIME %d S  (UP/DOWN)", svDurationSec(svDurIdx));
    lcoText(2, t);
    if ((long)(svMsgUntilMs - now) > 0) lcoBlock(lcoRowY(4) - 1, 9, "NO GPS FIX YET", false);
    else lcoBlock(lcoRowY(4) - 1, 9, "ENTER = MEASURE", true);
  } else if (svMode == SVM_GATHER) {
    snprintf(u, sizeof(u), "P%d", svPoint);
    lcoFrame("SURVEY", u);
    snprintf(t, sizeof(t), "%s  %d S LEFT", svReason == 0 ? "HOLD STILL" : "WEAK FIX", svRemainingSec(now));
    lcoText(0, t);
    snprintf(t, sizeof(t), "FIXES %d  SATS %d", svN, gps.satellites.isValid() ? (int)gps.satellites.value() : 0);
    lcoText(1, t);
    if (svN > 0) {
      svLenText(svAccSpread(), ft, u, sizeof(u));
      snprintf(t, sizeof(t), "SPREAD %s", u);
    } else {
      snprintf(t, sizeof(t), "SPREAD --");
    }
    lcoText(2, t);
    lcoText(3, "LEFT = CANCEL");
    lcoBar(9, 56, 14, svProgressSegments(now, 14), 6, 6, 8);
  } else if (svMode == SVM_FAIL) {
    lcoFrame("SURVEY", "FAIL");
    lcoBlock(lcoRowY(0), 9, "POOR FIX", true);
    snprintf(t, sizeof(t), "ONLY %d GOOD FIXES", svN);
    lcoText(2, t);
    lcoText(3, "NEED OPEN SKY");
    lcoText(4, "ENTER=RETRY LEFT=BACK");
  } else {                                                         // SVM_RESULT
    const char* tag = (svPoint == 1) ? "P1" : (svPage == 0 ? "LINE" : (svPage == 1 ? "P1" : "P2"));
    lcoFrame("SURVEY", tag);
    if (svPoint == 2 && svPage == 0) {
      svLenText(svDistM, ft, u, sizeof(u));
      svLenText(svDistM, !ft, v, sizeof(v));
      snprintf(t, sizeof(t), "%s = %s", u, v);
      lcoRow(0, "DIST", t);
      snprintf(t, sizeof(t), "%.1f", svBrgTrue);
      lcoRow(1, "TRUE", t);
      snprintf(t, sizeof(t), "%.1f", svMagBearing(svBrgTrue, declinationNow()));
      lcoRow(2, "MAG", t);
      svLenText(svSprV[0], ft, u, sizeof(u));
      svLenText(svSprV[1], ft, v, sizeof(v));
      snprintf(t, sizeof(t), "SPREAD %s %s", u, v);
      lcoText(3, t);
      lcoText(4, "RT=PAGE ENTER=NEW");
    } else {
      svOledPoint((svPoint == 1) ? 0 : (svPage == 2 ? 1 : 0), svPoint == 2);
    }
  }
  display.display();
}

// ---- the colour screen: drawn once, then only the parts that change ----
bool svTftReadyV = false;
int svShownKey = -1, svShownA = -1, svShownB = -1, svShownC = -1, svShownD = -1;

void svTftText(int x, int y, int size, uint16_t col, const char* text) {
  tft.setTextSize(size);
  tft.setTextColor(col, BLACK);
  tft.setCursor(x, y);
  tft.print(text);
}

void svTftPoint(int k) {
  char l1[24], l2[24], t[24], u[16];
  bool ft = useFeet;
  svPositionLines(svLatV[k], svLonV[k], l1, sizeof(l1), l2, sizeof(l2));
  svTftText(8, 25, 1, lcPeach(), l1);
  svTftText(8, 35, 1, lcPeach(), l2);
  svAltText(svAltV[k], ft, u, sizeof(u));
  snprintf(t, sizeof(t), "ALT %s", u);
  svTftText(8, 45, 1, lcLilac(), t);
  svLenText(svSprV[k], ft, u, sizeof(u));
  snprintf(t, sizeof(t), "SPR %s N%d", u, svCountV[k]);
  svTftText(8, 55, 1, lcLilac(), t);
}

void svDrawTft(unsigned long now) {
  bool fix = wpHaveFix();
  bool msg = (long)(svMsgUntilMs - now) > 0;
  int key = svMode | (svPoint << 3) | (svPage << 5) | (svCoordFmt() << 7) | ((useFeet ? 1 : 0) << 9) | (svDurIdx << 10) | ((msg ? 1 : 0) << 12);
  if (!svTftReadyV) {
    lcFrame("SURVEY", true);
    svShownKey = -1;
    svTftReadyV = true;
  }
  if (key != svShownKey) {                                         // another page: draw the parts that stay
    svShownKey = key;
    svShownA = svShownB = svShownC = svShownD = -1;
    tft.fillRect(8, 11, 88, 53, BLACK);
    char t[24], u[16], v[16];
    if (svMode == SVM_IDLE) {
      lcSetTag("PNT");
      snprintf(t, sizeof(t), "TIME %d S", svDurationSec(svDurIdx));
      svTftText(8, 46, 1, lcLilac(), t);
      if (msg) svTftText(8, 56, 1, lcAlert(), "NO GPS FIX YET");
      else svTftText(8, 56, 1, lcGold(), "ENTER = START");
    } else if (svMode == SVM_GATHER) {
      snprintf(u, sizeof(u), "P%d", svPoint);
      lcSetTag(u);
      svTftText(52, 33, 1, lcLilac(), "SEC");
    } else if (svMode == SVM_FAIL) {
      lcSetTag("FAIL");
      lcBigPill(8, 11, 88, 11, lcAlert(), "POOR FIX", 1);
      snprintf(t, sizeof(t), "ONLY %d GOOD", svN);
      svTftText(8, 26, 1, lcPeach(), t);
      svTftText(8, 36, 1, lcLilac(), "NEED OPEN SKY");
      svTftText(8, 46, 1, lcGold(), "ENTER = RETRY");
      svTftText(8, 56, 1, lcGold(), "LEFT = BACK");
    } else if (svPoint == 2 && svPage == 0) {                      // the line between the two points
      lcSetTag("LINE");
      lcBigPill(8, 11, 88, 11, lcOrange(), "DISTANCE", 1);
      svLenText(svDistM, useFeet, u, sizeof(u));
      svTftText(8, 26, 2, lcPeach(), u);
      snprintf(t, sizeof(t), "T%.1f M%.1f", svBrgTrue, svMagBearing(svBrgTrue, declinationNow()));
      svTftText(8, 44, 1, lcGold(), t);
      svLenText(svDistM, !useFeet, v, sizeof(v));
      snprintf(t, sizeof(t), "= %s", v);
      svTftText(8, 54, 1, lcLilac(), t);
    } else {                                                       // a point
      int k = (svPoint == 1) ? 0 : (svPage == 2 ? 1 : 0);
      snprintf(u, sizeof(u), "P%d", k + 1);
      lcSetTag(u);
      snprintf(t, sizeof(t), "POINT %d", k + 1);
      lcBigPill(8, 11, 88, 11, lcOk(), t, 1);
      svTftPoint(k);
    }
  }
  if (svMode == SVM_IDLE) {                                        // live: GPS state
    int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    int hd10 = gps.hdop.isValid() ? (int)(gps.hdop.hdop() * 10.0 + 0.5) : -1;
    int st = fix ? 1 : 0;
    if (st != svShownA) {
      svShownA = st;
      lcBigPill(8, 11, 88, 11, fix ? lcOk() : lcAlert(), fix ? "GPS READY" : "NO FIX", 1);
    }
    if (sats != svShownB || hd10 != svShownC) {
      svShownB = sats; svShownC = hd10;
      char t[24], h[8];
      if (hd10 >= 0) snprintf(h, sizeof(h), "%.1f", hd10 / 10.0); else snprintf(h, sizeof(h), "--");
      snprintf(t, sizeof(t), "SATS %-2d H %-4s", sats, h);
      svTftText(8, 28, 1, lcPeach(), t);
    }
  } else if (svMode == SVM_GATHER) {                               // live: time, bar, counts
    int left = svRemainingSec(now);
    if (left != svShownA) {
      svShownA = left;
      char t[8];
      snprintf(t, sizeof(t), "%-3d", left);
      svTftText(8, 26, 2, lcPeach(), t);
    }
    int ok = (svReason == 0) ? 1 : 0;
    if (ok != svShownB) {
      svShownB = ok;
      lcBigPill(8, 11, 88, 11, ok ? lcGold() : lcAlert(), ok ? "COLLECTING" : "WEAK FIX", 1);
    }
    int lit = svProgressSegments(now, 14);
    if (lit != svShownC) {
      int from = 0, to = 14;
      if (svShownC >= 0) { from = (lit < svShownC) ? lit : svShownC; to = (lit < svShownC) ? svShownC : lit; }
      for (int i = from; i < to; i++) lcSeg(8 + i * 6, 44, 5, 6, lcHeat(i, 14), i < lit);
      svShownC = lit;
    }
    int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    int cnt = svN * 100 + sats;
    if (cnt != svShownD) {
      svShownD = cnt;
      char t[24];
      snprintf(t, sizeof(t), "FIX %-3d SAT %-2d", svN, sats);
      svTftText(8, 54, 1, lcLilac(), t);
    }
  }
}

// ---- Bluetooth packet (20 bytes, protocol v18), sent by Bluetooth.ino ----
// Every packet starts with the live state (bytes 0-7) and then carries one record in bytes 8-19. The records take turns, so the phone
// puts the whole survey together: 0 = live, 1 = point 1, 2 = point 2, 3 = the line between them. All numbers little-endian.
//   0 flags: bit0 screen open, bit1 GPS fix, bit2 latest fix counted, bit3 point 1 done, bit4 point 2 done, bit5 feet
//   1 mode (0 start, 1 collecting, 2 result, 3 poor fix)   2 point (1 or 2)   3 duration s   4 seconds left   5 satellites
//   6 fixes counted (a point record: that point's)   7 HDOP x10 (a point record: its mean)   8 record type
//   live: 10-11 spread now, cm (uint16)
//   point: 9 spread, dm (uint8)   10-13 latitude, 1e-7 degrees (int32)   14-17 longitude (int32)   18-19 altitude, dm (int16)
//   line: 10-13 distance, m (float)   14-15 true bearing x10 (uint16)   16-17 magnetic bearing x10 (uint16)
int svPktSlot = 0;

void svPut16(uint8_t* p, int at, int v) { p[at] = (uint8_t)(v & 0xFF); p[at + 1] = (uint8_t)((v >> 8) & 0xFF); }
void svPut32(uint8_t* p, int at, long v) { for (int i = 0; i < 4; i++) p[at + i] = (uint8_t)((v >> (8 * i)) & 0xFF); }

int svClampInt(double v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return (int)lround(v);
}

void svPacket(uint8_t* p) {
  for (int i = 0; i < 20; i++) p[i] = 0;
  if (!svStarted) return;
  p[0] = 0x01 | (wpHaveFix() ? 0x02 : 0) | ((svMode == SVM_GATHER && svReason == 0) ? 0x04 : 0) | (svHave[0] ? 0x08 : 0) | (svHave[1] ? 0x10 : 0) | (useFeet ? 0x20 : 0);
  p[1] = (uint8_t)svMode;
  p[2] = (uint8_t)svPoint;
  p[3] = (uint8_t)svDurationSec(svDurIdx);
  p[4] = (uint8_t)(svMode == SVM_GATHER ? svRemainingSec(millis()) : 0);
  p[5] = (uint8_t)(gps.satellites.isValid() ? svClampInt((double)gps.satellites.value(), 0, 255) : 0);
  // choose the record: live, then point 1, live, point 2, live, line (those that exist)
  int rec = 0;
  for (int tries = 0; tries < 6; tries++) {
    int slot = svPktSlot % 6;
    svPktSlot = (svPktSlot + 1) % 6;
    if (slot == 1 && svHave[0]) { rec = 1; break; }
    if (slot == 3 && svHave[1]) { rec = 2; break; }
    if (slot == 5 && svHave[0] && svHave[1]) { rec = 3; break; }
    if ((slot & 1) == 0) { rec = 0; break; }
  }
  p[8] = (uint8_t)rec;
  if (rec == 0) {
    p[6] = (uint8_t)(svMode == SVM_GATHER ? svClampInt(svN, 0, 255) : 0);
    p[7] = (uint8_t)(gps.hdop.isValid() ? svClampInt(gps.hdop.hdop() * 10.0, 0, 255) : 255);
    svPut16(p, 10, svClampInt(svAccSpread() * 100.0, 0, 65535));
  } else if (rec <= 2) {
    int k = rec - 1;
    p[6] = (uint8_t)svClampInt(svCountV[k], 0, 255);
    p[7] = (uint8_t)svClampInt(svHdopV[k] * 10.0, 0, 255);
    p[9] = (uint8_t)svClampInt(svSprV[k] * 10.0, 0, 255);
    svPut32(p, 10, lround(svLatV[k] * 1e7));
    svPut32(p, 14, lround(svLonV[k] * 1e7));
    svPut16(p, 18, svClampInt(svAltV[k] * 10.0, -32768, 32767));
  } else {
    float d = (float)svDistM;
    uint8_t* q = (uint8_t*)&d;
    for (int i = 0; i < 4; i++) p[10 + i] = q[i];
    svPut16(p, 14, svClampInt(svBrgTrue * 10.0, 0, 3599));
    svPut16(p, 16, svClampInt(svMagBearing(svBrgTrue, declinationNow()) * 10.0, 0, 3599));
  }
}

void svLeave() {
  if (svBeepOn) noTone(BEEPER_PIN);
  svBeepOn = false;
  svStarted = false;
  svTftReadyV = false;
  svMode = SVM_IDLE;
  svHave[0] = svHave[1] = false;
  tft.fillScreen(BLACK);
  currentState = GEO_MENU;
  menuDirty = true;
}

void Survey(int pressType) {
  unsigned long now = millis();
  if (!svStarted) {
    svStarted = true;
    svMode = SVM_IDLE;
    svPoint = 1;
    svPage = 0;
    svHave[0] = svHave[1] = false;
    svTftReadyV = false;
    svShownKey = -1;
    svMsgUntilMs = 0;
    svOledMs = svTftMs = 0;
  }
  while (Serial1.available() > 0) gps.encode(Serial1.read());       // keep the GPS data coming
  if (svBeepOn && (long)(now - svBeepOffMs) >= 0) { noTone(BEEPER_PIN); svBeepOn = false; }

  if (pressType == LONG_PRESS && lastButton == 5) { svLeave(); return; }

  bool redraw = false;
  if (pressType == LONG_PRESS && lastButton == 3 && svMode != SVM_GATHER) {          // position format, as on Navigation
    coordFormat = (svCoordFmt() + 1) % 3;
    redraw = true;
  } else if (pressType == SHORT_PRESS) {
    if (svMode == SVM_IDLE) {
      if (lastButton == 2 && svDurIdx < 2) { svDurIdx++; redraw = true; }
      else if (lastButton == 4 && svDurIdx > 0) { svDurIdx--; redraw = true; }
      else if (lastButton == 1) {
        if (wpHaveFix()) { svStartGather(1); redraw = true; }
        else { svMsgUntilMs = now + 2500UL; redraw = true; }
      }
    } else if (svMode == SVM_GATHER) {
      if (lastButton == 5) {                                       // cancel: back to where we were
        svMode = (svPoint == 2 && svHave[0]) ? SVM_RESULT : SVM_IDLE;
        svPoint = (svMode == SVM_RESULT) ? 1 : 1;
        svPage = 1;
        redraw = true;
      }
    } else if (svMode == SVM_FAIL) {
      if (lastButton == 1) { svStartGather(svPoint); redraw = true; }
      else if (lastButton == 5) {
        svMode = (svPoint == 2 && svHave[0]) ? SVM_RESULT : SVM_IDLE;
        svPoint = 1;
        svPage = 1;
        redraw = true;
      }
    } else {                                                       // SVM_RESULT
      bool finalResult = (svPoint == 2);
      if (lastButton == 4) { useFeet = !useFeet; redraw = true; }
      else if (finalResult && lastButton == 3) { svPage = (svPage + 1) % 3; redraw = true; }
      else if (lastButton == 1) {
        if (finalResult) { svMode = SVM_IDLE; svPoint = 1; svHave[0] = svHave[1] = false; }
        else svStartGather(2);
        redraw = true;
      } else if (lastButton == 5) {                                // end (with only point 1) or back to the start
        svMode = SVM_IDLE;
        svPoint = 1;
        svHave[0] = svHave[1] = false;
        redraw = true;
      }
    }
  }

  if (svMode == SVM_GATHER) svGatherStep(now);

  unsigned long oledEvery = (svMode == SVM_IDLE || svMode == SVM_GATHER) ? 250UL : 600UL;
  if (redraw || (now - svOledMs) >= oledEvery) { svOledMs = now; svDrawOled(now); }
  if (redraw || (now - svTftMs) >= 150UL) { svTftMs = now; svDrawTft(now); }
}

// ---------- Calibration ----------

// Read one magnetometer sample (if a new one is ready) with the MAG_SIGN_* fix-ups applied.
// Returns false when no new sample is available.
bool readMagAxes(float &x, float &y, float &z) {
  if (!IMU.magneticFieldAvailable()) return false;
  IMU.readMagneticField(x, y, z);
  x *= MAG_SIGN_X;
  y *= MAG_SIGN_Y;
  z *= MAG_SIGN_Z;
  return true;
}

// ---------- Vehicle compass calibration ----------
//
// In a vehicle the steel body has a magnetic field of its own that turns WITH the vehicle, so the unit sees it as a constant
// extra offset. Tumbling the unit in your hand cannot find that offset (the field moves along with the unit), so the compass
// reads wrongly and gets "stuck" on some headings. The VEHICLE calibration finds it instead from the vehicle turning: the unit
// sits where it normally rides and you drive a slow figure-8 in an open parking lot (both ways round, so the sideways
// acceleration of the turns cancels out of the estimate of "up"). The horizontal offset is the centre of the circle the
// magnetometer readings draw. It is added on top of the HAND calibration, so do the HAND calibration first (or keep what you have).
//   Navigation: short ENTER = switch HAND / VEHICLE (the title shows NAV-VEH)    long ENTER = calibrate the one that is active
// The vehicle offset is saved in flash (when the core has it) and comes back after power-off.

#if defined(__has_include)
  #if __has_include("kvstore_global_api.h")
    #include "kvstore_global_api.h"
    #ifndef VCAL_HAVE_KV
      #define VCAL_HAVE_KV 1
    #endif
  #endif
#endif

#define VCAL_KV_KEY   "/kv/magveh"
#define VCAL_MS       75000UL            // the drive lasts up to this long (ENTER ends it early, LEFT cancels)
#define VCAL_MIN_MS   25000UL            // ENTER is ignored before this
#define VCAL_MAX      800                // most samples kept (the magnetometer gives about 10 a second)

float magVehX = 0.0, magVehY = 0.0, magVehZ = 0.0;   // the vehicle offset (uT), subtracted after the HAND calibration
bool magVehicleOn = false;                           // true = the VEHICLE calibration is in use

// Save the vehicle offset and which mode is active: 14 bytes (version 1, mode, three floats)
bool vehCalSave() {
#ifdef VCAL_HAVE_KV
  uint8_t b[14];
  b[0] = 1; b[1] = magVehicleOn ? 1 : 0;
  memcpy(b + 2, &magVehX, 4); memcpy(b + 6, &magVehY, 4); memcpy(b + 10, &magVehZ, 4);
  return kv_set(VCAL_KV_KEY, b, sizeof(b), 0) == 0;
#else
  return false;
#endif
}

// Restores the vehicle offset and the mode (called by vehCalEnsureLoaded() below)
void vehCalLoad() {
#ifdef VCAL_HAVE_KV
  uint8_t b[14];
  size_t actual = 0;
  if (kv_get(VCAL_KV_KEY, b, sizeof(b), &actual) == 0 && actual == sizeof(b) && b[0] == 1) {
    magVehicleOn = (b[1] != 0);
    memcpy(&magVehX, b + 2, 4); memcpy(&magVehY, b + 6, 4); memcpy(&magVehZ, b + 10, 4);
    Serial.print(F("Vehicle compass calibration restored, mode "));
    Serial.println(magVehicleOn ? F("VEHICLE") : F("HAND"));
  }
#endif
}

// The first time the compass needs it, restore the saved vehicle offset (so no line is needed in setup())
void vehCalEnsureLoaded() {
  static bool done = false;
  if (done) return;
  done = true;
  vehCalLoad();
}

// Remove the hard-iron offset and scale out the soft-iron distortion found by calibrateMagnetometer(), then the vehicle offset
void applyMagCal(float &x, float &y, float &z) {
  x = (x - magOffX) * magScaleX;
  y = (y - magOffY) * magScaleY;
  z = (z - magOffZ) * magScaleZ;
  vehCalEnsureLoaded();
  if (magVehicleOn) { x -= magVehX; y -= magVehY; z -= magVehZ; }
}

// ---- the maths, kept free of hardware so it can be tested on a computer ----
// VCAL MATH BEGIN
// Fit a circle to the samples (a, b) in the plane across "up": returns false if there are too few or they lie in a line.
// (Kasa fit on mean-removed values.) cx, cy = the centre, r = the radius, rms = how far the points are from the circle.
bool vcalCircle(const float* a, const float* b, int n, float &cx, float &cy, float &r, float &rms) {
  if (n < 20) return false;
  double ma = 0, mb = 0;
  for (int i = 0; i < n; i++) { ma += a[i]; mb += b[i]; }
  ma /= n; mb /= n;
  double Suu = 0, Svv = 0, Suv = 0, Suuu = 0, Svvv = 0, Suvv = 0, Svuu = 0;
  for (int i = 0; i < n; i++) {
    double u = a[i] - ma, v = b[i] - mb;
    Suu += u * u; Svv += v * v; Suv += u * v;
    Suuu += u * u * u; Svvv += v * v * v; Suvv += u * v * v; Svuu += v * u * u;
  }
  double det = Suu * Svv - Suv * Suv;
  if (fabs(det) < 1e-6) return false;
  double uc = (Svv * (Suuu + Suvv) - Suv * (Svvv + Svuu)) / (2.0 * det);
  double vc = (Suu * (Svvv + Svuu) - Suv * (Suuu + Suvv)) / (2.0 * det);
  double rr = sqrt(uc * uc + vc * vc + (Suu + Svv) / n);
  double e = 0;
  for (int i = 0; i < n; i++) {
    double d = sqrt((a[i] - ma - uc) * (a[i] - ma - uc) + (b[i] - mb - vc) * (b[i] - mb - vc)) - rr;
    e += d * d;
  }
  cx = (float)(ma + uc); cy = (float)(mb + vc); r = (float)rr; rms = (float)sqrt(e / n);
  return true;
}

// How many of 12 equal slices of the circle have samples (a vehicle that has turned all the way round fills them all)
int vcalCoverage(const float* a, const float* b, int n, float cx, float cy) {
  bool hit[12] = {false};
  for (int i = 0; i < n; i++) {
    float ang = atan2f(b[i] - cy, a[i] - cx);                     // -pi .. pi
    int k = (int)floorf((ang + 3.14159265f) / (6.28318531f / 12.0f));
    if (k < 0) k = 0;
    if (k > 11) k = 11;
    hit[k] = true;
  }
  int c = 0;
  for (int k = 0; k < 12; k++) if (hit[k]) c++;
  return c;
}
// VCAL MATH END

// The drive itself. Returns true if a new offset was stored.
bool vehicleCalibrate() {
  static float mv[VCAL_MAX][3];
  int n = 0;
  double ux = 0, uy = 0, uz = 0;                                  // sum of "up" over the samples
  char left[24];

  while (getPressedButton(analogRead(A7)) != 0) delay(10);        // let go of the button that started this
  lcoCalibrating("VEH", "DRIVE A SLOW", "FIGURE-8 IN A LOT", "UNIT STAYS PUT", 0, "ENTER=END LEFT=QUIT");
  unsigned long startTime = millis(), lastShow = 0;
  bool finished = false;

  while (millis() - startTime < VCAL_MS) {
    while (Serial1.available()) gps.encode(Serial1.read());
    seisBackground();                                             // keeps imuAx..imuAz (the filtered "up") current

    float x, y, z;
    if (readMagAxes(x, y, z) && n < VCAL_MAX) {
      float cxm = x, cym = y, czm = z;
      cxm = (cxm - magOffX) * magScaleX; cym = (cym - magOffY) * magScaleY; czm = (czm - magOffZ) * magScaleZ;   // HAND calibration only
      mv[n][0] = cxm; mv[n][1] = cym; mv[n][2] = czm;
      float gx, gy, gz;
      navGetUp(gx, gy, gz);
      ux += gx; uy += gy; uz += gz;
      n++;
    }

    int b = getPressedButton(analogRead(A7));
    if (b == 5) { lcoMessage("CAL CANCELLED", "VEH", "NOTHING CHANGED", NULL, NULL, NULL, NULL); delay(1500); return false; }
    if (b == 1 && millis() - startTime >= VCAL_MIN_MS) { finished = true; break; }

    if (millis() - lastShow >= 1000) {
      lastShow = millis();
      unsigned long el = millis() - startTime;
      snprintf(left, sizeof(left), "%lus  %d SAMPLES", (unsigned long)(el / 1000), n);
      lcoCalibrating("VEH", "DRIVE A SLOW", "FIGURE-8 IN A LOT", "UNIT STAYS PUT", (int)(el * 100UL / VCAL_MS), left);
    }
    delay(5);
  }
  (void)finished;

  float ul = sqrtf((float)(ux * ux + uy * uy + uz * uz));
  if (n < 120 || ul < 0.5f * n) {
    lcoMessage("CAL FAILED", "VEH", "NOT ENOUGH DATA", "DRIVE LONGER AND", "RETRY", NULL, NULL);
    Serial.println(F("Vehicle cal failed - too few samples or no steady up direction"));
    delay(2500);
    return false;
  }
  float upx = (float)(ux / ul), upy = (float)(uy / ul), upz = (float)(uz / ul);   // mean "up", a unit vector

  // two axes across "up"
  float tx = fabsf(upx) < 0.8f ? 1.0f : 0.0f, ty = fabsf(upx) < 0.8f ? 0.0f : 1.0f, tz = 0.0f;
  float e1x = ty * upz - tz * upy, e1y = tz * upx - tx * upz, e1z = tx * upy - ty * upx;
  float l1 = sqrtf(e1x * e1x + e1y * e1y + e1z * e1z);
  e1x /= l1; e1y /= l1; e1z /= l1;
  float e2x = upy * e1z - upz * e1y, e2y = upz * e1x - upx * e1z, e2z = upx * e1y - upy * e1x;

  static float pa[VCAL_MAX], pb[VCAL_MAX];
  for (int i = 0; i < n; i++) {
    pa[i] = mv[i][0] * e1x + mv[i][1] * e1y + mv[i][2] * e1z;
    pb[i] = mv[i][0] * e2x + mv[i][1] * e2y + mv[i][2] * e2z;
  }
  float cx, cy, r, rms;
  bool ok = vcalCircle(pa, pb, n, cx, cy, r, rms);
  int cover = ok ? vcalCoverage(pa, pb, n, cx, cy) : 0;
  Serial.print(F("Vehicle cal: samples ")); Serial.print(n);
  Serial.print(F(", radius ")); Serial.print(r, 1); Serial.print(F(" uT, fit error ")); Serial.print(rms, 1);
  Serial.print(F(" uT, headings covered ")); Serial.print(cover); Serial.println(F("/12"));

  if (!ok || cover < 10 || r < 3.0f || r > 80.0f || rms > 0.3f * r) {
    char c1[24], c2[24];
    snprintf(c1, sizeof(c1), "TURNED %d OF 12", cover);
    snprintf(c2, sizeof(c2), "FIT %.0f OF %.0f UT", rms, r);
    lcoMessage("CAL FAILED", "VEH", c1, c2, "DRIVE ALL THE WAY", "ROUND, SLOWLY", NULL);
    Serial.println(F("Vehicle cal failed - previous values kept"));
    delay(3000);
    return false;
  }

  // the centre of the circle is the offset (across "up" only: the part along "up" cannot be found from a flat drive)
  magVehX = cx * e1x + cy * e2x;
  magVehY = cx * e1y + cy * e2y;
  magVehZ = cx * e1z + cy * e2z;
  magVehicleOn = true;
  bool saved = vehCalSave();
  Serial.print(F("Vehicle offset (uT): ")); Serial.print(magVehX, 2); Serial.print(F(", ")); Serial.print(magVehY, 2);
  Serial.print(F(", ")); Serial.println(magVehZ, 2);

  char l2[24], l3[24];
  snprintf(l2, sizeof(l2), "OFFSET %.0f OF %.0f", sqrtf(cx * cx + cy * cy), r);
  snprintf(l3, sizeof(l3), "COVERED %d OF 12", cover);
  lcoMessage("CALIBRATED", "VEH", "VEHICLE CAL DONE", l2, l3, saved ? "SAVED" : "UNSAVED", NULL);
  delay(2500);
  return true;
}

void calibrateMagnetometer() {
  char left[20];                                             // the OLED in the LCARS look (see LcarsOled.ino)
  snprintf(left, sizeof(left), "TIME LEFT: %lus", (unsigned long)(MAG_CAL_MS / 1000UL));
  lcoCalibrating("MAG", "TUMBLE IT SLOWLY IN", "ALL DIRECTIONS", "(FIGURE-8)", 0, left);

  float minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9, minZ = 1e9, maxZ = -1e9;
  unsigned long startTime = millis();
  unsigned long lastCountdown = 0;

  while (millis() - startTime < MAG_CAL_MS) {
    while (Serial1.available()) gps.encode(Serial1.read());   // keep the GPS buffer from overflowing

    float x, y, z;
    if (readMagAxes(x, y, z)) {
      minX = min(minX, x); maxX = max(maxX, x);
      minY = min(minY, y); maxY = max(maxY, y);
      minZ = min(minZ, z); maxZ = max(maxZ, z);
    }

    // Countdown, once a second
    if (millis() - lastCountdown >= 1000) {
      lastCountdown = millis();
      unsigned long elapsed = millis() - startTime;
      snprintf(left, sizeof(left), "TIME LEFT: %lus", elapsed < MAG_CAL_MS ? (unsigned long)((MAG_CAL_MS - elapsed) / 1000 + 1) : 0UL);
      lcoCalibrating("MAG", "TUMBLE IT SLOWLY IN", "ALL DIRECTIONS", "(FIGURE-8)", (int)(elapsed * 100UL / MAG_CAL_MS), left);
    }
    delay(5);
  }

  // Half-range on each axis. For a perfect sphere these would all be equal to the field strength.
  float rX = (maxX - minX) / 2.0;
  float rY = (maxY - minY) / 2.0;
  float rZ = (maxZ - minZ) / 2.0;

  // If any axis barely moved, the device wasn't rotated through enough orientations: keep the old values
  if (rX < 10.0 || rY < 10.0 || rZ < 10.0) {
    lcoMessage("CAL FAILED", "MAG", "ROTATE THROUGH ALL", "ORIENTATIONS AND", "RETRY", NULL, NULL);
    Serial.println(F("Mag cal failed - not enough rotation, previous values kept"));
    delay(2500);
    return;
  }

  magOffX = (maxX + minX) / 2.0;
  magOffY = (maxY + minY) / 2.0;
  magOffZ = (maxZ + minZ) / 2.0;

  float avgR = (rX + rY + rZ) / 3.0;
  magScaleX = avgR / rX;
  magScaleY = avgR / rY;
  magScaleZ = avgR / rZ;

  // Print values so they can be pasted into the sketch as permanent defaults
  Serial.println(F("--- Magnetometer calibration (paste into Tricorder0_4332.ino) ---"));
  Serial.print(F("float magOffX = "));   Serial.print(magOffX, 2);   Serial.print(F(", magOffY = "));   Serial.print(magOffY, 2);
  Serial.print(F(", magOffZ = "));       Serial.print(magOffZ, 2);   Serial.println(F(";"));
  Serial.print(F("float magScaleX = ")); Serial.print(magScaleX, 3); Serial.print(F(", magScaleY = ")); Serial.print(magScaleY, 3);
  Serial.print(F(", magScaleZ = "));     Serial.print(magScaleZ, 3); Serial.println(F(";"));
  Serial.print(F("Field strength ~ ")); Serial.print(avgR, 1); Serial.println(F(" uT"));

  char field[24];
  snprintf(field, sizeof(field), "FIELD: %.1f uT", avgR);
  lcoMessage("CALIBRATED", "MAG", "CALIBRATION DONE", field, NULL, NULL, NULL);
  delay(2000);
}

void calibrateMetalDetector() {
  float sum = 0.0;
  int count = 0;
  Serial.println("Calibrating baseline... Keep away from metal.");
  lcoCalibrating("METAL", "KEEP AWAY FROM", "METAL", NULL, 0, "SETTING BASELINE...");   // the OLED in the LCARS look (see LcarsOled.ino)

  while (count < CALIBRATION_SAMPLES) {
    if (IMU.magneticFieldAvailable()) {
      float x, y, z;
      IMU.readMagneticField(x, y, z);
      float magnitude = sqrt(x * x + y * y + z * z);
      sum += magnitude;
      count++;
      if (count % 10 == 0) lcoCalibrating("METAL", "KEEP AWAY FROM", "METAL", NULL, count * 100 / CALIBRATION_SAMPLES, "SETTING BASELINE...");
      delay(100);
    }
  }

  baselineMagnitude = sum / CALIBRATION_SAMPLES;
  Serial.print("Baseline calibrated: ");
  Serial.print(baselineMagnitude);
  Serial.println(" uT");
}

void onPDMdata() {
  int bytesAvailable = PDM.available();
  PDM.read(sampleBuffer, bytesAvailable);
  samplesRead = bytesAvailable / 2;
  audioRingPush(sampleBuffer, bytesAvailable / 2);   // NEW: queue audio for the dB meter
  shotRingPush(sampleBuffer, bytesAvailable / 2);
  micStreamPush(sampleBuffer, bytesAvailable / 2);   // live audio to the phone (only queues while streaming)

}

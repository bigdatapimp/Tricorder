// ------------- Light meter (ENV > LIGHT) ---------------
//
// Ambient light in lux (or foot-candles) from the board's APDS-9960 colour sensor, the small window on the top of the Nano 33 BLE
// Sense. The sensor reports red, green, blue and "clear" counts; the lux value is worked out the way the sensor maker describes
// in its application note DN40 (remove the infrared part, weight the colours, divide by the counts per lux for the gain and
// integration time in use). The meter picks the gain and integration time by itself (9 ranges, from direct sun to a dark room), so
// it follows the light over the whole range, at about 10 readings a second in daylight and 1 a second in the dark.
//   UP / DOWN   adjust the calibration that is selected (see below), short press fine, long press coarse
//   long RIGHT  choose what UP / DOWN adjust:  LUX (brightness factor), K OFS (colour temperature offset), K SLP (colour temperature slope)
//   long ENTER  put the selected calibration back to its starting value
//   ENTER       hold / release the reading                  RIGHT   LUX <-> FC (foot-candles)
//   LEFT        reset MIN and MAX                           long LEFT   leave
//
// COLOUR TEMPERATURE (CCT, in kelvin) comes from the blue / red ratio after the infrared part is removed (also DN40):
// K = 3810 x B'/R' + 1391, again with the constants of the related TCS3472. It suits white light (bulbs, daylight, white LEDs);
// coloured light gives meaningless numbers. To calibrate with an adjustable-temperature light: set it near the middle of its range
// (about 4000 K), choose K OFS and press UP / DOWN until the reading matches; then set it near either end (3100 or 5200 K), choose
// K SLP and adjust until it matches; go back to the middle once more. Both are kept in flash.
//
// HOW CLOSE TO A REAL LUX METER? Honestly: within a factor of about 1.5 on daylight and most white lights, off by more on coloured
// or very warm lights, and the sensor looks straight out (it is not cosine-corrected, so light from the side reads low) and sees
// colours differently from your eye. The sensor maker does not publish DN40 constants for the APDS-9960, so the ones used here are
// those of a close relative (the TCS3472). For a better match, compare with a reference meter (a good phone app, or a lux meter) in
// ordinary light and press UP or DOWN until the numbers agree; the factor is kept in flash and used from then on (CAL x1.00 is
// shown on the screens). The factor is a single number, so check it in a second kind of light as well.
//
// Needs, in the main sketch:   State enum: LIGHTMETER      loop(): case LIGHTMETER: LightMeter(pressType); break;

#include <Wire.h>        // Wire1: the Nano 33 BLE Sense's internal I2C bus, where the light sensor sits
#include <math.h>

#if defined(__has_include)
  #if __has_include("kvstore_global_api.h")
    #include "kvstore_global_api.h"
    #ifndef LUX_HAVE_KV
      #define LUX_HAVE_KV 1
    #endif
  #endif
#endif

#define LUX_KV_KEY   "/kv/luxcal"
#define LUX_I2C_ADDR 0x39
#define LUX_RANGES   9
#define LUX_DF       310.0f        // device factor and glass attenuation (DN40); TCS3472 value, see above
#define LUX_GA       1.0f
#define LUX_COEF_R   0.136f
#define LUX_COEF_G   1.0f
#define LUX_COEF_B   (-0.444f)
#define LUX_CT_COEF  3810.0f       // colour temperature: K = LUX_CT_COEF x B'/R' + LUX_CT_OFFSET (DN40, TCS3472 values)
#define LUX_CT_OFFSET 1391.0f
#define LUX_CT_PIVOT 4000.0f       // the slope calibration turns the readings about this temperature
#define LUX_KV_CCT   "/kv/cctcal"
#define LUX_CT_DEF_OFFSET 144.0f   // starting colour temperature calibration, measured against an adjustable-temperature light (3100, 4000, 5200 K)
#define LUX_CT_DEF_SLOPE  1.31f

// ---- the maths, with no hardware code (tested on a computer) ----
// LUX BEGIN
// Range table: integration steps of 2.78 ms and the analog gain. Neighbouring ranges differ by at most 4 times in sensitivity.
const uint16_t luxCycles[LUX_RANGES]  = {1, 4, 16, 36, 36, 36, 36, 144, 256};
const uint8_t  luxGainIdx[LUX_RANGES] = {0, 0, 0, 0, 1, 2, 3, 3, 3};          // 0 = 1x, 1 = 4x, 2 = 16x, 3 = 64x
const float    luxGainX[4]            = {1.0f, 4.0f, 16.0f, 64.0f};

float luxIntegrationMs(int range) { return luxCycles[range] * 2.78f; }
float luxSensitivity(int range)   { return (float)luxCycles[range] * luxGainX[luxGainIdx[range]]; }
int luxFullScale(int range) {
  long fs = (long)luxCycles[range] * 1025L;
  return (int)(fs > 65535L ? 65535L : fs);
}

// Lux from the counts of one reading (before the user's calibration factor). Negative results (a very odd spectrum) become 0.
float luxFromCounts(int range, int r, int g, int b, int c) {
  float ir = ((float)r + (float)g + (float)b - (float)c) / 2.0f;
  if (ir < 0.0f) ir = 0.0f;
  float rp = r - ir, gp = g - ir, bp = b - ir;
  float gpp = LUX_COEF_R * rp + LUX_COEF_G * gp + LUX_COEF_B * bp;
  float cpl = (luxIntegrationMs(range) * luxGainX[luxGainIdx[range]]) / (LUX_GA * LUX_DF);
  float lux = gpp / cpl;
  return lux < 0.0f ? 0.0f : lux;
}

// Which range to use for the next reading: less sensitive if the clear channel is near full scale; more sensitive if it would
// still be under 70 % of full scale after the step (so it does not hop back and forth)
int luxNextRange(int range, int clearCount) {
  int fs = luxFullScale(range);
  if (clearCount >= (int)(0.90f * fs) && range > 0) return range - 1;
  if (range < LUX_RANGES - 1) {
    float ratio = luxSensitivity(range + 1) / luxSensitivity(range);
    if ((float)clearCount * ratio < 0.70f * (float)luxFullScale(range + 1)) return range + 1;
  }
  return range;
}

// Is the reading unusable because the sensor is full even in the least sensitive range?
bool luxOverRange(int range, int clearCount) {
  return range == 0 && clearCount >= (int)(0.98f * luxFullScale(0));
}

// The value as text: 2 decimals under 1, 1 decimal under 10, none above
void luxFormat(float v, char* out, int n) {
  if (v < 0.0f) v = 0.0f;
  if (v < 1.0f) snprintf(out, n, "%.2f", v);
  else if (v < 10.0f) snprintf(out, n, "%.1f", v);
  else if (v < 1000000.0f) snprintf(out, n, "%.0f", v);
  else snprintf(out, n, "%s", "OVER");
}

// A word for the light level (lux)
const char* luxScene(float lux) {
  if (lux < 1.0f) return "DARK";
  if (lux < 50.0f) return "DIM";
  if (lux < 400.0f) return "INDOOR";
  if (lux < 2000.0f) return "BRIGHT ROOM";
  if (lux < 10000.0f) return "OVERCAST";
  if (lux < 50000.0f) return "DAYLIGHT";
  return "FULL SUN";
}

// Segments (0..14) of the bar, which is logarithmic: 0.1 lux and below = 0, 100000 lux and above = 14
int luxBarSegments(float lux) {
  if (lux <= 0.1f) return 0;
  float d = log10f(lux) + 1.0f;                       // 0 at 0.1 lux, 6 at 100000
  int s = (int)(d * 14.0f / 6.0f + 0.5f);
  if (s < 0) s = 0;
  if (s > 14) s = 14;
  return s;
}
// Colour temperature in kelvin from one reading, before the user's calibration; 0 when it cannot be worked out
// (too little light, or an odd spectrum where red or blue is not above the infrared estimate)
float luxCctRaw(int r, int g, int b, int c) {
  if (c < 40) return 0.0f;
  float ir = ((float)r + (float)g + (float)b - (float)c) / 2.0f;
  if (ir < 0.0f) ir = 0.0f;
  float rp = r - ir, bp = b - ir;
  if (rp < 8.0f || bp < 4.0f) return 0.0f;
  float k = LUX_CT_COEF * (bp / rp) + LUX_CT_OFFSET;
  if (k < 1000.0f) k = 1000.0f;
  if (k > 15000.0f) k = 15000.0f;
  return k;
}

// The calibrated value: the slope turns it about 4000 K, the offset moves it. 0 stays 0.
float luxCctApply(float raw, float offset, float slope) {
  if (raw <= 0.0f) return 0.0f;
  float k = (raw - LUX_CT_PIVOT) * slope + LUX_CT_PIVOT + offset;
  if (k < 1000.0f) k = 1000.0f;
  if (k > 15000.0f) k = 15000.0f;
  return k;
}

// A word for the colour temperature
const char* luxCctName(float k) {
  if (k <= 0.0f) return "--";
  if (k < 2500.0f) return "CANDLE";
  if (k < 3500.0f) return "WARM";
  if (k < 4500.0f) return "NEUTRAL";
  if (k < 5800.0f) return "DAYLIGHT";
  return "COOL";
}
// LUX END

// ---- the sensor ----

#define LUX_REG_ENABLE  0x80
#define LUX_REG_ATIME   0x81
#define LUX_REG_CONTROL 0x8F
#define LUX_REG_ID      0x92
#define LUX_REG_STATUS  0x93
#define LUX_REG_CDATAL  0x94

bool luxWrite(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(LUX_I2C_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

bool luxRead(uint8_t reg, uint8_t* buf, int n) {
  Wire1.beginTransmission(LUX_I2C_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)LUX_I2C_ADDR, (uint8_t)n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire1.read();
  return true;
}

// State of the meter
bool  luxStarted = false;           // the sensor has been set up
bool  luxPresent = false;           // found on the I2C bus
int   luxRange = 3;
float luxValue = 0.0f;              // smoothed lux with the calibration applied
bool  luxHave = false;              // a reading has arrived
bool  luxOver = false;
float luxMin = 1e9f, luxMax = 0.0f;
float luxUserCal = 1.0f;            // the calibration factor (UP / DOWN), saved in flash
bool  luxCalChanged = false;
float luxCctSmooth = 0.0f;          // smoothed raw colour temperature (0 = none), before the calibration
float luxCctOffset = LUX_CT_DEF_OFFSET;   // kelvin, added after the slope
float luxCctSlope = LUX_CT_DEF_SLOPE;
int   luxAdj = 0;                   // what UP / DOWN adjust: 0 lux factor, 1 colour temperature offset, 2 colour temperature slope
bool  luxHold = false;
bool  luxFc = false;                // foot-candles instead of lux
unsigned long luxPollMs = 0, luxOledMs = 0, luxTftMs = 0, luxLastDataMs = 0;
int   luxLastClear = 0;

void luxSetRange(int r) {
  if (r < 0) r = 0;
  if (r >= LUX_RANGES) r = LUX_RANGES - 1;
  luxRange = r;
  luxWrite(LUX_REG_ENABLE, 0x00);                                    // stop, so the new setting starts a fresh reading
  luxWrite(LUX_REG_ATIME, (uint8_t)(256 - luxCycles[r]));            // 256 steps is written as 0
  uint8_t ctl = 0;
  luxRead(LUX_REG_CONTROL, &ctl, 1);
  luxWrite(LUX_REG_CONTROL, (uint8_t)((ctl & 0xFC) | luxGainIdx[r]));
  luxWrite(LUX_REG_ENABLE, 0x03);                                    // power on + colour/light measurement
}

void luxSaveCal() {
#ifdef LUX_HAVE_KV
  kv_set(LUX_KV_KEY, &luxUserCal, sizeof(luxUserCal), 0);
  float cc[2] = { luxCctOffset, luxCctSlope };
  kv_set(LUX_KV_CCT, cc, sizeof(cc), 0);
#endif
  luxCalChanged = false;
}

void luxLoadCal() {
#ifdef LUX_HAVE_KV
  float v = 0.0f;
  size_t actual = 0;
  if (kv_get(LUX_KV_KEY, &v, sizeof(v), &actual) == 0 && actual == sizeof(v) && v >= 0.2f && v <= 5.0f) luxUserCal = v;
  float cc[2] = { LUX_CT_DEF_OFFSET, LUX_CT_DEF_SLOPE };
  actual = 0;
  if (kv_get(LUX_KV_CCT, cc, sizeof(cc), &actual) == 0 && actual == sizeof(cc) && cc[0] >= -1500.0f && cc[0] <= 1500.0f && cc[1] >= 0.5f && cc[1] <= 2.0f) {
    luxCctOffset = cc[0];
    luxCctSlope = cc[1];
  }
#endif
}

bool luxBegin() {
  Wire1.begin();
  uint8_t id = 0;
  luxPresent = luxRead(LUX_REG_ID, &id, 1) && (id == 0xAB || id == 0xA8);
  if (luxPresent) luxSetRange(3);
  luxStarted = true;
  luxHave = false;
  luxOver = false;
  luxMin = 1e9f;
  luxMax = 0.0f;
  luxHold = false;
  luxCctSmooth = 0.0f;
  luxAdj = 0;
  luxLastDataMs = millis();
  return luxPresent;
}

// Look for a finished reading and use it
void luxPoll() {
  if (!luxPresent) return;
  uint8_t st = 0;
  if (!luxRead(LUX_REG_STATUS, &st, 1) || !(st & 0x01)) return;       // AVALID: a new reading is ready
  uint8_t d[8];
  if (!luxRead(LUX_REG_CDATAL, d, 8)) return;
  int c = d[0] | (d[1] << 8), r = d[2] | (d[3] << 8), g = d[4] | (d[5] << 8), b = d[6] | (d[7] << 8);
  luxLastClear = c;
  luxLastDataMs = millis();
  float lux = luxFromCounts(luxRange, r, g, b, c) * luxUserCal;
  luxOver = luxOverRange(luxRange, c);
  int next = luxNextRange(luxRange, c);
  float kRaw = luxCctRaw(r, g, b, c);
  if (kRaw <= 0.0f || luxCctSmooth <= 0.0f || next != luxRange) luxCctSmooth = kRaw;
  else luxCctSmooth = 0.6f * luxCctSmooth + 0.4f * kRaw;
  if (!luxHave || next != luxRange || lux > luxValue * 1.5f || lux < luxValue * 0.67f) luxValue = lux;     // follow quickly
  else luxValue = 0.5f * luxValue + 0.5f * lux;                                                             // otherwise smooth
  luxHave = true;
  if (!luxHold) {
    if (luxValue < luxMin) luxMin = luxValue;
    if (luxValue > luxMax) luxMax = luxValue;
  }
  if (next != luxRange) luxSetRange(next);
}

float luxCct() { return luxCctApply(luxCctSmooth, luxCctOffset, luxCctSlope); }

// A value in the unit in use, as text
void luxText(float lux, char* out, int n) {
  luxFormat(luxFc ? lux / 10.764f : lux, out, n);
}

void luxDrawOled() {
  display.clearDisplay();
  lcoFrame("LIGHT", luxHold ? "HOLD" : (luxFc ? "FC" : "LUX"));
  char num[16], a[24], b[24];
  if (!luxPresent) {
    lcoBlock(18, 9, "NO LIGHT SENSOR", false);
    lcoText(2, "APDS-9960 NOT FOUND");
  } else if (!luxHave) {
    lcoBlock(18, 9, "MEASURING...", true);
  } else {
    luxText(luxValue, num, sizeof(num));
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(9, 19);
    display.print(luxOver ? "OVER" : num);
    display.setTextSize(1);
    lcoTextAt(9, 37, luxScene(luxValue), 11);
    float kelvin = luxCct();
    char kb[12];
    if (kelvin > 0.0f) snprintf(kb, sizeof(kb), "%dK", (int)((kelvin + 25.0f) / 50.0f) * 50);
    else snprintf(kb, sizeof(kb), "--K");
    lcoTextAt(84, 37, kb, 6);
    luxText(luxMin > luxMax ? 0.0f : luxMin, a, sizeof(a));
    luxText(luxMax, b, sizeof(b));
    char line[24];
    snprintf(line, sizeof(line), "MIN %s MAX %s", a, b);
    lcoTextAt(9, 46, line, 19);
    if (luxAdj == 1) snprintf(line, sizeof(line), "ADJ K OFS %+d R%d", (int)luxCctOffset, luxRange + 1);
    else if (luxAdj == 2) snprintf(line, sizeof(line), "ADJ K SLP x%.2f R%d", luxCctSlope, luxRange + 1);
    else snprintf(line, sizeof(line), "ADJ LUX x%.2f R%d", luxUserCal, luxRange + 1);
    lcoTextAt(9, 55, line, 19);
  }
  display.display();
}

uint16_t luxSceneColor(float lux) {
  if (lux < 1.0f) return lcDim(lcBlue());
  if (lux < 50.0f) return lcBlue();
  if (lux < 400.0f) return lcLilac();
  if (lux < 2000.0f) return lcOk();
  if (lux < 10000.0f) return lcGold();
  return lcOrange();
}

char luxTftSig[64];
bool luxTftReady = false;

void luxDrawTft() {
  char num[16], mx[16], sig[72], kb[12];
  luxText(luxValue, num, sizeof(num));
  luxText(luxMax, mx, sizeof(mx));
  float kelvin = luxCct();
  if (kelvin > 0.0f) snprintf(kb, sizeof(kb), "%dK", (int)((kelvin + 25.0f) / 50.0f) * 50);
  else snprintf(kb, sizeof(kb), "--K");
  snprintf(sig, sizeof(sig), "%d|%d|%s|%s|%d|%d|%d|%s", luxPresent ? 1 : 0, luxHave ? 1 : 0, num, mx, luxHold ? 1 : 0, luxFc ? 1 : 0, luxOver ? 1 : 0, kb);
  if (luxTftReady && strcmp(sig, luxTftSig) == 0) return;
  strncpy(luxTftSig, sig, sizeof(luxTftSig) - 1);
  luxTftSig[sizeof(luxTftSig) - 1] = '\0';
  if (!luxTftReady) {
    luxTftReady = true;
    lcFrame("LIGHT", true);
  }
  lcSetTag(luxHold ? "HOLD" : (luxFc ? "FC" : "LUX"));
  tft.fillRect(8, 11, 88, 53, BLACK);
  if (!luxPresent) {
    lcBigPill(8, 11, 88, 11, lcAlert(), "NO SENSOR", 1);
    return;
  }
  if (!luxHave) {
    lcBigPill(8, 11, 88, 11, lcGold(), "MEASURING", 1);
    return;
  }
  lcBigPill(8, 11, 88, 11, luxSceneColor(luxValue), luxScene(luxValue), 1);
  tft.setTextSize(2);
  tft.setTextColor(lcPeach(), BLACK);
  tft.setCursor(8, 26);
  tft.print(luxOver ? "OVER" : num);
  int lit = luxBarSegments(luxValue);
  for (int i = 0; i < 14; i++) lcSeg(8 + i * 6, 44, 5, 6, lcHeat(i, 14), i < lit);
  tft.setTextSize(1);
  tft.setTextColor(lcLilac(), BLACK);
  if (strlen(mx) <= 5) {
    tft.setCursor(8, 54);
    tft.print("MAX ");
    tft.print(mx);
  }
  tft.setTextColor(lcGold(), BLACK);
  tft.setCursor(96 - 6 * (int)strlen(kb), 54);
  tft.print(kb);
}

// The Bluetooth packet (20 bytes, protocol v16), see the protocol document
//   0 flags: bit0 a reading exists, bit1 live (the screen is open and updating), bit2 hold, bit3 over range, bit4 sensor not found, bit5 Tricorder shows foot-candles
//   1 range 0-8     2 float32 lux (calibration applied)     6 float32 MIN     10 float32 MAX     14 uint16 calibration x 1000     16 uint16 clear-channel counts     18 uint16 colour temperature in kelvin (calibrated, 0 = none)
void luxPutFloat(uint8_t* p, float v) { memcpy(p, &v, 4); }

void luxPacket(uint8_t* p) {
  unsigned long now = millis();
  bool onScreen = (currentState == LIGHTMETER) && luxStarted;
  uint8_t flags = 0;
  if (luxHave) flags |= 0x01;
  if (onScreen && luxHave && luxPresent && (now - luxLastDataMs) < 2500UL + (unsigned long)luxIntegrationMs(luxRange) * 2UL) flags |= 0x02;
  if (onScreen && luxHold) flags |= 0x04;
  if (luxHave && luxOver) flags |= 0x08;
  if (onScreen && !luxPresent) flags |= 0x10;
  if (luxFc) flags |= 0x20;
  p[0] = flags;
  p[1] = (uint8_t)luxRange;
  luxPutFloat(p + 2, luxHave ? luxValue : 0.0f);
  luxPutFloat(p + 6, (luxHave && luxMin <= luxMax) ? luxMin : 0.0f);
  luxPutFloat(p + 10, luxHave ? luxMax : 0.0f);
  float cal = luxUserCal * 1000.0f + 0.5f;
  uint16_t c = (uint16_t)(cal < 0.0f ? 0.0f : (cal > 65535.0f ? 65535.0f : cal));
  p[14] = c & 0xFF; p[15] = c >> 8;
  uint16_t clr = (uint16_t)(luxLastClear < 0 ? 0 : (luxLastClear > 65535 ? 65535 : luxLastClear));
  p[16] = clr & 0xFF; p[17] = clr >> 8;
  float kk = luxHave ? luxCct() : 0.0f;
  uint16_t kv = (uint16_t)(kk < 0.0f ? 0.0f : (kk > 65535.0f ? 65535.0f : kk + 0.5f));
  p[18] = kv & 0xFF; p[19] = kv >> 8;
}

void LightMeter(int pressType) {
  unsigned long now = millis();
  if (!luxStarted) {
    luxLoadCal();
    luxTftReady = false;
    luxBegin();
    luxPollMs = luxOledMs = luxTftMs = 0;
  }

  if (pressType == LONG_PRESS && lastButton == 5) {              // long LEFT: leave
    if (luxPresent) luxWrite(LUX_REG_ENABLE, 0x00);              // power the light sensor down
    if (luxCalChanged) luxSaveCal();
    luxStarted = false;
    luxTftReady = false;
    tft.fillScreen(BLACK);
    currentState = ENV_MENU;
    menuDirty = true;
    return;
  }

  bool redraw = false;
  if (pressType == SHORT_PRESS && lastButton == 1) { luxHold = !luxHold; redraw = true; }
  else if (pressType == SHORT_PRESS && lastButton == 3) { luxFc = !luxFc; redraw = true; }
  else if (pressType == SHORT_PRESS && lastButton == 5) { luxMin = 1e9f; luxMax = luxHave ? luxValue : 0.0f; redraw = true; }
  else if (pressType == LONG_PRESS && lastButton == 3) { luxAdj = (luxAdj + 1) % 3; redraw = true; }          // choose what UP / DOWN adjust
  else if (pressType == LONG_PRESS && lastButton == 1) {                                                        // calibration back to the start
    if (luxAdj == 0) { luxValue /= luxUserCal; luxMin /= luxUserCal; luxMax /= luxUserCal; luxUserCal = 1.0f; }
    else if (luxAdj == 1) luxCctOffset = LUX_CT_DEF_OFFSET;
    else luxCctSlope = LUX_CT_DEF_SLOPE;
    luxCalChanged = true;
    redraw = true;
  } else if ((pressType == SHORT_PRESS || pressType == LONG_PRESS) && (lastButton == 2 || lastButton == 4)) {
    bool up = (lastButton == 2);
    bool coarse = (pressType == LONG_PRESS);
    if (luxAdj == 0) {
      float f = coarse ? 1.10f : 1.02f;
      if (!up) f = 1.0f / f;
      float nv = luxUserCal * f;
      if (nv >= 0.2f && nv <= 5.0f) { luxValue *= f; luxMin *= f; luxMax *= f; luxUserCal = nv; luxCalChanged = true; }
    } else if (luxAdj == 1) {
      float nv = luxCctOffset + (up ? 1.0f : -1.0f) * (coarse ? 100.0f : 25.0f);
      if (nv >= -1500.0f && nv <= 1500.0f) { luxCctOffset = nv; luxCalChanged = true; }
    } else {
      float f = coarse ? 1.10f : 1.02f;
      if (!up) f = 1.0f / f;
      float nv = luxCctSlope * f;
      if (nv >= 0.5f && nv <= 2.0f) { luxCctSlope = nv; luxCalChanged = true; }
    }
    redraw = true;
  }

  if (!luxHold && now - luxPollMs >= 15UL) { luxPollMs = now; luxPoll(); }
  if (luxPresent && luxHave && now - luxLastDataMs > 3000UL + (unsigned long)luxIntegrationMs(luxRange) * 2UL) {
    luxSetRange(luxRange);                                       // no reading for a long while: start the sensor again
    luxLastDataMs = now;
  }

  if (redraw || now - luxOledMs >= 300UL) { luxOledMs = now; luxDrawOled(); }
  if (redraw || now - luxTftMs >= 200UL) { luxTftMs = now; luxDrawTft(); }
}

// ------------- Proximity sensor (UTIL > PROXIMITY) ---------------
//
// Detects an object in front of the board's APDS-9960 (the small window on top of the Nano 33 BLE Sense, next to the light sensor).
// The sensor sends out infrared pulses and measures how much comes back: the nearer (and lighter coloured) the object, the more
// comes back, so the reading goes up as the object comes closer. It works from about 10 cm down to touching. The distance cannot be
// given in centimetres (a dark object gives a smaller reading than a white one at the same distance), so the meter shows how close
// the object is compared with the sensor's range.
//
// When the screen opens, the meter first measures what the sensor sees with nothing in front of it (about a second, KEEP CLEAR is
// shown) and then reports only what is added to that.
//
//   Object detected:   one beep every 2 seconds, getting faster as the object gets closer; a steady tone when it is touching.
//   UP / DOWN   sensitivity 1-5 (1 = short range, 5 = longest range: 8x gain, stronger infrared pulses and more of them)       RIGHT   measure the empty reading again
//   ENTER       sound on / off                                              long LEFT   leave
//
// Needs, in the main sketch:   State enum: PROXMETER      loop(): case PROXMETER: ProxMeter(pressType); break;
// Uses the sensor helper functions of LightMeter.ino (luxRead, luxWrite). Only one of the two screens uses the sensor at a time.

#define PX_REG_ENABLE  0x80
#define PX_REG_PPULSE  0x8E
#define PX_REG_CONTROL 0x8F
#define PX_REG_CONFIG2 0x90
#define PX_REG_ID      0x92
#define PX_REG_STATUS  0x93
#define PX_REG_PDATA   0x9C

#define PX_GAP_FAR_MS   2000UL     // time between beeps when the object has only just been detected
#define PX_GAP_NEAR_MS  120UL      // and when it is almost touching
#define PX_BEEP_MS      40UL       // length of one beep
#define PX_BEEP_HZ      2400
#define PX_ZERO_SAMPLES 20

// ---- the maths, with no hardware code (tested on a computer) ----
// PX BEGIN
// The proximity gain for each sensitivity (1..5): 1x, 2x, 4x, 8x, 8x. The sensor's PGAIN field is the number written to CONTROL bits 3:2.
int pxGainField(int sens) {
  if (sens < 1) sens = 1;
  if (sens > 5) sens = 5;
  return sens > 4 ? 3 : sens - 1;
}

// Sensitivity 5 also drives the infrared LED harder (300 % boost, the LED_BOOST field of CONFIG2 bits 5:4) and sends 16 pulses instead of 8
int pxBoostField(int sens) { return sens >= 5 ? 3 : 0; }
int pxPulseReg(int sens)   { return sens >= 5 ? 0x8F : 0x87; }          // PPLEN 16 us, then the number of pulses minus 1

// The reading must rise this far above the empty reading before an object counts: 4 counts plus the empty reading's own noise
int pxThreshold(int noise) {
  if (noise < 0) noise = 0;
  if (noise > 20) noise = 20;
  return 4 + noise;
}

// Quick to follow an approaching object, slower to let go
float pxSmooth(float prev, float raw) {
  if (raw > prev) return prev + 0.6f * (raw - prev);
  return prev + 0.3f * (raw - prev);
}

float pxDelta(float smoothed, int baseline) {
  float d = smoothed - (float)baseline;
  return d < 0.0f ? 0.0f : d;
}

// Detected? Once detected it takes a fall to 60 % of the threshold to let go, so a reading on the edge does not flicker
bool pxDetect(bool was, float delta, int thr) {
  return was ? (delta >= 0.6f * (float)thr) : (delta >= (float)thr);
}

// The most the reading can rise above the empty reading (the sensor's top is 255)
float pxSpan(int baseline, int thr) {
  float span = 255.0f - (float)baseline;
  float least = (float)thr + 10.0f;
  return span < least ? least : span;
}

// 0 = at the threshold, 1 = as close as the sensor can tell. The square root spreads the beeping more evenly over the distance,
// because the reading climbs steeply in the last few centimetres.
float pxCloseness(float delta, int thr, float span) {
  float t = (delta - (float)thr) / (span - (float)thr);
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return sqrtf(t);
}

bool pxTouching(float delta, float span) {
  return delta >= 0.96f * span;
}

// Time between beeps for a closeness 0..1
unsigned long pxGapMs(float closeness) {
  if (closeness < 0.0f) closeness = 0.0f;
  if (closeness > 1.0f) closeness = 1.0f;
  float g = (float)PX_GAP_FAR_MS - closeness * (float)(PX_GAP_FAR_MS - PX_GAP_NEAR_MS);
  return (unsigned long)(g + 0.5f);
}

// Bar segments (0..14): none when nothing is detected, at least one when something is
int pxBarSegments(bool detected, float closeness) {
  if (!detected) return 0;
  int s = 1 + (int)(closeness * 13.0f + 0.5f);
  if (s < 1) s = 1;
  if (s > 14) s = 14;
  return s;
}

// The middle of n readings (n is at most 32), and the spread between the lowest and highest
int pxMedian(const int* v, int n) {
  int t[32];
  if (n <= 0) return 0;
  if (n > 32) n = 32;
  for (int i = 0; i < n; i++) {
    int x = v[i], j = i;
    while (j > 0 && t[j - 1] > x) { t[j] = t[j - 1]; j--; }
    t[j] = x;
  }
  return t[n / 2];
}

int pxSpread(const int* v, int n) {
  if (n <= 0) return 0;
  int lo = v[0], hi = v[0];
  for (int i = 1; i < n; i++) { if (v[i] < lo) lo = v[i]; if (v[i] > hi) hi = v[i]; }
  return hi - lo;
}
// PX END

// ---- the sensor and the screen ----

bool  pxStarted = false;
bool  pxPresent = false;
int   pxSens = 4;                    // 1..5, kept while the sketch runs
bool  pxSound = true;
bool  pxZeroing = false;
int   pxZeroBuf[PX_ZERO_SAMPLES];
int   pxZeroN = 0;
unsigned long pxZeroStartMs = 0;
int   pxBaseline = 0;
int   pxNoise = 0;
int   pxRaw = 0;                     // the latest reading
float pxSmoothed = 0.0f;
bool  pxDetected = false;
bool  pxBlocked = false;             // the empty reading was very high: something is on or very near the sensor
unsigned long pxPollMs = 0, pxOledMs = 0, pxTftMs = 0, pxLastDataMs = 0;
bool  pxBeepOn = false, pxSolid = false;
unsigned long pxBeepMs = 0, pxBeepOffMs = 0;
bool  pxTftReady = false;
float pxDeltaNow = 0.0f, pxCloseNow = 0.0f;   // the latest values, for the Bluetooth packet
bool  pxTouchNow = false;

void pxApplyGain() {
  uint8_t ctl = (uint8_t)(pxGainField(pxSens) << 2);              // 100 mA LED drive, the chosen proximity gain
  luxWrite(PX_REG_CONTROL, ctl);
  luxWrite(PX_REG_CONFIG2, (uint8_t)(0x01 | (pxBoostField(pxSens) << 4)));      // LED boost (bit 0 must stay set)
  luxWrite(PX_REG_PPULSE, (uint8_t)pxPulseReg(pxSens));
}

void pxStartZero() {
  pxZeroing = true;
  pxZeroN = 0;
  pxZeroStartMs = millis();
  pxDetected = false;
  pxSolid = false;
}

bool pxBegin() {
  Wire1.begin();
  uint8_t id = 0;
  pxPresent = luxRead(PX_REG_ID, &id, 1) && (id == 0xAB || id == 0xA8);
  if (pxPresent) {
    luxWrite(PX_REG_ENABLE, 0x00);
    pxApplyGain();                                                // gain, LED boost and pulses for the chosen sensitivity
    luxWrite(PX_REG_ENABLE, 0x05);                                // power on + proximity
  }
  pxStarted = true;
  pxSmoothed = 0.0f;
  pxRaw = 0;
  pxBaseline = 0;
  pxNoise = 0;
  pxBlocked = false;
  pxBeepOn = false;
  pxLastDataMs = millis();
  pxStartZero();
  return pxPresent;
}

void pxStopBeep() {
  if (pxBeepOn || pxSolid) noTone(BEEPER_PIN);
  pxBeepOn = false;
  pxSolid = false;
}

// A finished reading, if there is one
bool pxReadSample(int* out) {
  uint8_t st = 0;
  if (!luxRead(PX_REG_STATUS, &st, 1) || !(st & 0x02)) return false;      // PVALID
  uint8_t p = 0;
  if (!luxRead(PX_REG_PDATA, &p, 1)) return false;
  *out = p;
  return true;
}

void pxPoll(unsigned long now) {
  if (!pxPresent) return;
  int v;
  if (pxReadSample(&v)) {
    pxLastDataMs = now;
    pxRaw = v;
    if (pxZeroing) {
      if (pxZeroN < PX_ZERO_SAMPLES) pxZeroBuf[pxZeroN++] = v;
      bool enough = (pxZeroN >= PX_ZERO_SAMPLES);
      bool late = ((long)(now - pxZeroStartMs) > 1500L) && pxZeroN >= 5;
      if (enough || late) {
        pxBaseline = pxMedian(pxZeroBuf, pxZeroN);
        pxNoise = pxSpread(pxZeroBuf, pxZeroN);
        pxBlocked = (pxBaseline > 200);
        pxSmoothed = (float)pxBaseline;
        pxZeroing = false;
      }
    } else {
      pxSmoothed = pxSmooth(pxSmoothed, (float)v);
    }
  } else if ((long)(now - pxLastDataMs) > 2000L) {
    luxWrite(PX_REG_ENABLE, 0x00);                                // no readings for a while: start the sensor again
    luxWrite(PX_REG_ENABLE, 0x05);
    pxLastDataMs = now;
  }
  if (pxZeroing && (long)(now - pxZeroStartMs) > 4000L && pxZeroN < 5) pxStartZero();    // the sensor gave nothing: try again
}

// The beeper ticks (no delay(): the buttons stay responsive)
void pxBeeper(unsigned long now, bool detected, float closeness, bool touching) {
  if (pxBeepOn && (long)(now - pxBeepOffMs) >= 0) {
    noTone(BEEPER_PIN);
    pxBeepOn = false;
  }
  if (!pxSound || !detected || pxZeroing) {
    pxStopBeep();
    return;
  }
  if (touching) {                                                  // a steady tone
    if (!pxSolid) { pxBeepOn = false; tone(BEEPER_PIN, PX_BEEP_HZ); pxSolid = true; }
    return;
  }
  if (pxSolid) { noTone(BEEPER_PIN); pxSolid = false; }
  if (pxBeepOn) return;
  if (now - pxBeepMs >= pxGapMs(closeness)) {
    pxBeepMs = now;
    tone(BEEPER_PIN, PX_BEEP_HZ);
    pxBeepOn = true;
    pxBeepOffMs = now + PX_BEEP_MS;
  }
}

// 0 clear, 1 object, 2 touching
int pxState(bool detected, bool touching) {
  return !detected ? 0 : (touching ? 2 : 1);
}

void pxDrawOled(int state, int delta, int lit) {
  display.clearDisplay();
  lcoFrame("PROXIMITY", pxSound ? "BEEP" : "MUTE");
  char line[24];
  if (!pxPresent) {
    lcoBlock(18, 9, "NO SENSOR", false);
    lcoText(2, "APDS-9960 NOT FOUND");
  } else if (pxZeroing) {
    lcoBlock(18, 9, "KEEP CLEAR", true);
    lcoText(2, "MEASURING THE EMPTY");
    lcoText(3, "READING...");
  } else {
    static const char* const words[3] = {"CLEAR", "OBJECT", "TOUCH"};
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(9, 19);
    display.print(words[state]);
    display.setTextSize(1);
    lcoBar(9, 38, 14, lit, 6, 6, 8);
    snprintf(line, sizeof(line), "SIG %d  ZERO %d", delta, pxBaseline);
    lcoTextAt(9, 47, line, 19);
    snprintf(line, sizeof(line), pxBlocked ? "SENS %d/5 BLOCKED?" : "SENS %d/5  RT=ZERO", pxSens);
    lcoTextAt(9, 55, line, 19);
  }
  display.display();
}

// The colour screen is drawn once and then only the parts that changed are redrawn (clearing and redrawing everything made it flicker)
int pxShownMode = -1, pxShownState = -1, pxShownDelta = -1, pxShownLit = -1, pxShownSens = -1, pxShownTag = -1;

void pxDrawTft(int state, int delta, int lit) {
  int mode = !pxPresent ? 0 : (pxZeroing ? 1 : 2);
  if (!pxTftReady) {
    pxTftReady = true;
    lcFrame("PROXIMITY", false);
    pxShownMode = -1;
  }
  if (mode != pxShownMode) {                                       // a different kind of screen: start it afresh
    pxShownMode = mode;
    tft.fillRect(8, 11, 88, 53, BLACK);
    pxShownState = pxShownDelta = pxShownLit = pxShownSens = pxShownTag = -1;
    if (mode == 0) lcBigPill(8, 11, 88, 11, lcAlert(), "NO SENSOR", 1);
    else if (mode == 1) lcBigPill(8, 11, 88, 11, lcGold(), "KEEP CLEAR", 1);
  }
  if (mode != 2) return;

  if (state != pxShownState) {                                     // the status pill
    pxShownState = state;
    static const char* const words[3] = {"CLEAR", "OBJECT", "TOUCHING"};
    uint16_t col = (state == 0) ? lcOk() : (state == 1 ? lcGold() : lcAlert());
    lcBigPill(8, 11, 88, 11, col, words[state], 1);
  }
  if (delta != pxShownDelta) {                                     // the number, over the old one (padded to three digits)
    pxShownDelta = delta;
    char num[8];
    snprintf(num, sizeof(num), "%-3d", delta);
    tft.setTextSize(2);
    tft.setTextColor(lcPeach(), BLACK);
    tft.setCursor(8, 26);
    tft.print(num);
  }
  if (lit != pxShownLit) {                                         // the bar: only the segments that changed
    int from = 0, to = 14;
    if (pxShownLit >= 0) { from = (lit < pxShownLit) ? lit : pxShownLit; to = (lit < pxShownLit) ? pxShownLit : lit; }
    for (int i = from; i < to; i++) lcSeg(8 + i * 6, 44, 5, 6, lcHeat(i, 14), i < lit);
    pxShownLit = lit;
  }
  if (pxSens != pxShownSens) {
    pxShownSens = pxSens;
    char sb[12];
    snprintf(sb, sizeof(sb), "SENS %d", pxSens);
    tft.setTextSize(1);
    tft.setTextColor(lcLilac(), BLACK);
    tft.setCursor(8, 54);
    tft.print(sb);
  }
  int tagId = pxBlocked ? 2 : (pxSound ? 0 : 1);
  if (tagId != pxShownTag) {
    pxShownTag = tagId;
    static const char* const tags[3] = {"   BEEP", "   MUTE", "BLOCKED"};   // all 7 characters, so the old one is overwritten
    tft.setTextSize(1);
    tft.setTextColor(pxBlocked ? lcAlert() : lcGold(), BLACK);
    tft.setCursor(96 - 6 * 7, 54);
    tft.print(tags[tagId]);
  }
}

// The Bluetooth packet (8 bytes, protocol v17), see the protocol document. All zero while the screen is closed.
//   0 flags: bit0 sensor found, bit1 live (screen open and readings arriving), bit2 measuring the empty reading, bit3 object detected,
//            bit4 touching, bit5 sound on, bit6 sensor blocked, bit7 packet holds data (the screen is open)
//   1 sensitivity 1-5   2 latest reading   3 empty reading   4 signal above the empty reading   5 closeness 0-100   6 uint16 beep interval in ms (0 = none)
void pxPacket(uint8_t* p) {
  for (int i = 0; i < 8; i++) p[i] = 0;
  if (!pxStarted) return;
  unsigned long now = millis();
  uint8_t f = 0x80;
  if (pxPresent) f |= 0x01;
  if (pxPresent && (long)(now - pxLastDataMs) < 1500L && currentState == PROXMETER) f |= 0x02;
  if (pxZeroing) f |= 0x04;
  if (pxDetected) f |= 0x08;
  if (pxDetected && pxTouchNow) f |= 0x10;
  if (pxSound) f |= 0x20;
  if (pxBlocked) f |= 0x40;
  p[0] = f;
  p[1] = (uint8_t)pxSens;
  p[2] = (uint8_t)(pxRaw < 0 ? 0 : (pxRaw > 255 ? 255 : pxRaw));
  p[3] = (uint8_t)(pxBaseline < 0 ? 0 : (pxBaseline > 255 ? 255 : pxBaseline));
  int d = (int)(pxDeltaNow + 0.5f);
  p[4] = (uint8_t)(d < 0 ? 0 : (d > 255 ? 255 : d));
  p[5] = pxDetected ? (uint8_t)(pxCloseNow * 100.0f + 0.5f) : 0;
  unsigned long gap = (pxDetected && !pxTouchNow) ? pxGapMs(pxCloseNow) : 0UL;
  p[6] = gap & 0xFF;
  p[7] = (gap >> 8) & 0xFF;
}

void ProxMeter(int pressType) {
  unsigned long now = millis();
  if (!pxStarted) {
    pxTftReady = false;
    pxBegin();
    pxPollMs = pxOledMs = pxTftMs = 0;
    pxBeepMs = now - 5000UL;
  }

  if (pressType == LONG_PRESS && lastButton == 5) {              // long LEFT: leave
    pxStopBeep();
    if (pxPresent) luxWrite(PX_REG_ENABLE, 0x00);                // power the sensor down
    pxStarted = false;
    pxTftReady = false;
    tft.fillScreen(BLACK);
    currentState = UTIL_MENU;
    menuDirty = true;
    return;
  }

  bool redraw = false;
  if (pressType == SHORT_PRESS) {
    if (lastButton == 1) { pxSound = !pxSound; redraw = true; }
    else if (lastButton == 3) { if (pxPresent) pxStartZero(); redraw = true; }
    else if ((lastButton == 2 && pxSens < 5) || (lastButton == 4 && pxSens > 1)) {
      pxSens += (lastButton == 2) ? 1 : -1;
      if (pxPresent) { pxApplyGain(); pxStartZero(); }          // the empty reading changes with the gain
      redraw = true;
    }
  }

  if (now - pxPollMs >= 12UL) { pxPollMs = now; pxPoll(now); }

  int thr = pxThreshold(pxNoise);
  float span = pxSpan(pxBaseline, thr);
  float delta = pxDelta(pxSmoothed, pxBaseline);
  if (!pxZeroing && pxPresent) pxDetected = pxDetect(pxDetected, delta, thr);
  else pxDetected = false;
  float closeness = pxCloseness(delta, thr, span);
  bool touching = pxDetected && pxTouching(delta, span);
  pxDeltaNow = delta;
  pxCloseNow = closeness;
  pxTouchNow = touching;
  int state = pxState(pxDetected, touching);
  int lit = pxBarSegments(pxDetected, closeness);

  if (pxDetected && !pxBeepOn && !pxSolid && now - pxBeepMs > 5000UL) pxBeepMs = now - 5000UL;    // the first beep comes at once
  pxBeeper(now, pxDetected, closeness, touching);

  if (redraw || now - pxOledMs >= 200UL) { pxOledMs = now; pxDrawOled(state, (int)(delta + 0.5f), lit); }
  if (redraw || now - pxTftMs >= 150UL) { pxTftMs = now; pxDrawTft(state, (int)(delta + 0.5f), lit); }
}

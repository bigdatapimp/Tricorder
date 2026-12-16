// ------------- Bluetooth scanner (COMMS > BT SCAN) ---------------
//
// Lists the Bluetooth Low Energy devices around you (phones, watches, earbuds, trackers, beacons, sensors...) with their signal
// strength, strongest first. A device that is not heard for 20 seconds drops off the list.
//   UP / DOWN   move through the list        ENTER   TRACK the selected device       RIGHT   clear the list
//   TRACK       the signal strength as a big number and a bar, and the beeper ticks faster the closer you get: walk towards
//               the beeps to find a hidden device.   RIGHT = beeper on / off     LEFT = back to the list
//   long LEFT   leave (from either view)
//
// What it can and cannot tell you:
//  - Many devices (most phones and trackers) hide their name and change their address every few minutes for privacy, so they show
//    as the end of their address and may appear again as a "new" device. That is the device protecting you, not a fault.
//  - The signal strength (RSSI, in dBm: -40 is very close, -90 is far) is a rough guide: walls, your body and the way the device
//    is held change it by 10 dB or more. Use it to find your way towards something, not to measure a distance.
//  - Only devices that advertise are seen. A phone that is connected to something else usually stops advertising.
//
// While this screen is open the Tricorder stops advertising to phones (the radio is scanning), so a phone cannot connect until you
// leave; a phone that is already connected stays connected, but then the scan may not start ("SCAN FAILED"). Leaving the screen
// restores the advertising. The first time it opens it starts the Bluetooth stack, as switching Bluetooth on does.
//
// Needs, in the main sketch:   State enum: BTSCAN     loop(): case BTSCAN: BtScan(pressType); break;

#define BTS_MAX        24          // devices kept
#define BTS_AGE_MS     20000UL     // dropped after this long without being heard
#define BTS_LOST_MS    3000UL      // the tracked device shows LOST after this long
#define BTS_PER_PASS   6           // advertisements read per pass of loop(), so the buttons stay responsive
#define BTS_ROWS       5           // rows of the OLED list

// ---- the list and the maths, with no hardware code (tested on a computer) ----
// BTS BEGIN
char btsAddr[BTS_MAX][18];
char btsName[BTS_MAX][17];
char btsSvc[BTS_MAX][9];           // the first advertised service, as text ("180F" or the start of a long one)
float btsRssi[BTS_MAX];            // smoothed
int btsPeak[BTS_MAX];              // strongest single reading
unsigned long btsSeen[BTS_MAX];    // millis() when last heard
unsigned int btsHits[BTS_MAX];     // advertisements heard
int btsCount = 0;
int btsOrder[BTS_MAX];             // list positions -> entries, strongest first (re-sorted about once a second)

// Add or update a device. Returns its entry, or -1 if the address is empty.
int btsUpdate(const char* addr, int rssi, const char* name, const char* svc, unsigned long now) {
  if (addr == NULL || addr[0] == '\0') return -1;
  int e = -1;
  for (int i = 0; i < btsCount; i++) {
    if (strcmp(btsAddr[i], addr) == 0) { e = i; break; }
  }
  if (e < 0) {
    if (btsCount < BTS_MAX) {
      e = btsCount++;
    } else {                                           // full: replace the one heard longest ago
      e = 0;
      for (int i = 1; i < btsCount; i++) if (btsSeen[i] < btsSeen[e]) e = i;
    }
    strncpy(btsAddr[e], addr, 17); btsAddr[e][17] = '\0';
    btsName[e][0] = '\0';
    btsSvc[e][0] = '\0';
    btsRssi[e] = (float)rssi;
    btsPeak[e] = rssi;
    btsHits[e] = 0;
  } else {
    btsRssi[e] = btsRssi[e] * 0.6f + (float)rssi * 0.4f;
    if (rssi > btsPeak[e]) btsPeak[e] = rssi;
  }
  if (name != NULL && name[0] != '\0') {                // the name often comes in a second advertisement: keep it
    int n = 0;
    for (int i = 0; name[i] != '\0' && n < 16; i++) {
      char c = name[i];
      btsName[e][n++] = (c >= 32 && c < 127) ? c : '?';
    }
    btsName[e][n] = '\0';
  }
  if (svc != NULL && svc[0] != '\0' && btsSvc[e][0] == '\0') {
    strncpy(btsSvc[e], svc, 8); btsSvc[e][8] = '\0';
  }
  btsSeen[e] = now;
  if (btsHits[e] < 65535) btsHits[e]++;
  return e;
}

// Remove the entries not heard for BTS_AGE_MS (except 'keepAddr', the one being tracked). Returns how many were removed.
int btsAge(unsigned long now, const char* keepAddr) {
  int removed = 0;
  int i = 0;
  while (i < btsCount) {
    bool keep = (keepAddr != NULL && keepAddr[0] != '\0' && strcmp(btsAddr[i], keepAddr) == 0);
    if (!keep && (long)(now - btsSeen[i]) > (long)BTS_AGE_MS) {   // signed: an entry updated a moment after 'now' was read is not old
      int last = btsCount - 1;
      if (i != last) {
        strcpy(btsAddr[i], btsAddr[last]); strcpy(btsName[i], btsName[last]); strcpy(btsSvc[i], btsSvc[last]);
        btsRssi[i] = btsRssi[last]; btsPeak[i] = btsPeak[last]; btsSeen[i] = btsSeen[last]; btsHits[i] = btsHits[last];
      }
      btsCount--;
      removed++;
    } else {
      i++;
    }
  }
  return removed;
}

// Sort btsOrder by signal, strongest first (ties: the first heard stays first)
void btsSort() {
  for (int i = 0; i < btsCount; i++) btsOrder[i] = i;
  for (int i = 1; i < btsCount; i++) {
    int v = btsOrder[i];
    int j = i - 1;
    while (j >= 0 && btsRssi[btsOrder[j]] < btsRssi[v]) { btsOrder[j + 1] = btsOrder[j]; j--; }
    btsOrder[j + 1] = v;
  }
}

int btsFind(const char* addr) {
  if (addr == NULL || addr[0] == '\0') return -1;
  for (int i = 0; i < btsCount; i++) if (strcmp(btsAddr[i], addr) == 0) return i;
  return -1;
}

// How far, in rough words, from a smoothed signal strength
const char* btsBucket(int rssi) {
  if (rssi >= -45) return "TOUCHING";
  if (rssi >= -60) return "NEAR";
  if (rssi >= -75) return "MIDDLE";
  if (rssi >= -88) return "FAR";
  return "VERY FAR";
}

// Segments (0..14) of the signal bar: -100 dBm and below = 0, -40 dBm and above = 14
int btsBarSegments(int rssi) {
  int s = (int)((rssi + 100) * 14 / 60);
  if (s < 0) s = 0;
  if (s > 14) s = 14;
  return s;
}

// Milliseconds between two beeps of the tracker: 1500 when far, 110 when touching. The curve is squared, so the beeps stay slow
// until the signal is fairly strong and only then speed up. 'shiftDb' (-20..+20, UP / DOWN on the tracker) moves the whole curve:
// +5 beeps as if the signal were 5 dB stronger.
unsigned long btsBeepGapMs(int rssi, int shiftDb) {
  int r = rssi + shiftDb;
  if (r < -90) r = -90;
  if (r > -40) r = -40;
  long t1000 = (long)(r + 90) * 1000L / 50L;                   // 0..1000
  long q = t1000 * t1000 / 1000L;                              // squared, 0..1000
  return (unsigned long)(1500L - q * 1390L / 1000L);
}

// A few well-known Bluetooth service numbers, as words (the text is the service as the library gives it, "180f")
const char* btsServiceName(const char* svc) {
  if (svc == NULL || svc[0] == '\0') return "";
  char u[5];
  int n = 0;
  for (; n < 4 && svc[n] != '\0'; n++) u[n] = (svc[n] >= 'a' && svc[n] <= 'z') ? svc[n] - 32 : svc[n];
  u[n] = '\0';
  if (strlen(svc) != 4) return "";
  if (!strcmp(u, "180D")) return "HEART RATE";
  if (!strcmp(u, "180F")) return "BATTERY";
  if (!strcmp(u, "180A")) return "DEVICE INFO";
  if (!strcmp(u, "1812")) return "KEYBOARD/MOUSE";
  if (!strcmp(u, "181A")) return "ENVIRONMENT";
  if (!strcmp(u, "1809")) return "THERMOMETER";
  if (!strcmp(u, "1810")) return "BLOOD PRESSURE";
  if (!strcmp(u, "1816")) return "CYCLING";
  if (!strcmp(u, "1814")) return "RUNNING";
  if (!strcmp(u, "1826")) return "FITNESS";
  if (!strcmp(u, "1800")) return "GENERIC";
  if (!strcmp(u, "FEAA")) return "EDDYSTONE";
  return "";
}
// BTS END

// ---- the screen ----

#define BTM_LIST  0
#define BTM_TRACK 1

int btsMode = BTM_LIST;
int btsCursor = 0;                  // position in the list
char btsTrackAddr[18];              // the device being tracked
bool btsScanning = false;           // the scan is running
bool btsFailed = false;
bool btsScanDup = false;           // the running scan reports every broadcast (tracking only)
bool btsSound = true;               // the tracker beeps
int btsShift = 0;                   // tracker sensitivity in dB (-20..+20)
int btsFailTries = 0;               // scan starts that were refused in a row
unsigned long btsRestartMs = 0;     // when the scan was last started
bool btsAdvPaused = false;          // we stopped the advertising and must restore it
int btsSortedCount = -1;            // how many entries the last sort covered
unsigned long btsSortMs = 0, btsOledMs = 0, btsTftMs = 0, btsBeepMs = 0, btsBeepOffMs = 0;
bool btsBeepOn = false;
int btsTftMode = -1;
char btsTftSig[72];

// One try at starting the scan. 'duplicates' = every advertisement is reported, so the signal keeps updating. The library keeps
// every device it has heard until the scan stops, and phones that change their address often would fill its memory, so the scan is
// restarted every few seconds to empty it. A refused start is tried again every second, and only reported after 4 tries in a row.
bool btsTryScan(bool duplicates) {
  btsScanDup = duplicates;
  if (BLE.scan(duplicates)) { btsScanning = true; btsFailTries = 0; btsFailed = false; return true; }
  btsScanning = false;
  if (++btsFailTries >= 10) btsFailed = true;
  return false;
}

// After a stop, let the radio finish what it was sending (a scan that reports every broadcast leaves a lot of it queued)
void btsSettle(bool afterDuplicates) {
  unsigned long t = millis();
  unsigned long ms = afterDuplicates ? 80UL : 10UL;              // only that kind of scan leaves much queued
  while (millis() - t < ms) BLE.poll();
}

// Start the screen's scan (the Bluetooth stack is started if it has not been yet)
void btsStart() {
  btsFailed = false;
  btsScanning = false;
  btsFailTries = 0;
  if (!bleBegin()) { btsFailed = true; return; }
  if (!BLE.connected() && bleEnabled && !btsAdvPaused) { BLE.stopAdvertise(); btsAdvPaused = true; }
  BLE.stopScan();                                                // in case an earlier scan is still running
  btsSettle(false);
  btsTryScan(false);                                             // the list: each device once per start, so the Tricorder stays quick
  btsRestartMs = millis();
}

// Stop and start the scan again: the library forgets what it heard
void btsRestartScan(bool duplicates) {
  BLE.stopScan();
  btsScanning = false;
  btsSettle(btsScanDup);                                         // let the radio settle before the next start
  btsTryScan(duplicates);
  btsRestartMs = millis();
}

void btsStop() {
  if (btsBeepOn) { noTone(BEEPER_PIN); btsBeepOn = false; }
  BLE.stopScan();
  btsScanning = false;
  if (btsAdvPaused) {
    btsAdvPaused = false;
    if (bleEnabled && !BLE.connected()) BLE.advertise();        // the phone can connect again
  }
}

// Read what the radio has heard (a few at a time)
void btsPoll() {
  if (!btsScanning) return;
  if (!bleEnabled) BLE.poll();                                   // bleUpdate() polls when Bluetooth is on
  unsigned long t0 = millis();
  for (int k = 0; k < BTS_PER_PASS * 4 && millis() - t0 < 8UL; k++) {   // empty what the radio has heard, but never hold the buttons up
    BLEDevice d = BLE.available();
    if (!d) break;
    char addr[20];
    String a = d.address();
    a.toUpperCase();
    a.toCharArray(addr, sizeof(addr));
    char name[20] = "";
    if (d.hasLocalName()) d.localName().toCharArray(name, sizeof(name));
    char svc[10] = "";
    if (d.advertisedServiceUuidCount() > 0) d.advertisedServiceUuid(0).toCharArray(svc, sizeof(svc));
    btsUpdate(addr, d.rssi(), name, svc, millis());
  }
}

// The name shown in the list: the device's own, or the end of its address
void btsLabel(int e, char* out, int n) {
  if (btsName[e][0] != '\0') snprintf(out, n, "%s", btsName[e]);
  else {
    int len = (int)strlen(btsAddr[e]);
    snprintf(out, n, "%s", btsAddr[e] + (len > 11 ? len - 11 : 0));
  }
}

void btsClamp() {
  if (btsCursor >= btsCount) btsCursor = btsCount - 1;
  if (btsCursor < 0) btsCursor = 0;
}

void btsDrawOled() {
  display.clearDisplay();
  char tag[8];
  if (btsMode == BTM_TRACK) { if (btsSound) snprintf(tag, sizeof(tag), "SND%+d", btsShift); else snprintf(tag, sizeof(tag), "MUTE"); }
  else snprintf(tag, sizeof(tag), "%d", btsCount);
  lcoFrame("BT SCAN", tag);

  if (btsFailed) {
    lcoBlock(18, 9, "SCAN FAILED", false);
    lcoText(2, "DISCONNECT THE PHONE");
    lcoText(3, "AND OPEN AGAIN");
  } else if (btsMode == BTM_TRACK) {
    int e = btsFind(btsTrackAddr);
    if (e < 0) {
      lcoBlock(18, 9, "NOT FOUND", false);
    } else {
      char line[24];
      btsLabel(e, line, sizeof(line));
      lcoBlock(18, 9, line, true);
      lcoText(1, btsAddr[e]);
      bool lost = (long)(millis() - btsSeen[e]) > (long)BTS_LOST_MS;
      if (lost) snprintf(line, sizeof(line), "LOST  PEAK %d", btsPeak[e]);
      else snprintf(line, sizeof(line), "%d dBm  PEAK %d", (int)lroundf(btsRssi[e]), btsPeak[e]);
      lcoText(2, line);
      snprintf(line, sizeof(line), "%s  HEARD %u", lost ? "-" : btsBucket((int)lroundf(btsRssi[e])), (unsigned)btsHits[e]);
      lcoText(3, line);
      const char* w = btsServiceName(btsSvc[e]);
      if (w[0] != '\0') snprintf(line, sizeof(line), "SVC %s", w);
      else if (btsSvc[e][0] != '\0') snprintf(line, sizeof(line), "SVC %s", btsSvc[e]);
      else snprintf(line, sizeof(line), "NO SERVICE SHOWN");
      lcoText(4, line);
    }
  } else if (btsCount == 0) {
    lcoBlock(18, 9, "SCANNING...", true);
    lcoText(1, "NOTHING HEARD YET");
    lcoText(3, "ENTER=TRACK RT=CLEAR");
  } else {
    int top = (btsCursor < BTS_ROWS) ? 0 : btsCursor - (BTS_ROWS - 1);
    for (int r = 0; r < BTS_ROWS; r++) {
      int pos = top + r;
      if (pos >= btsCount) break;
      int e = btsOrder[pos];
      char name[20], line[24];
      btsLabel(e, name, sizeof(name));
      snprintf(line, sizeof(line), "%-12.12s %4d", name, (int)lroundf(btsRssi[e]));
      if (pos == btsCursor) lcoPill(9, lcoRowY(r), 118, 8, line);
      else lcoTextAt(9 + 3, lcoRowY(r), line, 18);
    }
  }
  display.display();
}

// The colour screen
void btsDrawTft() {
  int e = -1;
  if (btsMode == BTM_TRACK) e = btsFind(btsTrackAddr);
  else if (btsCount > 0) e = btsOrder[btsCursor];

  char name[20] = "";
  int rssi = -100;
  bool lost = false;
  if (e >= 0) {
    btsLabel(e, name, sizeof(name));
    rssi = (int)lroundf(btsRssi[e]);
    lost = (long)(millis() - btsSeen[e]) > (long)BTS_LOST_MS && btsMode == BTM_TRACK;
  }
  char sig[64];
  snprintf(sig, sizeof(sig), "%d|%s|%d|%d|%d|%d|%d|%d|%d", btsMode, name, e >= 0 ? rssi : 999, btsCount, lost ? 1 : 0, btsSound ? 1 : 0, btsFailed ? 1 : 0, btsScanning ? 1 : 0, btsShift);
  if (btsTftMode == btsMode && strcmp(sig, btsTftSig) == 0) return;
  strncpy(btsTftSig, sig, sizeof(btsTftSig) - 1);
  btsTftSig[sizeof(btsTftSig) - 1] = '\0';

  if (btsTftMode != btsMode) {                                   // another view: draw the frame again
    btsTftMode = btsMode;
    lcFrame("BT SCAN", true);
    lcSetTag(btsMode == BTM_TRACK ? "TRK" : "LIST");
  }
  tft.fillRect(8, 11, 88, 53, BLACK);

  if (btsFailed) {
    lcBigPill(8, 11, 88, 11, lcAlert(), "SCAN FAILED", 1);
    tft.setTextSize(1);
    tft.setTextColor(lcLilac(), BLACK);
    tft.setCursor(8, 28);
    tft.print("PHONE CONNECTED?");
    return;
  }
  if (e < 0) {
    lcBigPill(8, 11, 88, 11, lcGold(), btsMode == BTM_TRACK ? "NOT FOUND" : "SCANNING", 1);
    return;
  }

  char shown[16];
  strncpy(shown, name, 14);
  shown[14] = '\0';
  lcBigPill(8, 11, 88, 11, btsMode == BTM_TRACK ? lcOk() : lcBlue(), shown, 1);

  // the signal: number, bar
  tft.setTextColor(lost ? lcDim(lcPeach()) : lcPeach(), BLACK);
  char num[12];
  if (btsMode == BTM_TRACK) {
    tft.setTextSize(2);
    snprintf(num, sizeof(num), lost ? "---" : "%d", rssi);
    tft.setCursor(8, 26);
    tft.print(num);
    tft.setTextSize(1);
    tft.setTextColor(lcLilac(), BLACK);
    tft.setCursor(8 + 12 * (int)strlen(num) + 4, 33);
    tft.print("dBm");
    char sens[8];
    snprintf(sens, sizeof(sens), "S%+d", btsShift);                    // sensitivity: UP / DOWN
    tft.setCursor(72, 33);
    tft.print(sens);
  } else {
    tft.setTextSize(1);
    snprintf(num, sizeof(num), "%d dBm", rssi);
    tft.setCursor(8, 28);
    tft.print(num);
  }
  int lit = lost ? 0 : btsBarSegments(rssi);
  int barY = (btsMode == BTM_TRACK) ? 44 : 38;
  int barH = (btsMode == BTM_TRACK) ? 8 : 6;
  for (int i = 0; i < 14; i++) lcSeg(8 + i * 6, barY, 5, barH, lcHeat(i, 14), i < lit);

  if (btsMode == BTM_TRACK) {
    lcPill(8, 56, 30, btsSound ? lcOk() : lcDim(lcBlue()), btsSound ? "SND" : "MUTE");
    lcPill(42, 56, 54, lcLilac(), lost ? "LOST" : btsBucket(rssi));
  } else {
    lcPill(8, 48, 54, lcLilac(), btsBucket(rssi));
    char cnt[12];
    snprintf(cnt, sizeof(cnt), "%d DEV", btsCount);
    tft.setTextSize(1);
    tft.setTextColor(lcPeach(), BLACK);
    tft.setCursor(66, 48);
    tft.print(cnt);
    tft.setTextColor(lcLilac(), BLACK);
    tft.setCursor(8, 57);
    tft.print("ENTER:TRACK");
  }
}

// The beeper ticks while tracking (no delay(): the buttons stay responsive)
void btsBeeper(unsigned long now) {
  if (btsBeepOn && (long)(now - btsBeepOffMs) >= 0) {
    noTone(BEEPER_PIN);
    btsBeepOn = false;
  }
  if (btsMode != BTM_TRACK || !btsSound || btsBeepOn) return;
  int e = btsFind(btsTrackAddr);
  if (e < 0 || (long)(now - btsSeen[e]) > (long)BTS_LOST_MS) return;
  unsigned long gap = btsBeepGapMs((int)lroundf(btsRssi[e]), btsShift);
  if (now - btsBeepMs >= gap) {
    btsBeepMs = now;
    tone(BEEPER_PIN, 1800);
    btsBeepOn = true;
    btsBeepOffMs = now + 35UL;
  }
}

void BtScan(int pressType) {
  static bool started = false;
  unsigned long now = millis();
  if (!started) {
    started = true;
    btsMode = BTM_LIST;
    btsCursor = 0;
    btsCount = 0;
    btsTrackAddr[0] = '\0';
    btsTftMode = -1;
    btsTftSig[0] = '\0';
    btsSortMs = btsOledMs = btsTftMs = 0;
    btsSortedCount = -1;
    lcoBlockScreen("BT SCAN", NULL, "STARTING...", true);       // the first start of the Bluetooth stack takes a moment
    btsStart();
  }

  if (pressType == LONG_PRESS && lastButton == 5) {              // long LEFT: leave
    btsStop();
    started = false;
    tft.fillScreen(BLACK);
    currentState = COMMS_MENU;
    menuDirty = true;
    return;
  }

  if (pressType == SHORT_PRESS) {
    if (btsMode == BTM_LIST) {
      if (lastButton == 2 && btsCount > 0) { btsCursor = (btsCursor - 1 + btsCount) % btsCount; btsOledMs = 0; }
      else if (lastButton == 4 && btsCount > 0) { btsCursor = (btsCursor + 1) % btsCount; btsOledMs = 0; }
      else if (lastButton == 1 && btsCount > 0 && !btsFailed) {           // track the selected device
        strncpy(btsTrackAddr, btsAddr[btsOrder[btsCursor]], 17);
        btsTrackAddr[17] = '\0';
        btsMode = BTM_TRACK;
        btsBeepMs = 0;
        btsOledMs = 0;
      } else if (lastButton == 3) {                                       // clear the list
        btsCount = 0;
        btsCursor = 0;
        btsOledMs = 0;
      }
    } else {
      if (lastButton == 5) { btsMode = BTM_LIST; btsOledMs = 0; if (btsBeepOn) { noTone(BEEPER_PIN); btsBeepOn = false; } }
      else if (lastButton == 2 && btsShift < 20) { btsShift += 5; btsOledMs = 0; }                 // more sensitive: beeps sooner
      else if (lastButton == 4 && btsShift > -20) { btsShift -= 5; btsOledMs = 0; }                // less sensitive
      else if (lastButton == 3) { btsSound = !btsSound; btsOledMs = 0; if (!btsSound && btsBeepOn) { noTone(BEEPER_PIN); btsBeepOn = false; } }
    }
  }

  // the scan: restarted every few seconds so the library's memory stays small; a refused start is tried again every second
  bool wantDup = (btsMode == BTM_TRACK);                        // every broadcast only while tracking: it is what makes the signal quick, and what loads the Tricorder
  if (btsScanning) {
    unsigned long every = wantDup ? 8000UL : 4000UL;
    if (wantDup != btsScanDup || now - btsRestartMs >= every) btsRestartScan(wantDup);
  } else if (now - btsRestartMs >= 1000UL && bleStarted) {
    btsRestartScan(wantDup);
  }

  btsPoll();
  if (btsScanning && btsAge(now, btsMode == BTM_TRACK ? btsTrackAddr : NULL) > 0) btsOledMs = 0;

  // the list is re-sorted about once a second, and the cursor stays on the same device
  if (now - btsSortMs >= 1000UL || btsSortMs == 0 || btsCount != btsSortedCount) {
    btsSortMs = now;
    btsSortedCount = btsCount;
    char keep[18] = "";
    if (btsCount > 0 && btsCursor < btsCount) strncpy(keep, btsAddr[btsOrder[btsCursor]], 17);
    keep[17] = '\0';
    btsSort();
    if (keep[0] != '\0') {
      for (int p = 0; p < btsCount; p++) if (strcmp(btsAddr[btsOrder[p]], keep) == 0) { btsCursor = p; break; }
    }
    btsClamp();
  }

  btsBeeper(now);

  // the OLED takes about 25 ms to send: in the list it is redrawn twice a second (at once when a button was pressed)
  unsigned long oledEvery = (btsMode == BTM_TRACK) ? 250UL : 500UL;
  if (now - btsOledMs >= oledEvery) { btsOledMs = now; btsDrawOled(); }
  if (now - btsTftMs >= 400UL) { btsTftMs = now; btsDrawTft(); }
}

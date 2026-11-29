// ------------- Time Zone Selection ---------------
//
// Lets you pick the local time zone used by the GPS clock, with automatic daylight saving: the US zones first, then the rest of
// the world from west to east.
//   UP / DOWN = move     LEFT / RIGHT = jump 5 zones     ENTER = select this zone     LEFT (long) = exit
// The GPS clock on the colour TFT stays visible while you do this, so you see the change straight away.
//
// Remembering the choice across power-off:
//   If this core provides mbed's flash key-value store (kvstore_global_api.h), the choice is saved there
//   automatically and the screen says "Saved". If not (or if the save fails) the screen says "Not saved":
//   the zone still changes, but returns to TZ_DEFAULT_INDEX after a reboot. Change TZ_DEFAULT_INDEX
//   below to make a zone permanent that way.
//
// Needs one line in setup():   tzLoad();     and the GPS clock in Helpers.ino to call tzToLocal().

#if defined(__has_include)
  #if __has_include("kvstore_global_api.h")
    #include "kvstore_global_api.h"
    #define TZ_HAVE_KV 1
  #endif
#endif

#define TZ_COUNT          56
#define TZ_DEFAULT_INDEX  1                 // 0=Eastern 1=Central 2=Mountain 3=Arizona 4=Pacific 5=Alaska 6=Hawaii (7 on: see tzZones below)
#define TZ_LIB_COUNT      7                 // the zones that use the Timezone library
#define TZ_KV_KEY         "/kv/tz_index"
#define TZ_LIST_ROWS      5                 // rows of the list visible on the OLED at once

// US daylight saving: starts 2nd Sunday in March 02:00, ends 1st Sunday in November 02:00 (local time).
// Offsets are minutes from UTC.
TimeChangeRule tzRuleEDT = {"EDT", Second, Sun, Mar, 2, -240};
TimeChangeRule tzRuleEST = {"EST", First,  Sun, Nov, 2, -300};
TimeChangeRule tzRuleCDT = {"CDT", Second, Sun, Mar, 2, -300};   // (same values as the old US_Central rules in the main file)
TimeChangeRule tzRuleCST = {"CST", First,  Sun, Nov, 2, -360};
TimeChangeRule tzRuleMDT = {"MDT", Second, Sun, Mar, 2, -360};
TimeChangeRule tzRuleMST = {"MST", First,  Sun, Nov, 2, -420};
TimeChangeRule tzRulePDT = {"PDT", Second, Sun, Mar, 2, -420};
TimeChangeRule tzRulePST = {"PST", First,  Sun, Nov, 2, -480};
TimeChangeRule tzRuleAKDT = {"AKDT", Second, Sun, Mar, 2, -480};
TimeChangeRule tzRuleAKST = {"AKST", First,  Sun, Nov, 2, -540};
TimeChangeRule tzRuleAZST = {"MST", First, Sun, Nov, 2, -420};   // Arizona: MST all year (no DST)
TimeChangeRule tzRuleHST  = {"HST", First, Sun, Nov, 2, -600};   // Hawaii: HST all year (no DST)

Timezone tzEastern(tzRuleEDT, tzRuleEST);
Timezone tzCentral(tzRuleCDT, tzRuleCST);
Timezone tzMountain(tzRuleMDT, tzRuleMST);
Timezone tzArizona(tzRuleAZST);
Timezone tzPacific(tzRulePDT, tzRulePST);
Timezone tzAlaska(tzRuleAKDT, tzRuleAKST);
Timezone tzHawaii(tzRuleHST);

// Same order as the first 7 zones in tzZones below and as TZ_DEFAULT_INDEX
Timezone* const tzTable[TZ_LIB_COUNT] = {&tzEastern, &tzCentral, &tzMountain, &tzArizona, &tzPacific, &tzAlaska, &tzHawaii};

// ---- the zones from number 7 on: a table, and the daylight saving rules worked out here ----
// (The first 7 zones, the US ones, use the Timezone library above, as they always did. The rest do not need it: each zone is a
// standard offset, the names it shows, and one of the rules below. The rules were checked against the time zone database
// (tzdata 2026e) for every zone, year after year, to the second.)
//
// A rule says when daylight saving starts and ends, in a month: the last 'dow' of the month (TZK_LAST) or the first 'dow' on
// or after 'day' (TZK_ON_OR_AFTER; Sunday on or after the 1st is the first Sunday). The time is in minutes from midnight and
// is either UTC ('u') or the zone's standard time (nothing is given in "wall clock" time, so there is no guessing which
// side of the change it is on). dow: 0 = Sunday ... 6 = Saturday. A start later in the year than the end is a southern
// hemisphere zone, whose daylight saving runs over the new year.
#define TZK_LAST         0
#define TZK_ON_OR_AFTER  1
struct TzRule {
  uint8_t save;                                   // minutes of daylight saving
  uint8_t sMonth, sKind, sDow, sDay; int16_t sMin; uint8_t sUtc;     // the start
  uint8_t eMonth, eKind, eDow, eDay; int16_t eMin; uint8_t eUtc;     // the end
};
#define TZR_NONE     0
#define TZR_US       1       // second Sunday of March 02:00 to first Sunday of November 02:00 (Atlantic Canada, Newfoundland, Aleutian)
#define TZR_EU       2       // last Sunday of March to last Sunday of October, both at 01:00 UTC (UK, Europe, Azores, Greenland)
#define TZR_AU       3       // first Sunday of October to first Sunday of April, 02:00 standard time (Australia, Norfolk Island)
#define TZR_LH       4       // the same, but half an hour of daylight saving (Lord Howe Island); it ends at 01:30 standard time
#define TZR_NZ       5       // last Sunday of September to first Sunday of April, 02:00 standard time
#define TZR_CHATHAM  6       // the same days as New Zealand, at 02:45 standard time
#define TZR_CHILE    7       // first Sunday on or after 2 September 04:00 UTC to first Sunday on or after 2 April 03:00 UTC
#define TZR_ISRAEL   8       // the Friday before the last Sunday of March 02:00 to the last Sunday of October 02:00 daylight time
#define TZR_EGYPT    9       // last Friday of April 00:00 to the last Thursday of October at the end of the day (daylight time)
#define TZR_CUBA     10      // second Sunday of March 00:00 to first Sunday of November 00:00 (standard time)
#define TZR_LIB      255     // one of the first 7 zones: uses the Timezone library
const TzRule tzRules[] = {
  {0},                                                                                    // TZR_NONE
  {60,  3, TZK_ON_OR_AFTER, 0, 8, 120, 0,   11, TZK_ON_OR_AFTER, 0, 1, 60, 0},            // TZR_US
  {60,  3, TZK_LAST, 0, 0, 60, 1,           10, TZK_LAST, 0, 0, 60, 1},                   // TZR_EU
  {60,  10, TZK_ON_OR_AFTER, 0, 1, 120, 0,  4, TZK_ON_OR_AFTER, 0, 1, 120, 0},            // TZR_AU
  {30,  10, TZK_ON_OR_AFTER, 0, 1, 120, 0,  4, TZK_ON_OR_AFTER, 0, 1, 90, 0},             // TZR_LH
  {60,  9, TZK_LAST, 0, 0, 120, 0,          4, TZK_ON_OR_AFTER, 0, 1, 120, 0},            // TZR_NZ
  {60,  9, TZK_LAST, 0, 0, 165, 0,          4, TZK_ON_OR_AFTER, 0, 1, 165, 0},            // TZR_CHATHAM
  {60,  9, TZK_ON_OR_AFTER, 0, 2, 240, 1,   4, TZK_ON_OR_AFTER, 0, 2, 180, 1},            // TZR_CHILE
  {60,  3, TZK_ON_OR_AFTER, 5, 23, 120, 0,  10, TZK_LAST, 0, 0, 60, 0},                   // TZR_ISRAEL
  {60,  4, TZK_LAST, 5, 0, 0, 0,            10, TZK_LAST, 4, 0, 1380, 0},                 // TZR_EGYPT
  {60,  3, TZK_ON_OR_AFTER, 0, 8, 0, 0,     11, TZK_ON_OR_AFTER, 0, 1, 0, 0},             // TZR_CUBA
};

// name on the OLED (16 characters at most), name on the colour screen (14), the labels for standard and daylight saving
// time (4 each, shown beside the local clock), the standard offset in minutes east of UTC, and the rule
struct TzZone {
  const char* name;
  const char* panel;
  const char* stdAbbr;
  const char* dstAbbr;
  int16_t stdMin;
  uint8_t rule;
};
// The first 7 are the US zones, in the order they have always had (so a saved choice and the phone's list keep working), then the
// Aleutian Islands, then the rest of the world from west to east
const TzZone tzZones[TZ_COUNT] = {
  {"Eastern", "EASTERN", "", "", 0, TZR_LIB},   // 0
  {"Central", "CENTRAL", "", "", 0, TZR_LIB},   // 1
  {"Mountain", "MOUNTAIN", "", "", 0, TZR_LIB},   // 2
  {"Arizona (no DST)", "ARIZONA", "", "", 0, TZR_LIB},   // 3
  {"Pacific", "PACIFIC", "", "", 0, TZR_LIB},   // 4
  {"Alaska", "ALASKA", "", "", 0, TZR_LIB},   // 5
  {"Hawaii (no DST)", "HAWAII", "", "", 0, TZR_LIB},   // 6
  {"Aleutian (US)", "ALEUTIAN", "HST", "HDT", -600, TZR_US},   // 7
  {"-12 Baker Is.", "-12 BAKER IS", "-12", "-12", -720, TZR_NONE},   // 8
  {"-11 Am. Samoa", "-11 AM SAMOA", "SST", "SST", -660, TZR_NONE},   // 9
  {"-9:30 Marquesas", "-9:30 MARQ.", "MART", "MART", -570, TZR_NONE},   // 10
  {"-6 Mexico/C.Am.", "-6 MEXICO", "CST", "CST", -360, TZR_NONE},   // 11
  {"-5 Bogota/Lima", "-5 BOGOTA", "-05", "-05", -300, TZR_NONE},   // 12
  {"-5 Havana", "-5 HAVANA", "CST", "CDT", -300, TZR_CUBA},   // 13
  {"-4 Atlantic", "-4 ATLANTIC", "AST", "ADT", -240, TZR_US},   // 14
  {"-4 Caracas/PR", "-4 CARACAS", "-04", "-04", -240, TZR_NONE},   // 15
  {"-4 Santiago", "-4 SANTIAGO", "-04", "-03", -240, TZR_CHILE},   // 16
  {"-3:30 St Johns", "-3:30 ST JOHNS", "NST", "NDT", -210, TZR_US},   // 17
  {"-3 Brasilia/B.A.", "-3 BRASILIA", "-03", "-03", -180, TZR_NONE},   // 18
  {"-2 Mid-Atlantic", "-2 MID-ATL", "-02", "-02", -120, TZR_NONE},   // 19
  {"-2 Greenland", "-2 GREENLAND", "-02", "-01", -120, TZR_EU},   // 20
  {"-1 Azores", "-1 AZORES", "-01", "+00", -60, TZR_EU},   // 21
  {"-1 Cape Verde", "-1 CAPE VERDE", "-01", "-01", -60, TZR_NONE},   // 22
  {"0 UTC/Reykjavik", "0 UTC", "UTC", "UTC", 0, TZR_NONE},   // 23
  {"0 London/Dublin", "0 LONDON", "GMT", "BST", 0, TZR_EU},   // 24
  {"+1 Central Eur.", "+1 CENTRAL EU", "CET", "CEST", 60, TZR_EU},   // 25
  {"+1 W. Africa", "+1 W AFRICA", "WAT", "WAT", 60, TZR_NONE},   // 26
  {"+2 Eastern Eur.", "+2 EASTERN EU", "EET", "EEST", 120, TZR_EU},   // 27
  {"+2 Cairo", "+2 CAIRO", "EET", "EEST", 120, TZR_EGYPT},   // 28
  {"+2 S. Africa", "+2 S AFRICA", "SAST", "SAST", 120, TZR_NONE},   // 29
  {"+2 Israel", "+2 ISRAEL", "IST", "IDT", 120, TZR_ISRAEL},   // 30
  {"+3 Moscow/Arabia", "+3 MOSCOW", "+03", "+03", 180, TZR_NONE},   // 31
  {"+3:30 Tehran", "+3:30 TEHRAN", "IRST", "IRST", 210, TZR_NONE},   // 32
  {"+4 Dubai/Baku", "+4 DUBAI", "+04", "+04", 240, TZR_NONE},   // 33
  {"+4:30 Kabul", "+4:30 KABUL", "AFT", "AFT", 270, TZR_NONE},   // 34
  {"+5 Pakistan", "+5 PAKISTAN", "PKT", "PKT", 300, TZR_NONE},   // 35
  {"+5:30 India", "+5:30 INDIA", "IST", "IST", 330, TZR_NONE},   // 36
  {"+5:45 Nepal", "+5:45 NEPAL", "NPT", "NPT", 345, TZR_NONE},   // 37
  {"+6 Dhaka", "+6 DHAKA", "+06", "+06", 360, TZR_NONE},   // 38
  {"+6:30 Yangon", "+6:30 YANGON", "MMT", "MMT", 390, TZR_NONE},   // 39
  {"+7 Bangkok/Jkt", "+7 BANGKOK", "+07", "+07", 420, TZR_NONE},   // 40
  {"+8 China/Sing.", "+8 CHINA", "+08", "+08", 480, TZR_NONE},   // 41
  {"+8:45 Eucla", "+8:45 EUCLA", "CWST", "CWST", 525, TZR_NONE},   // 42
  {"+9 Tokyo/Seoul", "+9 TOKYO", "+09", "+09", 540, TZR_NONE},   // 43
  {"+9:30 Darwin", "+9:30 DARWIN", "ACST", "ACST", 570, TZR_NONE},   // 44
  {"+9:30 Adelaide", "+9:30 ADELAIDE", "ACST", "ACDT", 570, TZR_AU},   // 45
  {"+10 Brisbane", "+10 BRISBANE", "AEST", "AEST", 600, TZR_NONE},   // 46
  {"+10 Sydney", "+10 SYDNEY", "AEST", "AEDT", 600, TZR_AU},   // 47
  {"+10:30 Lord Howe", "+10:30 L.HOWE", "LHST", "LHDT", 630, TZR_LH},   // 48
  {"+11 Solomon Is.", "+11 SOLOMON", "+11", "+11", 660, TZR_NONE},   // 49
  {"+11 Norfolk Is.", "+11 NORFOLK", "NFT", "NFDT", 660, TZR_AU},   // 50
  {"+12 Auckland", "+12 AUCKLAND", "NZST", "NZDT", 720, TZR_NZ},   // 51
  {"+12 Fiji", "+12 FIJI", "+12", "+12", 720, TZR_NONE},   // 52
  {"+12:45 Chatham", "+12:45 CHATHAM", "CHST", "CHDT", 765, TZR_CHATHAM},   // 53
  {"+13 Tonga/Samoa", "+13 TONGA", "+13", "+13", 780, TZR_NONE},   // 54
  {"+14 Kiritimati", "+14 KIRITIMATI", "+14", "+14", 840, TZR_NONE},   // 55
};

// Days since 1970-01-01 for a date (a day count that works for any year)
long tzDays(int y, int m, int d) {
  y -= (m <= 2) ? 1 : 0;
  long era = (y >= 0 ? y : y - 399) / 400;
  long yoe = y - era * 400;
  long doy = (153L * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097L + doe - 719468L;
}

// The year that a day count (days since 1970-01-01) falls in
int tzYearOfDays(long days) {
  long z = days + 719468L;
  long era = (z >= 0 ? z : z - 146096) / 146097;
  long doe = z - era * 146097;
  long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  long mp = (5 * doy + 2) / 153;
  int m = (int)(mp < 10 ? mp + 3 : mp - 9);
  return (int)(yoe + era * 400) + (m <= 2 ? 1 : 0);
}

int tzWeekday(long days) { return (int)(((days % 7) + 11) % 7); }       // 0 = Sunday (1970-01-01 was a Thursday)

int tzDaysInMonth(int y, int m) {
  static const uint8_t n[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) return 29;
  return n[m - 1];
}

// The moment (seconds since 1970 UTC) of one change of a rule in a year
int64_t tzChange(int year, int month, uint8_t kind, uint8_t dow, uint8_t day, int16_t minutes, uint8_t isUtc, int stdMin) {
  int d;
  if (kind == TZK_LAST) {
    d = tzDaysInMonth(year, month);
    d -= (tzWeekday(tzDays(year, month, d)) - dow + 7) % 7;
  } else {
    d = day + (dow - tzWeekday(tzDays(year, month, day)) + 7) % 7;
  }
  int64_t t = (int64_t)tzDays(year, month, d) * 86400 + (int64_t)minutes * 60;
  if (!isUtc) t -= (int64_t)stdMin * 60;
  return t;
}

// The offset from UTC in minutes of a zone from number 7 on (its number in tzZones), at a moment in UTC; 'dst' says whether it is
// daylight saving time. (It takes the number and not the zone itself because the Arduino IDE puts a prototype of every function
// at the top of the sketch, before the TzZone type exists, so a function must not take a TzZone as a parameter.)
int tzOffsetMinutes(int zoneIndex, int64_t utc, bool* dst) {
  const TzZone& z = tzZones[zoneIndex];
  bool on = false;
  if (z.rule != TZR_NONE && z.rule != TZR_LIB) {
    const TzRule& r = tzRules[z.rule];
    int64_t lt = utc + (int64_t)z.stdMin * 60;                                  // standard time, in seconds
    long localDays = (long)(lt >= 0 ? lt / 86400 : -((-lt + 86399) / 86400));
    int year = tzYearOfDays(localDays);
    int64_t s = tzChange(year, r.sMonth, r.sKind, r.sDow, r.sDay, r.sMin, r.sUtc, z.stdMin);
    int64_t e = tzChange(year, r.eMonth, r.eKind, r.eDow, r.eDay, r.eMin, r.eUtc, z.stdMin);
    on = (s < e) ? (utc >= s && utc < e) : (utc >= s || utc < e);
    if (on) { if (dst != NULL) *dst = true; return z.stdMin + r.save; }
  }
  if (dst != NULL) *dst = false;
  return z.stdMin;
}


int tzIndex = TZ_DEFAULT_INDEX;   // zone currently in use
bool tzSavedOk = false;           // true if the zone in use came from flash or was saved there (false: it is lost at power-off)

// UTC -> local time for the selected zone. 'abbrev' (optional) receives e.g. "CDT" or "CST".
time_t tzToLocal(time_t utc, const char** abbrev) {
  if (tzIndex >= TZ_LIB_COUNT) {
    bool dst = false;
    int minutes = tzOffsetMinutes(tzIndex, (int64_t)utc, &dst);
    if (abbrev != NULL) *abbrev = dst ? tzZones[tzIndex].dstAbbr : tzZones[tzIndex].stdAbbr;
    return (time_t)((int64_t)utc + (int64_t)minutes * 60);
  }
  TimeChangeRule* tcr = NULL;
  time_t local = tzTable[tzIndex]->toLocal(utc, &tcr);
  if (abbrev != NULL) *abbrev = (tcr != NULL) ? tcr->abbrev : "";
  return local;
}

// Save the selected zone. Returns true only if it really was stored.
bool tzSave() {
#ifdef TZ_HAVE_KV
  uint8_t v = (uint8_t)tzIndex;
  int r = kv_set(TZ_KV_KEY, &v, sizeof(v), 0);
  if (r != 0) {
    Serial.print(F("Time zone save failed, code "));
    Serial.println(r);
    tzSavedOk = false;
    return false;
  }
  tzSavedOk = true;
  return true;
#else
  tzSavedOk = false;
  return false;
#endif
}

// Call once from setup(): restores the saved zone if there is one, otherwise keeps TZ_DEFAULT_INDEX
void tzLoad() {
  tzIndex = TZ_DEFAULT_INDEX;
#ifdef TZ_HAVE_KV
  uint8_t v = 0;
  size_t actual = 0;
  int r = kv_get(TZ_KV_KEY, &v, sizeof(v), &actual);
  if (r == 0 && actual == sizeof(v) && v < TZ_COUNT) {
    tzIndex = v;
    tzSavedOk = true;
    Serial.print(F("Time zone restored: "));
    Serial.println(tzZones[tzIndex].name);
  } else {
    Serial.println(F("No saved time zone, using default"));
  }
#else
  Serial.println(F("Time zone saving not available on this core, using default"));
#endif
}

// The zone in use and whether it will survive a power-off: sent to the phone in the Device packet (Bluetooth.ino)
uint8_t tzIndexForPhone() { return (uint8_t)tzIndex; }
bool tzSavedForPhone() { return tzSavedOk; }

// The phone chose a zone (Remote.ino): use it and try to save it, exactly as ENTER does on the Time Zone screen.
// False if there is no such zone.
bool tzApplyFromPhone(int index) {
  if (index < 0 || index >= TZ_COUNT) return false;
  tzIndex = index;
  bool saved = tzSave();
  Serial.print(F("Time zone set from the phone: "));
  Serial.print(tzZones[tzIndex].name);
  Serial.println(saved ? F(" (saved)") : F(" (this session only)"));
  invalidateClockCache();                          // repaint the TFT clock with the new zone label
  return true;
}

// What the colour screen shows in the Time Zone screen (the menu panel in Helpers.ino): short names, which zone is
// highlighted by the cursor and which one is in use
int tzPanelCursor = 0;                             // set by TimeZoneSetup on every pass
int tzCursorForPanel() { return tzPanelCursor; }
int tzCountForPanel() { return TZ_COUNT; }
const char* tzPanelName(int i) {
  return (i >= 0 && i < TZ_COUNT) ? tzZones[i].panel : "";
}
bool tzInUseForPanel(int i) { return i == tzIndex; }

// The OLED (LCARS look, see LcarsOled.ino): the zone list with the cursor as a solid block and * on the zone in use; the tag says
// whether the last save worked
void tzDrawOled(int cursor, int inUse, bool hasMessage, bool savedFlag) {
  display.clearDisplay();                                  // (LCARS look, see LcarsOled.ino)
  lcoFrame("TIME ZONE", hasMessage ? (savedFlag ? "SAVED" : "UNSAVED") : NULL);

  // Scrolling window of TZ_LIST_ROWS rows that always contains the cursor
  int first = cursor - (TZ_LIST_ROWS - 1) / 2;
  if (first < 0) first = 0;
  if (first > TZ_COUNT - TZ_LIST_ROWS) first = TZ_COUNT - TZ_LIST_ROWS;

  display.setTextSize(1);
  for (int r = 0; r < TZ_LIST_ROWS; r++) {
    int i = first + r;
    int y = lcoRowY(r);
    if (i == cursor) display.fillRoundRect(9, y, 118, 8, 3, SSD1306_WHITE);   // the cursor: a solid block
    else             display.drawRoundRect(9, y, 118, 8, 3, SSD1306_WHITE);
    display.setTextColor(i == cursor ? SSD1306_BLACK : SSD1306_WHITE);
    display.setCursor(9 + 6, y);
    display.print(tzZones[i].name);
    if (i == inUse) {                                    // * marks the zone currently in use
      display.setCursor(9 + 108, y);
      display.print("*");
    }
  }
  display.display();
}

void TimeZoneSetup(int pressType) {
  static bool initialized = false;
  static bool dirty = true;
  static int cursor = 0;
  static unsigned long messageUntil = 0;
  static bool messageSaved = false;

  // --- Exit ---
  if (pressType == LONG_PRESS && lastButton == 5) {
    initialized = false;
    messageUntil = 0;
    currentState = SYS_MENU;
    return;
  }

  // --- First pass after entering: start with the cursor on the zone in use ---
  if (!initialized) {
    initialized = true;
    cursor = tzIndex;
    dirty = true;
    messageUntil = 0;
  }

  // --- Buttons ---
  if (pressType == SHORT_PRESS) {
    if (lastButton == 2) {                         // Up
      cursor = (cursor - 1 + TZ_COUNT) % TZ_COUNT;
      dirty = true;
    } else if (lastButton == 4) {                  // Down
      cursor = (cursor + 1) % TZ_COUNT;
      dirty = true;
    } else if (lastButton == 3) {                  // Right: 5 zones further on (the list is long)
      cursor = (cursor + 5) % TZ_COUNT;
      dirty = true;
    } else if (lastButton == 5) {                  // Left: 5 zones back (a long press of Left leaves the screen)
      cursor = (cursor - 5 + TZ_COUNT) % TZ_COUNT;
      dirty = true;
    } else if (lastButton == 1) {                  // Enter: use this zone
      tzIndex = cursor;
      messageSaved = tzSave();
      if (!messageSaved) {
        Serial.print(F("Time zone set for this session only. To keep it, set TZ_DEFAULT_INDEX to "));
        Serial.println(tzIndex);
      }
      invalidateClockCache();                      // repaint the TFT clock with the new zone label
      messageUntil = millis() + 2000;
      dirty = true;
    }
  }

  // Take the "Saved" message away after two seconds
  if (messageUntil != 0 && millis() > messageUntil) {
    messageUntil = 0;
    dirty = true;
  }

  // --- OLED: only when something changed ---
  if (dirty) {
    dirty = false;
    tzDrawOled(cursor, tzIndex, messageUntil != 0, messageSaved);
  }

  tzPanelCursor = cursor;
  displayGPSClock();   // TFT keeps showing the live clock in the active zone
}

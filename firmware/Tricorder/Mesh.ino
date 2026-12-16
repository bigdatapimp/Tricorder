// ------------- Mesh messages (COMMS > MESH) ---------------
//
// Sends and receives short text messages through a Meshtastic node (for example the Heltec Wireless Tracker) wired to the Tricorder.
//
// WIRING (3.3 V logic on both sides):   Nano D4 (TX) -> node serial RX pin      Nano D5 (RX) <- node serial TX pin      GND to GND
// NODE SETTINGS (Serial module):        enabled, mode PROTO, baud 9600, echo off, rxd/txd = the two pins wired above.
// PROTO mode is the node's own client protocol (the one the phone apps use), which lets the Tricorder choose the channel. At power-on the
// Tricorder asks the node for its configuration (a few seconds, longer on a busy mesh; the Mesh screen says NODE LINK until that is done),
// then it sends on channel MESH_CHANNEL_INDEX and shows the messages that arrive on it. The channel numbers are the order of the channels
// on the node: 0 is the primary (LongFast), 1 the first secondary (ATAK). To use the older TEXTMSG mode (primary channel only) set MESH_USE_PROTO 0
// and the node's serial mode to TEXTMSG.
//
// The Tricorder listens all the time, on every screen (meshBackground(), called from bleUpdate() in Bluetooth.ino). The last 8
// messages are kept in RAM (they are lost at power-off). A new message gives two short beeps, and the screen shows how many are unread.
//
// BUTTONS
//   Home screen:  ENTER = send a message     RIGHT = read the messages     long LEFT = leave
//   Reading:      UP = older, DOWN = newer     RIGHT = next page of a long message     LEFT = back
//   Send list:    UP / DOWN choose, ENTER sends it (the canned messages, MY POSITION with altitude, speed and course, ATMO READING
//                 with temperature, humidity, dew point and pressure as set on the Atmospheric screen), TYPE TEXT opens the editor
//   Typing:       UP / DOWN change the letter     RIGHT = add it to the message     LEFT = delete the last letter (back out when empty)
//                 ENTER = send     long LEFT = cancel
//
// Needs, in the main sketch:   State enum: MESH      loop(): case MESH: Mesh(pressType); break;

#define MESH_BAUD        9600
#define MESH_USE_PROTO   1          // 1 = talk to the node in PROTO mode, so the channel can be chosen (needed for a secondary channel)
                                    // 0 = the older TEXTMSG mode (the node sends everything on its primary channel; lines in, lines out)
#define MESH_CHANNEL_INDEX 1        // PROTO mode: the node's channel number to send on and to listen to: 0 = the primary channel,
                                    // 1 = the first secondary channel (ATAK), 2 = the next one, ...
#define MESH_RX_ONLY_OUR_CHANNEL 1  // PROTO mode: 1 = only show messages that came in on MESH_CHANNEL_INDEX, 0 = show every channel
#define MESH_FRAME_MAX   300        // the longest packet from the node that is read (the config dump has longer ones: those are skipped)
#define MESH_NAMES       24         // sender names remembered (the node tells us its node list when we connect)
#define MESH_TEXT_LEN    100        // longest message kept (longer lines are cut)
#define MESH_NAME_LEN    12         // longest sender name kept
#define MESH_INBOX       8          // messages kept
#define MESH_TYPED_MAX   60         // longest message typed on the Tricorder
#define MESH_SEND_GAP_MS 3000UL     // at least this long between sends (the mesh has its own rate limits)
#define MESH_BEEP_HZ     1800

// ---- the maths and the text (no hardware code; tested on a computer) ----
// MESH BEGIN
const char meshChars[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,!?-/:@";

int meshCharCount() { return (int)sizeof(meshChars) - 1; }
int meshCharNext(int i) { return (i + 1) % meshCharCount(); }
int meshCharPrev(int i) { return (i + meshCharCount() - 1) % meshCharCount(); }

// Collects the characters from the node into lines. Returns true when a line is complete (and not empty).
char meshRx[MESH_TEXT_LEN + MESH_NAME_LEN + 8];
int  meshRxLen = 0;

bool meshLineFeed(char c) {
  if (c == '\n' || c == '\r') {
    if (meshRxLen == 0) return false;
    meshRx[meshRxLen] = '\0';
    meshRxLen = 0;
    return true;
  }
  if ((unsigned char)c < 32 || (unsigned char)c > 126) c = '?';
  if (meshRxLen < (int)sizeof(meshRx) - 1) meshRx[meshRxLen++] = c;
  return false;
}

// The messages received, newest at meshHead - 1
char meshFrom[MESH_INBOX][MESH_NAME_LEN + 1];
char meshBody[MESH_INBOX][MESH_TEXT_LEN + 1];
int  meshHead = 0, meshCount = 0, meshUnread = 0;
unsigned long meshTotal = 0;      // messages received since power-on

// "Name: text" -> name and text. A line without the colon is all text. A name in <angle brackets> loses them.
void meshSplit(const char* line, char* name, size_t nn, char* text, size_t nt) {
  name[0] = '\0';
  const char* p = line;
  const char* colon = NULL;
  for (int i = 0; i < MESH_NAME_LEN + 3 && p[i]; i++) {
    if (p[i] == ':' && p[i + 1] == ' ') { colon = p + i; break; }
  }
  if (colon) {
    const char* s = line;
    size_t len = (size_t)(colon - line);
    if (len >= 2 && s[0] == '<' && s[len - 1] == '>') { s++; len -= 2; }
    if (len >= nn) len = nn - 1;
    memcpy(name, s, len);
    name[len] = '\0';
    p = colon + 2;
  }
  strncpy(text, p, nt - 1);
  text[nt - 1] = '\0';
}

void meshInboxAddParts(const char* name, const char* text) {
  strncpy(meshFrom[meshHead], name, sizeof(meshFrom[0]) - 1);
  meshFrom[meshHead][sizeof(meshFrom[0]) - 1] = '\0';
  strncpy(meshBody[meshHead], text, sizeof(meshBody[0]) - 1);
  meshBody[meshHead][sizeof(meshBody[0]) - 1] = '\0';
  meshHead = (meshHead + 1) % MESH_INBOX;
  if (meshCount < MESH_INBOX) meshCount++;
  if (meshUnread < MESH_INBOX) meshUnread++;
  meshTotal++;
}

void meshInboxAdd(const char* line) {
  meshSplit(line, meshFrom[meshHead], sizeof(meshFrom[0]), meshBody[meshHead], sizeof(meshBody[0]));
  meshHead = (meshHead + 1) % MESH_INBOX;
  if (meshCount < MESH_INBOX) meshCount++;
  if (meshUnread < MESH_INBOX) meshUnread++;
  meshTotal++;
}

// Message number pos, 0 = newest. Returns false if there is none.
bool meshInboxGet(int pos, const char** name, const char** text) {
  if (pos < 0 || pos >= meshCount) return false;
  int idx = (meshHead - 1 - pos + 2 * MESH_INBOX) % MESH_INBOX;
  *name = meshFrom[idx];
  *text = meshBody[idx];
  return true;
}

// Cuts text into lines of at most width characters at the spaces (a word longer than the width is broken). At most maxLines lines of
// width characters each are stored in out (row length rowLen). Returns the number of lines.
int meshWrap(const char* text, int width, char out[][24], int maxLines) {
  int n = 0, i = 0, len = (int)strlen(text);
  if (width > 22) width = 22;
  while (i < len && n < maxLines) {
    int take = len - i;
    if (take > width) {
      take = width;
      int cut = take;
      while (cut > 0 && text[i + cut] != ' ') cut--;       // the break is before a space if there is one
      if (cut > 0) take = cut;
    }
    memcpy(out[n], text + i, take);
    out[n][take] = '\0';
    n++;
    i += take;
    while (i < len && text[i] == ' ') i++;
  }
  return n;
}

// "TRICORDER POS 36.60512,-121.90000 ALT 645ft SPD 3.2MPH CRS 270T": the altitude, speed and course are left out when not known
// (the course also when hardly moving, because a GPS course is only meaningful while moving). Course is true, not magnetic.
void meshPositionText(double lat, double lon, bool altOk, double altM, bool feet, bool spdOk, double spd, const char* spdUnit,
                      bool crsOk, double crs, char* out, size_t n) {
  snprintf(out, n, "TRICORDER POS %.5f,%.5f", lat, lon);
  size_t len = strlen(out);
  if (altOk && len < n) {
    if (feet) snprintf(out + len, n - len, " ALT %ldft", lround(altM * 3.28084));
    else      snprintf(out + len, n - len, " ALT %ldm", lround(altM));
    len = strlen(out);
  }
  if (spdOk && len < n) {
    snprintf(out + len, n - len, " SPD %.1f%s", spd, spdUnit);
    len = strlen(out);
  }
  if (crsOk && len < n) {
    int c = (int)lround(crs) % 360;
    if (c < 0) c += 360;
    snprintf(out + len, n - len, " CRS %03dT", c);
  }
}

// "TRICORDER ATMO 72.5F H45% DP51.2F P30.12inHg": the reading of the Atmospheric screen, in the units chosen there. A value that is
// not known is left out.
void meshAtmoText(double temp, char tempUnit, bool humOk, double hum, bool dewOk, double dew, bool pressOk, double press,
                  const char* pressUnit, char* out, size_t n) {
  snprintf(out, n, "TRICORDER ATMO %.1f%c", temp, tempUnit);
  size_t len = strlen(out);
  if (humOk && len < n) { snprintf(out + len, n - len, " H%.0f%%", hum); len = strlen(out); }
  if (dewOk && len < n) { snprintf(out + len, n - len, " DP%.1f%c", dew, tempUnit); len = strlen(out); }
  if (pressOk && len < n) snprintf(out + len, n - len, " P%.2f%s", press, pressUnit);
}

// A message goes to the phone as "name, a zero byte, text" in pieces of 13 bytes
int meshChunkCount(const char* name, const char* text) {
  int len = (int)strlen(name) + 1 + (int)strlen(text);
  return (len + 12) / 13;
}

void meshChunkFill(const char* name, const char* text, int chunk, uint8_t* out) {
  int nl = (int)strlen(name), tl = (int)strlen(text);
  int total = nl + 1 + tl;
  for (int i = 0; i < 13; i++) {
    int at = chunk * 13 + i;
    uint8_t b = 0;
    if (at < nl) b = (uint8_t)name[at];
    else if (at == nl) b = 0;
    else if (at < total) b = (uint8_t)text[at - nl - 1];
    out[i] = b;
  }
}

// A message typed on the phone arrives in pieces of up to 17 characters. Returns 0 = still waiting for pieces, 1 = a whole message is in out,
// 2 = the pieces were wrong (start again).
char meshPhoneBuf[MESH_TYPED_MAX + 1];
int  meshPhoneLen = 0, meshPhoneNext = 0;

int meshPhoneChunk(const uint8_t* d, int n, char* out, size_t outSize) {
  if (n < 4) return 2;
  int idx = d[1], total = d[2];
  if (total < 1 || total > 4 || idx >= total) { meshPhoneNext = 0; return 2; }
  if (idx == 0) { meshPhoneLen = 0; meshPhoneNext = 0; }
  if (idx != meshPhoneNext) { meshPhoneNext = 0; return 2; }
  for (int i = 3; i < n && i < 20; i++) {
    if (d[i] == 0) break;
    char c = (d[i] < 32 || d[i] > 126) ? '?' : (char)d[i];
    if (meshPhoneLen < MESH_TYPED_MAX) meshPhoneBuf[meshPhoneLen++] = c;
  }
  meshPhoneBuf[meshPhoneLen] = '\0';
  meshPhoneNext++;
  if (idx < total - 1) return 0;
  meshPhoneNext = 0;
  while (meshPhoneLen > 0 && meshPhoneBuf[meshPhoneLen - 1] == ' ') meshPhoneBuf[--meshPhoneLen] = '\0';
  strncpy(out, meshPhoneBuf, outSize - 1);
  out[outSize - 1] = '\0';
  return 1;
}

// ---- the node's client protocol (hand-made protobuf; tested on a computer) ----
// A packet on the wire: 0x94 0xC3, the length (2 bytes, big-endian), then the protobuf. Field numbers used (from Meshtastic's mesh.proto):
//   ToRadio:   packet 1, want_config_id 3, heartbeat 7           MeshPacket: from 1 (fixed32), to 2 (fixed32), channel 3, decoded 4
//   Data:      portnum 1 (1 = a text message), payload 2        FromRadio: packet 2, node_info 4, config_complete_id 7, rebooted 8
//   NodeInfo:  num 1, user 2                                    User: short_name 3
int meshPutVarint(uint8_t* o, uint32_t v) {
  int n = 0;
  while (v >= 0x80) { o[n++] = (uint8_t)(v | 0x80); v >>= 7; }
  o[n++] = (uint8_t)v;
  return n;
}

bool meshGetVarint(const uint8_t* b, int n, int* pos, uint32_t* v) {
  uint32_t r = 0;
  int shift = 0;
  while (*pos < n && shift < 35) {
    uint8_t c = b[(*pos)++];
    r |= (uint32_t)(c & 0x7F) << shift;
    if ((c & 0x80) == 0) { *v = r; return true; }
    shift += 7;
  }
  return false;
}

// Puts the 4-byte frame header in front of a protobuf. out needs len + 4 bytes. Returns the length of the whole frame.
int meshFrameWrap(uint8_t* out, const uint8_t* payload, int len) {
  out[0] = 0x94; out[1] = 0xC3; out[2] = (uint8_t)(len >> 8); out[3] = (uint8_t)(len & 0xFF);
  for (int i = 0; i < len; i++) out[4 + i] = payload[i];
  return len + 4;
}

int meshEncodeWantConfig(uint8_t* o, uint32_t id) {            // ToRadio { want_config_id = id }
  o[0] = 0x18;
  return 1 + meshPutVarint(o + 1, id);
}

int meshEncodeHeartbeat(uint8_t* o) {                          // ToRadio { heartbeat = {} }
  o[0] = 0x3A; o[1] = 0x00;
  return 2;
}

// ToRadio { packet = { to, channel, decoded = { portnum = 1, payload = text } } }. Returns the length, or 0 if it does not fit in cap.
int meshEncodeText(uint8_t* o, int cap, const char* text, int channel, uint32_t dest) {
  int tl = (int)strlen(text);
  if (tl > 200 || cap < tl + 40) return 0;
  uint8_t data[220];
  int dn = 0;
  data[dn++] = 0x08; data[dn++] = 0x01;                        // portnum = TEXT_MESSAGE_APP
  data[dn++] = 0x12; dn += meshPutVarint(data + dn, (uint32_t)tl);
  for (int i = 0; i < tl; i++) data[dn++] = (uint8_t)text[i];
  uint8_t pk[240];
  int pn = 0;
  pk[pn++] = 0x15;                                             // to (fixed32, little-endian)
  for (int i = 0; i < 4; i++) pk[pn++] = (uint8_t)((dest >> (8 * i)) & 0xFF);
  if (channel > 0) { pk[pn++] = 0x18; pn += meshPutVarint(pk + pn, (uint32_t)channel); }
  pk[pn++] = 0x22; pn += meshPutVarint(pk + pn, (uint32_t)dn);  // decoded
  for (int i = 0; i < dn; i++) pk[pn++] = data[i];
  int on = 0;
  o[on++] = 0x0A; on += meshPutVarint(o + on, (uint32_t)pn);   // packet
  for (int i = 0; i < pn; i++) o[on++] = pk[i];
  return on;
}

// Moves pos past a value of the given wire type (the length of a length-delimited value is returned in *len, its start is pos)
bool meshSkipValue(const uint8_t* b, int n, int* pos, int wire) {
  uint32_t v;
  if (wire == 0) return meshGetVarint(b, n, pos, &v);
  if (wire == 1) { if (*pos + 8 > n) return false; *pos += 8; return true; }
  if (wire == 5) { if (*pos + 4 > n) return false; *pos += 4; return true; }
  if (wire == 2) { if (!meshGetVarint(b, n, pos, &v)) return false; if (*pos + (int)v > n) return false; *pos += (int)v; return true; }
  return false;
}

// Event types from meshParseFromRadio
#define MESH_EV_NONE   0
#define MESH_EV_TEXT   1      // a text message: from, channel and text are set
#define MESH_EV_NAME   2      // a node's name: from (its number) and name are set
#define MESH_EV_READY  3      // the node has sent its whole configuration: cfg is the number we asked with
#define MESH_EV_REBOOT 4      // the node restarted

// A MeshPacket: a text message gives true
bool meshParsePacket(const uint8_t* b, int n, uint32_t* from, int* channel, char* text, size_t tn) {
  int pos = 0;
  bool gotText = false;
  *from = 0; *channel = 0; text[0] = '\0';
  while (pos < n) {
    uint32_t tag;
    if (!meshGetVarint(b, n, &pos, &tag)) break;
    int field = (int)(tag >> 3), wire = (int)(tag & 7);
    if (field == 1 && wire == 5 && pos + 4 <= n) {
      *from = (uint32_t)b[pos] | ((uint32_t)b[pos + 1] << 8) | ((uint32_t)b[pos + 2] << 16) | ((uint32_t)b[pos + 3] << 24);
      pos += 4;
    } else if (field == 3 && wire == 0) {
      uint32_t v;
      if (!meshGetVarint(b, n, &pos, &v)) break;
      *channel = (int)v;
    } else if (field == 4 && wire == 2) {
      uint32_t len;
      if (!meshGetVarint(b, n, &pos, &len) || pos + (int)len > n) break;
      int dp = pos, dn = pos + (int)len;                      // the Data message
      uint32_t port = 0;
      while (dp < dn) {
        uint32_t dt;
        if (!meshGetVarint(b, dn, &dp, &dt)) break;
        int df = (int)(dt >> 3), dw = (int)(dt & 7);
        if (df == 1 && dw == 0) { if (!meshGetVarint(b, dn, &dp, &port)) break; }
        else if (df == 2 && dw == 2) {
          uint32_t pl;
          if (!meshGetVarint(b, dn, &dp, &pl) || dp + (int)pl > dn) break;
          if (port == 1 || port == 0) {
            size_t k = 0;
            for (int i = 0; i < (int)pl && k < tn - 1; i++) {
              uint8_t c = b[dp + i];
              text[k++] = (c < 32 || c > 126) ? '?' : (char)c;
            }
            text[k] = '\0';
            gotText = true;
          }
          dp += (int)pl;
        } else if (!meshSkipValue(b, dn, &dp, dw)) break;
      }
      // the port number may come after the payload: only a text port counts
      if (port != 1) gotText = false;
      pos = dn;
    } else if (!meshSkipValue(b, n, &pos, wire)) break;
  }
  return gotText;
}

// A NodeInfo: gives true when it holds a number and a short name
bool meshParseNodeInfo(const uint8_t* b, int n, uint32_t* num, char* name, size_t nn) {
  int pos = 0;
  bool gotNum = false, gotName = false;
  name[0] = '\0';
  while (pos < n) {
    uint32_t tag;
    if (!meshGetVarint(b, n, &pos, &tag)) break;
    int field = (int)(tag >> 3), wire = (int)(tag & 7);
    if (field == 1 && wire == 0) {
      uint32_t v;
      if (!meshGetVarint(b, n, &pos, &v)) break;
      *num = v; gotNum = true;
    } else if (field == 2 && wire == 2) {
      uint32_t len;
      if (!meshGetVarint(b, n, &pos, &len) || pos + (int)len > n) break;
      int up = pos, un = pos + (int)len;                      // the User message
      while (up < un) {
        uint32_t ut;
        if (!meshGetVarint(b, un, &up, &ut)) break;
        int uf = (int)(ut >> 3), uw = (int)(ut & 7);
        if (uf == 3 && uw == 2) {
          uint32_t sl;
          if (!meshGetVarint(b, un, &up, &sl) || up + (int)sl > un) break;
          size_t k = 0;
          for (int i = 0; i < (int)sl && k < nn - 1; i++) {
            uint8_t c = b[up + i];
            name[k++] = (c < 32 || c > 126) ? '?' : (char)c;
          }
          name[k] = '\0';
          gotName = k > 0;
          up += (int)sl;
        } else if (!meshSkipValue(b, un, &up, uw)) break;
      }
      pos = un;
    } else if (!meshSkipValue(b, n, &pos, wire)) break;
  }
  return gotNum && gotName;
}

// One FromRadio message: the event type (MESH_EV_...)
int meshParseFromRadio(const uint8_t* b, int n, uint32_t* from, int* channel, char* text, size_t tn, char* name, size_t nn, uint32_t* cfg) {
  int pos = 0, ev = MESH_EV_NONE;
  while (pos < n) {
    uint32_t tag;
    if (!meshGetVarint(b, n, &pos, &tag)) break;
    int field = (int)(tag >> 3), wire = (int)(tag & 7);
    if (wire == 2 && (field == 2 || field == 4)) {
      uint32_t len;
      if (!meshGetVarint(b, n, &pos, &len) || pos + (int)len > n) break;
      if (field == 2) { if (meshParsePacket(b + pos, (int)len, from, channel, text, tn)) ev = MESH_EV_TEXT; }
      else            { if (meshParseNodeInfo(b + pos, (int)len, from, name, nn)) ev = MESH_EV_NAME; }
      pos += (int)len;
    } else if (wire == 0 && (field == 7 || field == 8)) {
      uint32_t v;
      if (!meshGetVarint(b, n, &pos, &v)) break;
      if (field == 7) { *cfg = v; ev = MESH_EV_READY; }
      else if (v != 0) ev = MESH_EV_REBOOT;
    } else if (!meshSkipValue(b, n, &pos, wire)) break;
  }
  return ev;
}

// Finds the packets in the stream from the node: gives the length when a whole one is in meshFrame, else 0. Text the node prints
// between packets is ignored, and packets longer than MESH_FRAME_MAX are skipped.
uint8_t meshFrame[MESH_FRAME_MAX];
int meshFrameState = 0, meshFrameLen = 0, meshFrameGot = 0;

int meshFrameFeed(uint8_t c) {
  switch (meshFrameState) {
    case 0: if (c == 0x94) meshFrameState = 1; break;
    case 1: if (c == 0xC3) meshFrameState = 2; else if (c != 0x94) meshFrameState = 0; break;
    case 2: meshFrameLen = (int)c << 8; meshFrameState = 3; break;
    case 3:
      meshFrameLen |= c;
      if (meshFrameLen == 0 || meshFrameLen > 512) meshFrameState = 0;
      else { meshFrameGot = 0; meshFrameState = 4; }
      break;
    default:
      if (meshFrameGot < MESH_FRAME_MAX) meshFrame[meshFrameGot] = c;
      meshFrameGot++;
      if (meshFrameGot >= meshFrameLen) {
        meshFrameState = 0;
        if (meshFrameLen <= MESH_FRAME_MAX) return meshFrameLen;
      }
      break;
  }
  return 0;
}

// Sender names: the short names the node tells us at the start. An unknown sender shows as "!" and the last four hex digits of its number.
uint32_t meshNameNum[MESH_NAMES];
char     meshNameStr[MESH_NAMES][8];
int      meshNameCount = 0, meshNameNext = 0;

void meshNameStore(uint32_t num, const char* name) {
  int slot = -1;
  for (int i = 0; i < meshNameCount; i++) if (meshNameNum[i] == num) { slot = i; break; }
  if (slot < 0) {
    if (meshNameCount < MESH_NAMES) slot = meshNameCount++;
    else { slot = meshNameNext; meshNameNext = (meshNameNext + 1) % MESH_NAMES; }
  }
  meshNameNum[slot] = num;
  strncpy(meshNameStr[slot], name, sizeof(meshNameStr[0]) - 1);
  meshNameStr[slot][sizeof(meshNameStr[0]) - 1] = '\0';
}

void meshNameFor(uint32_t num, char* out, size_t n) {
  for (int i = 0; i < meshNameCount; i++) {
    if (meshNameNum[i] == num) { strncpy(out, meshNameStr[i], n - 1); out[n - 1] = '\0'; return; }
  }
  snprintf(out, n, "!%04lx", (unsigned long)(num & 0xFFFF));
}
// MESH END

// ---- the serial link ----
UART meshSerial(digitalPinToPinName(4), digitalPinToPinName(5), NC, NC);       // TX = D4, RX = D5
bool meshStarted = false;
unsigned long meshLastRxMs = 0, meshWatchUntilMs = 0;   // when a message last arrived; until when the phone's Mesh screen counts as open
unsigned long meshBeepStep = 0, meshBeepNextMs = 0, meshLastSendMs = 0;
int meshBeepPhase = 0;

void meshBeepStart() {
  if (currentState == PROXMETER) return;                       // that screen uses the beeper itself
  meshBeepPhase = 1;
  meshBeepNextMs = millis();
}

bool meshReady = false;                                        // PROTO mode: the node has sent its configuration, so it is ready for messages
unsigned long meshWantMs = 0, meshHeartbeatMs = 0;
uint32_t meshConfigId = 0;

// Writes one protobuf to the node as a framed packet
void meshWriteProto(const uint8_t* payload, int len) {
  uint8_t buf[300];
  if (len <= 0 || len > (int)sizeof(buf) - 4) return;
  int n = meshFrameWrap(buf, payload, len);
  meshSerial.write(buf, n);
}

// Asks the node for its configuration: that makes it ready to take messages and sends us the names of the nodes it knows
void meshRequestConfig(unsigned long now) {
  uint8_t p[8];
  meshConfigId = (uint32_t)(now | 1UL);
  meshWriteProto(p, meshEncodeWantConfig(p, meshConfigId));
  meshWantMs = now;
}

// One packet from the node
void meshHandleFrame(int n) {
  uint32_t from = 0, cfg = 0;
  int channel = 0;
  char text[MESH_TEXT_LEN + 1], name[8], who[MESH_NAME_LEN + 1];
  int ev = meshParseFromRadio(meshFrame, n, &from, &channel, text, sizeof(text), name, sizeof(name), &cfg);
  if (ev == MESH_EV_TEXT) {
    if (MESH_RX_ONLY_OUR_CHANNEL && channel != MESH_CHANNEL_INDEX) return;
    meshNameFor(from, who, sizeof(who));
    meshInboxAddParts(who, text);
    meshLastRxMs = millis();
    meshBeepStart();
  } else if (ev == MESH_EV_NAME) {
    meshNameStore(from, name);
  } else if (ev == MESH_EV_READY) {
    if (cfg == meshConfigId) { meshReady = true; meshHeartbeatMs = millis(); }
  } else if (ev == MESH_EV_REBOOT) {
    meshReady = false;
    meshWantMs = 0;
  }
}

// Called on every pass of loop(): reads what the node sends and runs the new-message beeps
void meshBackground() {
  unsigned long now = millis();
  if (!meshStarted) { meshSerial.begin(MESH_BAUD); meshStarted = true; }
#if MESH_USE_PROTO
  while (meshSerial.available() > 0) {
    int n = meshFrameFeed((uint8_t)meshSerial.read());
    if (n > 0) meshHandleFrame(n);
  }
  // connect: ask for the configuration (again every 15 seconds until the node has answered); afterwards a heartbeat every 60 seconds
  // keeps the node from dropping the connection
  if (!meshReady) {
    if (now > 2000UL && (meshWantMs == 0 || (now - meshWantMs) >= 15000UL)) meshRequestConfig(now);
  } else if ((now - meshHeartbeatMs) >= 60000UL) {
    uint8_t p[4];
    meshWriteProto(p, meshEncodeHeartbeat(p));
    meshHeartbeatMs = now;
  }
#else
  meshReady = true;                                            // TEXTMSG mode has nothing to connect
  while (meshSerial.available() > 0) {
    if (meshLineFeed((char)meshSerial.read())) {
      meshInboxAdd(meshRx);
      meshLastRxMs = now;
      meshBeepStart();
    }
  }
#endif
  if (meshBeepPhase > 0 && (long)(now - meshBeepNextMs) >= 0) {
    // phases: 1 tone, 2 gap, 3 tone, 4 off
    switch (meshBeepPhase) {
      case 1: tone(BEEPER_PIN, MESH_BEEP_HZ); meshBeepNextMs = now + 90UL; meshBeepPhase = 2; break;
      case 2: noTone(BEEPER_PIN); meshBeepNextMs = now + 80UL; meshBeepPhase = 3; break;
      case 3: tone(BEEPER_PIN, MESH_BEEP_HZ); meshBeepNextMs = now + 90UL; meshBeepPhase = 4; break;
      default: noTone(BEEPER_PIN); meshBeepPhase = 0; break;
    }
  }
}

// Sends one message. 0 = sent, 1 = too soon after the last, 2 = nothing to send, 3 = the node is not connected yet
int meshSend(const char* text) {
  if (text[0] == '\0') return 2;
  if (!meshReady) return 3;
  unsigned long now = millis();
  if (meshLastSendMs != 0 && (now - meshLastSendMs) < MESH_SEND_GAP_MS) return 1;
#if MESH_USE_PROTO
  uint8_t p[260];
  int n = meshEncodeText(p, sizeof(p), text, MESH_CHANNEL_INDEX, 0xFFFFFFFFUL);
  if (n == 0) return 2;
  meshWriteProto(p, n);
#else
  meshSerial.println(text);
#endif
  meshLastSendMs = now;
  return 0;
}

// (the number the phone is given for a send: 1 sent, 2 too soon, 3 nothing to send, 7 node not connected)
int meshResultFor(int sendResult) {
  if (sendResult == 0) return 1;
  if (sendResult == 1) return 2;
  if (sendResult == 3) return 7;
  return 3;
}

bool  mmStarted = false;           // the Mesh screen is open

// ---- Bluetooth (protocol v19), used by Bluetooth.ino ----
// The phone gets the stored messages in a stream of 20-byte packets, one piece of one message each, cycling through all of them:
//   0 flags (bit0 packet holds data, bit1 the node is connected)   1 messages received since power-on (low 8 bits; the phone starts over when it changes)
//   2 messages stored (0-8)   3 message slot (high 4 bits, 0 = newest) and piece number (low 4 bits)   4 pieces in that message (0 = none)
//   5 result of the last send (0 none, 1 sent, 2 too soon, 3 nothing to send, 4 no GPS fix, 5 bad pieces, 6 no sensor reading, 7 node not connected)   6 send counter (counts attempts)
//   7-19 13 bytes of "name, zero byte, text"
// The phone sends its commands on the waypoint command characteristic: [8, piece, pieces, up to 17 characters] = a text message,
// [9] = send my position, [11] = send the Atmospheric reading, [10] = "my Mesh screen is open" (the stream goes fast; no remote control needed).
int meshLastResult = 0;
uint8_t meshSendSeq = 0;
int meshPktSlot = 0, meshPktChunk = 0;
unsigned long meshPktTotal = 0xFFFFFFFFUL;

// (Bluetooth.ino comes before this tab, so it reads the result through a function)
int meshLastResultNow() { return meshLastResult; }

void meshPhoneWatch() { meshWatchUntilMs = millis() + 12000UL; }

// should the stream run fast: the Mesh screen or the phone's Mesh screen is open, or a message came in lately
bool meshStreamFast() {
  unsigned long now = millis();
  if (mmStarted) return true;
  if ((long)(meshWatchUntilMs - now) > 0) return true;
  return meshLastRxMs != 0 && (now - meshLastRxMs) < 20000UL;
}

void meshNoteResult(int r) {
  meshLastResult = r;
  meshSendSeq++;
}

// The text of "my position" and of "the Atmospheric reading", read from the GPS and the sensors. false = cannot (no fix / no sensor)
bool meshBuildPosition(char* t, size_t n) {
  if (!wpHaveFix()) return false;
  bool altOk = gps.altitude.isValid();
  bool spdOk = gps.speed.isValid();
  double spd = 0.0;
  const char* unit = (speedUnit == 1) ? "KPH" : ((speedUnit == 2) ? "KTS" : "MPH");
  if (spdOk) spd = (speedUnit == 1) ? gps.speed.kmph() : ((speedUnit == 2) ? gps.speed.knots() : gps.speed.mph());
  bool crsOk = gps.course.isValid() && spdOk && gps.speed.kmph() >= 2.0;
  meshPositionText(gps.location.lat(), gps.location.lng(), altOk, altOk ? gps.altitude.meters() : 0.0, useFeet, spdOk, spd, unit,
                   crsOk, crsOk ? gps.course.deg() : 0.0, t, n);
  return true;
}

bool meshBuildAtmo(char* t, size_t n) {
  float tc = HS300x.readTemperature();
  float hum = HS300x.readHumidity();
  float hpa = atmoSeaLevelHpa(BARO.readPressure(MILLIBAR), ATMO_ELEVATION_M);
  if (!atmoFinite(tc)) return false;
  bool humOk = atmoFinite(hum) && hum > 0.0;
  double dewC = 0.0;
  bool dewOk = false;
  if (humOk) {
    double alpha = log(hum / 100.0) + (17.27 * tc) / (237.7 + tc);
    dewC = (237.7 * alpha) / (17.27 - alpha);
    dewOk = atmoFinite((float)dewC);
  }
  bool pressOk = atmoFinite(hpa) && hpa > 0.0;
  double temp = useCelsius ? tc : tc * 9.0 / 5.0 + 32.0;
  double dew = useCelsius ? dewC : dewC * 9.0 / 5.0 + 32.0;
  double press = useKPa ? hpa * 0.1 : hpa * ATMO_INHG_PER_HPA;
  meshAtmoText(temp, useCelsius ? 'C' : 'F', humOk, hum, dewOk, dew, pressOk, press, useKPa ? "kPa" : "inHg", t, n);
  return true;
}

// A command from the phone (remote control has to be on at the Tricorder for [8] and [9])
void meshPhoneCommand(const uint8_t* d, int n) {
  if (n < 1) return;
  if (d[0] == 8) {
    char text[MESH_TYPED_MAX + 1];
    int r = meshPhoneChunk(d, n, text, sizeof(text));
    if (r == 2) meshNoteResult(5);
    else if (r == 1) meshNoteResult(meshResultFor(meshSend(text)));
  } else if (d[0] == 9) {
    char t[96];
    if (!meshBuildPosition(t, sizeof(t))) { meshNoteResult(4); return; }
    meshNoteResult(meshResultFor(meshSend(t)));
  } else if (d[0] == 11) {
    char t[96];
    if (!meshBuildAtmo(t, sizeof(t))) { meshNoteResult(6); return; }
    meshNoteResult(meshResultFor(meshSend(t)));
  }
}

void meshPacket(uint8_t* p) {
  for (int i = 0; i < 20; i++) p[i] = 0;
  p[0] = 0x01 | (meshReady ? 0x02 : 0);                      // bit1: the node is connected
  p[1] = (uint8_t)(meshTotal & 0xFF);
  p[2] = (uint8_t)meshCount;
  p[5] = (uint8_t)meshLastResult;
  p[6] = meshSendSeq;
  if (meshTotal != meshPktTotal) { meshPktTotal = meshTotal; meshPktSlot = 0; meshPktChunk = 0; }   // a new message: start at the newest
  const char *nm, *tx;
  if (meshCount == 0 || !meshInboxGet(meshPktSlot, &nm, &tx)) { meshPktSlot = 0; meshPktChunk = 0; return; }
  int chunks = meshChunkCount(nm, tx);
  if (meshPktChunk >= chunks) meshPktChunk = 0;
  p[3] = (uint8_t)((meshPktSlot << 4) | meshPktChunk);
  p[4] = (uint8_t)chunks;
  meshChunkFill(nm, tx, meshPktChunk, p + 7);
  meshPktChunk++;
  if (meshPktChunk >= chunks) {
    meshPktChunk = 0;
    meshPktSlot++;
    if (meshPktSlot >= meshCount) meshPktSlot = 0;
  }
}

// ---- the screen ----
#define MM_HOME  0
#define MM_INBOX 1
#define MM_SEND  2
#define MM_TYPE  3

const char* const meshCanned[8] = {"OK", "NEED HELP", "ALL CLEAR", "AT THE POINT", "ON MY WAY", "RETURNING", "CALL ME", "WAIT"};
const char* const meshSendNames[11] = {"OK", "NEED HELP", "ALL CLEAR", "AT THE POINT", "ON MY WAY", "RETURNING", "CALL ME", "WAIT", "MY POSITION", "ATMO READING", "TYPE TEXT"};

bool  mmTftReady = false;
int   mmMode = MM_HOME, mmCursor = 0, mmPos = 0, mmPage = 0, mmCharIdx = 1;
char  mmTyped[MESH_TYPED_MAX + 1];
int   mmTypedLen = 0;
char  mmStatus[20];
unsigned long mmStatusUntil = 0, mmOledMs = 0, mmTftMs = 0;
unsigned long mmShownKey = 0, mmShownTotal = 0;
bool  mmKeyValid = false, mmShownReady = false;

void mmSetStatus(const char* s, unsigned long now) {
  strncpy(mmStatus, s, sizeof(mmStatus) - 1);
  mmStatus[sizeof(mmStatus) - 1] = '\0';
  mmStatusUntil = now + 1800UL;
}

// "...the last chars" so a long typed message shows its end
const char* mmTail(const char* s, int maxChars) {
  int len = (int)strlen(s);
  return (len > maxChars) ? s + (len - maxChars) : s;
}

bool mmDoSend(const char* text, unsigned long now) {
  int r = meshSend(text);
  if (r == 0) mmSetStatus("SENT", now);
  else if (r == 1) mmSetStatus("WAIT A MOMENT", now);
  else if (r == 3) mmSetStatus("NODE NOT READY", now);
  else mmSetStatus("NOTHING TO SEND", now);
  return r == 0;
}

void mmSendPosition(unsigned long now) {
  char t[96];
  if (!meshBuildPosition(t, sizeof(t))) { mmSetStatus("NO GPS FIX", now); return; }
  mmDoSend(t, now);
}

void mmSendAtmo(unsigned long now) {
  char t[96];
  if (!meshBuildAtmo(t, sizeof(t))) { mmSetStatus("NO SENSOR READING", now); return; }
  mmDoSend(t, now);
}

void mmDrawOled(unsigned long now) {
  display.clearDisplay();
  char t[32];
  bool status = (long)(mmStatusUntil - now) > 0;
  if (mmMode == MM_SEND) {                                  // the list draws the whole screen
    lcoDrawMenu("SEND", meshSendNames, 11, mmCursor);
    return;
  }
  if (mmMode == MM_HOME) {
    lcoFrame("MESH", !meshReady ? "LINK" : (meshUnread > 0 ? "NEW" : "MSG"));
    snprintf(t, sizeof(t), "STORED %d  NEW %d", meshCount, meshUnread);
    lcoText(0, t);
    const char *nm, *tx;
    if (meshInboxGet(0, &nm, &tx)) {
      char ln[3][24];
      snprintf(t, sizeof(t), "LAST: %s", nm[0] ? nm : "?");
      lcoText(1, t);
      int n = meshWrap(tx, 19, ln, 2);
      for (int i = 0; i < n; i++) lcoText(2 + i, ln[i]);
    } else {
      lcoText(1, "NO MESSAGES YET");
    }
    if (status) lcoBlock(lcoRowY(4) - 1, 9, mmStatus, false);
    else if (!meshReady) lcoText(4, "NODE LINK...");
    else lcoText(4, "ENT=SEND RT=READ");
  } else if (mmMode == MM_INBOX) {
    lcoFrame("MESH", "READ");
    const char *nm, *tx;
    if (meshInboxGet(mmPos, &nm, &tx)) {
      char ln[8][24];
      int n = meshWrap(tx, 19, ln, 8);
      int pages = (n + 2) / 3;
      if (pages < 1) pages = 1;
      if (mmPage >= pages) mmPage = 0;
      snprintf(t, sizeof(t), "%d/%d %s%s", mmPos + 1, meshCount, nm[0] ? nm : "?", pages > 1 ? " +" : "");
      lcoText(0, t);
      for (int i = 0; i < 3; i++) {
        int k = mmPage * 3 + i;
        if (k < n) lcoText(1 + i, ln[k]);
      }
      if (pages > 1) { snprintf(t, sizeof(t), "PAGE %d/%d RT=NEXT", mmPage + 1, pages); lcoText(4, t); }
      else lcoText(4, "UP/DN  LEFT=BACK");
    } else {
      lcoText(0, "NO MESSAGES");
    }
  } else {                                                   // MM_TYPE
    lcoFrame("MESH", "TYPE");
    snprintf(t, sizeof(t), "TEXT %d/%d", mmTypedLen, MESH_TYPED_MAX);
    lcoText(0, t);
    char ln[4][24];
    char shown[40];
    strncpy(shown, mmTail(mmTyped, 38), sizeof(shown) - 1);
    shown[sizeof(shown) - 1] = '\0';
    int n = meshWrap(shown, 19, ln, 2);
    for (int i = 0; i < n; i++) lcoText(1 + i, ln[i]);
    char c = meshChars[mmCharIdx];
    snprintf(t, sizeof(t), "LETTER  [%c]", c == ' ' ? '_' : c);
    lcoText(3, t);
    if (status) lcoBlock(lcoRowY(4) - 1, 9, mmStatus, false);
    else lcoText(4, "RT+ LT- ENTER=SEND");
  }
  display.display();
}

void mmTftText(int x, int y, uint16_t col, const char* text) {
  tft.setTextSize(1);
  tft.setTextColor(col, BLACK);
  tft.setCursor(x, y);
  tft.print(text);
}

// The colour screen is only redrawn when what it shows changes
void mmDrawTft(unsigned long now) {
  bool status = (long)(mmStatusUntil - now) > 0;
  unsigned long key = (unsigned long)mmMode | ((unsigned long)meshUnread << 2) | ((unsigned long)meshCount << 6) | ((unsigned long)mmPos << 10) |
                      ((unsigned long)mmPage << 13) | ((unsigned long)mmCursor << 15) | ((status ? 1UL : 0UL) << 19) |
                      ((unsigned long)mmTypedLen << 20) | ((unsigned long)mmCharIdx << 26);
  if (!mmTftReady) { lcFrame("MESH", true); mmTftReady = true; mmKeyValid = false; }
  if (mmKeyValid && key == mmShownKey && meshTotal == mmShownTotal && meshReady == mmShownReady) return;
  mmKeyValid = true;
  mmShownKey = key;
  mmShownTotal = meshTotal;
  mmShownReady = meshReady;
  tft.fillRect(8, 11, 88, 53, BLACK);
  char t[24];
  const char *nm, *tx;
  if (mmMode == MM_HOME) {
    lcSetTag(!meshReady ? "LINK" : (meshUnread > 0 ? "NEW" : "MSG"));
    lcBigPill(8, 11, 88, 11, !meshReady ? lcGold() : (meshUnread > 0 ? lcGold() : lcOk()), !meshReady ? "NODE LINK..." : (meshUnread > 0 ? "NEW MESSAGE" : "MESH READY"), 1);
    snprintf(t, sizeof(t), "STORED %d NEW %d", meshCount, meshUnread);
    mmTftText(8, 26, lcLilac(), t);
    if (meshInboxGet(0, &nm, &tx)) {
      char ln[3][24];
      mmTftText(8, 36, lcPeach(), nm[0] ? nm : "?");
      int n = meshWrap(tx, 14, ln, 2);
      for (int i = 0; i < n; i++) mmTftText(8, 46 + i * 9, lcPeach(), ln[i]);
    }
    if (status) mmTftText(8, 56, lcAlert(), mmStatus);
  } else if (mmMode == MM_INBOX) {
    lcSetTag("READ");
    if (meshInboxGet(mmPos, &nm, &tx)) {
      char ln[8][24];
      int n = meshWrap(tx, 14, ln, 8);
      int pages = (n + 3) / 4;
      snprintf(t, sizeof(t), "%d/%d %s", mmPos + 1, meshCount, nm[0] ? nm : "?");
      lcBigPill(8, 11, 88, 11, lcOrange(), t, 1);
      for (int i = 0; i < 4; i++) {
        int k = (mmPage % (pages < 1 ? 1 : pages)) * 4 + i;
        if (k < n) mmTftText(8, 26 + i * 9, lcPeach(), ln[k]);
      }
    } else {
      lcBigPill(8, 11, 88, 11, lcGrey(), "NO MESSAGES", 1);
    }
  } else if (mmMode == MM_SEND) {
    lcSetTag("SEND");
    lcBigPill(8, 11, 88, 11, lcBlue(), "SEND", 1);
    mmTftText(8, 28, lcPeach(), meshSendNames[mmCursor]);
    snprintf(t, sizeof(t), "%d OF 11", mmCursor + 1);
    mmTftText(8, 40, lcLilac(), t);
    if (status) mmTftText(8, 56, lcAlert(), mmStatus); else mmTftText(8, 56, lcGold(), "ENTER = SEND");
  } else {
    lcSetTag("TYPE");
    lcBigPill(8, 11, 88, 11, lcBlue(), "TYPE TEXT", 1);
    char ln[4][24];
    int n = meshWrap(mmTail(mmTyped, 28), 14, ln, 2);
    for (int i = 0; i < n; i++) mmTftText(8, 26 + i * 9, lcPeach(), ln[i]);
    char c = meshChars[mmCharIdx];
    snprintf(t, sizeof(t), "LETTER %c  %d/%d", c == ' ' ? '_' : c, mmTypedLen, MESH_TYPED_MAX);
    mmTftText(8, 46, lcLilac(), t);
    if (status) mmTftText(8, 56, lcAlert(), mmStatus); else mmTftText(8, 56, lcGold(), "ENTER = SEND");
  }
}

void mmLeave() {
  mmStarted = false;
  mmTftReady = false;
  tft.fillScreen(BLACK);
  currentState = COMMS_MENU;
  menuDirty = true;
}

void Mesh(int pressType) {
  unsigned long now = millis();
  if (!mmStarted) {
    mmStarted = true;
    mmMode = MM_HOME;
    mmCursor = 0; mmPos = 0; mmPage = 0;
    mmTypedLen = 0; mmTyped[0] = '\0'; mmCharIdx = 1;
    mmStatusUntil = 0;
    mmTftReady = false;
    mmOledMs = mmTftMs = 0;
  }
  while (Serial1.available() > 0) gps.encode(Serial1.read());       // keep the GPS data coming (for MY POSITION)

  bool redraw = false;
  if (pressType == LONG_PRESS && lastButton == 5) {
    if (mmMode == MM_TYPE) { mmMode = MM_SEND; redraw = true; }
    else { mmLeave(); return; }
  } else if (pressType == SHORT_PRESS) {
    if (mmMode == MM_HOME) {
      if (lastButton == 1) { mmMode = MM_SEND; redraw = true; }
      else if (lastButton == 3 && meshCount > 0) { mmMode = MM_INBOX; mmPos = 0; mmPage = 0; meshUnread = 0; redraw = true; }
    } else if (mmMode == MM_INBOX) {
      if (lastButton == 2 && mmPos < meshCount - 1) { mmPos++; mmPage = 0; redraw = true; }
      else if (lastButton == 4 && mmPos > 0) { mmPos--; mmPage = 0; redraw = true; }
      else if (lastButton == 3) { mmPage = (mmPage + 1) % 4; redraw = true; }   // wraps again in the drawing code
      else if (lastButton == 5) { mmMode = MM_HOME; redraw = true; }
    } else if (mmMode == MM_SEND) {
      if (lastButton == 2) { mmCursor = (mmCursor + 10) % 11; redraw = true; }
      else if (lastButton == 4) { mmCursor = (mmCursor + 1) % 11; redraw = true; }
      else if (lastButton == 5) { mmMode = MM_HOME; redraw = true; }
      else if (lastButton == 1) {
        if (mmCursor < 8) { mmDoSend(meshCanned[mmCursor], now); mmMode = MM_HOME; }
        else if (mmCursor == 8) { mmSendPosition(now); mmMode = MM_HOME; }
        else if (mmCursor == 9) { mmSendAtmo(now); mmMode = MM_HOME; }
        else { mmMode = MM_TYPE; }
        redraw = true;
      }
    } else {                                                                  // MM_TYPE
      if (lastButton == 2) { mmCharIdx = meshCharNext(mmCharIdx); redraw = true; }
      else if (lastButton == 4) { mmCharIdx = meshCharPrev(mmCharIdx); redraw = true; }
      else if (lastButton == 3) {
        if (mmTypedLen < MESH_TYPED_MAX) { mmTyped[mmTypedLen++] = meshChars[mmCharIdx]; mmTyped[mmTypedLen] = '\0'; }
        redraw = true;
      } else if (lastButton == 5) {
        if (mmTypedLen > 0) { mmTyped[--mmTypedLen] = '\0'; }
        else mmMode = MM_SEND;
        redraw = true;
      } else if (lastButton == 1) {
        while (mmTypedLen > 0 && mmTyped[mmTypedLen - 1] == ' ') mmTyped[--mmTypedLen] = '\0';   // no trailing spaces
        if (mmTypedLen > 0) {
          if (mmDoSend(mmTyped, now)) { mmTypedLen = 0; mmTyped[0] = '\0'; mmMode = MM_HOME; }
        } else {
          mmSetStatus("NOTHING TO SEND", now);
        }
        redraw = true;
      }
    }
  }
  // a new message while the screen is open: show it right away; the unread count is only cleared by reading
  if (mmMode == MM_INBOX && meshUnread > 0) meshUnread = 0;

  if (redraw || (now - mmOledMs) >= 400UL) { mmOledMs = now; mmDrawOled(now); }
  if (redraw || (now - mmTftMs) >= 300UL) { mmTftMs = now; mmDrawTft(now); }
}

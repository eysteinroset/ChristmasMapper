// ChristmasMapper – live mapper firmware (one ESP32, several LED chains).
//
// The phone's mapper app (mapper/) drives this over UDP (MappedNet, port 4210). Every LED has a
// fixed colour codeword (codeplan.h, made by tools/gen_codes.py): 3 sync slots where all lit LEDs
// show R, G, B, then 12 data slots with the LED's own word, at K<hz> slots per second. The app
// decides which LEDs are lit ("M" bitmask) and never lights two LEDs with the same word together.
//
// Chains: ids are consecutive across the configured pins (chain 1 = 1..n1, chain 2 = n1+1..n1+n2).
// The pins that can be used are compiled in (CANDIDATE_PINS); which of them carry how many LEDs
// is set at runtime with "cfg" and saved in flash (NVS), then the board restarts.
//
// Commands:
//   M<base64>       lit set: bit (id-1) of the mask = lit; the running code is NOT restarted
//   M<b64>;H<b64>   lit set + hunt set in one packet (same bit layout). A hunt LED is lit even if it is
//                   not in M, never shows the sync slots (it shows word[slot % 12] all the time) and uses
//                   the hunt level. A plain M, Z or A clears the hunt set.
//   W<level>        hunt level 1-255 (default 8)
//   Z:<n>,<n>,...   lit set as a list of ids;  A = all lit
//   K<hz>           start the code (default 10 slots/s); a repeated K keeps it running
//   V<level>        colour level 1-255 for the code / steady colours (default 2)
//   Y<r|g|b|0>      the lit set steady red / green / blue / off
//   #RRGGBB         ALL LEDs in this colour (at full brightness; for inspecting the hung lights)
//   0               all off           <number>   only that LED, white
//   r g b w         all red/green/blue/white (dimmed)      c   chase
//   =<n>            global brightness 0-255 for the simple effects
//   cfg             channel config as JSON     cfg <pin>:<count>,<pin>:<count>,...   set + restart
//   board           which board this is: "devkit" (default) or "domraem" (DOMRAEM DOM-Z-102: Ethernet,
//                   outputs on IO18/16/14/2 + spare IO13, output relay on GPIO12).  board <name>  set + restart
//   v               "livemap <build> built <date> <time>, <n> LEDs on <k> chains"
//   st              status JSON (firmware, build, WiFi, chains);  wifi ssid=<b64>;pass=<b64>[;host=<n>]
//   scan            nearby networks as JSON;  i   reset reason, RSSI, uptime   (all four in MappedNet)
//   fx <name> [b]   effect on the 3D map (fx.h + treemap.h): off, fire, rainbow, across, red, snow,
//                   clock, text, confetti, purple;  b = global brightness 1-255 (default 64, not used by "red"/"purple").
//                   "confetti" is random colours on every LED, each chain at its own random fps.
//                   fxb <b>  brightness only.  The effect is kept in flash and resumes after a reboot
//                   (brownout), until a mapping/simple command takes over.  fx  alone shows what runs.
//   txt <text>      the text for "text" (UTF-8, kept in flash)
//   fxc <mode> <r> <g> <b> [mirror] [cell_rad] [speed]   colour of clock/text: mode 0 = the colour,
//                   1 = rainbow following the text, 2 = rainbow fixed on the tree, 3 = rainbow moving down
//   draw [b]        live drawing from the app ("living paint", paint.h): the LEDs show the canvas that arrives
//                   on UDP port 4212 (binary, no reply), offset = id-1, slot 0 = the live canvas:
//                     "DP" <slot u8> <0> <offset u16 LE> <count u16 LE> <count x 6 bytes r g b type a b>
//                     "DL" <offset u16 LE> <count u16 LE> <count x RGB>          (older: plain colours)
//                   Starts black; b = brightness (default: the fx brightness). A slot 0 packet also switches to
//                   drawing. The canvas is written to flash (LittleFS /draw.bin) 4 s after the last change and
//                   comes back after a reboot, until an effect or a mapping command takes over.
//   page <k>        flip book: store what was sent to slot k (1-6) as page k (/page<k>.bin); replies its CRC32
//   book <n> <sec>  play pages 1..n, <sec> seconds each with a 1 s cross-fade; kept in flash.  book  shows it
//   time <epoch>    sets the clock (UTC seconds; shown in local time, MAPPED_TZ). NTP is tried as well.
//   power off|on    DOMRAEM only: the LEDs' V+ (the output relay on GPIO12). Off stays off until "power on" or a
//                   reboot, and no data is sent meanwhile; effects and drawings carry on when it comes back.
//                   "fx off" (the Off button of the app) cuts the power the same way, and it comes back
//                   by itself as soon as anything is to be shown (an effect, a drawing, a mapping command).
//                   power <sec>  off for 1-30 s and on again (for LEDs that have latched up and no longer listen).
//                   power  alone replies "power on" or "power off".
//
// The same commands work over USB serial (115200), which is how the phone app sets the
// board up: flash, WiFi, chains. Boots dark (or into the saved effect).

#include <FastLED.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <MappedNet.h>
#include <Preferences.h>
#include <sys/time.h>
#include <time.h>

#include "codeplan.h"
#include "fx.h"
#include "paint.h"

// POSIX time zone for the clock effect (default: Central European Time). Override with -DMAPPED_TZ=...
#ifndef MAPPED_TZ
#define MAPPED_TZ "CET-1CEST,M3.5.0,M10.5.0/3"
#endif

#define MAX_LEDS    CODE_COUNT   // from the code plan (tools/gen_codes.py --leds)
#define LED_TYPE    WS2812B
#define COLOR_ORDER RGB          // the fairy-light curtains used during development; WS2812B strips are usually GRB

// Pins a chain may hang on (DevKit, 30-pin). 2/12/15 are strapping pins, 4 is the ESP32-CAM flash.
const int DEVKIT_PINS[] = {16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 13, 14};
// DOMRAEM DOM-Z-102 (WLED LAN 4-channel): the DATA terminals, top to bottom, then the spare terminal.
// The RMII pins (0, 5, 19, 21, 22, 23, 25, 26, 27, 33) belong to the Ethernet PHY on that board.
const int DOMRAEM_PINS[] = {18, 16, 14, 2, 13};
const int DOMRAEM_RELAY_PIN = 12;    // HIGH = the V+ outputs are switched on
bool powerOff = false;               // "power off": the relay is open, nothing is sent to the LEDs
uint32_t powerOffUntil = 0;          // "power <sec>": millis() when it closes again (0 = stays off)
bool powerOffByFx = false;           // it was "fx off" that cut the power: back on when something is to be shown
const int MAX_CHAINS = 8;

enum Board { BOARD_DEVKIT, BOARD_DOMRAEM };
Board board = BOARD_DEVKIT;
const int *CANDIDATE_PINS = DEVKIT_PINS;
int N_CANDIDATES = sizeof(DEVKIT_PINS) / sizeof(DEVKIT_PINS[0]);
const char *boardName() { return board == BOARD_DOMRAEM ? "domraem" : "devkit"; }

CRGB leds[MAX_LEDS];
int numLeds = 0;                    // sum of the configured chains
struct Chain { int pin, count; };
Chain chains[MAX_CHAINS];
int numChains = 0;
Preferences prefs;

enum Mode { MODE_SOLID, MODE_SINGLE, MODE_CHASE, MODE_STEADY, MODE_CODE, MODE_FX, MODE_DRAW };
Mode mode = MODE_SOLID;
CRGB solidColor = CRGB::Black;
uint8_t brightness = 50;            // for the simple effects only; code/steady run at 255
int singleIndex = 0;

// ---- effects on the map (fx.h)
int fxEffect = fx::OFF;             // what runs (and what is saved in flash)
uint8_t fxBrightness = 64;
uint32_t fxLastMs = 0;

// ---- live drawing (UDP 4212)
const uint16_t DRAW_PORT = 4212;
WiFiUDP drawUdp;
bool drawUdpStarted = false;
uint32_t drawLastShow = 0;
uint8_t *canvas = nullptr;          // the live canvas / the book page showing (paint::CELL bytes per LED)
uint8_t *canvasB = nullptr;         // the next book page / the page being uploaded
bool canvasUnsaved = false;         // the live canvas differs from /draw.bin
uint32_t canvasChangedMs = 0;
const int MAX_PAGES = 6;           // 12 kB each; the LittleFS partition (min_spiffs) is 128 kB
int bookN = 0, bookSec = 6;         // bookN > 0: the book plays
int bookPage = -1;                  // index (0-based) of the page in canvas
uint32_t bookT0 = 0;
uint8_t drawSaved = 0;              // what flash says to resume: 0 nothing, 1 the drawing, 2 the book

// ---- mapping state
uint8_t litMask[(MAX_LEDS + 7) / 8];   // bit (id-1): lit
uint8_t huntMask[(MAX_LEDS + 7) / 8];  // bit (id-1): hunt LED (data slots only, hunt level)
uint8_t mapLevel = 2;
uint8_t huntLevel = 8;
int steadyColour = -1;                 // -1 off, 0 R, 1 G, 2 B
float mapHz = 10;
uint32_t mapT0;                        // millis() when the code started
int mapLastSlot = -1;

inline bool isLit(int i) { return (litMask[i >> 3] >> (i & 7)) & 1; }
inline void setLit(int i, bool on) {
  if (on) litMask[i >> 3] |= 1 << (i & 7);
  else litMask[i >> 3] &= ~(1 << (i & 7));
}
inline bool isHunt(int i) { return (huntMask[i >> 3] >> (i & 7)) & 1; }
int countLit() {
  int n = 0;
  for (int i = 0; i < numLeds; i++) n += isLit(i) || isHunt(i);
  return n;
}
int countHunt() {
  int n = 0;
  for (int i = 0; i < numLeds; i++) n += isHunt(i);
  return n;
}

// "mode r g b [mirror] [cell_rad] [speed]" -> the clock/text style (missing fields keep the defaults).
fx::Style parseStyle(const String &s) {
  fx::Style st;
  int mode = st.mode, r = st.r, g = st.g, b = st.b, mirror = st.mirror;
  float cell = st.cellRad, speed = st.speed;
  int n = sscanf(s.c_str(), "%d %d %d %d %d %f %f", &mode, &r, &g, &b, &mirror, &cell, &speed);
  if (n >= 4) {
    st.mode = constrain(mode, 0, 3);
    st.r = constrain(r, 0, 255);
    st.g = constrain(g, 0, 255);
    st.b = constrain(b, 0, 255);
  }
  if (n >= 5) st.mirror = mirror != 0;
  if (n >= 6 && cell > 0) st.cellRad = cell;
  if (n >= 7 && speed > 0) st.speed = speed;
  return st;
}

// ---- chain config (NVS)
void loadConfig() {
  prefs.begin("livemap", true);
  board = prefs.getString("board", "devkit") == "domraem" ? BOARD_DOMRAEM : BOARD_DEVKIT;
  if (board == BOARD_DOMRAEM) {
    CANDIDATE_PINS = DOMRAEM_PINS;
    N_CANDIDATES = sizeof(DOMRAEM_PINS) / sizeof(DOMRAEM_PINS[0]);
  }
  String s = prefs.getString("chains", board == BOARD_DOMRAEM ? "18:400,16:400,14:400,2:400,13:400" : "16:400");
  drawSaved = prefs.getUChar("draw", 0);
  bookN = prefs.getUChar("bookn", 0);
  bookSec = prefs.getUChar("booksec", 6);
  fxEffect = prefs.getUChar("fx", fx::OFF);
  fxBrightness = prefs.getUChar("fxb", 64);
  String txt = prefs.getString("fxtext", "MERRY CHRISTMAS");
  String col = prefs.getString("fxcol", "");
  prefs.end();
  if (fxEffect < 0 || fxEffect >= fx::N_EFFECTS) fxEffect = fx::OFF;
  if (fxBrightness == 0) fxBrightness = 64;
  fx::setText(txt.c_str());
  fx::setStyle(parseStyle(col));
  numChains = 0;
  numLeds = 0;
  const char *p = s.c_str();
  while (*p && numChains < MAX_CHAINS) {
    int pin = atoi(p);
    const char *colon = strchr(p, ':');
    if (!colon) break;
    int count = atoi(colon + 1);
    bool ok = false;
    for (int k = 0; k < N_CANDIDATES; k++) ok |= CANDIDATE_PINS[k] == pin;
    if (ok && count > 0 && numLeds + count <= MAX_LEDS) {
      chains[numChains++] = {pin, count};
      numLeds += count;
    }
    p = strchr(colon, ',');
    if (!p) break;
    p++;
  }
}

// The fields the phone app reads: the chains, their total, the limits and the usable pins.
// Shared by "cfg" (as an object), "st" (appended to MappedNet's status) and the boot banner.
String configFields() {
  String j = "\"board\":\"" + String(boardName()) + "\",\"chains\":[";
  for (int c = 0; c < numChains; c++) {
    if (c) j += ",";
    j += "{\"pin\":" + String(chains[c].pin) + ",\"n\":" + String(chains[c].count) + "}";
  }
  j += "],\"total\":" + String(numLeds) + ",\"max\":" + String(MAX_LEDS);
  j += ",\"max_chains\":" + String(MAX_CHAINS) + ",\"pins\":[";
  for (int k = 0; k < N_CANDIDATES; k++) {
    if (k) j += ",";
    j += String(CANDIDATE_PINS[k]);
  }
  return j + "]";
}

String configJson() { return "{" + configFields() + "}"; }

void addStatusFields(String &j) { j += "," + configFields(); }

// FastLED needs the pin as a template argument, hence the switch.
#define ADD_PIN(P) case P: FastLED.addLeds<LED_TYPE, P, COLOR_ORDER>(leds + offset, count); break;
void addChain(int pin, int offset, int count) {
  switch (pin) {
    ADD_PIN(16) ADD_PIN(17) ADD_PIN(18) ADD_PIN(19) ADD_PIN(21) ADD_PIN(22) ADD_PIN(23)
    ADD_PIN(25) ADD_PIN(26) ADD_PIN(27) ADD_PIN(32) ADD_PIN(33) ADD_PIN(13) ADD_PIN(14) ADD_PIN(2)
    default: break;
  }
}

void handleCfg(const String &cmd) {
  if (cmd.length() <= 4) {
    MappedNet::reply("%s", configJson().c_str());
    return;
  }
  String s = cmd.substring(4);
  s.trim();
  prefs.begin("livemap", false);
  prefs.putString("chains", s);
  prefs.end();
  MappedNet::reply("Config saved: %s - restarting", s.c_str());
  delay(200);
  ESP.restart();
}

void handleBoard(const String &cmd) {
  String s = cmd.substring(5);
  s.trim();
  if (s.length() == 0) {
    MappedNet::reply("board %s (devkit or domraem)", boardName());
    return;
  }
  if (s != "devkit" && s != "domraem") {
    MappedNet::reply("Unknown board '%s' (devkit or domraem)", s.c_str());
    return;
  }
  prefs.begin("livemap", false);
  prefs.putString("board", s);
  if (s != boardName()) prefs.remove("chains");   // the other board's pins: start from its defaults
  prefs.end();
  MappedNet::reply("Board saved: %s - restarting", s.c_str());
  delay(200);
  ESP.restart();
}

// ---- lit set
int b64val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

// Decodes base64 from cmd[from] up to ';', '=' or the end into mask; bits past numLeds are cleared.
// Returns the index where it stopped, or -1 on a bad character.
int readMask(const String &cmd, size_t from, uint8_t *mask) {
  memset(mask, 0, sizeof(litMask));
  uint32_t acc = 0;
  int bits = 0;
  size_t out = 0, k = from;
  for (; k < cmd.length(); k++) {
    char c = cmd[k];
    if (c == ';') break;
    if (c == '=') continue;
    int v = b64val(c);
    if (v < 0) return -1;
    acc = (acc << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (out < sizeof(litMask)) mask[out++] = (acc >> bits) & 255;
    }
  }
  for (int i = numLeds; i < MAX_LEDS; i++) mask[i >> 3] &= ~(1 << (i & 7));
  return k;
}

// "M<base64>[;H<base64>]": the masks, byte (id-1)/8, bit (id-1)%8. Both are taken or neither.
void handleMask(const String &cmd) {
  static uint8_t lit[sizeof(litMask)], hunt[sizeof(litMask)];
  memset(hunt, 0, sizeof(hunt));
  int k = readMask(cmd, 1, lit);
  if (k >= 0 && (size_t)k < cmd.length()) {   // stopped at ';'
    if ((size_t)k + 1 < cmd.length() && cmd[k + 1] == 'H') k = readMask(cmd, k + 2, hunt);
    else k = -1;
  }
  if (k < 0) {
    MappedNet::reply("Bad mask");
    return;
  }
  memcpy(litMask, lit, sizeof(litMask));
  memcpy(huntMask, hunt, sizeof(huntMask));
  int h = countHunt();
  if (h) MappedNet::reply("Set: %d LEDs, hunt %d", countLit(), h);
  else MappedNet::reply("Set: %d LEDs", countLit());
}

void handleList(const String &cmd) {
  memset(litMask, 0, sizeof(litMask));
  memset(huntMask, 0, sizeof(huntMask));
  const char *p = strchr(cmd.c_str(), ':');
  while (p && *p) {
    p++;
    int n = atoi(p);
    if (n >= 1 && n <= numLeds) setLit(n - 1, true);
    p = strchr(p, ',');
  }
  MappedNet::reply("Set: %d LEDs", countLit());
}

// ---- code / steady
CRGB mapColour(int c) {
  return c == 0 ? CRGB(mapLevel, 0, 0) : c == 1 ? CRGB(0, mapLevel, 0) : CRGB(0, 0, mapLevel);
}

void showSteady() {
  FastLED.clear();
  if (steadyColour >= 0)
    for (int i = 0; i < numLeds; i++)
      if (isLit(i)) leds[i] = mapColour(steadyColour);
  FastLED.show();
}

// Shows the slot that is due now; touches the LEDs only when the slot changes, right away,
// so the slot edges are sharp in time. All chains are shown in parallel (RMT).
void showCode() {
  uint32_t slotMs = (uint32_t)(1000.0f / mapHz + 0.5f);
  int abs = (millis() - mapT0) / slotMs;
  if (abs == mapLastSlot) return;
  mapLastSlot = abs;
  const int period = 3 + CODE_DATA_LEN;
  int slot = abs % period;
  FastLED.clear();
  int huntSlot = abs % CODE_DATA_LEN;
  for (int i = 0; i < numLeds; i++) {
    if (isHunt(i)) {   // no sync slots: a short glimpse is all data
      int c = (pgm_read_dword(&CODES[i]) >> (2 * huntSlot)) & 3;
      leds[i] = c == 0 ? CRGB(huntLevel, 0, 0) : c == 1 ? CRGB(0, huntLevel, 0) : CRGB(0, 0, huntLevel);
      continue;
    }
    if (!isLit(i)) continue;
    int c = slot < 3 ? slot : (pgm_read_dword(&CODES[i]) >> (2 * (slot - 3))) & 3;
    leds[i] = mapColour(c);
  }
  FastLED.show();
}

// ---- effects
void saveFx() {
  prefs.begin("livemap", false);
  prefs.putUChar("fx", fxEffect);
  prefs.putUChar("fxb", fxBrightness);
  prefs.end();
}

void startFx(int effect) {
  fxEffect = effect;
  if (effect == fx::OFF) {
    mode = MODE_SOLID;
    solidColor = CRGB::Black;
    return;
  }
  mode = MODE_FX;
  fxLastMs = millis();
}

// A mapping or simple command takes over: the effect stops and is no longer resumed at boot.
void takeOver() {
  if (fxEffect == fx::OFF) return;
  fxEffect = fx::OFF;
  saveFx();
}

void saveDrawMode(uint8_t m);

// "off fire rainbow ... purple", for the replies.
String fxNames() {
  String s;
  for (int e = 0; e < fx::N_EFFECTS; e++) s += String(e ? " " : "") + fx::name(e);
  return s;
}

// "fx", "fx <name> [brightness]", "fxb <brightness>"
void handleFx(const String &cmd) {
  if (cmd.startsWith("fxb")) {
    int b = cmd.substring(3).toInt();
    if (b < 1 || b > 255) {
      MappedNet::reply("fxb 1-255");
      return;
    }
    fxBrightness = b;
    saveFx();
    MappedNet::reply("fx %s brightness %d", fx::name(fxEffect), fxBrightness);
    return;
  }
  String s = cmd.substring(2);
  s.trim();
  if (s.length() == 0) {
    MappedNet::reply("fx %s brightness %d (%s)", fx::name(fxEffect), fxBrightness, fxNames().c_str());
    return;
  }
  int sp = s.indexOf(' ');
  String name = sp < 0 ? s : s.substring(0, sp);
  int effect = fx::byName(name.c_str());
  if (effect < 0) {
    MappedNet::reply("Unknown effect '%s' (%s)", name.c_str(), fxNames().c_str());
    return;
  }
  if (sp >= 0) {
    int b = s.substring(sp + 1).toInt();
    if (b >= 1 && b <= 255) fxBrightness = b;
  }
  startFx(effect);
  saveFx();
  if (effect == fx::OFF && board == BOARD_DOMRAEM) {   // "off" really is off: the relay cuts the LEDs' V+
    digitalWrite(DOMRAEM_RELAY_PIN, LOW);
    powerOff = true;
    powerOffUntil = 0;
    powerOffByFx = true;
  }
  MappedNet::reply("fx %s brightness %d, %d LEDs", fx::name(fxEffect), fxBrightness, numLeds);
}

size_t canvasBytes() { return (size_t)numLeds * paint::CELL; }

bool readCanvas(const char *path, uint8_t *dst) {
  memset(dst, 0, (size_t)MAX_LEDS * paint::CELL);
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  f.read(dst, canvasBytes());
  f.close();
  return true;
}

bool writeCanvas(const char *path, const uint8_t *src) {
  File f = LittleFS.open(path, "w");
  if (!f) return false;
  size_t n = f.write(src, canvasBytes());
  f.close();
  return n == canvasBytes();
}

String pagePath(int k) { return "/page" + String(k) + ".bin"; }

// What the board resumes after a reboot: 0 nothing, 1 the drawing, 2 the book.
void saveDrawMode(uint8_t m) {
  if (m == drawSaved && m != 2) return;
  drawSaved = m;
  prefs.begin("livemap", false);
  prefs.putUChar("draw", m);
  if (m == 2) {
    prefs.putUChar("bookn", bookN);
    prefs.putUChar("booksec", bookSec);
  }
  prefs.end();
}

void startDraw(int b) {
  if (mode != MODE_DRAW || bookN > 0) {
    mode = MODE_DRAW;
    bookN = 0;
    memset(canvas, 0, (size_t)MAX_LEDS * paint::CELL);
    canvasUnsaved = false;
  }
  if (b >= 1 && b <= 255) fxBrightness = b;
}

bool startBook(int n, int sec) {
  for (int k = 1; k <= n; k++)
    if (!LittleFS.exists(pagePath(k))) return false;
  mode = MODE_DRAW;
  canvasUnsaved = false;
  bookN = n;
  bookSec = sec;
  bookPage = -1;
  bookT0 = millis();
  return true;
}

// Reads every waiting drawing packet into the canvas; rendered from loop().
void pollDraw() {
  if (!drawUdpStarted) {
    if (!(MappedNet::ethernetUp() || WiFi.status() == WL_CONNECTED)) return;
    drawUdp.begin(DRAW_PORT);
    drawUdpStarted = true;
  }
  static uint8_t buf[1472];
  for (int k = 0; k < 16; k++) {
    int len = drawUdp.parsePacket();
    if (len <= 0) return;
    len = drawUdp.read(buf, sizeof(buf));
    if (len < 6 || buf[0] != 'D') continue;
    bool cells = buf[1] == 'P';
    if (!cells && buf[1] != 'L') continue;
    int slot = 0, head = 6, per = 3;
    if (cells) {
      if (len < 8) continue;
      slot = buf[2];
      head = 8;
      per = paint::CELL;
    }
    int off = buf[head - 4] | (buf[head - 3] << 8), cnt = buf[head - 2] | (buf[head - 1] << 8);
    if (cnt > (len - head) / per) cnt = (len - head) / per;
    if (off >= numLeds || slot > MAX_PAGES) continue;
    if (off + cnt > numLeds) cnt = numLeds - off;
    uint8_t *dst;
    if (slot == 0) {   // the live canvas
      if (mode != MODE_DRAW || bookN > 0) {
        takeOver();
        startDraw(0);
      }
      dst = canvas;
    } else {           // a book page on its way in: the book (which uses canvasB) stops
      if (bookN > 0) {
        bookN = 0;
        memset(canvas, 0, (size_t)MAX_LEDS * paint::CELL);
      }
      dst = canvasB;
    }
    dst += (size_t)off * paint::CELL;
    bool changed = false;
    if (cells) {
      changed = memcmp(dst, buf + head, (size_t)cnt * paint::CELL) != 0;
      if (changed) memcpy(dst, buf + head, (size_t)cnt * paint::CELL);
    } else {
      for (int i = 0; i < cnt; i++) {
        const uint8_t cell[paint::CELL] = {buf[head + 3 * i], buf[head + 3 * i + 1], buf[head + 3 * i + 2], 0, 0, 0};
        if (memcmp(dst + i * paint::CELL, cell, paint::CELL)) {
          memcpy(dst + i * paint::CELL, cell, paint::CELL);
          changed = true;
        }
      }
    }
    if (changed && slot == 0) {
      canvasUnsaved = true;
      canvasChangedMs = millis();
    }
  }
}

// One frame of the drawing or the book.
void showDraw() {
  uint32_t now = millis();
  if (now - drawLastShow < 25) return;
  drawLastShow = now;
  float mix = 0;
  const uint8_t *b = nullptr;
  if (bookN > 0) {
    uint32_t period = (uint32_t)bookSec * 1000u, el = now - bookT0;
    int page = (int)((el / period) % (uint32_t)bookN);
    if (page != bookPage) {   // the page that was fading in becomes the page; fetch the one after it
      if (bookPage < 0) readCanvas(pagePath(page + 1).c_str(), canvas);
      else { uint8_t *t = canvas; canvas = canvasB; canvasB = t; }
      readCanvas(pagePath((page + 1) % bookN + 1).c_str(), canvasB);
      bookPage = page;
    }
    uint32_t within = el % period, fade = period < 2000u ? period / 2 : 1000u;
    if (bookN > 1 && within > period - fade) {
      mix = (float)(within - (period - fade)) / (float)fade;
      b = canvasB;
    }
  } else if (canvasUnsaved && now - canvasChangedMs > 4000) {
    canvasUnsaved = false;
    writeCanvas("/draw.bin", canvas);
    saveDrawMode(1);
  }
  paint::render(canvas, b, mix, numLeds, &TREE_XYZ[0][0], TREE_COUNT, now, (uint8_t *)leds);   // CRGB is r, g, b
  FastLED.setBrightness(fxBrightness);
  FastLED.show();
}

// "page <k>": the uploaded slot becomes page k of the flip book.  "book <n> <sec>": play.  "book": what plays.
void handleBook(const String &cmd) {
  if (cmd.startsWith("page")) {
    int k = cmd.substring(4).toInt();
    if (k < 1 || k > MAX_PAGES) {
      MappedNet::reply("page 1-%d", MAX_PAGES);
      return;
    }
    bool ok = writeCanvas(pagePath(k).c_str(), canvasB);
    MappedNet::reply("page %d %s crc=%08x", k, ok ? "ok" : "FAIL", (unsigned)paint::crc32(canvasB, canvasBytes()));
    return;
  }
  String a = cmd.substring(4);
  a.trim();
  if (a.length() == 0) {
    MappedNet::reply("book n=%d sec=%d (now: %s, at boot: %s)", bookN, bookSec,
                     mode != MODE_DRAW ? "something else" : bookN > 0 ? "book" : "drawing",
                     drawSaved == 2 ? "book" : drawSaved == 1 ? "drawing" : "nothing");
    return;
  }
  int sp = a.indexOf(' ');
  int n = a.toInt(), sec = sp > 0 ? a.substring(sp + 1).toInt() : 6;
  if (n < 1 || n > MAX_PAGES || sec < 1 || sec > 250) {
    MappedNet::reply("book <1-%d pages> <1-250 s>", MAX_PAGES);
    return;
  }
  takeOver();
  if (!startBook(n, sec)) {
    MappedNet::reply("book FAIL: a page is missing");
    return;
  }
  saveDrawMode(2);
  MappedNet::reply("book n=%d sec=%d", bookN, bookSec);
}

// "txt <text>": the text for the "text" effect.
void handleText(const String &cmd) {
  String s = cmd.substring(3);
  s.trim();
  fx::setText(s.c_str());
  prefs.begin("livemap", false);
  prefs.putString("fxtext", s);
  prefs.end();
  MappedNet::reply("Text: %s", fx::text());
}

// "fxc <mode> <r> <g> <b> [mirror] [cell_rad] [speed]": how the clock/text is coloured.
void handleStyle(const String &cmd) {
  String s = cmd.substring(3);
  s.trim();
  if (s.length() == 0) {
    const fx::Style &st = fx::style();
    MappedNet::reply("fxc %d %d %d %d %d %.3f %.2f", st.mode, st.r, st.g, st.b, st.mirror ? 1 : 0, st.cellRad, st.speed);
    return;
  }
  fx::setStyle(parseStyle(s));
  prefs.begin("livemap", false);
  prefs.putString("fxcol", s);
  prefs.end();
  const fx::Style &st = fx::style();
  MappedNet::reply("fxc mode %d colour %d,%d,%d mirror %d cell %.3f speed %.2f", st.mode, st.r, st.g, st.b,
                   st.mirror ? 1 : 0, st.cellRad, st.speed);
}

// "time <epoch>": the phone's time (UTC seconds), for the clock.
void handleTime(const String &cmd) {
  long long epoch = atoll(cmd.c_str() + 4);
  if (epoch > 1600000000LL) {
    struct timeval tv = {(time_t)epoch, 0};
    settimeofday(&tv, nullptr);
  }
  time_t nowT = time(nullptr);
  struct tm tm;
  localtime_r(&nowT, &tm);
  if (nowT > 1600000000) MappedNet::reply("Time: %02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
  else MappedNet::reply("Time unknown (send time <epoch>)");
}

// "power", "power on", "power off", "power <sec>": the relay that feeds the LEDs (DOMRAEM).
void handlePower(const String &cmd) {
  if (board != BOARD_DOMRAEM) {
    MappedNet::reply("power: only the DOMRAEM board has an output relay");
    return;
  }
  String a = cmd.substring(5);
  a.trim();
  if (a == "on") {
    powerOffByFx = false;
    if (powerOff) {
      powerOffUntil = millis();   // loop() switches it on (and waits for the LEDs to wake up)
      if (powerOffUntil == 0) powerOffUntil = 1;
    }
    MappedNet::reply("power on");
  } else if (a == "off") {
    digitalWrite(DOMRAEM_RELAY_PIN, LOW);
    powerOff = true;
    powerOffUntil = 0;
    MappedNet::reply("power off");
  } else if (a.length() == 0) {
    MappedNet::reply(powerOff && !powerOffUntil ? "power off" : "power on");
  } else {
    int sec = a.toInt();
    if (sec < 1) sec = 1;
    if (sec > 30) sec = 30;
    digitalWrite(DOMRAEM_RELAY_PIN, LOW);
    powerOff = true;
    powerOffUntil = millis() + (uint32_t)sec * 1000u;
    if (powerOffUntil == 0) powerOffUntil = 1;
    MappedNet::reply("power off for %d s", sec);
  }
}

void handleCommand(const String &cmd) {
  char c = cmd[0];
  if (cmd.startsWith("cfg")) { handleCfg(cmd); return; }
  if (cmd == "board" || cmd.startsWith("board ")) { handleBoard(cmd); return; }
  if (cmd.startsWith("fxc")) { handleStyle(cmd); return; }
  if (cmd.startsWith("fx")) { handleFx(cmd); return; }
  if (cmd.startsWith("txt")) { handleText(cmd); return; }
  if (cmd.startsWith("time")) { handleTime(cmd); return; }
  if (cmd == "power" || cmd.startsWith("power ")) { handlePower(cmd); return; }
  if (cmd.startsWith("page") || cmd == "book" || cmd.startsWith("book ")) { handleBook(cmd); return; }
  if (cmd == "draw" || cmd.startsWith("draw ")) {
    takeOver();
    startDraw(cmd.length() > 5 ? cmd.substring(5).toInt() : 0);
    MappedNet::reply("draw brightness %d, %d LEDs, UDP %d", fxBrightness, numLeds, DRAW_PORT);
    return;
  }
  if (c == 'M') { handleMask(cmd); return; }
  if (c == 'Z') { handleList(cmd); return; }
  if (c == 'A') {
    memset(huntMask, 0, sizeof(huntMask));
    for (int i = 0; i < numLeds; i++) setLit(i, true);
    MappedNet::reply("Set: %d LEDs", numLeds);
    return;
  }
  if (c == 'V') {
    mapLevel = constrain(cmd.substring(1).toInt(), 1, 255);
    MappedNet::reply("Level %d", mapLevel);
    return;
  }
  if (c == 'W') {
    huntLevel = constrain(cmd.substring(1).toInt(), 1, 255);
    MappedNet::reply("Hunt level %d", huntLevel);
    return;
  }
  if (c == 'Y') {
    takeOver();
    char k = cmd.length() > 1 ? cmd[1] : '0';
    steadyColour = k == 'r' ? 0 : k == 'g' ? 1 : k == 'b' ? 2 : -1;
    mode = MODE_STEADY;
    FastLED.setBrightness(255);
    MappedNet::reply("Steady %c: %d LEDs, level %d", k, countLit(), mapLevel);
    return;
  }
  if (c == 'K') {
    takeOver();
    float hz = cmd.substring(1).toFloat();
    float newHz = hz > 0 ? constrain(hz, 1.0f, 30.0f) : mapHz;
    // A repeated K (the reply got lost on the WiFi) must not restart the running code.
    if (mode != MODE_CODE || newHz != mapHz) {
      mapHz = newHz;
      mode = MODE_CODE;
      mapT0 = millis();
      mapLastSlot = -1;
    }
    FastLED.setBrightness(255);
    MappedNet::reply("Code: %d LEDs, %.1f Hz, level %d", countLit(), mapHz, mapLevel);
    return;
  }
  if (c == '#' && cmd.length() == 7) {
    takeOver();
    mode = MODE_SOLID;
    FastLED.setBrightness(255);
    solidColor = CRGB(strtoul(cmd.c_str() + 1, nullptr, 16));
    MappedNet::reply("All %s", cmd.c_str());
    return;
  }
  if (c == '=') {
    brightness = constrain(cmd.substring(1).toInt(), 0, 255);
    FastLED.setBrightness(brightness);
    MappedNet::reply("Brightness %d", brightness);
    return;
  }
  if (isdigit(c)) {
    takeOver();
    int n = cmd.toInt();
    if (n == 0) {
      mode = MODE_SOLID;
      solidColor = CRGB::Black;
      MappedNet::reply("Off");
    } else if (n >= 1 && n <= numLeds) {
      mode = MODE_SINGLE;
      singleIndex = n - 1;
      FastLED.setBrightness(brightness);
      MappedNet::reply("LED %d", n);
    } else {
      MappedNet::reply("LED must be 1-%d", numLeds);
    }
    return;
  }
  if (strchr("rgbwc", c)) takeOver();
  switch (c) {
    case 'r': mode = MODE_SOLID; solidColor = CRGB::Red; FastLED.setBrightness(brightness); break;
    case 'g': mode = MODE_SOLID; solidColor = CRGB::Green; FastLED.setBrightness(brightness); break;
    case 'b': mode = MODE_SOLID; solidColor = CRGB::Blue; FastLED.setBrightness(brightness); break;
    case 'w': mode = MODE_SOLID; solidColor = CRGB::White; FastLED.setBrightness(brightness); break;
    case 'c': mode = MODE_CHASE; FastLED.setBrightness(brightness); break;
    case 'v':
      MappedNet::reply("livemap %s built %s %s, %d LEDs on %d chains", MappedNet::buildId(), __DATE__, __TIME__,
                       numLeds, numChains);
      return;
    default:
      MappedNet::reply("Unknown command '%s'", cmd.c_str());
      return;
  }
  MappedNet::reply("OK %s", cmd.c_str());
}

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;
  if (!MappedNet::handleBuiltin(cmd)) handleCommand(cmd);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  loadConfig();
  if (board == BOARD_DOMRAEM) {
    pinMode(DOMRAEM_RELAY_PIN, OUTPUT);
    digitalWrite(DOMRAEM_RELAY_PIN, HIGH);   // the V+ outputs are behind a relay on this board
    MappedNet::enableEthernet({5, 23, 33});  // LAN8720: power, MDC, MDIO (clock on GPIO0)
  }
  int offset = 0;
  for (int c = 0; c < numChains; c++) {
    addChain(chains[c].pin, offset, chains[c].count);
    offset += chains[c].count;
  }
  FastLED.setBrightness(brightness);
  // No firmware power cap: the PSU's current limit is the guard rail.
  FastLED.clear(true);
  memset(litMask, 0, sizeof(litMask));
  fx::begin(numLeds);
  int counts[MAX_CHAINS];
  for (int c = 0; c < numChains; c++) counts[c] = chains[c].count;
  fx::setChains(counts, numChains);              // "confetti" runs every chain at its own pace
  canvas = (uint8_t *)calloc((size_t)MAX_LEDS * paint::CELL, 1);
  canvasB = (uint8_t *)calloc((size_t)MAX_LEDS * paint::CELL, 1);
  if (!LittleFS.begin(true)) Serial.println("LittleFS failed");   // formats the first time
  int resumeBook = bookN;
  bookN = 0;
  if (fxEffect != fx::OFF) startFx(fxEffect);   // the saved effect resumes (e.g. after a brownout)
  else if (drawSaved == 2 && resumeBook >= 1 && resumeBook <= MAX_PAGES && bookSec >= 1) startBook(resumeBook, bookSec);
  else if (drawSaved == 1 && readCanvas("/draw.bin", canvas)) mode = MODE_DRAW;

  delay(500);
  Serial.println("\n=== ChristmasMapper livemap ===");
  Serial.println(configJson());
  Serial.printf("fx %s brightness %d\n", fx::name(fxEffect), fxBrightness);
  configTzTime(MAPPED_TZ, "pool.ntp.org", "time.google.com");   // for the clock; the app sends "time" too
  MappedNet::setStatusExtender(addStatusFields);  // "st" also lists chains, total, max and pins
  MappedNet::begin(handleCommand, "livemap");
}

void loop() {
  MappedNet::loop();
  handleSerial();
  if (MappedNet::otaInProgress()) return;
  pollDraw();            // also while the power is off: a drawing packet switches it on again
  if (powerOffByFx && !(mode == MODE_SOLID && solidColor == CRGB(CRGB::Black))) {   // something to show after "fx off"
    powerOffByFx = false;
    powerOffUntil = millis();
    if (powerOffUntil == 0) powerOffUntil = 1;
  }
  if (powerOff) {        // "power": no data while V+ is off (the LEDs would feed on the data line)
    if (!powerOffUntil || (int32_t)(millis() - powerOffUntil) < 0) return;
    powerOff = false;
    powerOffUntil = 0;
    digitalWrite(DOMRAEM_RELAY_PIN, HIGH);
    delay(150);          // the LEDs wake up before the next frame
  }

  static int chasePos = 0;
  static uint32_t lastStep = 0;

  pollDraw();
  if (mode == MODE_DRAW) {   // the living paint: ~40 frames/s
    showDraw();
    return;
  }
  if (drawSaved) saveDrawMode(0);   // something else runs now: the drawing/book is not resumed at boot
  if (mode == MODE_CODE) {   // no delay: slot edges must be on time
    showCode();
    return;
  }
  if (mode == MODE_FX) {     // ~40 frames/s at most (60 for confetti); show() itself takes ~12 ms for 400 LEDs per chain
    uint32_t now = millis();
    if (now - fxLastMs < (fxEffect == fx::CONFETTI ? 16u : 25u)) return;
    float dt = (now - fxLastMs) * 0.001f;
    fxLastMs = now;
    float t = (now % 3600000UL) * 0.001f;   // wraps hourly, keeps float precision
    if (fxEffect == fx::CLOCK) {
      time_t nowT = time(nullptr);
      if (nowT > 1600000000) {
        struct tm tm;
        localtime_r(&nowT, &tm);
        fx::setClock(tm.tm_hour * 3600 + tm.tm_min * 60 + tm.tm_sec);
      } else {
        fx::setClock(-1);
      }
    }
    fx::render(fxEffect, t, dt, reinterpret_cast<fx::RGB *>(leds), numLeds);
    FastLED.setBrightness((fxEffect == fx::RED || fxEffect == fx::PURPLE) ? 255 : fxBrightness);
    FastLED.show();
    return;
  }
  switch (mode) {
    case MODE_STEADY:
      showSteady();
      delay(10);
      return;
    case MODE_SOLID:
      fill_solid(leds, numLeds, solidColor);
      break;
    case MODE_SINGLE:
      FastLED.clear();
      leds[singleIndex] = CRGB::White;
      break;
    case MODE_CHASE:
      if (millis() - lastStep > 50) {
        lastStep = millis();
        FastLED.clear();
        leds[chasePos] = CRGB::White;
        chasePos = (chasePos + 1) % max(numLeds, 1);
      }
      break;
    default:
      break;
  }
  FastLED.show();
  delay(10);
}

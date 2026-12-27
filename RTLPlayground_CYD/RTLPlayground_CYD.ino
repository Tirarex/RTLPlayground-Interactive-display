/*
  RTLPlayground CYD monitor v20 - styled after the RTLPlayground web UI
  Board:  ESP32-2432S028 (CYD), 320x240 landscape
  Libs:   TFT_eSPI, XPT2046_Touchscreen. Fonts are in fonts.h
  Wiring: Switch TX -> CN1 IO27,  Switch RX <- CN1 IO22,  GND -> GND, 115200 8N1

  Top:    port strip. Tap a port for details, tap it again to close.
  Below:  packet rates of the linked ports.
  TxGood/RxGood are packet counters, so rates are packets/s (pps).

  CLI commands used (the switch console has no login, it echoes typed chars):
    stat          every 1.5 s   port table, incl. the per-port learned-MAC count
    temp          every 10 s    ASIC temperature
    sfp           every 10 s    SFP EEPROM identity and DDM/DDOM readings
    hostname/ip/mac/version/    slow round-robin, one command per SLOW_POLL_MS,
    unifi status/                 which fills the Info page, the UNIFI row of
    vlan show/health/             Home and the VLAN row of a port card.
    port <n> show                  "health" (switch uptime, CPU load, stack
                                   headroom), "unifi status" and "port <n> show"
                                   depend on build options of the switch: two
                                   "Unknown command" answers in a row drop that
                                   slot, and "unifi status" can also be turned
                                   off in Settings. A row whose command the
                                   switch does not have is not drawn at all.
  Only one query is in flight at a time (see pending), so the answers cannot be
  confused with each other or with the asynchronous SFP hot-plug lines. Commands
  are sent only in a quiet UART gap, with one exception: while no stat table has
  arrived for BLIND_MS the gap rule is dropped, because a switch that prints
  continuously (boot log, hot-plug storm, another terminal on the same console)
  would otherwise keep the monitor from ever asking again. After BLIND_CR_MS a
  bare CR goes out first, which frees the console's line editor, and the parsing
  context is reset. The "waiting" and "no data" screens show commands sent, bytes
  received and bytes/s, which is what tells a silent switch apart from an answer
  this parser does not recognise.

  Counter note (port_stats_print() in the firmware): the "stat" table prints
  TxGood, TxBad, RxGood, RxBad, but TxBad and RxBad are the LOW and the HIGH
  word of the same per-port ERR_PKTS counter, not two independent counters.
  The 4th column is therefore the carry word of the error counter and stays 0
  until a port has more than 2^32 error packets. Errors are kept as one 64-bit
  counter here (errHigh:errLow) so the display neither shows a fake "Rx errors"
  value nor loses errors when the low word wraps.

  Two numbers are measured by the monitor, not by the switch, because the CLI
  has no source for them: how long the current link state of a port lasts, and
  how often that port went down since the monitor booted (flaps).

  A reboot of the switch is written to the journal as SWITCH REBOOT. Two things
  can reveal it: the boot banner the switch prints before its console exists, and
  in a switch built with HEALTH, the uptime counter of "health" going down. The
  banner is the one that works everywhere, because otherwise a reboot only shows
  as counters that stop growing.

  The "sfp" answer also carries the module's own fault word (SFF-8472 A2:110):
  Rx loss of signal, Tx fault and Tx disabled. Those three explain an optical
  port that stays down, so they are put in front of the module identity and tint
  the tile border. DDM values here are the raw A2 words: a "~" marks a module
  whose readings the switch would have to calibrate with constants that this CLI
  does not print.

  Two palettes are built in and picked in Settings: the dark theme of the
  RTLPlayground web UI (same colours as its html/index.html), and the neutral
  near-black of the current UniFi Network UI. A theme is only a row of colours;
  no view has layout that depends on it.
*/

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <math.h>
#include <Preferences.h>
#include "fonts.h"

// ---------- settings ----------
#define XPT2046_IRQ   36
#define XPT2046_MOSI  32
#define XPT2046_MISO  39
#define XPT2046_CLK   25
#define XPT2046_CS    33
#define ROTATE_180     0
#define INVERT_COLORS  1
#define SWITCH_RX_PIN 27
#define SWITCH_TX_PIN 22
#define SWITCH_BAUD   115200
#define BACKLIGHT_PIN 21
#define DEBUG_UART 1          // 1 = echo switch lines to USB serial
#define DEBUG_BRIDGE 0        // 1 = forward keys typed in the Serial Monitor to
                              // the switch console. Only for reading the output
                              // of a command this display does not ask about:
                              // the monitor itself is read-only, and a bridge
                              // build lets anything be typed into the switch, so
                              // it must never be the build that runs on the wall.

static const uint32_t POLL_MS      = 1500;
static const uint32_t OFFLINE_MS   = 10000;
static const uint8_t BRIGHTNESS_LEVELS[5] = { 51, 102, 153, 204, 255 };
static const uint32_t SCREEN_TIMEOUTS[5] = { 0, 300000UL, 1800000UL, 3600000UL, 18000000UL };
static const char *SCREEN_TIMEOUT_LABELS[5] = { "OFF", "5 MIN", "30 MIN", "60 MIN", "5 HOURS" };
static const uint32_t MAX_PPS = 15000000;      // above 10G line rate = counter reset
static const uint32_t SLOW_POLL_MS  = 6000;    // one info command per slot
static const uint32_t PENDING_MS    = 1500;    // answer window for one command
static const uint32_t INFO_FRESH_MS = 90000;   // trust info/UniFi answers this long
static const uint32_t BLIND_MS      = 3000;    // no stat table this long -> escape mode
static const uint32_t BLIND_CR_MS   = 10000;   // also drop the console's input line

static const int MAX_PORTS = 9;
static const int SAMPLES   = 60;
enum Align : uint8_t { LEFT, CENTER, RIGHT };
static const int BAND_H    = 40;
static const int STRIP_H   = 56;
static const int NAV_Y = 214;
static const int NAV_H = 26;
static const int CONTENT_BOTTOM = 210;
static const int EVENT_CAP = 24;

// ---------- themes ----------
// Rounded (not truncated) to RGB565, otherwise the dark greys turn greenish.
#define RGB(r,g,b) (uint16_t)(((((r)*31+127)/255)<<11) | ((((g)*63+127)/255)<<5) | (((b)*31+127)/255))
// Every view draws with the C_* names, so a theme is one row of this table:
// applyTheme() copies it into `pal` and the next frame is redrawn. Nothing else
// in the sketch picks a colour of its own.
enum Theme : uint8_t { THEME_RTLPG, THEME_UNIFI, THEME_COUNT };

struct Palette {
  uint16_t bg, panel, panel2, bd, fg, fg2;   // surfaces and text
  uint16_t ac, cy, bad;                      // accent, TX, faults
  uint16_t s100, s1g, s2g5, s10g;            // link speeds
  uint8_t tint;                              // how much of a speed colour a lit tile gets
};

static const Palette PALETTES[THEME_COUNT] = {
  // The dark theme of the RTLPlayground web UI (html/index.html).
  { RGB(14,17,22), RGB(22,27,34), RGB(31,38,46), RGB(44,51,60), RGB(230,237,243),
    RGB(141,150,160), RGB(76,142,247), RGB(57,197,207), RGB(248,81,73),
    RGB(210,153,34), RGB(63,185,80), RGB(45,212,191), RGB(88,166,255), 10 },
  // UniFi Network as it looks today: neutral near-black, cards a half step
  // lighter, hairline grid, and one soft sky blue doing all the accent work.
  // Its charts add green, amber and purple, which is what the speed colours use.
  { RGB(11,12,15), RGB(22,23,27), RGB(28,30,35), RGB(42,45,51), RGB(236,238,242),
    RGB(140,146,156), RGB(79,163,227), RGB(34,199,232), RGB(240,68,56),
    RGB(224,165,38), RGB(0,210,106), RGB(25,190,176), RGB(177,75,244), 12 },
};

const char *THEME_NAMES[THEME_COUNT] = { "RTLPG", "UniFi" };

Palette pal = PALETTES[THEME_RTLPG];   // set from Preferences in setup()

#define C_BG     pal.bg
#define C_PANEL  pal.panel
#define C_PANEL2 pal.panel2
#define C_BD     pal.bd
#define C_FG     pal.fg
#define C_FG2    pal.fg2
#define C_AC     pal.ac
#define C_CY     pal.cy
#define C_BAD    pal.bad
#define C_S100   pal.s100
#define C_S1G    pal.s1g
#define C_S2G5   pal.s2g5
#define C_S10G   pal.s10g

// ---------- data ----------
struct Port {
  bool seen, link, sfp, noSfp, off, hasMacs;
  uint16_t mbps, macs;
  char speed[8];                   // link text exactly as the switch prints it
  uint32_t tx, rx;                 // TxGood / RxGood, in packets
  uint32_t errLow, errHigh;        // ERR_PKTS low and high word (see file header)
  uint32_t linkSince;              // when the link last came up (0 while down)
  uint16_t flaps;                  // link losses seen since the monitor booted
  uint32_t txPps, rxPps;
  uint32_t sampledAt;
  uint32_t in[SAMPLES], out[SAMPLES];
};

TFT_eSPI tft;
uint16_t fb[320 * BAND_H];          // one band of the screen
SPIClass touchSPI(VSPI);
XPT2046_Touchscreen touch(XPT2046_CS, XPT2046_IRQ);
HardwareSerial Sw(2);

Port port[MAX_PORTS];
int portCount = 0;
int selected = 0;                  // Port 1 is selected by default
int histHead = 0, histCount = 0;
char line[240];
int lineLen = 0;
bool lineOverflow = false;
uint32_t lastPoll = 0, lastStat = 0, lastSample = 0, lastDraw = 0;
uint32_t lastSfpPoll = 0, lastTempPoll = 0, lastSlowPoll = 0, lastSend = 0;
bool sfpAwaitVendor = false;
uint32_t lastTouch = 0, rxBytes = 0, lastRxAt = 0;
uint32_t cmdsSent = 0;      // commands typed into the switch console
uint32_t rxPerSec = 0, rxSecBase = 0, lastRateSec = 0;   // bytes/s, shown blind
uint32_t lastCr = 0;        // last time a bare CR was sent to free the console
Preferences settingsStore;
uint8_t brightnessLevel = 4;   // 1..5, default 100%
uint8_t timeoutLevel = 0;      // OFF by default
bool unifiEnabled = true;      // ask the switch about its UniFi agent
uint8_t themeLevel = THEME_RTLPG;  // which palette is drawn with
bool online = false, dirty = true, dimmed = false;

int oy = 0;

// SFP EEPROM is queried through the switch CLI "sfp" command.
// ---------- navigation / event journal ----------
enum Page : uint8_t { PAGE_HOME, PAGE_PORTS, PAGE_EVENTS, PAGE_INFO, PAGE_SETTINGS };
Page page = PAGE_HOME;

struct Event {
  uint32_t at;
  uint8_t port;
  uint8_t kind;       // 1 link, 2 speed, 3 errors, 4 SFP module / optical signal,
                      // 5 the switch itself (reboot), which has no port
  uint32_t value;     // kind 1: 1 up, 0 down; kind 4: 1 inserted, 0 removed,
                      //         2 loss of signal, 3 signal restored
};
Event events[EVENT_CAP];
uint8_t eventHead = 0, eventCount = 0;
uint8_t eventScroll = 0;
// DDM/DDOM values are the raw SFF-8472 A2 page words the "sfp" command prints:
// temp (1/256 C, signed), Vcc (100 uV), bias (2 uA), Tx/Rx power (0.1 uW).
struct SfpInfo { bool valid, ddm, intCal; char vendor[17]; char part[17]; char revision[5];
                 char mode[17]; int16_t temp16; uint16_t vcc, bias, txPwr, rxPwr;
                 uint8_t rateCode, encoding, signal, state; };
SfpInfo sfpInfo[MAX_PORTS];
int8_t sfpPendingPort = -1;

// ---------- live system information (filled by the CLI, "--" until answered) ----------
char systemHostname[33] = "--";
char systemIp[16] = "--";
char systemMac[20] = "--";
char systemVersion[40] = "--";
char systemBuilt[24] = "--";
char systemHardware[40] = "--";
char systemTemp[16] = "--";                  // ASIC temperature, e.g. "45.7 C"
uint32_t infoAt = 0;                         // when the last info answer was accepted

// One query is in flight at a time, otherwise the answers cannot be told apart
// from the stat table or from the asynchronous SFP hot-plug lines.
enum Pending : uint8_t { PEND_NONE, PEND_SFP, PEND_HOSTNAME, PEND_IP, PEND_MAC,
                         PEND_VERSION, PEND_UNIFI, PEND_VLAN, PEND_HEALTH,
                         PEND_PORTSHOW };
Pending pending = PEND_NONE;
uint32_t pendingAt = 0;
char sentCmd[24];                            // the console echoes typed chars, skip that echo

// UniFi agent state, from "unifi status" (goodtop-unifi fork). The agent is a
// build option of the switch firmware, so querying it can be turned off.
// "supported" only goes false after the switch has answered "Unknown command"
// twice, so it means "proven missing" rather than "not answered yet".
struct UniFi {
  bool supported, adopted, gcm;
  char state[16], ctrl[30], uplink[20], informs[20];
};
UniFi unifi = { true };

// What the switch says about itself in "health" - a build option of the switch
// firmware (HEALTH), so the answer may be "Unknown command". All numbers of this
// answer are printed in hexadecimal by print_byte()/print_short()/print_long(),
// except the two CPU percentages, which are decimal.
//
//   up 00003a2f ticks 0x00001234 loops 0x000004b2 rx 0x0000
//   link max 04 slow 0x0000        one line per phase of the main loop
//   cpu busy 12% max 34%
//   sp 9c untouched 5a             bytes of painted stack never used
//   httpd left 0x0000 entry 00 stp 01 mvlan 0x0001
enum { PH_LINK, PH_SFP, PH_RX, PH_TX, PH_STP, PH_CMD, PH_LLDP, PH_N };
struct Health {
  bool supported;                 // false only after two "Unknown command" answers
  bool stackSeen;                 // "untouched" really was reported
  uint32_t up;                    // seconds since the switch booted
  uint8_t busy, busyMax;          // CPU load of the switch, %
  uint16_t untouched;             // stack headroom, bytes
  uint16_t phSlow[PH_N];          // times a phase ran past its slot
};
Health health = { true };

// Per-port VLAN membership from "vlan show", which prints
//   Port<TAB>PVID<TAB>Type<TAB>Filtering
// Type is the frame type the port accepts for untagged/tagged traffic.
enum VlanType : uint8_t { VLAN_NONE, VLAN_UNTAGGED, VLAN_TAGGED, VLAN_ANY };
uint16_t portVlan[MAX_PORTS];
uint8_t portVlanType[MAX_PORTS];
bool portVlanFilter[MAX_PORTS], portVlanKnown[MAX_PORTS];
uint16_t vlanSeenMask = 0;         // one answer may also list the CPU port

// Port configuration from "port <n> show", which is the only CLI command that
// gives the name the operator typed for a port and what the link negotiated.
// It works on one port at a time, so one slow slot per round walks the ports;
// this data hardly changes.
char portName[MAX_PORTS][32];    // PORT_NAME_SIZE in the switch
uint8_t portRole[MAX_PORTS];     // 0 not answered, 1 master, 2 slave
uint8_t portPause[MAX_PORTS];    // bit 7 answered, bit 0 TX, bit 1 RX
int8_t portShowIdx = -1;         // port the current answer belongs to
uint8_t showPort = 0;            // next port to ask about, 0-based
bool portShowSupported = true;   // "port <n> show" exists in this firmware

// The slow info commands are queried one per slot, in this order, so the whole
// round takes 8 * SLOW_POLL_MS and only one answer is ever in flight. The last
// slot is "port <n> show" for one port per round; its command is built in loop().
static const char *SLOW_CMDS[] = { "hostname", "ip", "mac", "version",
                                   "unifi status", "vlan show", "health",
                                   "port show" };
static const Pending SLOW_PENDING[] = { PEND_HOSTNAME, PEND_IP, PEND_MAC, PEND_VERSION,
                                        PEND_UNIFI, PEND_VLAN, PEND_HEALTH,
                                        PEND_PORTSHOW };
static const uint8_t SLOW_N = sizeof(SLOW_CMDS) / sizeof(SLOW_CMDS[0]);
uint8_t slowIdx = 0;

// A slot the switch firmware cannot answer is skipped rather than asked again:
// "unifi status" needs the UniFi agent and "health" needs the HEALTH build
// option, and both answer "Unknown command" without them.
static bool slowSkip(uint8_t idx) {
  if (SLOW_PENDING[idx] == PEND_UNIFI) return !unifiEnabled || !unifi.supported;
  if (SLOW_PENDING[idx] == PEND_HEALTH) return !health.supported;
  // Nothing to ask about until the switch has reported its ports.
  if (SLOW_PENDING[idx] == PEND_PORTSHOW) return portCount == 0 || !portShowSupported;
  return false;
}

// The firmware prints the single per-port ERR_PKTS counter as two words: the
// low word under "TxBad" and the high word under "RxBad" (see file header), so
// the display keeps them as one counter instead of two independent ones.
uint64_t errTotal(const Port &p) { return ((uint64_t)p.errHigh << 32) | p.errLow; }

void addEvent(uint8_t portNo, uint8_t kind, uint32_t value) {
  Event &e = events[eventHead];
  e.at = millis(); e.port = portNo; e.kind = kind; e.value = value;
  eventHead = (eventHead + 1) % EVENT_CAP;
  if (eventCount < EVENT_CAP) eventCount++;
  dirty = true;
}


// ---------- backlight ----------
void setLight(bool off) {
  dimmed = off;
  analogWrite(BACKLIGHT_PIN, off ? 0 : BRIGHTNESS_LEVELS[brightnessLevel]);
}
void wake() {
  lastTouch = millis();
  if (dimmed) setLight(false);
}

// ---------- parsing ----------
uint16_t speedMbps(const char *s) {
  if (strstr(s, "2500") || strstr(s, "2.5")) return 2500;
  if (strstr(s, "10000") || strstr(s, "10G")) return 10000;
  if (strstr(s, "5000") || strstr(s, "5G")) return 5000;
  if (strstr(s, "1000") || strstr(s, "1G")) return 1000;
  if (strstr(s, "100")) return 100;
  if (strstr(s, "10")) return 10;
  return 0;
}

uint32_t rate(uint32_t now, uint32_t before, uint32_t dt) {
  uint64_t v = (uint64_t)(uint32_t)(now - before) * 1000ULL / dt;
  return v > MAX_PPS ? 0 : (uint32_t)v;
}


static int findPresentSfpPort() {
  // Prefer the port identified by the asynchronous insertion event.
  if (sfpPendingPort >= 0 && sfpPendingPort < MAX_PORTS &&
      port[sfpPendingPort].sfp && !port[sfpPendingPort].noSfp)
    return sfpPendingPort;

  // Fallback for modules that were already inserted before the CYD booted.
  for (int i = 0; i < portCount; ++i)
    if (port[i].sfp && !port[i].noSfp) return i;
  return -1;
}

static void copyTrimmed(char *dst, size_t dstSize, const char *src, size_t len) {
  while (len && (*src == ' ' || *src == '\t')) { ++src; --len; }
  while (len && (src[len-1] == ' ' || src[len-1] == '\t' ||
                 src[len-1] == '\r' || src[len-1] == '\n')) --len;
  size_t n = min(len, dstSize - 1);
  memcpy(dst, src, n);
  dst[n] = 0;
}

// copyTrimmed() plus forcing the result into the ASCII range the fonts in
// fonts.h can draw (32..126). SFP EEPROM text and switch hostnames come off
// the wire, so their bytes are not necessarily printable.
static void copyClean(char *dst, size_t dstSize, const char *src, size_t len) {
  while (len && (*src == ' ' || *src == '\t')) { ++src; --len; }
  while (len && (src[len-1] == ' ' || src[len-1] == '\t' ||
                 src[len-1] == '\r' || src[len-1] == '\n')) --len;
  size_t n = min(len, dstSize - 1);
  for (size_t i = 0; i < n; ++i)
    dst[i] = ((uint8_t)src[i] < 32 || (uint8_t)src[i] > 126) ? '?' : src[i];
  dst[n] = 0;
}

// Text after "label" on this line, or nullptr when the label is not there.
static const char *afterLabel(const char *s, const char *label) {
  const char *p = strstr(s, label);
  if (!p) return nullptr;
  p += strlen(label);
  while (*p == ' ' || *p == '\t') ++p;
  return p;
}

// One or two hex byte tokens ("2b 3a") read as a 16-bit big-endian value.
static bool hexPair(const char *p, uint16_t &v) {
  char *e1, *e2;
  unsigned long a = strtoul(p, &e1, 16);
  if (e1 == p) return false;
  const char *q = e1;
  while (*q == ' ' || *q == '\t') ++q;
  unsigned long b = strtoul(q, &e2, 16);
  v = (e2 == q) ? (uint16_t)a : (uint16_t)((a << 8) | b);
  return true;
}

static bool pendingIs(Pending p) {
  if (pending != p) return false;
  if (millis() - pendingAt > PENDING_MS) { pending = PEND_NONE; return false; }
  return true;
}

// The console echoes every typed character, so the command itself comes back as
// a line before its output. That echo must never be read as an answer.
static bool isSentEcho(const char *s) { return sentCmd[0] && !strcasecmp(s, sentCmd); }

static void sendCmd(const char *cmd, Pending p) {
  if (p == PEND_VLAN) vlanSeenMask = 0;    // one answer may list a port once
  snprintf(sentCmd, sizeof(sentCmd), "%s", cmd);
  pending = p;
  pendingAt = millis();
  lastSend = millis();
  cmdsSent++;
#if DEBUG_UART
  // Marks the answer that follows: without it the log is one long stream of
  // tables and there is no way to tell which command produced which line. The
  // switch uses "> " as its own prompt, so the marker has to be something else.
  Serial.print(">> ");
  Serial.println(cmd);
#endif
  Sw.print(cmd);
  Sw.print("\r");
}

// Drops everything the console parsers are holding on to. After a switch reboot
// or a run of binary boot output, a half-filled line buffer, an answer that is
// still being waited for, or a pending SFP slot can keep the parsers from ever
// locking onto the next real answer, and nothing else in the code clears them.
static void resetConsoleState() {
  lineLen = 0;
  lineOverflow = false;
  pending = PEND_NONE;
  sentCmd[0] = 0;
  sfpPendingPort = -1;
  sfpAwaitVendor = false;
}

// An optional CLI command is dropped from the rotation only after two
// "Unknown command" answers in a row. The same answer also comes from a garbled
// command, and the console is shared: anything typed by hand, or a character
// left in the switch's line editor, turns "health" into "?health". Without the
// second answer one glitch would silence the switch uptime or the port names
// until the monitor is rebooted, which is a much worse failure than one wasted
// query.
enum : uint8_t { HIT_UNIFI = 1, HIT_HEALTH = 2, HIT_SHOW = 4 };
uint8_t unknownHits = 0;

static uint8_t hitBit(Pending p) {
  return p == PEND_UNIFI ? HIT_UNIFI : p == PEND_HEALTH ? HIT_HEALTH : HIT_SHOW;
}

static void unknownAnswer(Pending p) {
  uint8_t bit = hitBit(p);
  if (unknownHits & bit) {              // the command really is missing
    if (p == PEND_UNIFI)    unifi.supported = false;
    if (p == PEND_HEALTH)   health.supported = false;
    if (p == PEND_PORTSHOW) portShowSupported = false;
  }
  unknownHits |= bit;
  infoAt = millis();
  dirty = true;
}

// Any answer that proves the command exists starts the count over.
static void knownAnswer(Pending p) { unknownHits &= (uint8_t)~hitBit(p); }

static bool infoFresh() { return infoAt && millis() - infoAt <= INFO_FRESH_MS; }

// Short UniFi state for the compact Home row.
const char *unifiLabel() {
  if (!unifiEnabled) return "not asked";
  // Proven missing is a property of the firmware, not of the link, so it outlives
  // the freshness of the answer.
  if (!unifi.supported) return "no CLI";
  if (!infoFresh()) return "--";
  if (unifi.adopted) return unifi.gcm ? "adopted GCM" : "adopted";
  if (!strcmp(unifi.state, "on")) return "not adopted";
  if (unifi.state[0]) return unifi.state;
  return "--";
}

// The palette is a plain copy; the redraw happens through the same dirty flag as
// everything else, so no view has to know that the theme changed.
void applyTheme() {
  pal = PALETTES[themeLevel];
  dirty = true;
}

// Turning the query off must not leave the previous answer on screen, turning it
// back on must forget a "this build has no UniFi CLI" verdict.
void setUniFiQuery(bool on) {
  unifiEnabled = on;
  memset(&unifi, 0, sizeof(unifi));
  unifi.supported = true;               // "no CLI" was a verdict about the last query
  unknownHits &= (uint8_t)~HIT_UNIFI;
  slowIdx = 0;
  settingsStore.putUChar("unifi", unifiEnabled);
  dirty = true;
}

void parseTemperatureLine(const char *s) {
  const char *tag = strstr(s, "Chip temperature:");
  if (!tag) return;

  tag += strlen("Chip temperature:");
  while (*tag == ' ' || *tag == '\t') ++tag;

  char value[20];
  size_t n = 0;
  while (*tag && n < sizeof(value) - 1) {
    if (*tag == '\r' || *tag == '\n') break;
    value[n++] = *tag++;
  }
  while (n && (value[n - 1] == ' ' || value[n - 1] == '\t')) --n;
  value[n] = 0;

  // Accept only a numeric reading followed by the unit emitted by RTLPlayground.
  char *unit = strstr(value, "C");
  if (!unit || unit == value) return;
  bool digit = false;
  for (char *p = value; p < unit; ++p) {
    if ((*p >= '0' && *p <= '9')) digit = true;
    else if (*p != '.' && *p != '-' && *p != '+' && *p != ' ') return;
  }
  if (!digit) return;
  snprintf(systemTemp, sizeof(systemTemp), "%s", value);
  dirty = true;
}

// "<MODULE INSERTED|REMOVED>  port: N", "<SFP-RX OK|LOS>  port: N". The journal
// and the SFP card are the only places these ever surface, so record them here.
static void sfpHotplug(const char *tagPos, int what) {
  const char *portField = strstr(tagPos, "port:");
  int n = portField ? atoi(portField + 5) : 0;
  if (n < 1 || n > MAX_PORTS) return;
  int i = n - 1;

  addEvent(n, 4, what);
  wake();
  if (what == 1) {                         // inserted: its EEPROM follows
    memset(&sfpInfo[i], 0, sizeof(SfpInfo));
    sfpPendingPort = i;
    sfpAwaitVendor = true;
  } else if (what == 0) {                  // removed: never keep the old identity
    memset(&sfpInfo[i], 0, sizeof(SfpInfo));
    if (sfpPendingPort == i) { sfpPendingPort = -1; sfpAwaitVendor = false; }
  } else {
    sfpInfo[i].signal = (what == 2) ? 2 : 1;   // 2 = LOS, 1 = signal present
  }
  dirty = true;
}

void parseSfpLine(char *s) {
  // Supported CLI output variants:
  // 1) <MODULE INSERTED>  port: 6           (asynchronous hot-plug notice)
  //    Rate: 67  Encoding: 01  Module: Mellanox        MCP2100-X002B   A2
  // 2) sfp
  //    Port 6 - Rate: 67  Encoding: 01      ("Port 6 - empty" when no module)
  //    Mellanox        MCP2100-X002B   A2
  // The "sfp" response names every cage explicitly, so select that port before
  // parsing Rate: two modules must not both land on whichever cage came first.

  const char *hot = strstr(s, "<MODULE INSERTED>");
  if (!hot) hot = strstr(s, "<MODULE REMOVED>");
  if (!hot) hot = strstr(s, "<SFP-RX LOS>");
  if (!hot) hot = strstr(s, "<SFP-RX OK>");
  if (hot) {
    sfpHotplug(hot, strstr(s, "<MODULE INSERTED>") ? 1 :
                    strstr(s, "<MODULE REMOVED>") ? 0 :
                    strstr(s, "<SFP-RX LOS>") ? 2 : 3);
    return;
  }

  char *portLine = strstr(s, "Port ");
  if (portLine) {
    portLine += 5;
    int n = atoi(portLine);
    if (n >= 1 && n <= MAX_PORTS) {
      sfpPendingPort = n - 1;
      // The periodic "sfp" answer re-reads the EEPROM, but the optical signal
      // state comes from the switch pin and is only announced when it changes.
      // The module's own fault word describes a condition as well, so it must
      // not be lost between EEPROM polls either.
      uint8_t keepSignal = sfpInfo[sfpPendingPort].signal;
      uint8_t keepState = sfpInfo[sfpPendingPort].state;
      memset(&sfpInfo[sfpPendingPort], 0, sizeof(SfpInfo));
      sfpInfo[sfpPendingPort].signal = keepSignal;
      sfpInfo[sfpPendingPort].state = keepState;
      sfpAwaitVendor = true;
      dirty = true;
    }
  }

  // The periodic "sfp" command does not print the port number. Resolve it
  // against the SFP port reported by "stat" or the insertion event.
  if (strstr(s, "Rate:") && (sfpPendingPort < 0 ||
      sfpPendingPort >= MAX_PORTS || !port[sfpPendingPort].sfp)) {
    sfpPendingPort = findPresentSfpPort();
  }
  if (sfpPendingPort < 0 || sfpPendingPort >= MAX_PORTS) return;
  SfpInfo &info = sfpInfo[sfpPendingPort];

  char *modeField = strstr(s, "mode:");
  if (modeField) {
    modeField += 5;
    while (*modeField == ' ' || *modeField == '\t') ++modeField;
    size_t j = 0;
    while (modeField[j] && modeField[j] != ',' && modeField[j] != ' ' &&
           modeField[j] != '\r' && modeField[j] != '\n' &&
           j < sizeof(info.mode)-1) {
      info.mode[j] = modeField[j];
      ++j;
    }
    info.mode[j] = 0;
    dirty = true;
  }

  char *rateField = strstr(s, "Rate:");
  if (rateField) {
    rateField += 5;
    while (*rateField == ' ' || *rateField == '\t') ++rateField;
    info.rateCode = (uint8_t)strtoul(rateField, nullptr, 16);
    sfpAwaitVendor = true;
    dirty = true;
  }
  char *encField = strstr(s, "Encoding:");
  if (encField) {
    encField += 9;
    while (*encField == ' ' || *encField == '\t') ++encField;
    info.encoding = (uint8_t)strtoul(encField, nullptr, 16);
    dirty = true;
  }

  // DDM/DDOM readings. The CLI prints the raw A2 page words, so decoding is
  // done where they are shown. "Options" bit 0x40 says whether the module
  // implements DDM at all, which is how DACs and cheap modules are detected;
  // bit 0x20 says the words are already calibrated (SFF-8472 byte 92), and the
  // switch never prints the calibration constants, so anything else can only be
  // shown as an approximation.
  uint16_t raw;
  const char *ddm = afterLabel(s, "Options:");
  if (ddm) {
    if (hexPair(ddm, raw)) {
      info.ddm = (raw & 0x40) != 0;
      info.intCal = (raw & 0x20) != 0;
      dirty = true;
    }
    return;
  }
  if ((ddm = afterLabel(s, "Temp:")) && hexPair(ddm, raw)) {
    info.temp16 = (int16_t)raw; dirty = true; return;
  }
  if ((ddm = afterLabel(s, "Vcc:")) && hexPair(ddm, raw)) {
    info.vcc = raw; dirty = true; return;
  }
  if ((ddm = afterLabel(s, "TX Bias:")) && hexPair(ddm, raw)) {
    info.bias = raw; dirty = true; return;
  }
  if ((ddm = afterLabel(s, "TX Power:")) && hexPair(ddm, raw)) {
    info.txPwr = raw; dirty = true; return;
  }
  if ((ddm = afterLabel(s, "RX Power:")) && hexPair(ddm, raw)) {
    info.rxPwr = raw; dirty = true; return;
  }
  // "State and Faults" (SFF-8472 A2:110): bit 1 Rx loss of signal, bit 2 Tx
  // fault, bit 7 transmitter disabled. These are the module's own words about
  // why an optical link stays down, and the CLI only prints them when the
  // module has DDM.
  if ((ddm = afterLabel(s, "State:")) && hexPair(ddm, raw)) {
    info.state = (uint8_t)raw; dirty = true; return;
  }

  char *moduleField = strstr(s, "Module:");
  if (moduleField) {
    moduleField += 7;
    while (*moduleField == ' ' || *moduleField == '\t') ++moduleField;
    // In this variant, the vendor/part/revision fields follow the label.
    size_t len = strlen(moduleField);
    if (len >= 16) {
      copyTrimmed(info.vendor, sizeof(info.vendor), moduleField, 16);
      if (len > 16) copyTrimmed(info.part, sizeof(info.part), moduleField + 16,
                                min((size_t)16, len - 16));
      if (len > 32) copyTrimmed(info.revision, sizeof(info.revision), moduleField + 32,
                                min((size_t)4, len - 32));
      info.valid = info.vendor[0] || info.part[0];
      sfpAwaitVendor = false;
      dirty = true;
    }
    return;
  }

  // The stock RTLPlayground CLI prints EEPROM bytes on the line following
  // "Rate: ... Encoding: ...", with three fixed-width SFF fields:
  // vendor[16], part number[16], revision[4]. A bare line may only be read as
  // EEPROM while nothing else is being answered, otherwise free text from a
  // slow info command ("Filtering - Whether packets ...") would land here.
  if (sfpAwaitVendor && s[0] && !rateField && !modeField &&
      !strchr(s, ':') && !strchr(s, '\t') && !isDigit((unsigned char)s[0]) &&
      !strstr(s, "Encoding:") && (pending == PEND_NONE || pending == PEND_SFP) &&
      !isSentEcho(s) &&
      !strstr(s, "Set SDS:") && s[0] != '>' && s[0] != '<') {
    size_t len = strlen(s);
    if (len >= 16) {
      copyTrimmed(info.vendor, sizeof(info.vendor), s, 16);
      if (len > 16) copyTrimmed(info.part, sizeof(info.part), s + 16,
                                min((size_t)16, len - 16));
      if (len > 32) copyTrimmed(info.revision, sizeof(info.revision), s + 32,
                                min((size_t)4, len - 32));
      info.valid = info.vendor[0] || info.part[0];
      sfpAwaitVendor = false;
      dirty = true;
    }
  }
}

// ---------- answers of the slow info commands ----------

// A "vlan show" row is "<phys port>\t<PVID>\t<Untag.|Tagged|Any>\t<Enabled|Disabled>".
// The type column is what tells this apart from any other numeric line.
static bool parseVlanRow(char *line) {
  if (!isDigit((unsigned char)line[0]) || !strchr(line, '\t')) return false;
  // strtok() writes NUL bytes into its argument, so the row is tokenised in a
  // copy: the same line must still be readable by the stat parser afterwards.
  char s[48];
  snprintf(s, sizeof(s), "%s", line);
  char *tok[4];
  int n = 0;
  for (char *t = strtok(s, " \t"); t && n < 4; t = strtok(nullptr, " \t")) tok[n++] = t;
  if (n < 4 || !isDigit((unsigned char)tok[0][0])) return false;
  int p = atoi(tok[0]);
  if (p < 1 || p > MAX_PORTS) return false;

  VlanType type;
  if (!strcasecmp(tok[2], "Untag.")) type = VLAN_UNTAGGED;
  else if (!strcasecmp(tok[2], "Tagged")) type = VLAN_TAGGED;
  else if (!strcasecmp(tok[2], "Any")) type = VLAN_ANY;
  else return false;

  // The answer ends with the CPU port, which can print a number that a real
  // port also uses, so only the first row of a port counts.
  uint16_t bit = (uint16_t)1 << (p - 1);
  if (vlanSeenMask & bit) return true;
  vlanSeenMask |= bit;

  portVlan[p - 1] = (uint16_t)atoi(tok[1]);
  portVlanType[p - 1] = (uint8_t)type;
  portVlanFilter[p - 1] = !strcasecmp(tok[3], "Enabled");
  portVlanKnown[p - 1] = true;
  infoAt = millis();
  dirty = true;
  return true;
}

// Returns true when the line is an answer to one of the slow info commands, so
// that the stat/SFP parsers do not try to read it as something else.
bool parseInfoLine(char *s) {
  if (!*s) return false;
  if (isSentEcho(s)) return true;              // the console echoes typed chars

  if (strstr(s, "Unknown command")) {
    if (pending == PEND_UNIFI || pending == PEND_HEALTH || pending == PEND_PORTSHOW)
      unknownAnswer(pending);
    pending = PEND_NONE;
    return true;
  }
  if (strstr(s, "Error:")) { pending = PEND_NONE; return true; }

  // A "vlan show" row has a shape none of the other answers has, so it is
  // recognised by itself instead of only inside its own polling slot.
  if (parseVlanRow(s)) return true;

  const char *v;
  if ((v = afterLabel(s, "Current IP:"))) {
    copyClean(systemIp, sizeof(systemIp), v, strcspn(v, " \t"));
    infoAt = millis(); dirty = true;
    if (pending == PEND_IP) pending = PEND_NONE;
    return true;
  }
  if ((v = afterLabel(s, "Current MAC:"))) {
    copyClean(systemMac, sizeof(systemMac), v, strcspn(v, " \t"));
    infoAt = millis(); dirty = true;
    if (pending == PEND_MAC) pending = PEND_NONE;
    return true;
  }
  if ((v = afterLabel(s, "Software version:"))) {
    copyClean(systemVersion, sizeof(systemVersion), v, strlen(v));
    infoAt = millis(); dirty = true;
    return true;
  }
  if ((v = afterLabel(s, "Build date:"))) {
    copyClean(systemBuilt, sizeof(systemBuilt), v, strlen(v));
    infoAt = millis(); dirty = true;
    return true;
  }
  if ((v = afterLabel(s, "Hardware:"))) {         // last line of "version"
    copyClean(systemHardware, sizeof(systemHardware), v, strlen(v));
    infoAt = millis(); dirty = true;
    if (pending == PEND_VERSION) pending = PEND_NONE;
    return true;
  }

  if (pendingIs(PEND_UNIFI)) {
    if ((v = afterLabel(s, "UniFi agent:"))) {
      copyClean(unifi.state, sizeof(unifi.state), v, strlen(v));
      unifi.supported = true;
      knownAnswer(PEND_UNIFI);
      unifi.adopted = unifi.gcm = false;
      unifi.ctrl[0] = unifi.uplink[0] = unifi.informs[0] = 0;
      infoAt = millis(); dirty = true;
      return true;
    }
    if ((v = afterLabel(s, "Adopted:"))) {
      unifi.adopted = !strncasecmp(v, "yes", 3);
      unifi.gcm = strstr(v, "GCM") != nullptr;
      infoAt = millis(); dirty = true;
      return true;
    }
    if ((v = afterLabel(s, "Controller:"))) {
      copyClean(unifi.ctrl, sizeof(unifi.ctrl), v, strcspn(v, " \t"));
      infoAt = millis(); dirty = true;
      return true;
    }
    if ((v = afterLabel(s, "Uplink port:"))) {
      copyClean(unifi.uplink, sizeof(unifi.uplink), v, strcspn(v, " \t"));
      infoAt = millis(); dirty = true;
      return true;
    }
    if ((v = afterLabel(s, "Informs/ok/fail:"))) {
      copyClean(unifi.informs, sizeof(unifi.informs), v, strlen(v));
      infoAt = millis(); dirty = true;
      return true;
    }
    // UniFi status prints many more lines (cfgversion, guarded port, HTTP
    // counters...). They only matter in the web UI, but they belong to this
    // answer, so consume them - except the port table and the asynchronous
    // SFP hot-plug notices, which have their own parsers.
    if (s[0] != '<' && !(isDigit((unsigned char)s[0]) && strstr(s, "0x"))) return true;
  }

  // "health" is the switch talking about itself: how long it has been up, how
  // busy its CPU is, and how much of its (very small) stack was never touched -
  // the last one is what tells an impending crash apart from a healthy box.
  // Every number of this answer is hexadecimal except the two CPU percentages.
  // A reboot is recognised by the uptime counter going down, which is worth a
  // journal entry: without it a reboot only shows as counters that stop growing.
  if (pendingIs(PEND_HEALTH)) {
    bool known = false;
    if (!strncmp(s, "up ", 3)) {
      uint32_t up = (uint32_t)strtoul(s + 3, nullptr, 16);
      if (health.up && up < health.up) addEvent(0, 5, 1);
      health.up = up;
      known = true;
    } else if ((v = afterLabel(s, "cpu busy"))) {
      health.busy = (uint8_t)strtoul(v, nullptr, 10);
      const char *mx = strstr(v, "max");
      if (mx) health.busyMax = (uint8_t)strtoul(mx + 3, nullptr, 10);
      known = true;
    } else if ((v = afterLabel(s, "untouched"))) {
      health.untouched = (uint16_t)strtoul(v, nullptr, 16);
      health.stackSeen = true;
      known = true;
    } else {
      // One line per phase of the switch main loop: "<name> max <hex> slow <hex>",
      // where max is the longest duration in ticks of 5 ms and slow counts the
      // passes that ran past their slot, that is the main loop falling behind.
      static const char *PH_NAMES[] = { "link", "sfp", "rx", "tx", "stp", "cmd", "lldp" };
      for (int k = 0; k < PH_N; k++) {
        size_t l = strlen(PH_NAMES[k]);
        if (strncmp(s, PH_NAMES[k], l) || (s[l] != ' ' && s[l] != '\t')) continue;
        const char *sl = afterLabel(s, "slow");
        if (sl) health.phSlow[k] = (uint16_t)strtoul(sl, nullptr, 16);
        known = true;
        break;
      }
    }
    if (known) {
      health.supported = true;      // the line proves the command exists
      knownAnswer(PEND_HEALTH);
      infoAt = millis(); dirty = true;
      return true;
    }
    // The rest of the answer (ticks, loops, the TCP slots, httpd) belongs to this
    // slot as well, so consume it instead of letting another parser guess.
    if (s[0] != '<' && !(isDigit((unsigned char)s[0]) && strstr(s, "0x"))) return true;
    return false;
  }

  // "port <n> show" answers about a single port: the name the operator gave it,
  // and what the link negotiated. Everything else it prints is PHY detail this
  // display does not use, and while this answer is in flight no "stat" answer
  // can be on the wire, so the whole of it is consumed here.
  if (pendingIs(PEND_PORTSHOW)) {
    if (afterLabel(s, "Logical Port:")) {
      // The number printed here is the switch's own logical port, which is not
      // the front-panel number the command was given and not the one the "stat"
      // table labels its rows with: "port 2 show" answers "Logical Port: 05".
      // The machine's mapping is its own, so the answer is matched to the port
      // that was asked about instead of to this number.
      if (portShowIdx >= 0) {        // a port that is down prints no role
        portRole[portShowIdx] = 0;
        portPause[portShowIdx] = 0;
      }
      knownAnswer(PEND_PORTSHOW);   // the line proves the command exists
      infoAt = millis(); dirty = true;
      return true;
    }
    if (portShowIdx >= 0) {
      int i = portShowIdx;
      if ((v = afterLabel(s, "Name:"))) {
        // A name of "Port 4" is the default the controller gives every port, and
        // that is already the label of the row, so only a name somebody chose is
        // kept.
        char nm[32], def[12];
        copyClean(nm, sizeof(nm), v, strlen(v));
        snprintf(def, sizeof(def), "Port %u", i + 1);
        if (strcasecmp(nm, def)) snprintf(portName[i], sizeof(portName[i]), "%s", nm);
        else portName[i][0] = 0;
        infoAt = millis(); dirty = true;
      } else if ((v = afterLabel(s, "Link role:"))) {
        portRole[i] = !strncasecmp(v, "master", 6) ? 1 : 2;
        infoAt = millis(); dirty = true;
      } else if ((v = afterLabel(s, "Pause negotiated:"))) {
        portPause[i] = 0x80 | (strstr(v, "TX") ? 1 : 0) | (strstr(v, "RX") ? 2 : 0);
        infoAt = millis(); dirty = true;
      }
    }
    if (s[0] != '<') return true;
    return false;
  }

  if (pendingIs(PEND_VERSION) && (afterLabel(s, "Compiler:") ||
                                  afterLabel(s, "Toolchain:")))
    return true;

  // "hostname" prints only the name, so it is the one bare-line answer. Never
  // take a stat row or a labelled line for it.
  if (pendingIs(PEND_HOSTNAME)) {
    if (s[0] == '>' || s[0] == '<' || strchr(s, ':')) return false;
    if (isDigit((unsigned char)s[0]) && strstr(s, "0x")) return false;
    copyClean(systemHostname, sizeof(systemHostname), s, strlen(s));
    pending = PEND_NONE;
    infoAt = millis();
    dirty = true;
    return true;
  }
  return false;
}

void parseRow(char *s) {
  char *tok[10];
  int n = 0;
  for (char *t = strtok(s, " \t"); t && n < 10; t = strtok(nullptr, " \t")) tok[n++] = t;
  if (n < 7 || !isDigit(tok[0][0])) return;
  int num = atoi(tok[0]);
  if (num < 1 || num > MAX_PORTS) return;

  bool noSfp = !strcmp(tok[1], "NO");
  bool sfp = noSfp || !strcmp(tok[1], "SFP");
  int i = sfp ? 3 : 2;              // index of the Link column
  if (n < i + 5) return;
  if (strncmp(tok[i + 1], "0x", 2)) return;   // not a counter row

  Port &p = port[num - 1];
  uint32_t now = millis();
  bool off = !strcasecmp(tok[1], "Off");
  bool link = !noSfp && !off && strcasecmp(tok[i], "Down");
  uint16_t mbps = link ? speedMbps(tok[i]) : 0;
  uint32_t tx = strtoul(tok[i + 1], nullptr, 0), errLow = strtoul(tok[i + 2], nullptr, 0);
  uint32_t rx = strtoul(tok[i + 3], nullptr, 0), errHigh = strtoul(tok[i + 4], nullptr, 0);
  uint64_t errNow = ((uint64_t)errHigh << 32) | errLow;
  uint64_t errPrev = p.seen ? errTotal(p) : 0;

  if (p.seen) {
    if (link != p.link) {
      wake();                                // link change lights the screen
      p.linkSince = now;                     // the new state starts now
      if (!link && p.flaps < 0xffff) p.flaps++;   // a link loss is a flap
    }
    if (errNow > errPrev) wake();            // so does a new error packet
    if (link != p.link) addEvent(num, 1, link ? 1 : 0);
    if (link && p.link && mbps != p.mbps) addEvent(num, 2, mbps);
    if (errNow > errPrev) {
      uint64_t d = errNow - errPrev;
      addEvent(num, 3, d > 0xffffffffULL ? 0xffffffffUL : (uint32_t)d);
    }
    // A counter that went down means the switch counters were cleared; the
    // events above only ever report a positive difference, so nothing to do.
  }
  // On its first row a port already carries counters from before the monitor
  // started; they are shown as they are, like in the switch web UI. The link
  // timer likewise starts at the first look, which is the best it can do.
  else p.linkSince = now;

  uint32_t dt = now - p.sampledAt;
  // A slow info command can delay the next "stat" by up to PENDING_MS, so the
  // rate window is a little wider than the polling interval.
  if (p.seen && dt > 0 && dt < 6000) {
    p.txPps = rate(tx, p.tx, dt);
    p.rxPps = rate(rx, p.rx, dt);
  } else p.txPps = p.rxPps = 0;

  p.tx = tx; p.rx = rx; p.errLow = errLow; p.errHigh = errHigh;
  p.hasMacs = n > i + 5;
  p.macs = p.hasMacs ? atoi(tok[i + 5]) : 0;
  strncpy(p.speed, tok[i], sizeof(p.speed) - 1);
  p.link = link; p.sfp = sfp; p.noSfp = noSfp; p.off = off; p.mbps = mbps;
  p.sampledAt = now;
  p.seen = true;
  if (num > portCount) portCount = num;

  if (!online) { online = true; dirty = true; }
  lastStat = now;
}

// The switch prints these two lines once, at the very start of main(), before
// its console exists at all. Seeing one of them therefore means the switch has
// just booted, which is the only reboot signal a firmware without the "health"
// command gives: counters dropping to zero could also be somebody clearing them.
// The banner is a run of lines, so the first one within a period is the event.
static bool bootBannerLine(const char *s) {
  return !strncmp(s, "Detecting CPU:", 14) ||
         !strncmp(s, "Initializing Flash controller", 27);
}

static void noteSwitchBoot() {
  static uint32_t lastBootAt = 0;
  if (millis() - lastBootAt < 15000) return;
  lastBootAt = millis();
  addEvent(0, 5, 1);
  // Everything the display holds about this switch belongs to the previous boot:
  // an answer that is still expected will never arrive, and the uptime of the old
  // boot must not be shown as the current one.
  resetConsoleState();
  health.up = 0;
  health.stackSeen = false;
  online = false;
  dirty = true;
}

void pollUart() {
  // Bound work per call so a continuous/noisy UART stream cannot starve
  // touch handling, rendering, or the ESP32 task watchdog.
  uint16_t budget = 256;
  while (budget-- && Sw.available()) {
    char c = (char)Sw.read();
    rxBytes++;
    lastRxAt = millis();

    if (c == '\r' || c == '\n') {
      if (lineLen && !lineOverflow) {
        line[lineLen] = 0;
#if DEBUG_UART
        Serial.println(line);
#endif
        char *s = line;
        while (*s == ' ' || *s == '\t') s++;
        // The boot banner belongs to no answer, so it is checked before the
        // parsers get to claim the line.
        if (bootBannerLine(s)) noteSwitchBoot();
        // The labelled info/UniFi answers are consumed first; SFP hot-plug
        // and EEPROM lines come next; parseRow() only accepts port counter rows.
        else if (!parseInfoLine(s)) {
          parseTemperatureLine(s);
          parseSfpLine(s);
          parseRow(s);
        }
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (((uint8_t)c >= 32 || c == '\t')) {
      if (!lineOverflow && lineLen < (int)sizeof(line) - 1) {
        line[lineLen++] = c;
      } else {
        lineOverflow = true;
        lineLen = 0;
      }
    }
  }
}

void sampleHistory() {
  for (int i = 0; i < MAX_PORTS; i++) {
    Port &p = port[i];
    bool up = online && p.link;
    p.in[histHead]  = up ? p.rxPps : 0;
    p.out[histHead] = up ? p.txPps : 0;
  }
  histHead = (histHead + 1) % SAMPLES;
  if (histCount < SAMPLES) histCount++;
}

// ---------- anti-aliased drawing into the band buffer ----------
void px(int x, int y, uint16_t c, int a = 255) {
  y -= oy;
  if (x < 0 || x >= 320 || y < 0 || y >= BAND_H || a <= 0) return;
  uint16_t &d = fb[y * 320 + x];
  if (a >= 255) { d = c; return; }
  int r  = (d >> 11)       + (((c >> 11)       - (d >> 11))       * a) / 255;
  int gr = ((d >> 5) & 63) + ((((c >> 5) & 63) - ((d >> 5) & 63)) * a) / 255;
  int b  = (d & 31)        + (((c & 31)        - (d & 31))        * a) / 255;
  d = (r << 11) | (gr << 5) | b;
}

uint16_t mix(uint16_t base, uint16_t c, int pct) {
  int r  = ((base >> 11) * (100 - pct) + (c >> 11) * pct + 50) / 100;
  int gr = (((base >> 5) & 63) * (100 - pct) + ((c >> 5) & 63) * pct + 50) / 100;
  int b  = ((base & 31) * (100 - pct) + (c & 31) * pct + 50) / 100;
  return (r << 11) | (gr << 5) | b;
}

void rrect(int x, int y, int w, int h, int r, uint16_t c) {
  int from = max(y, oy), to = min(y + h, oy + BAND_H);
  for (int j = from; j < to; j++) {
    float dy = max(0.0f, max(y + r - (j + 0.5f), (j + 0.5f) - (y + h - r)));
    for (int i = x; i < x + w; i++) {
      float dx = max(0.0f, max(x + r - (i + 0.5f), (i + 0.5f) - (x + w - r)));
      if (dx == 0 || dy == 0) px(i, j, c);
      else {
        float cover = r + 0.5f - sqrtf(dx * dx + dy * dy);
        if (cover > 0) px(i, j, c, cover >= 1 ? 255 : (int)(cover * 255));
      }
    }
  }
}

void panel(int x, int y, int w, int h, int r, uint16_t border, uint16_t fill, int t = 1) {
  rrect(x, y, w, h, r, border);
  rrect(x + t, y + t, w - 2 * t, h - 2 * t, r - t, fill);
}

void line_(float x0, float y0, float x1, float y1, uint16_t c, float width = 1.4f) {
  int top = (int)min(y0, y1) - 2, bottom = (int)max(y0, y1) + 2;
  if (bottom < oy || top >= oy + BAND_H) return;
  float vx = x1 - x0, vy = y1 - y0, len = vx * vx + vy * vy;
  for (int j = max(top, oy); j <= min(bottom, oy + BAND_H - 1); j++)
    for (int i = (int)min(x0, x1) - 2; i <= (int)max(x0, x1) + 2; i++) {
      float ax = i + 0.5f - x0, ay = j + 0.5f - y0;
      float t = len > 0 ? constrain((ax * vx + ay * vy) / len, 0.0f, 1.0f) : 0;
      float cover = width / 2 + 0.5f - sqrtf((ax - t * vx) * (ax - t * vx) + (ay - t * vy) * (ay - t * vy));
      if (cover > 0) px(i, j, c, cover >= 1 ? 255 : (int)(cover * 255));
    }
}

// ---------- text ----------

void circleAA(float cx, float cy, float radius, uint16_t c, float width = 1.3f) {
  const int segs = 24;
  for (int i = 0; i < segs; ++i) {
    float a0 = 6.2831853f * i / segs;
    float a1 = 6.2831853f * (i + 1) / segs;
    line_(cx + cosf(a0) * radius, cy + sinf(a0) * radius,
          cx + cosf(a1) * radius, cy + sinf(a1) * radius, c, width);
  }
}

// The fonts in fonts.h hold ASCII 32..126 only; anything else draws as '?'.
static const Glyph &glyph(const Font &f, char ch) {
  uint8_t u = (uint8_t)ch;
  if (u < 32 || u > 126) u = '?';
  return f.g[u - 32];
}

int textW(const char *s, const Font &f) {
  int w = 0;
  for (; *s; s++) w += glyph(f, *s).adv;
  return w;
}

// y is the middle of the capital letters. Returns the x after the text.
int txt(const char *s, int x, int y, const Font &f, uint16_t c, Align al = LEFT) {
  if (al != LEFT) x -= al == CENTER ? textW(s, f) / 2 : textW(s, f);
  int base = y + (f.cap + 1) / 2;
  for (; *s; s++) {
    const Glyph &gl = glyph(f, *s);
    for (int j = 0, n = 0; j < gl.h; j++)
      for (int i = 0; i < gl.w; i++, n++) {
        uint8_t v = f.bits[gl.off + n / 2];
        v = (n & 1) ? (v & 15) : (v >> 4);
        if (v) px(x + gl.x + i, base + gl.y + j, c, v * 17);
      }
    x += gl.adv;
  }
  return x;
}

// Draws only the leading part of s that fits maxW pixels, so a string read from
// the wire can never run past its column.
int txtFit(const char *s, int x, int y, const Font &f, uint16_t c, Align al, int maxW) {
  char tmp[48];
  int w = 0, n = 0;
  while (s[n] && n < (int)sizeof(tmp) - 1) {
    int adv = glyph(f, s[n]).adv;
    if (w + adv > maxW) break;
    tmp[n++] = s[n];
    w += adv;
  }
  tmp[n] = 0;
  return txt(tmp, x, y, f, c, al);
}

// ---------- formatting ----------
void fmtNum(uint32_t v, char *b) {
  if (v < 1000)            sprintf(b, "%lu", (unsigned long)v);
  else if (v < 10000)      sprintf(b, "%.2fk", v / 1e3);
  else if (v < 100000)     sprintf(b, "%.1fk", v / 1e3);
  else if (v < 1000000)    sprintf(b, "%luk", (unsigned long)(v / 1000));
  else if (v < 100000000)  sprintf(b, "%.2fM", v / 1e6);
  else if (v < 1000000000) sprintf(b, "%luM", (unsigned long)(v / 1000000));
  else                     sprintf(b, "%.2fG", v / 1e9);
}

// Error counters are 64-bit (low word plus the carry word the CLI prints).
void fmtNum64(uint64_t v, char *b) {
  if (v <= 0xffffffffULL) fmtNum((uint32_t)v, b);
  else sprintf(b, "%.2fG", (double)v / 1e9);
}

// "43s", "12m 07s", "4h 12m", "3d 04h": how long the current link state lasts.
// The switch CLI has no per-port uptime, so this is measured by the monitor.
static void fmtSpan(uint32_t ms, char *b, size_t n) {
  uint32_t s = ms / 1000;
  if (s >= 86400)      snprintf(b, n, "%ud %02uh", s / 86400, (s / 3600) % 24);
  else if (s >= 3600)  snprintf(b, n, "%uh %02um", (s / 3600) % 24, (s / 60) % 60);
  else if (s >= 60)    snprintf(b, n, "%um %02us", s / 60, s % 60);
  else                 snprintf(b, n, "%lus", s);
}

// The frame type "vlan show" says this port takes for untagged traffic.
static const char *vlanTypeName(uint8_t t) {
  return t == VLAN_TAGGED ? "tagged" : t == VLAN_UNTAGGED ? "untag" :
         t == VLAN_ANY ? "any" : "--";
}

// SFF-8472 A2 page units: temp is signed 1/256 C, Vcc is 100 uV, laser bias is
// 2 uA and both optical powers are 0.1 uW, so power turns into dBm by log().
static double sfpDbm(uint16_t raw) {
  if (!raw) return -40.0;
  return 10.0 * log10((double)raw / 10000.0);
}

// Builds the module monitoring line and returns the colour it deserves: amber
// for a warm module or a weak optical signal, red when something looks broken.
// A "~" marks the values as raw A/D counts: the CLI does not print the module's
// calibration constants, so only internally calibrated modules are exact here.
static uint16_t sfpDdmLine(const SfpInfo &m, char *b, size_t n) {
  b[0] = 0;
  if (!m.ddm || !m.vcc) return C_FG2;
  double t = (double)m.temp16 / 256.0;
  double v = (double)m.vcc / 10000.0;
  double mA = (double)m.bias / 500.0;
  double tx = sfpDbm(m.txPwr), rx = sfpDbm(m.rxPwr);
  snprintf(b, n, "DDM%s %.1fC  %.2fV  %.1fmA  TX %.1f  RX %.1f dBm",
           m.intCal ? "" : "~", t, v, mA, tx, rx);
  if (t >= 70.0 || rx <= -20.0) return C_BAD;
  if (t >= 60.0 || rx <= -14.0 || (m.txPwr && rx - tx < -12.0)) return C_S100;
  return C_FG2;
}

// Appends one alarm tag to a short alarm list.
static void addAlarm(char *b, size_t n, const char *tag) {
  char t[64];
  snprintf(t, sizeof(t), "%s%s%s", b, b[0] ? " " : "", tag);
  snprintf(b, n, "%s", t);
}

uint16_t speedColor(uint16_t m) {
  if (m >= 5000) return C_S10G;
  if (m >= 2500) return C_S2G5;
  if (m >= 1000) return C_S1G;
  return C_S100;
}

// ---------- port media icons ----------
// Small icons made of solid blocks only, because a tile is barely 32 px wide.
// The two media are deliberately different silhouettes, otherwise they read as
// the same wide rectangle: an RJ45 is drawn as its plug (body, the latch
// sticking up, the gold contacts along the bottom edge), an SFP(+) cage as a
// wide slot with rounded corners and the bail slot in the middle of its top
// edge. A module shows as its own housing inside the cage, an empty cage stays
// hollow.
void iconRJ45(int cx, int top, uint16_t ink, uint16_t bg) {
  panel(cx - 7, top + 3, 15, 10, 1, ink, bg, 1);        // plug body
  rrect(cx - 3, top, 6, 3, 0, ink);                     // latch
  for (int i = 0; i < 4; i++)                           // contacts, 3 px pitch
    rrect(cx - 5 + i * 3, top + 10, 2, 1, 0, ink);
}

void iconSFP(int cx, int top, uint16_t ink, uint16_t bg, bool mod) {
  uint16_t inner = mix(bg, ink, 30);
  panel(cx - 10, top, 21, 12, 2, ink, mod ? inner : bg, 1);
  rrect(cx - 1, top, 3, 1, 0, bg);          // the bail slot cut into the cage
  if (mod) panel(cx - 7, top + 3, 15, 6, 1, ink, inner, 1);   // module housing
}

// ---------- port strip, same proportions as the web UI ----------
int tileW()  { return portCount > 6 ? 32 : 40; }
int tileGap(){ return portCount > 6 ? 3 : 6; }
int stripX() { return (320 - (portCount * tileW() + (portCount - 1) * tileGap())) / 2; }

int linked(int *list) {
  int n = 0;
  for (int i = 0; i < portCount; i++) if (port[i].link) list[n++] = i;
  return n;
}

// Port shown in the card, or -1 for the table of all linked ports.
int shown() {
  if (selected >= 0) return selected;
  int list[MAX_PORTS];
  return linked(list) == 1 ? list[0] : -1;
}

void strip() {
  rrect(0, 0, 320, STRIP_H, 0, C_PANEL);
  rrect(0, STRIP_H, 320, 1, 0, C_BD);
  int w = tileW(), sel = shown();
  for (int i = 0; i < portCount; i++) {
    Port &p = port[i];
    int x = stripX() + i * (w + tileGap()), y = 4, cx = x + w / 2;
    bool up = online && p.link;
    bool dis = p.off || p.noSfp;
    uint16_t sc = speedColor(p.mbps);
    uint16_t fill = up ? mix(C_PANEL2, sc, pal.tint) : dis ? mix(C_PANEL, C_PANEL2, 45) : C_PANEL2;
    uint16_t ink = dis ? mix(C_PANEL, C_FG2, 45) : C_FG2;

    // An optical fault is more than "just another down port": the port is down
    // either way, but only the module says whether the fiber or its own
    // transmitter is the reason, so the tile border picks it out.
    SfpInfo &m = sfpInfo[i];
    bool alarm = p.sfp && !p.noSfp &&
                 (m.signal == 2 || (m.ddm && (m.state & 0x86)));

    panel(x, y, w, 46, 6, up ? sc : alarm ? mix(C_BD, C_BAD, 70) : C_BD, fill,
          up ? 2 : alarm ? 2 : 1);
    if (dis)                                        // dashed border
      for (int k = 6; k < 40; k += 6) {
        if (k < w - 6) { rrect(x + k, y, 3, 1, 0, C_PANEL); rrect(x + k, y + 45, 3, 1, 0, C_PANEL); }
        rrect(x, y + k, 1, 3, 0, C_PANEL); rrect(x + w - 1, y + k, 1, 3, 0, C_PANEL);
      }

    char n[4];
    sprintf(n, "%d", i + 1);
    // Keep the number fully inside the tile; center it in a fixed inset area.
    txt(n, x + 3, y + 10, F_TINY, dis ? ink : C_FG, LEFT);

    uint16_t jc = up ? sc : mix(fill, C_FG2, dis ? 35 : 60);
    // The icon sits between the port number and the speed label.
    const int iconTop = y + 16;
    if (p.sfp) iconSFP(cx, iconTop, jc, fill, !p.noSfp);
    else       iconRJ45(cx, iconTop, jc, fill);
    const char *label = !p.seen ? "--" : dis ? "off" : !p.link ? "down" : p.speed;
    txt(label, cx, y + 34, F_TINY, up ? sc : ink, CENTER);

    // Same figure as the Errors row of the card: the port's ERR_PKTS counter.
    if (errTotal(p)) rrect(x + w - 7, y + 3, 4, 4, 2, C_BAD);
    if (i == sel && online) rrect(x + 5, 53, w - 10, 2, 1, C_AC);
  }
}
// ---------- card ----------
void card(uint16_t border) { (void)border; }

// Port name from "port <n> show", drawn only when the switch says the port has
// one. The port tiles are 32 px wide, far too little for a name, so it appears
// in the list of links and in the port cards instead.
static void nameRow(int i, int x, int y, int maxW, bool labeled) {
  if (!portName[i][0]) return;
  char b[40];
  snprintf(b, sizeof(b), labeled ? "NAME  %s" : "%s", portName[i]);
  txtFit(b, x, y, F_TINY, C_FG, LEFT, maxW);
}

// What the link negotiated: master or slave, and pause frames in which
// direction. Both come from the same "port <n> show" answer as the name. A port
// that is down answers "Pause negotiated: none" and nothing else, which is not
// worth a row: something is only said when a role was reported or pause frames
// were negotiated.
static void mediaRow(int x, int y, int i) {
  uint8_t bits = portPause[i] & 3;
  if (!portRole[i] && !bits) return;
  char b[40];
  b[0] = 0;
  if (portRole[i]) snprintf(b, sizeof(b), "%s", portRole[i] == 1 ? "master" : "slave");
  if (bits) {
    const char *p = bits == 3 ? "TX RX" : bits == 1 ? "TX" : "RX";
    size_t used = strlen(b);
    snprintf(b + used, sizeof(b) - used, "%spause %s", used ? "  " : "", p);
  }
  txt(b, x, y, F_TINY, C_FG2);
}

void table() {
  card(C_BD);
  int list[MAX_PORTS], n = linked(list);
  if (!n) { txt("No active links", 160, 141, F_SM, C_FG2, CENTER); return; }
  txt("Port", 20, 78, F_SM, C_FG2);
  txt("TX pps", 200, 78, F_SM, C_FG2, RIGHT);
  txt("RX pps", 300, 78, F_SM, C_FG2, RIGHT);
  int h = min(30, 124 / n);
  for (int r = 0; r < n; r++) {
    Port &p = port[list[r]];
    int y = 88 + r * h, m = y + (h + 1) / 2;
    rrect(20, y, 280, 1, 0, C_BD);
    char b[16];
    sprintf(b, "Port %d", list[r] + 1);
    txt(b, 20, m, F_SM, C_FG);
    nameRow(list[r], 92, m, 98, false);
    fmtNum(p.txPps, b); txt(b, 200, m, F_MD, C_FG, RIGHT);
    fmtNum(p.rxPps, b); txt(b, 300, m, F_MD, C_FG, RIGHT);
  }
}

uint32_t niceScale(uint32_t v) {
  for (uint32_t s = 10; s <= 10000000; s *= 10) {
    if (v <= s) return s;
    if (v <= s * 2) return s * 2;
    if (v <= s * 5) return s * 5;
  }
  return v;
}

void graph(const Port &p, int x, int y, int w, int h) {
  uint32_t peak = 0;
  for (int k = 0; k < histCount; k++) {
    int ix = (histHead + SAMPLES - histCount + k) % SAMPLES;
    peak = max(peak, max(p.in[ix], p.out[ix]));
  }
  uint32_t sc = niceScale(peak);
  int base = y + h;
  for (int k = 0; k <= 2; k++) rrect(x, y + k * h / 2, w, 1, 0, mix(C_PANEL, C_BD, 70));
  float lx = 0, la = 0, lb = 0;
  for (int k = 0; k < histCount; k++) {
    int ix = (histHead + SAMPLES - histCount + k) % SAMPLES;
    float cx = x + w - (histCount - 1 - k) * (float)w / (SAMPLES - 1);
    float a = base - (float)p.out[ix] * (h - 2) / sc;
    float b = base - (float)p.in[ix] * (h - 2) / sc;
    if (k) {
      for (int i = (int)lx; i < (int)cx; i++) {     // soft fill under RX
        float top = lb + (b - lb) * (i - lx) / (cx - lx);
        for (int j = max((int)top, oy); j < min(base, oy + BAND_H); j++) px(i, j, C_AC, 28);
      }
      line_(lx, la, cx, a, C_CY);
      line_(lx, lb, cx, b, C_AC);
    }
    lx = cx; la = a; lb = b;
  }
  char n[12];
  fmtNum(sc, n);
  txt(n, x + w, y + 8, F_TINY, C_FG2, RIGHT);
}

void rate_(int x, const char *label, uint32_t v, uint16_t c) {
  rrect(x, 75, 6, 6, 3, c);
  txt(label, x + 11, 78, F_SM, C_FG2);
  char b[12];
  fmtNum(v, b);
  txt(b, x, 97, F_BIG, C_FG);
}

int pair(int x, const char *label, const char *value, uint16_t c) {
  x = txt(label, x, 185, F_SM, C_FG2);
  return txt(value, x + 4, 185, F_MD, c) + 14;
}

// Bottom row shared by both port cards: the VLAN this port belongs to, straight
// from the switch, and the link history the monitor has measured by itself.
void portInfoRow(int i, Port &p) {
  char b[48];
  if (portVlanKnown[i]) {
    snprintf(b, sizeof(b), "VLAN %u %s%s", portVlan[i],
             vlanTypeName(portVlanType[i]), portVlanFilter[i] ? "" : " unfiltered");
    // Clipped well before the link column on the right, so the two can never
    // run into each other, whatever the switch reports.
    txtFit(b, 20, 197, F_TINY, portVlan[i] ? C_FG : C_FG2, LEFT, 130);
  } else {
    txt("VLAN --", 20, 197, F_TINY, C_FG2);
  }

  char span[14];
  fmtSpan(millis() - p.linkSince, span, sizeof(span));
  snprintf(b, sizeof(b), "%s %s", p.link ? "up" : "down", span);
  uint16_t ink = !p.link && !p.off && !p.noSfp ? C_BAD : C_FG2;
  int w = textW(b, F_TINY);
  txt(b, 300, 197, F_TINY, ink, RIGHT);
  if (p.flaps) {
    snprintf(b, sizeof(b), "%u flaps", p.flaps);
    txt(b, 300 - w - 12, 197, F_TINY, p.flaps > 2 ? C_S100 : C_FG2, RIGHT);
  }
}

void portView(int i) {
  Port &p = port[i];
  card(C_BD);
  nameRow(i, 20, 66, 150, true);
  rate_(20, "TX pps", p.link ? p.txPps : 0, C_CY);
  rate_(120, "RX pps", p.link ? p.rxPps : 0, C_AC);
  char a[24];
  if (p.hasMacs) {
    txt("MACs", 300, 78, F_SM, C_FG2, RIGHT);
    sprintf(a, "%u", p.macs);
    txt(a, 300, 97, F_BIG, C_FG, RIGHT);
  }
  graph(p, 20, 112, 280, 45);
  rrect(20, 166, 280, 1, 0, C_BD);

  uint64_t bad = errTotal(p);
  fmtNum64(bad, a);
  int errEnd = pair(20, "Errors", a, bad ? C_BAD : C_FG) - 14;
  // Master/slave and pause frames go behind the error count: same kind of
  // information, and both only mean anything for a copper link that is up.
  mediaRow(errEnd + 14, 185, i);
  portInfoRow(i, p);
}


// ---------- bottom navigation ----------
void navIcon(int cx, int cy, Page p, uint16_t c) {
  if (p == PAGE_HOME) {
    // Simple home outline.
    line_(cx-8, cy-1, cx, cy-8, c, 1.5f);
    line_(cx, cy-8, cx+8, cy-1, c, 1.5f);
    line_(cx-6, cy-2, cx-6, cy+7, c, 1.5f);
    line_(cx+6, cy-2, cx+6, cy+7, c, 1.5f);
    line_(cx-6, cy+7, cx+6, cy+7, c, 1.5f);
    line_(cx-2, cy+7, cx-2, cy+1, c, 1.2f);
    line_(cx+2, cy+7, cx+2, cy+1, c, 1.2f);
  } else if (p == PAGE_PORTS) {
    panel(cx-8, cy-7, 16, 14, 2, c, C_PANEL, 1);
    line_(cx, cy-6, cx, cy+6, c, 1.2f);
    line_(cx-7, cy, cx+7, cy, c, 1.2f);
  } else if (p == PAGE_EVENTS) {
    circleAA(cx, cy, 7, c, 1.4f);
    line_(cx, cy, cx, cy-4, c, 1.3f);
    line_(cx, cy, cx+4, cy+2, c, 1.3f);
  } else if (p == PAGE_INFO) {
    circleAA(cx, cy, 7, c, 1.4f);
    rrect(cx, cy-4, 2, 2, 1, c);
    line_(cx, cy-1, cx, cy+4, c, 1.5f);
  } else {
    // Gear: hub plus eight teeth.
    circleAA(cx, cy, 5, c, 1.5f);
    circleAA(cx, cy, 2, c, 1.2f);
    for (int a = 0; a < 8; a++) {
      float ang = a * 0.785398f;
      line_(cx + cosf(ang)*6.0f, cy + sinf(ang)*6.0f,
            cx + cosf(ang)*8.0f, cy + sinf(ang)*8.0f, c, 1.5f);
    }
  }
}
void navItem(int x, int w, Page p) {
  bool active = page == p;
  uint16_t c = active ? C_AC : C_FG2;
  if (active) rrect(x+7, NAV_Y, w-14, 2, 1, C_AC);
  navIcon(x+w/2, NAV_Y+12, p, c);
}
void navigation() {
  rrect(0, NAV_Y-1, 320, 1, 0, C_BD);
  rrect(0, NAV_Y, 320, NAV_H, 0, C_PANEL);
  navItem(0,64,PAGE_HOME);
  navItem(64,64,PAGE_PORTS);
  navItem(128,64,PAGE_EVENTS);
  navItem(192,64,PAGE_INFO);
  navItem(256,64,PAGE_SETTINGS);
}

void eventLine(int y, const Event &e) {
  char b[28], v[20] = "";
  uint16_t c = C_FG2;
  const char *kind = "EVENT";
  if (e.kind == 1) {
    kind = e.value ? "LINK UP" : "LINK DOWN";
    c = e.value ? C_S1G : C_BAD;
  } else if (e.kind == 2) {
    kind = "SPEED";
    if (e.value >= 10000) sprintf(v, "10G");
    else if (e.value >= 2500) sprintf(v, "2.5G");
    else if (e.value >= 1000) sprintf(v, "1G");
    else sprintf(v, "%luM", (unsigned long)e.value);
    c = C_AC;
  } else if (e.kind == 3) {
    kind = "ERRORS";
    sprintf(v, "+%lu", (unsigned long)e.value);
    c = C_BAD;
  } else if (e.kind == 4) {
    kind = e.value == 1 ? "SFP INSERTED" : e.value == 0 ? "SFP REMOVED" :
           e.value == 2 ? "SFP SIGNAL LOST" : "SFP SIGNAL OK";
    c = e.value == 2 ? C_BAD : C_S2G5;
  } else if (e.kind == 5) {
    kind = "SWITCH REBOOT";        // the switch uptime counter went down
    c = C_AC;
  }
  uint32_t sec = (millis() - e.at) / 1000;
  if (sec < 60) sprintf(b, "%lus ago", (unsigned long)sec);
  else if (sec < 3600) sprintf(b, "%lum ago", (unsigned long)(sec / 60));
  else sprintf(b, "%luh ago", (unsigned long)(sec / 3600));

  char portLabel[12];
  if (e.kind == 5) snprintf(portLabel, sizeof(portLabel), "SYS");  // not about one port
  else sprintf(portLabel, "P%u", e.port);
  txt(portLabel, 20, y, F_SM, C_FG2);
  txt(kind, 54, y, F_SM, c);
  if (e.kind == 1) sprintf(v, "%s", e.value ? "UP" : "DOWN");
  else if (e.kind == 3) sprintf(v, "+%lu errors", (unsigned long)e.value);
  txt(v, 210, y, F_SM, C_FG, RIGHT);
  txt(b, 300, y, F_TINY, C_FG2, RIGHT);
}

void eventsView() {
  card(C_BD);
  if (!eventCount) {
    txt("No events recorded", 160, 141, F_SM, C_FG2, CENTER);
    return;
  }
  int maxScroll = max(0, (int)eventCount - 5);
  if (eventScroll > maxScroll) eventScroll = maxScroll;
  int rows = min(5, (int)eventCount - (int)eventScroll);
  for (int r = 0; r < rows; r++) {
    int idx = (eventHead + EVENT_CAP - 1 - (r + eventScroll) + EVENT_CAP) % EVENT_CAP;
    int y = 82 + r * 21;
    eventLine(y, events[idx]);
    if (r != rows - 1) rrect(20, y + 11, 280, 1, 0, mix(C_PANEL, C_BD, 55));
  }
  char footer[24];
  sprintf(footer, "%u-%u / %u", eventScroll + 1,
          eventScroll + rows, eventCount);
  txt(footer, 300, 185, F_TINY, C_FG2, RIGHT);
}

void sysField(int x, int y, const char *label, const char *value,
              int maxW = 130, uint16_t ink = C_FG) {
  // Label and value are deliberately on separate baselines.
  // Each field occupies a 25px row: label first, value directly below.
  txt(label, x, y, F_TINY, C_FG2);
  txtFit(value, x, y + 10, F_TINY, ink, LEFT, maxW);
}

// How long this monitor has been running; the switch uptime is a separate row
// and comes from the switch itself.
static void monitorUptime(char *b, size_t n) {
  uint32_t s = millis() / 1000;
  if (s >= 86400)
    snprintf(b, n, "%ud %02uh %02um", s / 86400, (s / 3600) % 24, (s / 60) % 60);
  else
    snprintf(b, n, "%02uh %02um", (s / 3600) % 24, (s / 60) % 60);
}

// ---------- the switch's own report, from "health" ----------
// "no CLI" is used for all three rows once the switch has answered "Unknown
// command" twice, so the difference between "this firmware has no health
// command" and "no answer yet" stays visible.
static const char *healthVal(const char *plain) {
  static char b[40];
  if (!health.supported) snprintf(b, sizeof(b), "no CLI");
  else if (!infoFresh()) snprintf(b, sizeof(b), "--");
  else snprintf(b, sizeof(b), "%s", plain);
  return b;
}

static void switchUptime(char *b, size_t n) {
  uint32_t s = health.up;
  if (s >= 86400)      snprintf(b, n, "%ud %02uh %02um", s / 86400, (s / 3600) % 24, (s / 60) % 60);
  else if (s >= 3600)  snprintf(b, n, "%uh %02um", (s / 3600) % 24, (s / 60) % 60);
  else                 snprintf(b, n, "%um %02us", s / 60, s % 60);
}

// The two names of the main-loop phases are the switch's own; the monitor only
// picks the one that runs past its slot most often, because a single total would
// hide whether it is the SFP polling or STP that is too slow.
static const char *PH_NAME[] = { "link", "sfp", "rx", "tx", "stp", "cmd", "lldp" };
static void switchLoad(char *b, size_t n) {
  snprintf(b, n, "busy %u%%  max %u%%", health.busy, health.busyMax);
}

static void switchStack(char *b, size_t n) {
  if (!health.stackSeen) { snprintf(b, n, "not reported"); return; }
  uint8_t w = 0;
  for (int k = 1; k < PH_N; k++) if (health.phSlow[k] > health.phSlow[w]) w = k;
  if (!health.phSlow[w]) snprintf(b, n, "free %u B", health.untouched);
  else snprintf(b, n, "free %u B  late %s %u",
                health.untouched, PH_NAME[w], health.phSlow[w]);
}

// The switch has no thresholds of its own, so these are the monitor's: over about
// 60% the control plane of the switch starts reacting slowly, and the firmware
// only paints 134 bytes of IDATA to measure the stack, so a few dozen bytes of
// headroom there is the difference between a reboot and a hang.
static uint16_t healthInk(uint32_t v, uint32_t warn, uint32_t bad) {
  if (!health.supported || !infoFresh()) return C_FG2;
  return v > bad ? C_BAD : v > warn ? C_AC : C_FG;
}

static uint16_t stackInk() {
  if (!health.supported || !infoFresh() || !health.stackSeen)
    return C_FG2;
  return health.untouched < 32 ? C_BAD : health.untouched < 64 ? C_AC : C_FG;
}

void homeView() {
  // Left 70%: compact live counters above a larger aggregate graph.
  const int splitX = 224;
  rrect(splitX, 67, 1, 136, 0, C_BD);

  txt("TOTAL TRAFFIC", 12, 70, F_TINY, C_FG2);
  uint32_t txRate = 0, rxRate = 0;
  uint64_t errSum = 0;
  Port aggregate = {};
  for (int i = 0; i < portCount; ++i) {
    Port &p = port[i];
    txRate += p.link ? p.txPps : 0;
    rxRate += p.link ? p.rxPps : 0;
    errSum += errTotal(p);
    for (int k = 0; k < histCount; ++k) {
      int ix = (histHead + SAMPLES - histCount + k) % SAMPLES;
      aggregate.in[ix] += p.in[ix];
      aggregate.out[ix] += p.out[ix];
    }
  }

  char n[16];
  // Two dense rows instead of four large metric blocks.
  txt("TX", 12, 91, F_TINY, C_CY);
  fmtNum(txRate, n); txt(n, 31, 91, F_TINY, C_FG);
  txt("pps", 70, 91, F_TINY, C_FG2);
  txt("RX", 108, 91, F_TINY, C_AC);
  fmtNum(rxRate, n); txt(n, 127, 91, F_TINY, C_FG);
  txt("pps", 166, 91, F_TINY, C_FG2);

  // The switch has one error counter per port, so there is one error figure.
  txt("ERRORS", 12, 106, F_TINY, errSum ? C_BAD : C_FG2);
  fmtNum64(errSum, n); txt(n, 56, 106, F_TINY, errSum ? C_FG : C_FG2);

  // The graph now gets most of the available left-column height.
  graph(aggregate, 12, 122, 198, 79);

  txt("DEVICE", 234, 70, F_TINY, C_AC);
  txt("HOSTNAME", 234, 88, F_TINY, C_FG2);
  // 12-character moving window fits the 30% info column.
  {
    const int window = 12;
    int len = strlen(systemHostname);
    int start = len > window ? (millis() / 450) % (len - window + 1) : 0;
    char host[window + 1];
    int count = min(window, len - start);
    memcpy(host, systemHostname + start, count);
    host[count] = 0;
    txt(host, 234, 100, F_TINY, C_FG);
  }
  txt("IP", 234, 121, F_TINY, C_FG2);
  txt(systemIp, 234, 133, F_TINY, C_FG);
  txt("TEMP", 234, 154, F_TINY, C_FG2);
  txt(systemTemp, 234, 166, F_SM, C_FG);
  // UniFi agent state; asking about it at all is a Settings option, and when it
  // is off the row is not drawn, so the device column does not show a row of
  // dashes for a question that is never asked.
  if (unifiEnabled) {
    uint16_t ufc = C_FG2;
    if (infoFresh() && unifi.supported && unifi.state[0])
      ufc = unifi.adopted ? C_S1G : C_S100;
    txt("UNIFI", 234, 185, F_TINY, C_FG2);
    txtFit(unifiLabel(), 234, 197, F_TINY, ufc, LEFT, 86);
  }
}

void firmwareMarquee(int x, int y, const char *version, const char *built,
                     const char *machine) {
  char full[128];
  snprintf(full, sizeof(full), "%s   BUILT %s   %s", version, built, machine);
  const int window = 27;
  int len = strlen(full);
  if (len <= window) {
    txt(full, x, y, F_TINY, C_FG);
    return;
  }
  int maxStart = len - window;
  int start = (millis() / 450) % (maxStart + 1);
  char view[window + 1];
  memcpy(view, full + start, window);
  view[window] = 0;
  txt(view, x, y, F_TINY, C_FG);
}

void infoView() {
  rrect(160, 70, 1, 130, 0, C_BD);

  // Everything here comes from the CLI; stale values are drawn in grey.
  uint16_t ink = infoFresh() ? C_FG : C_FG2;

  // The machine name went into the scrolling firmware line: it never changes,
  // and the space was needed for the switch's own report.
  txt("DEVICE", 16, 70, F_TINY, C_AC);
  sysField(16, 86, "HOSTNAME", systemHostname, 138, ink);
  sysField(16, 107, "IP ADDRESS", systemIp, 138, ink);
  sysField(16, 128, "MAC", systemMac, 138, ink);

  // The three rows of the switch's own report exist only in a switch built with
  // the HEALTH build option. Where that command is missing the rows are not drawn
  // at all - a column of "no CLI" says the same thing three times - and the space
  // goes to two numbers every switch reports: the ASIC temperature and how long
  // this monitor has been watching.
  bool monitorUpHere = false;
  if (health.supported) {
    char hv[40];
    if (health.up) switchUptime(hv, sizeof(hv)); else snprintf(hv, sizeof(hv), "--");
    sysField(16, 149, "SWITCH UP", healthVal(hv), 138, ink);
    switchLoad(hv, sizeof(hv));
    sysField(16, 170, "SWITCH CPU", healthVal(hv), 138, healthInk(health.busy, 60, 85));
    switchStack(hv, sizeof(hv));
    sysField(16, 191, "SWITCH STACK", healthVal(hv), 138, stackInk());
  } else {
    char up[20];
    monitorUptime(up, sizeof(up));
    sysField(16, 149, "ASIC TEMP", systemTemp, 138,
             strcmp(systemTemp, "--") ? C_FG : C_FG2);
    sysField(16, 170, "MONITOR UP", up, 138);
    monitorUpHere = true;
  }

  txt("FIRMWARE", 176, 70, F_TINY, C_AC);
  txt("VERSION / BUILD / HW", 176, 86, F_TINY, C_FG2);
  firmwareMarquee(176, 99, systemVersion, systemBuilt, systemHardware);
  // The UniFi rows only mean something when the switch is asked about its agent.
  uint16_t uInk = (unifiEnabled && infoFresh()) ? C_FG : C_FG2;
  sysField(176, 120, "UNIFI AGENT", unifiLabel(), 130, uInk);
  sysField(176, 141, "CONTROLLER", unifi.ctrl[0] ? unifi.ctrl : "--", 130, uInk);

  char inf[40];
  snprintf(inf, sizeof(inf), "%s  informs %s",
           unifi.uplink[0] ? unifi.uplink : "--",
           unifi.informs[0] ? unifi.informs : "--");
  sysField(176, 162, "UPLINK / INFORMS",
           (unifiEnabled && infoFresh()) ? inf : "--", 130, uInk);

  // MONITOR UP is a number of the monitor itself, so it goes wherever there is
  // room: under the switch's own report when there is one, in the device column
  // when the switch has nothing to report.
  if (!monitorUpHere) {
    char up[20];
    monitorUptime(up, sizeof(up));
    sysField(176, 183, "MONITOR UP", up, 130);
  }
}

// A settings row with its "< value >" stepper.
void settingRow(int y, const char *label, const char *value) {
  txt(label, 20, y, F_SM, C_FG);
  txt("<", 220, y, F_MD, C_FG2, CENTER);
  txt(value, 260, y, F_SM, C_FG, CENTER);
  txt(">", 300, y, F_MD, C_FG2, CENTER);
}

void settingsView() {
  char value[20];

  txt("DISPLAY", 20, 66, F_SM, C_AC);

  snprintf(value, sizeof(value), "%u / 5", brightnessLevel + 1);
  settingRow(88, "Brightness", value);

  rrect(20, 108, 280, 1, 0, C_BD);

  settingRow(120, "Screen off", SCREEN_TIMEOUT_LABELS[timeoutLevel]);

  rrect(20, 140, 280, 1, 0, C_BD);

  settingRow(152, "Theme", THEME_NAMES[themeLevel]);

  // A separator before the one setting that is about the switch, not the display.
  rrect(20, 176, 280, 1, 0, C_BD);

  // Switch firmware may be built with or without the UniFi agent, so asking the
  // switch about it is a setting. Nothing is ever written to the switch.
  settingRow(188, "UniFi status", unifiEnabled ? "ON" : "OFF");
}
void sfpView(int i) {
  Port &p = port[i];
  SfpInfo &m = sfpInfo[i];

  card(C_BD);
  rate_(20, "TX pps", p.link ? p.txPps : 0, C_CY);
  rate_(120, "RX pps", p.link ? p.rxPps : 0, C_AC);

  // DDM/DDOM is part of the EEPROM answer, so it gets its own line above the
  // counters. A module without DDM (a DAC, for example) prints nothing there.
  char ddm[64];
  uint16_t ddmInk = sfpDdmLine(m, ddm, sizeof(ddm));
  if (ddm[0]) txtFit(ddm, 300, 66, F_TINY, ddmInk, RIGHT, 250);

  char a[24];
  if (p.hasMacs) {
    txt("MACs", 300, 78, F_SM, C_FG2, RIGHT);
    sprintf(a, "%u", p.macs);
    txt(a, 300, 97, F_BIG, C_FG, RIGHT);
  }

  graph(p, 20, 112, 280, 45);
  rrect(20, 166, 280, 1, 0, C_BD);

  // Same Errors row as the RJ45 card, a short vertical divider, and only then
  // the module identity read out of the SFP EEPROM.
  uint64_t bad = errTotal(p);
  fmtNum64(bad, a);
  int errEnd = pair(20, "Errors", a, bad ? C_BAD : C_FG) - 14;
  rrect(errEnd + 10, 172, 1, 24, 0, C_BD);

  char mod[96];
  uint16_t ink = C_FG2;
  if (p.sfp && !p.noSfp && m.valid) {
    snprintf(mod, sizeof(mod), "%s  %s  REV %s",
             m.vendor[0] ? m.vendor : "UNKNOWN",
             m.part[0] ? m.part : "UNKNOWN",
             m.revision[0] ? m.revision : "--");
    ink = C_FG;
  } else if (p.sfp && !p.noSfp) {
    snprintf(mod, sizeof(mod), "MODULE DETECTED, READING EEPROM");
    ink = C_S100;
  } else {
    snprintf(mod, sizeof(mod), "NO MODULE");
  }
  // Loss of signal is known twice: from the switch's LOS pin and from the
  // module's own fault word. Only the module can say that its transmitter has
  // failed or was switched off, which is exactly why an optical link refuses to
  // come up, so the alarms go in front of the identity instead of replacing it.
  if (p.sfp && !p.noSfp) {
    char alarm[40];
    alarm[0] = 0;
    if (m.signal == 2 || (m.ddm && (m.state & 0x02))) addAlarm(alarm, sizeof(alarm), "OPTICAL LOS");
    if (m.ddm && (m.state & 0x04)) addAlarm(alarm, sizeof(alarm), "TX FAULT");
    if (m.ddm && (m.state & 0x80)) addAlarm(alarm, sizeof(alarm), "TX OFF");
    if (alarm[0]) {
      char full[120];
      snprintf(full, sizeof(full), "%s  %s", alarm, mod);
      snprintf(mod, sizeof(mod), "%s", full);
      ink = C_BAD;
    }
  }

  // The name the operator gave this port goes in front of the module identity.
  // The line scrolls inside the space right of the divider, so the extra word
  // costs nothing, and the module stays where it was.
  if (portName[i][0]) {
    char full[128];
    snprintf(full, sizeof(full), "%s |  %s", portName[i], mod);
    snprintf(mod, sizeof(mod), "%s", full);
  }

  // The identity scrolls inside the space right of the divider.
  int mx = errEnd + 20;
  int window = max(6, (300 - mx) / 7);
  char view[sizeof(mod)];
  int len = strlen(mod);
  int offset = len > window ? (millis() / 420) % (len - window + 1) : 0;
  int count = min(window, len - offset);
  memcpy(view, mod + offset, count);
  view[count] = 0;
  txtFit(view, mx, 185, F_TINY, ink, LEFT, 300 - mx);
  portInfoRow(i, p);
}
void waiting() {
  rrect(0, 0, 320, 240, 0, C_BG);
  txt("Waiting for switch", 24, 34, F_MD, C_FG);
  const char *k[3] = { "Switch TX", "Switch RX", "GND" };
  const char *v[3] = { "IO27", "IO22", "GND" };
  for (int i = 0; i < 3; i++) {
    rrect(24, 56 + i * 34, 272, 1, 0, C_BD);
    txt(k[i], 24, 73 + i * 34, F_SM, C_FG2);
    txt(v[i], 296, 73 + i * 34, F_MD, C_FG, RIGHT);
  }
  rrect(24, 158, 272, 1, 0, C_BD);
  // Three numbers tell the three failure modes apart: nothing sent means the
  // monitor is stuck, sent but no bytes means the switch is silent, and bytes
  // without a table means the answers are not in the form the parser expects.
  char b[56];
  snprintf(b, sizeof(b), "115200 8N1   sent %lu cmd   got %lu B",
           (unsigned long)cmdsSent, (unsigned long)rxBytes);
  txt(b, 24, 176, F_SM, C_FG2);
  uint32_t age = lastRxAt ? (millis() - lastRxAt) / 1000 : 0;
  snprintf(b, sizeof(b), "last byte %lus ago   rx %lu B/s",
           (unsigned long)age, (unsigned long)rxPerSec);
  txt(b, 24, 200, F_SM, C_FG2);
}

void lost() {
  card(mix(C_PANEL, C_BAD, 50));
  char b[56];
  snprintf(b, sizeof(b), "Last answer %lu s ago", (unsigned long)((millis() - lastStat) / 1000));
  txt("No data from switch", 160, 121, F_MD, C_FG, CENTER);
  txt(b, 160, 144, F_SM, C_FG2, CENTER);
  // The same three numbers as on the "waiting" screen, see waiting().
  snprintf(b, sizeof(b), "sent %lu cmd   rx %lu B/s",
           (unsigned long)cmdsSent, (unsigned long)rxPerSec);
  txt(b, 160, 166, F_SM, C_FG2, CENTER);
}

void render() {
  for (oy = 0; oy < 240; oy += BAND_H) {
    for (int i = 0; i < 320 * BAND_H; i++) fb[i] = C_BG;
    if (!portCount) waiting();
    else {
      strip();
      if (page == PAGE_HOME) homeView();
      else if (page == PAGE_PORTS) {
        if (!online)          lost();
        else if (shown() < 0) table();
        else if (port[shown()].sfp) sfpView(shown());
        else                  portView(shown());
      } else if (page == PAGE_EVENTS) eventsView();
      else if (page == PAGE_INFO) infoView();
      else settingsView();
      navigation();
    }
    tft.pushImage(0, oy, 320, BAND_H, fb);
    pollUart();
    yield();
  }
  dirty = false;
  lastDraw = millis();
}

// ---------- touch ----------
bool readTouch(int &x, int &y) {
  static bool wasDown = false;
  static uint32_t lastTap = 0;
  bool down = touch.tirqTouched() && touch.touched();
  if (!down) { wasDown = false; return false; }
  if (wasDown || millis() - lastTap < 180) return false;
  TS_Point p = touch.getPoint();
  x = constrain(map(p.x, 200, 3700, 1, 320), 0, 319);
  y = constrain(map(p.y, 240, 3800, 1, 240), 0, 239);
#if ROTATE_180
  x = 319 - x;
  y = 239 - y;
#endif
  wasDown = true;
  lastTap = millis();
  return true;
}

void handleTap(int x, int y) {
  if (!portCount) return;
  if (y >= NAV_Y) {
    Page next = x < 64 ? PAGE_HOME : (x < 128 ? PAGE_PORTS :
                (x < 192 ? PAGE_EVENTS : (x < 256 ? PAGE_INFO : PAGE_SETTINGS)));
    if (page != next) { page = next; dirty = true; }
    return;
  }
  // The port strip is persistent on every tab, so it must be interactive
  // before page-specific touch handling. Selecting a port always opens its
  // detail on the Ports page.
  if (y <= STRIP_H) {
    int i = (x - stripX() + tileGap() / 2) / (tileW() + tileGap());
    int tileX = stripX() + i * (tileW() + tileGap());
    if (x < stripX() || i >= portCount ||
        x >= tileX + tileW()) return;
    selected = i;
    page = PAGE_PORTS;
    dirty = true;
    return;
  }

  if (page == PAGE_SETTINGS) {
    if (y >= 76 && y <= 106) {
      if (x >= 205 && x < 242 && brightnessLevel > 0) brightnessLevel--;
      else if (x >= 278 && x <= 319 && brightnessLevel < 4) brightnessLevel++;
      analogWrite(BACKLIGHT_PIN, BRIGHTNESS_LEVELS[brightnessLevel]);
      settingsStore.putUChar("bright", brightnessLevel);
      dirty = true;
    } else if (y >= 108 && y <= 138) {
      if (x >= 205 && x < 242 && timeoutLevel > 0) timeoutLevel--;
      else if (x >= 278 && x <= 319 && timeoutLevel < 4) timeoutLevel++;
      settingsStore.putUChar("timeout", timeoutLevel);
      lastTouch = millis();
      dirty = true;
    } else if (y >= 140 && y <= 170) {
      if (x >= 205 && x < 242 && themeLevel > 0) themeLevel--;
      else if (x >= 278 && x <= 319 && themeLevel < THEME_COUNT - 1) themeLevel++;
      applyTheme();
      settingsStore.putUChar("theme", themeLevel);
    } else if (y >= 176 && y <= 208) {
      if (x >= 205 && x < 242) setUniFiQuery(false);
      else if (x >= 278 && x <= 319) setUniFiQuery(true);
    }
    return;
  }

  if (page != PAGE_PORTS) {
    if (page == PAGE_EVENTS && y > 90 && eventCount > 5) {
      int maxScroll = max(0, (int)eventCount - 5);
      if (y > 180) eventScroll = max(0, (int)eventScroll - 1);
      else eventScroll = min(maxScroll, (int)eventScroll + 1);
      dirty = true;
    }
    return;
  }
  if (selected >= 0) {
    // Keep the selected port until another port tile is explicitly tapped.
    return;
  } else if (shown() < 0) {
    int list[MAX_PORTS], n = linked(list);
    if (!n) return;
    int r = (y - 102) / min(30, 124 / n);
    if (y >= 102 && r < n) selected = list[r];
  }
  dirty = true;
}

// ---------- main ----------
void setup() {
  Serial.begin(115200);
  Sw.setRxBufferSize(2048);          // a full stat table must not overflow while drawing
  Sw.begin(SWITCH_BAUD, SERIAL_8N1, SWITCH_RX_PIN, SWITCH_TX_PIN);
#if DEBUG_BRIDGE
  Serial.println(F("bridge: keys typed here go to the switch console, its output"
                   " comes back as printed. No polling, no drawing."));
#endif

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  touch.begin(touchSPI);
  touch.setRotation(1);

  // The palette has to be known before the first pixel is put on the screen.
  settingsStore.begin("cyd-display", false);
  themeLevel = min((uint8_t)(THEME_COUNT - 1), settingsStore.getUChar("theme", THEME_RTLPG));
  pal = PALETTES[themeLevel];

  tft.init();
  tft.setRotation(1);
  tft.invertDisplay(INVERT_COLORS);
  tft.fillScreen(C_BG);
  tft.setSwapBytes(true);

  pinMode(BACKLIGHT_PIN, OUTPUT);
  brightnessLevel = min((uint8_t)4, settingsStore.getUChar("bright", 4));
  timeoutLevel = min((uint8_t)4, settingsStore.getUChar("timeout", 0));
  unifiEnabled = settingsStore.getUChar("unifi", 1) != 0;
  setLight(false);
  lastTouch = millis();
  lastRxAt = 0;
  lastPoll = millis() - POLL_MS;
  lastSfpPoll = millis() - 10000;
  lastSlowPoll = millis() - SLOW_POLL_MS;   // ask for the info block right after boot
}

void loop() {
#if DEBUG_BRIDGE
  // Debug only, and off in the build that runs on the wall: the monitor stops
  // polling and becomes a wire between the USB port and the switch console, so a
  // command can be typed in the Serial Monitor and its answer read exactly as the
  // switch prints it. The display freezes and the counters stop updating, since
  // nothing is parsed while the bridge is open.
  while (Serial.available()) {
    int c = Serial.read();
    Sw.write(c == '\n' ? '\r' : (uint8_t)c);   // the console wants CR, the IDE sends LF
  }
  while (Sw.available()) Serial.write((uint8_t)Sw.read());
  return;
#endif

  pollUart();
  uint32_t now = millis();

  // Poll quickly until the first valid stat table arrives. Some switches
  // are not ready to answer immediately after the CYD boots; retrying at
  // 400 ms avoids leaving the display on "Waiting for switch" for several
  // long polling intervals. Once online, retain the normal 1.5 s cadence.
  uint32_t pollInterval = online ? POLL_MS : 400;

  // Send only in a quiet UART gap and never while an answer is still expected,
  // so the reply to one command can never be mixed with the output of another.
  if (pending != PEND_NONE && now - pendingAt > PENDING_MS) pending = PEND_NONE;

  // The quiet-gap rule has one failure mode that cannot recover by itself: a
  // switch that never stops printing (its boot log, a storm of hot-plug lines, a
  // second terminal on the same console) keeps the gap from ever opening, so no
  // command is ever sent and the display stays on "no data" until the monitor is
  // restarted. Once no stat table has arrived for a while, keeping answers apart
  // is worth less than asking at all, and after a longer while the console's line
  // editor may also be holding a half-typed command - a bare CR cancels it, and
  // the command itself follows in the next pass, never glued to that line.
  uint32_t statAge = lastStat ? now - lastStat : now;
  bool blind = statAge > BLIND_MS;
  if (blind && statAge > BLIND_CR_MS && now - lastCr > 3000) {
    lastCr = now;
    lastSend = now;
    Sw.print("\r");
    resetConsoleState();
  }

  bool waitingAnswer = pending != PEND_NONE;
  bool uartQuiet = (lastRxAt == 0 || now - lastRxAt >= 180) && now - lastSend >= 350;
  bool canSend = waitingAnswer ? false : (blind ? now - lastSend >= 500 : uartQuiet);

  // "temp" reads RTL837X_TM_RESULT and prints "Chip temperature: x.y C".
  if (online && !blind && canSend && now - lastTempPoll >= 10000) {
    sendCmd("temp", PEND_NONE);
    lastTempPoll = now;
    lastPoll = now;
  } else if (canSend && now - lastPoll >= pollInterval) {
    int sfpPort = findPresentSfpPort();
    // Refresh EEPROM data on boot and every 10 seconds. The CLI command is
    // "sfp"; this also handles modules inserted before the monitor started.
    // While blind only "stat" matters, so the slower queries wait for it.
    if (!blind && sfpPort >= 0 && now - lastSfpPoll >= 10000) {
      sfpPendingPort = sfpPort;
      sfpAwaitVendor = true;
      sendCmd("sfp", PEND_SFP);
      lastSfpPoll = now;
    } else {
      sendCmd("stat", PEND_NONE);
    }
    lastPoll = now;
  }

  // The info commands (hostname, ip, mac, version, unifi status) run one per
  // slot. "unifi status", "health" and "port <n> show" exist only in switch
  // builds with those options: the Settings toggle decides whether to ask about
  // UniFi, and two "Unknown command" answers stop that slot from then on.
  if (online && !blind && canSend && now - lastSlowPoll >= SLOW_POLL_MS) {
    uint8_t idx = slowIdx;
    if (slowSkip(idx)) idx = (idx + 1) % SLOW_N;
    // The last slot asks about one port, so its command is built here; the port
    // rotates, and a full sweep of names takes portCount rounds.
    const char *cmd = SLOW_CMDS[idx];
    char show[16];
    if (SLOW_PENDING[idx] == PEND_PORTSHOW) {
      snprintf(show, sizeof(show), "port %u show", (unsigned)(showPort + 1));
      cmd = show;
      // The answer belongs to the port that is being asked about. The switch
      // numbers its ports differently on its own lines, so that number cannot
      // be used to find out which port an answer is about.
      portShowIdx = (int8_t)showPort;
    }
    // Nothing is remembered about whether the switch "has" a command: an answer
    // that proves it (see knownAnswer) and an "Unknown command" that disproves it
    // twice (see unknownAnswer) are the only things that change the rotation.
    sendCmd(cmd, SLOW_PENDING[idx]);
    if (SLOW_PENDING[idx] == PEND_PORTSHOW && portCount)
      showPort = (showPort + 1) % portCount;
    slowIdx = (idx + 1) % SLOW_N;
    lastSlowPoll = now;
    lastPoll = now;
  }
  if (online && millis() - lastStat > OFFLINE_MS) {
    online = false;
    wake();
    dirty = true;
  }
  if (now - lastSample >= 1000) {
    if (portCount) sampleHistory();
    lastSample = now;
  }
  // Bytes per second, so the "waiting" screen can tell a silent switch apart
  // from a switch that talks but is not understood.
  if (now - lastRateSec >= 1000) {
    rxPerSec = rxBytes - rxSecBase;
    rxSecBase = rxBytes;
    lastRateSec = now;
  }

  int x, y;
  if (readTouch(x, y)) {
    bool wasDim = dimmed;
    wake();
    if (!wasDim) handleTap(x, y);   // first tap on a dimmed screen only wakes it
  }
  if (SCREEN_TIMEOUTS[timeoutLevel] && !dimmed && millis() - lastTouch > SCREEN_TIMEOUTS[timeoutLevel]) setLight(true);

  if (dirty || millis() - lastDraw >= 250) render();
  delay(1);
}

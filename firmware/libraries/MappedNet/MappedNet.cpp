#include "MappedNet.h"

#include <ArduinoOTA.h>
#include <ETH.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>
#include <stdarg.h>

#include "secrets.h"  // found via -I firmware/ (see tools/fw.sh)

// tools/fw.sh passes -DMAPPED_BUILD_ID=<yyyymmdd-hhmmss> (unquoted; stringified here).
#define MN_STR2(x) #x
#define MN_STR(x) MN_STR2(x)
#ifdef MAPPED_BUILD_ID
#define MN_BUILD MN_STR(MAPPED_BUILD_ID)
#else
#define MN_BUILD "dev"
#endif

namespace MappedNet {

static const uint16_t CMD_PORT = 4210;
static const uint16_t BEACON_PORT = 4211;
static const uint32_t BEACON_MS = 2000;

static WiFiUDP udp;
static WiFiUDP beacon;
static CommandHandler handler = nullptr;
static const char *fw = "mapped";
static bool ota = false;
static bool replying = false;
static bool started = false;      // OTA/UDP are started once WiFi is up (once)
static bool wasConnected = false;
static uint32_t lastBeacon = 0;
static String ssid, pass, host;
static StatusExtender extender = nullptr;

// Wired Ethernet (enableEthernet()). ethStarted = the PHY answered and the driver runs.
static bool ethEnabled = false, ethStarted = false;
static EthernetPins ethPins;
static const char *ethClockName = "";
// WiFi is only the fallback on a board with a cable: once Ethernet has had an address for a while
// the radio is switched off ("parked"), and it comes back when the cable has been gone for a while.
// The wait before parking also leaves time to start an OTA after a reboot, whatever happens later.
static bool wifiParked = false;
static uint32_t ethUpSince = 0, ethDownSince = 0;   // 0 = not in that state
static const uint32_t PARK_AFTER_MS = 20000, UNPARK_AFTER_MS = 15000;

// A join in progress (after begin() or a "wifi" command): we report "WiFi OK"/"WiFi FAIL" once.
static bool joinPending = false;
static uint32_t joinStart = 0;
static const uint32_t JOIN_TIMEOUT_MS = 30000;   // mesh APs (band steering) can take 15-20 s to let us in
static IPAddress joinReplyIp;      // where the "wifi" command came from over UDP (0 = Serial only)
static uint16_t joinReplyPort = 0;

static const char *resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_SW:       return "software (e.g. after OTA)";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT (power too weak!)";
    case ESP_RST_EXT:      return "reset button";
    default:               return "other";
  }
}

static void loadCredentials() {
  Preferences p;
  p.begin("mappednet", true);
  ssid = p.getString("ssid", "");
  pass = p.getString("pass", "");
  host = p.getString("host", "");
  p.end();
  if (ssid.length() == 0) {
    ssid = MAPPED_WIFI_SSID;
    pass = MAPPED_WIFI_PASSWORD;
  }
  if (host.length() == 0) host = MAPPED_HOSTNAME;
}

bool ethernetUp() { return ethStarted && ETH.linkUp() && ETH.hasIP(); }
static bool wifiUp() { return WiFi.status() == WL_CONNECTED; }
static bool anyUp() { return ethernetUp() || wifiUp(); }
// Ethernet wins when both are up: it is the one in the box, WiFi is the fallback.
static IPAddress ourIp() { return ethernetUp() ? ETH.localIP() : WiFi.localIP(); }
static IPAddress ourMask() { return ethernetUp() ? ETH.subnetMask() : WiFi.subnetMask(); }
static int rssiOrZero() { return wifiUp() ? WiFi.RSSI() : 0; }

void enableEthernet(const EthernetPins &pins) {
  ethEnabled = true;
  ethPins = pins;
}

static void onEthEvent(arduino_event_id_t id, arduino_event_info_t) {
  switch (id) {
    case ARDUINO_EVENT_ETH_CONNECTED:
      Serial.printf("ETH: link up, %d Mbps%s\n", ETH.linkSpeed(), ETH.fullDuplex() ? " full duplex" : "");
      break;
    case ARDUINO_EVENT_ETH_DISCONNECTED: Serial.println("ETH: link down"); break;
    default: break;
  }
}

// Brings the PHY up. The 50 MHz RMII clock on GPIO0 either comes from an oscillator on the board
// (GPIO0_IN) or must be made by the ESP32 (GPIO0_OUT); the first mode whose PHY answers wins.
static void startEthernet() {
  Network.onEvent(onEthEvent);
  ETH.setHostname(host.c_str());
  const struct { eth_clock_mode_t mode; const char *name; } modes[] = {
      {ETH_CLOCK_GPIO0_IN, "GPIO0 in"}, {ETH_CLOCK_GPIO0_OUT, "GPIO0 out"}};
  for (auto &m : modes) {
    Serial.printf("ETH: starting LAN8720 (power %d, MDC %d, MDIO %d, clock %s)...\n",
                  ethPins.power, ethPins.mdc, ethPins.mdio, m.name);
    if (ETH.begin(ETH_PHY_LAN8720, ETH_PHY_ADDR_AUTO, ethPins.mdc, ethPins.mdio, ethPins.power, m.mode)) {
      ethStarted = true;
      ethClockName = m.name;
      Serial.printf("ETH: PHY ok, MAC %s\n", ETH.macAddress().c_str());
      return;
    }
  }
  Serial.println("ETH FAIL: no PHY found - is this really an Ethernet board?");
}

static void connect() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(host.c_str());
  WiFi.setSleep(false);  // lower latency for streaming LED data later
  // Mesh networks: scan every channel and take the strongest access point, not the first one heard.
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
#ifdef MAPPED_BOARD_CAM
  // 18.5 dBm ≈ 80 % of max power (19.5 dBm). Slightly smaller current spikes;
  // the ESP32-CAM browns out easily on weak supplies at full power.
  WiFi.setTxPower(WIFI_POWER_18_5dBm);
#else
  WiFi.setTxPower(WIFI_POWER_19_5dBm);  // DevKit: full power
#endif
  Serial.printf("WiFi: connecting to \"%s\"...\n", ssid.c_str());
  joinPending = true;
  joinStart = millis();
  if (WiFi.begin(ssid.c_str(), pass.c_str()) == WL_CONNECT_FAILED) {
    // The core refused (STA not started, or it could not drop the old network in time).
    joinPending = false;
    Serial.println("WiFi FAIL: begin() failed - try the wifi command again");
  }
}

// Prints to Serial and, if the join was asked for over UDP, to that sender.
static void joinReport(const char *line) {
  Serial.println(line);
  if (joinReplyPort != 0 && anyUp()) {
    udp.beginPacket(joinReplyIp, joinReplyPort);
    udp.write((const uint8_t *)line, strlen(line));
    udp.endPacket();
  }
  joinReplyPort = 0;
}

// The raw reason of the last disconnect (from the WiFi event task); the status codes of the core
// lump a wrong password in with "disconnected", the reason does not.
static volatile int lastReason = 0;
static volatile uint32_t lastReasonMs = 0;
static void onWifiEvent(WiFiEvent_t, WiFiEventInfo_t info) {
  lastReason = info.wifi_sta_disconnected.reason;
  lastReasonMs = millis();
}

// Why a join failed, as the phone app shows it. Called from loop() while a join is pending.
static void checkJoin() {
  if (!joinPending) return;
  wl_status_t st = WiFi.status();
  const char *why = nullptr;
  if (st == WL_CONNECTED) {
    joinPending = false;
    return;  // onConnected() prints "WiFi OK"
  }
  int reason = (int32_t)(lastReasonMs - joinStart) >= 0 ? lastReason : 0;
  if (st == WL_NO_SSID_AVAIL || reason == WIFI_REASON_NO_AP_FOUND) why = "network not found";
  else if (st == WL_CONNECT_FAILED || reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
           reason == WIFI_REASON_AUTH_FAIL || reason == WIFI_REASON_ASSOC_FAIL)
    why = "wrong password?";
  else if (millis() - joinStart > JOIN_TIMEOUT_MS) why = "no connection after 30 s (weak signal or wrong password?), still trying";
  if (!why) return;
  joinPending = false;  // the core keeps retrying in the background
  char buf[160];
  snprintf(buf, sizeof(buf), "WiFi FAIL: %s (\"%s\")", why, ssid.c_str());
  joinReport(buf);
}

static void startServices() {
  ArduinoOTA.setHostname(host.c_str());
  ArduinoOTA.setPassword(MAPPED_OTA_PASSWORD);
  // Default is 1 s without data -> abort. On weak WiFi, TCP retransmits
  // easily take longer, so be patient.
  ArduinoOTA.setTimeout(10000);
  ArduinoOTA.onStart([]() {
    ota = true;
    Serial.println("OTA: start");
  });
  ArduinoOTA.onEnd([]() { Serial.println("OTA: done, rebooting"); });
  ArduinoOTA.onError([](ota_error_t e) {
    ota = false;
    Serial.printf("OTA: error %u\n", e);
  });
  ArduinoOTA.begin();  // also starts mDNS

  udp.begin(CMD_PORT);
  beacon.begin(BEACON_PORT);
  started = true;
}

static void onConnected() {
  // "WiFi OK: <ip>  ->  <host>.local" – the phone app waits for this line over USB.
  if (!started) startServices();
  char buf[160];
  if (ethernetUp()) {
    snprintf(buf, sizeof(buf), "ETH OK: %s  ->  %s.local", ETH.localIP().toString().c_str(), host.c_str());
  } else if (WiFi.SSID() != ssid) {
    // The old configuration won (the core reconnected before the new one was set): say so, the app
    // shows it, and the user can simply try again.
    snprintf(buf, sizeof(buf), "WiFi FAIL: joined \"%s\" instead of \"%s\" - try again",
             WiFi.SSID().c_str(), ssid.c_str());
  } else {
    snprintf(buf, sizeof(buf), "WiFi OK: %s  ->  %s.local", WiFi.localIP().toString().c_str(), host.c_str());
  }
  joinPending = false;
  joinReport(buf);
  lastBeacon = 0;
}

void begin(CommandHandler onCommand, const char *fwName) {
  handler = onCommand;
  fw = fwName;
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  Serial.printf("Last reset: %s | build %s\n", resetReasonName(esp_reset_reason()), MN_BUILD);
  loadCredentials();
  if (ethEnabled) startEthernet();
  connect();

  // Wait a little so OTA is ready early, but never block the LEDs forever:
  // if WiFi is down, the sketch still runs and we keep retrying in loop().
  uint32_t t0 = millis();
  while (!anyUp() && millis() - t0 < 10000) {
    delay(100);
    checkJoin();
    if (!joinPending && !ethStarted) break;  // failed with a reason; the sketch must not wait any longer
  }
  if (anyUp()) {
    wasConnected = true;
    onConnected();
  } else {
    Serial.println(ethStarted ? "Net: no address yet (cable? DHCP?), will keep trying"
                              : "WiFi: not connected yet, will keep trying");
  }
}

static void manageFallback() {
  if (!ethStarted || ota) return;
  uint32_t now = millis() | 1;
  if (ethernetUp()) {
    ethDownSince = 0;
    if (ethUpSince == 0) ethUpSince = now;
    if (!wifiParked && now - ethUpSince >= PARK_AFTER_MS) {
      wifiParked = true;
      joinPending = false;
      WiFi.disconnect(true, false);   // radio off, the saved network stays
      WiFi.mode(WIFI_OFF);
      Serial.println("WiFi: off, the cable is in use (comes back if the cable goes away)");
    }
  } else {
    ethUpSince = 0;
    if (ethDownSince == 0) ethDownSince = now;
    if (wifiParked && now - ethDownSince >= UNPARK_AFTER_MS) {
      wifiParked = false;
      Serial.println("ETH: no cable for a while, back to WiFi");
      connect();
    }
  }
}

static void sendBeacon() {
  // "MC <host> <ip> <rssi> <fw> <build>" to the broadcast address of our subnet.
  IPAddress ip = ourIp(), mask = ourMask();
  IPAddress bcast(ip[0] | ~mask[0], ip[1] | ~mask[1], ip[2] | ~mask[2], ip[3] | ~mask[3]);
  char buf[160];
  snprintf(buf, sizeof(buf), "MC %s %s %d %s %s", host.c_str(), ip.toString().c_str(), rssiOrZero(), fw, MN_BUILD);
  beacon.beginPacket(bcast, BEACON_PORT);
  beacon.write((const uint8_t *)buf, strlen(buf));
  beacon.endPacket();
}

void loop() {
  manageFallback();
  bool connected = anyUp();
  if (connected && !wasConnected) onConnected();
  wasConnected = connected;
  checkJoin();
  if (!connected || !started) return;
  ArduinoOTA.handle();

  if (millis() - lastBeacon >= BEACON_MS) {
    lastBeacon = millis();
    sendBeacon();
  }

  int len = udp.parsePacket();
  if (len <= 0) return;
  // Big enough for the lit + hunt masks of 2000 LEDs ("M" + 336 + ";H" + 336 base64 chars) and long lists.
  static char buf[1460];
  len = udp.read(buf, sizeof(buf) - 1);
  buf[len > 0 ? len : 0] = '\0';
  String cmd(buf);
  cmd.trim();
  if (cmd.length() == 0) return;

  replying = true;
  if (!handleBuiltin(cmd) && handler) handler(cmd);
  replying = false;
}

// ---- built-in commands

static int b64val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

static String b64decode(const String &s) {
  String out;
  uint32_t acc = 0;
  int bits = 0;
  for (size_t i = 0; i < s.length(); i++) {
    int v = b64val(s[i]);
    if (v < 0) continue;  // '=' and anything else
    acc = (acc << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out += (char)((acc >> bits) & 255);
    }
  }
  return out;
}

static String jsonStr(const String &s) {
  String o = "\"";
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') o += '\\';
    if (c < 32) continue;
    o += c;
  }
  return o + "\"";
}

// "wifi ssid=<base64>;pass=<base64>[;host=<name>]"
static void handleWifiCommand(const String &cmd) {
  String s, p, h;
  int from = 4;
  while (from < (int)cmd.length()) {
    int end = cmd.indexOf(';', from);
    if (end < 0) end = cmd.length();
    String part = cmd.substring(from, end);
    part.trim();
    if (part.startsWith("ssid=")) s = b64decode(part.substring(5));
    else if (part.startsWith("pass=")) p = b64decode(part.substring(5));
    else if (part.startsWith("host=")) h = part.substring(5);
    from = end + 1;
  }
  if (s.length() == 0) {
    reply("wifi: ssid missing (wifi ssid=<base64>;pass=<base64>[;host=<name>])");
    return;
  }
  setWifi(s, p, h);
}

bool handleBuiltin(const String &cmd) {
  if (cmd == "i") {
    // Why did we last reboot, and how is WiFi?
    reply("reset: %s | uptime %lus | %s %s | RSSI %d dBm | heap %u | build %s",
          resetReasonName(esp_reset_reason()), millis() / 1000, ethernetUp() ? "ETH" : wifiUp() ? "WiFi" : "no net",
          ourIp().toString().c_str(), rssiOrZero(), ESP.getFreeHeap(), MN_BUILD);
    return true;
  }
  if (cmd == "st") {
    reply("%s", statusJson().c_str());
    return true;
  }
  if (cmd == "scan") {
    reply("%s", scanJson().c_str());
    return true;
  }
  if (cmd.startsWith("wifi ")) {
    if (replying) {
      joinReplyIp = udp.remoteIP();
      joinReplyPort = udp.remotePort();
    } else {
      joinReplyPort = 0;
    }
    handleWifiCommand(cmd);
    return true;
  }
  return false;
}

void setWifi(const String &newSsid, const String &newPass, const String &newHost) {
  Preferences p;
  p.begin("mappednet", false);
  p.putString("ssid", newSsid);
  p.putString("pass", newPass);
  if (newHost.length() > 0) p.putString("host", newHost);
  p.end();
  ssid = newSsid;
  pass = newPass;
  if (newHost.length() > 0) host = newHost;
  wasConnected = false;
  joinPending = false;
  if (wifiParked) {
    // The cable is in use: keep the radio off, the network is saved for when the cable goes away.
    reply("WiFi: saved \"%s\" (off while the cable is in use)", ssid.c_str());
    return;   // loop() answers "ETH OK"
  }
  reply("WiFi: connecting to \"%s\"", ssid.c_str());
  // Leave the old network for good before begin() installs the new configuration. With the default
  // 100 ms the core gives up waiting, keeps the old configuration and reconnects to the old network.
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false, 3000);
  uint32_t t0 = millis();
  while (WiFi.status() == WL_CONNECTED && millis() - t0 < 3000) delay(20);
  WiFi.setAutoReconnect(true);
  connect();
}

String statusJson() {
  bool c = anyUp();
  String j = "{\"fw\":" + jsonStr(fw) + ",\"build\":\"" MN_BUILD "\"";
  // "ip" is the address to use (Ethernet first); "net" says which one it is.
  j += ",\"ssid\":" + jsonStr(ssid) + ",\"ip\":" + jsonStr(c ? ourIp().toString() : String(""));
  j += ",\"rssi\":" + String(rssiOrZero()) + ",\"host\":" + jsonStr(host);
  j += ",\"net\":\"" + String(ethernetUp() ? "eth" : wifiUp() ? "wifi" : "") + "\"";
  j += ",\"wifi_ip\":" + jsonStr(wifiUp() ? WiFi.localIP().toString() : String(""));
  j += ",\"wifi\":\"" + String(wifiParked ? "off" : wifiUp() ? "on" : "joining") + "\"";
  if (ethEnabled) {
    j += ",\"eth\":{\"phy\":" + String(ethStarted ? "true" : "false") + ",\"link\":" + String(ethStarted && ETH.linkUp() ? "true" : "false");
    j += ",\"ip\":" + jsonStr(ethernetUp() ? ETH.localIP().toString() : String("")) + ",\"clock\":" + jsonStr(ethClockName) + "}";
  }
  j += ",\"uptime\":" + String(millis() / 1000) + ",\"reset\":" + jsonStr(resetReasonName(esp_reset_reason()));
  if (extender) extender(j);  // the sketch's own fields (chains, pins, ...)
  return j + "}";
}

void setStatusExtender(StatusExtender fn) { extender = fn; }

String scanJson() {
  // Blocking, ~3 s. The LEDs freeze meanwhile; only used while setting up.
  if (wifiParked) WiFi.mode(WIFI_STA);   // the radio is off while the cable is in use
  int n = WiFi.scanNetworks(false, false, false, 200);
  String j = "{\"networks\":[";
  for (int i = 0; i < n && i < 12; i++) {   // sorted by RSSI by the core
    if (i) j += ",";
    j += "{\"ssid\":" + jsonStr(WiFi.SSID(i)) + ",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
  }
  WiFi.scanDelete();
  if (wifiParked) WiFi.mode(WIFI_OFF);
  return j + "]}";
}

const char *buildId() { return MN_BUILD; }

void reply(const char *fmt, ...) {
  char buf[1024];  // room for JSON replies (status with chains, scan results)
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  Serial.println(buf);
  if (replying) {
    // remoteIP/remotePort = the sender, also when the command was broadcast.
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.write((const uint8_t *)buf, strlen(buf));
    udp.endPacket();
  }
}

bool otaInProgress() { return ota; }

}  // namespace MappedNet

// MappedNet – shared networking for the ChristmasMapper firmware.
//
// Every sketch MUST call MappedNet::begin() in setup() and MappedNet::loop()
// in loop(). That keeps OTA alive, so the next update can also go over WiFi.
//
// Provides:
//   - WiFi connection: credentials from flash (NVS, set with setWifi() – the phone app does
//     this over USB), falling back to firmware/secrets.h
//   - Wired Ethernet on boards that have it (enableEthernet()); WiFi is then off while the cable works
//   - ArduinoOTA (hostname e.g. "xmaslights" -> xmaslights.local), over whichever network is up
//   - Text commands over UDP port 4210 (see tools/cmd.py), with replies
//   - A discovery beacon on UDP port 4211 every 2 s: "MC <host> <ip> <rssi> <fw> <build>"
//   - Built-in commands: "i" (reset reason, uptime, RSSI, heap), "st" (status JSON),
//     "wifi ssid=<base64>;pass=<base64>[;host=<name>]", "scan" (networks as JSON)
//   - Join result lines over Serial/UDP: "WiFi OK: <ip>  ->  <host>.local" or
//     "WiFi FAIL: <reason>" (network not found, wrong password, timeout)
#pragma once
#include <Arduino.h>

namespace MappedNet {

using CommandHandler = void (*)(const String &cmd);

// Wired Ethernet (RMII PHY, e.g. the DOMRAEM DOM-Z-102: LAN8720 with power on GPIO5, MDC 23,
// MDIO 33, 50 MHz clock on GPIO0). Call before begin(). The link is brought up next to WiFi;
// when it has an address it is the one the beacon, "st" and OTA use. WiFi is only the fallback:
// the radio is switched off after 20 s with an address on the cable, and comes back when the
// cable has been gone for 15 s ("st" has "wifi": "on" / "off" / "joining").
struct EthernetPins { int power, mdc, mdio; };
void enableEthernet(const EthernetPins &pins);
bool ethernetUp();   // link up and an IP address

// onCommand is called for every text command that is not built in (may be nullptr).
// fwName is what the beacon and "st" report (e.g. "livemap").
void begin(CommandHandler onCommand, const char *fwName = "mapped");
void loop();

// Handles a command from any source (Serial or UDP). Returns true if it was a built-in.
bool handleBuiltin(const String &cmd);

// Print to Serial and, if we are answering a UDP command, back to the sender.
void reply(const char *fmt, ...);

// The sketch may add its own fields to the "st" status JSON: the callback appends
// ',"key":value' pairs to json (no braces). Set it before begin().
using StatusExtender = void (*)(String &json);
void setStatusExtender(StatusExtender fn);

// New WiFi credentials: saved to flash, then reconnects. host may be empty (keeps the old one).
// The result is printed later: "WiFi OK: <ip>  ->  <host>.local" or "WiFi FAIL: <reason>".
void setWifi(const String &ssid, const String &pass, const String &host);
String statusJson();  // complete JSON object, including the sketch's fields
String scanJson();
const char *buildId();

bool otaInProgress();

}  // namespace MappedNet

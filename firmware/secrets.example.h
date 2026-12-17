// Copy this file to secrets.h and fill in your own values.
// secrets.h is private (it is in .gitignore) - don't share it or commit it.
// The phone app can also set the WiFi over USB ("wifi" command); that is saved in flash and wins
// over the values here.
#pragma once

#define MAPPED_WIFI_SSID      "your-wifi-name"
#define MAPPED_WIFI_PASSWORD  "your-wifi-password"

// Name on the network: "xmaslights" -> xmaslights.local
#define MAPPED_HOSTNAME       "xmaslights"

// Password needed to upload new firmware over the network (OTA). Pick anything.
#define MAPPED_OTA_PASSWORD   "choose-a-password"

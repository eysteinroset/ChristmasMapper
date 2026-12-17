# Third-party code and dependencies

ChristmasMapper itself is MIT-licensed (see [LICENSE](LICENSE)). It includes or uses the following.

## Included in this repository

| component | where | license |
|---|---|---|
| [Eigen](https://eigen.tuxfamily.org) 3.4.0 (C++ linear algebra, headers only) | `mapper/app/src/main/cpp/third_party/eigen/` | [MPL-2.0](mapper/app/src/main/cpp/third_party/eigen/COPYING.MPL2). A few files carry additional permissive notices in their headers (e.g. BSD-3-Clause in `Geometry/AlignedBox.h`, Apache-2.0 in `Core/arch/Default/BFloat16.h`). |
| Gradle Wrapper (`gradlew`, `gradlew.bat`, `gradle-wrapper.jar`) | `mapper/gradle/wrapper/`, `mapper/` | Apache-2.0 |

`mapper/app/src/main/cpp/map3d/json.hpp` is a small JSON reader written for this project, not a copy of
nlohmann/json.

The ESP32 ROM loader client (`mapper/.../esp/RomLoader.java`, `EspFlasher.java`) is an independent
implementation written from Espressif's public description of the serial protocol (esptool documentation, "Serial Protocol").

## Fetched at build time (not included)

| component | used by | license |
|---|---|---|
| [usb-serial-for-android](https://github.com/mik3y/usb-serial-for-android) 3.8.1 | the app (USB serial to the ESP32) | MIT |
| Android Gradle Plugin, Android SDK / NDK | building the app | Apache-2.0 and the Android SDK License |
| JUnit 4.13.2, org.json 20240303 | the app's JVM unit tests only | EPL-1.0 (JUnit), public domain (org.json) |
| [Arduino core for the ESP32](https://github.com/espressif/arduino-esp32) 3.x (incl. ESP-IDF, ArduinoOTA, ESPmDNS, WiFi, ETH, Preferences) | the firmware | LGPL-2.1 (core), Apache-2.0 (ESP-IDF) |
| [FastLED](https://github.com/FastLED/FastLED) | the firmware (LED output) | MIT |

Firmware binaries you build link these libraries; if you distribute such binaries, follow their licenses.

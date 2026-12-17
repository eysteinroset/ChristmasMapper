# Getting started

From a box of LEDs to a mapped tree running 3D effects. Read the power section before you connect anything.

1. [Hardware](#1-hardware)
2. [Wiring and power safety](#2-wiring-and-power-safety)
3. [Build the firmware](#3-build-the-firmware)
4. [Build and install the app](#4-build-and-install-the-app)
5. [Set up the controller from the phone](#5-set-up-the-controller-from-the-phone)
6. [Map the tree](#6-map-the-tree)
7. [Put the map into the firmware](#7-put-the-map-into-the-firmware)
8. [Choose effects](#8-choose-effects)

## 1. Hardware

| part | notes |
|---|---|
| Addressable LEDs | anything FastLED drives as a WS2812-style stream. Tested: 5 V curtains of 20 x 20 fairy-light LEDs (factory-addressed, they read a WS2812 stream, colour order RGB) and 12 V WS2811 strings. Up to 8 chains, 2000 LEDs with the default code plan. |
| Controller | a classic ESP32 with 4 MB flash. Tested: ESP32 DevKit (30-pin, CH340 USB) and a 4-channel "DOMRAEM" WLED-style board (DOM-Z-102, ESP32-WROOM-32E, LAN8720 Ethernet, fused outputs, output relay). |
| Power supply | matching the LED voltage, sized for your worst case (see below), with fuses per chain. A bench supply with a current limit is ideal for the first tests. |
| Phone | Android 10 or newer, arm64, with a Camera2 API that allows manual exposure/ISO, a gyroscope and a USB-C port (OTG) for setting up the controller. Tested: Samsung Galaxy A56. |
| USB-C to USB cable | phone to ESP32, for flashing and setup. |
| WiFi | a 2.4 GHz network that both the phone and the controller join. UDP broadcast must pass (guest networks with client isolation will not work). |
| PC | Linux (the scripts assume `~/.arduino15`) with `arduino-cli`, Python 3 (+ numpy for `gen_codes.py`), and a JDK + Android SDK to build the app. |

## 2. Wiring and power safety

LEDs at full white draw a lot of current, and a wrong or loose connection can burn wires, connectors and
LEDs. Go through this list before power goes on.

**Power**

- **Power the LEDs from their own supply**, never from the ESP32's 5V or 3V3 pin. The ESP32 can be powered by
  USB or by its own regulator.
- **Common ground**: connect the ground of the LED supply, the LED chains and the ESP32 together. Data without
  a shared ground is garbage at best.
- **Work out the worst case** before choosing the supply and wires: LED count x current per LED at full white.
  For WS2812-type LEDs that is up to about 60 mA per LED at 5 V; the tested fairy-light curtains measured about
  30 mA per LED (20 LEDs full white = 0.6 A), so 400 of them could ask for 12 A. Never assume the effect
  will stay dim.
- **Limit the current**: use the current limit of a bench supply for first tests, and a **fuse per chain**
  (the DOMRAEM board has them) sized for that chain's wiring. The firmware does **not** cap the current.
- **Keep the brightness down in software**: mapping uses colour levels 1-5 of 255; the effects default to
  brightness 64 of 255 (`fxb`), and the app's slider can go higher. The `#RRGGBB` test command and the
  `confetti` effect at full brightness are the most power-hungry things the firmware does.
- **Inject power** at the middle or end of long chains if the far end turns yellow or dim. On the tested 5 V
  curtains, more than about 2 A per curtain caused a visible voltage drop.
- Put a **~1000 µF electrolytic capacitor** across V+ and GND where the power enters each chain (mind the
  polarity), to absorb the inrush when the supply switches on.
- Use wire and connectors rated for the current, and keep 230 V/120 V mains parts in a closed, outdoor-rated
  enclosure if the tree is outside.

**Data**

- A **~330 Ω series resistor** in the data line, close to the first LED.
- Data flows one way: check the arrows on the strip (DIN → DOUT).
- The ESP32 outputs 3.3 V logic; WS281x LEDs want about 0.7 x VDD. Often 3.3 V works directly (it did for all
  tested hardware: DevKit GPIO16 straight to DIN), but a **level shifter** such as a 74AHCT125 makes it
  robust, especially with long data wires. Auto-direction shifters like the TXS0108E have weak outputs and
  are marginal for this; keep the data wire short if you use one.
- On a DevKit avoid the strapping pins (GPIO 0, 2, 12, 15) for data; the firmware's pin list already does.
- The default `COLOR_ORDER` in `firmware/livemap/livemap.ino` is `RGB` (the tested curtains). Most WS2812B
  strips are `GRB`: change it if red and green come out swapped (`r` and `g` commands).

## 3. Build the firmware

Install [arduino-cli](https://arduino.github.io/arduino-cli/), the ESP32 core (version 3.x; tested with 3.3.12)
and FastLED (tested with 3.10.6):

```sh
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install FastLED
```

Create your secrets file (it is in `.gitignore`):

```sh
cp firmware/secrets.example.h firmware/secrets.h
# edit: WiFi name and password (optional, the app can set them), host name, OTA password
```

Build, flash over USB, or put the binaries into the app so the phone can flash them:

```sh
tools/fw.sh build livemap              # compile only (output in build/devkit/livemap)
tools/fw.sh usb livemap [/dev/ttyUSB0] # compile + flash over USB
tools/fw.sh monitor                    # serial monitor, 115200
tools/fw.sh bundle livemap             # copy the last build into mapper/app/src/main/assets/firmware/
tools/fw.sh ota livemap [host]         # later: compile + flash over the network
```

The same build runs on the DevKit and the DOMRAEM board; the board type is chosen at runtime (step 5).

**Number of LEDs.** The default code plan is for up to 2000 LEDs. For a different maximum, regenerate it; this
rewrites both `firmware/livemap/codeplan.h` and the app's `assets/codeplan.json`, so rebuild **both**:

```sh
python3 tools/gen_codes.py --leds 2000 --chains 400,400,400,400,400 --column-len 20
```

`--column-len` is how many consecutive ids hang in one column (20 for a 20 x 20 curtain). The engine takes the
metric scale from the spacing between consecutive ids within a column.

## 4. Build and install the app

You need a JDK 17 or 21 and the Android SDK (Android Studio installs both). Bundle the firmware first
(`tools/fw.sh bundle livemap`) so the app can flash it.

```sh
cd mapper
echo "sdk.dir=$HOME/Android/Sdk" > local.properties      # path to your Android SDK
export JAVA_HOME=/path/to/jdk-21                          # if the default java is not 17 or 21
./gradlew assembleDebug                                   # app/build/outputs/apk/debug/app-debug.apk
adb install -r app/build/outputs/apk/debug/app-debug.apk
./gradlew testDebugUnitTest                               # optional: JVM tests of the USB flasher
```

The build needs the Android NDK and CMake 3.22.1 from the SDK Manager (the engine is native code), compiles
for `arm64-v8a` only, and fetches `usb-serial-for-android` from JitPack. Opening `mapper/` in Android Studio
works too.

Two launcher icons appear: **Christmas Mapper** (setup and mapping) and **Xmas FX** (effects).

## 5. Set up the controller from the phone

Plug the ESP32 into the phone with a USB cable. On the setup screen tap **Set up with a USB cable**; the
controller guide walks through:

1. **Connect**: allow USB access. The app reads which firmware and build the board runs.
2. **Firmware**: installs the bundled firmware if the board has none or an older build. This erases the
   saved WiFi and chain settings, which the next steps set again. If the board does not enter the bootloader,
   hold its BOOT button while pressing EN.
3. **WiFi**: pick the network (the controller scans, so you see the signal where it hangs) and enter the
   password. The address it gets becomes the controller address in the app.
4. **Chains and wiring**: choose the board (`devkit` or `domraem`), then which pin carries how many LEDs. A
   drawing shows where to connect. Saving restarts the controller.

Back on the setup screen, use **Light all** with the colour sliders (capped at 40 %) to check that every LED
lights and the colours are right, then switch it off. If the controller is already on the WiFi, **Find
controller on the network** fills in its address.

Without the app, the same works over serial or UDP (see [protocol.md](protocol.md)):

```sh
tools/cmd.py --host <controller-ip> st
tools/cmd.py --host <controller-ip> "cfg 16:400,17:400"
```

If the phone later loses the controller (new address), the app finds it again through its UDP beacon.

## 6. Map the tree

- **Darkness helps.** Mapping works best at dusk or in the dark, with no other bright lights in view.
- Set the **LED spacing** (cm between neighbouring LEDs on the wire) and **how far you can walk around the
  tree** (all around, 180°, 90°) on the setup screen.
- Press **Start mapping**. Point the phone at the tree and hold it still: the app calibrates for a few seconds
  (the LEDs flash red, green, blue).
- Walk **slowly** around the tree, to the left, 2-3 m away, keeping the tree in the picture. Film some of it
  from low and some from high. Follow the spoken prompts: "Slower", "Film the top", "Go to the other side".
- The counter shows mapped / total. The 3D view below the camera is rendered from the phone's estimated pose,
  so it should look like the camera image; if it does not, the tracking is lost; point at the lights again.
- When the app says it is done (or you press **Done**), it runs a final adjustment, fills in what it never saw
  from the wire neighbours, and opens the 3D viewer.

The map is saved as `map3d.json` in the app's files folder, together with a `live-<time>.rec` recording of
the session. Copy them to the PC, e.g.:

```sh
adb pull /sdcard/Android/data/no.mappedchristmas.mapper/files/map3d.json
adb pull /sdcard/Android/data/no.mappedchristmas.mapper/files/ recordings/   # all recordings
```

**New map …** (setup screen) moves the old map and recordings to an archive folder before a fresh start.

A recording can be replayed through the same engine on the PC, which is the place to investigate a bad map:

```sh
mapping/native/live_replay mapper/app/src/main/assets/codeplan.json recordings/live-<time>.rec --verbose
```

## 7. Put the map into the firmware

```sh
python3 tools/map2fx.py map3d.json          # writes firmware/livemap/treemap.h
tools/fw.sh ota livemap                     # or: tools/fw.sh usb livemap
```

Keep `--leds` of `map2fx.py` equal to `CODE_COUNT` in `codeplan.h` (default 2000). LEDs without a position
stay dark in the effects.

To preview the effects on the PC first:

```sh
mkdir -p build/fx
g++ -O2 -std=c++17 -I firmware/livemap mapping/native/fx_preview.cpp -o build/fx_preview
build/fx_preview build/fx     # PPM images: front view | side view, per effect (and paint) and time
```

## 8. Choose effects

Open **Xmas FX** on the phone and pick an effect, the brightness, and for the clock and text effects the
text, colour mode and direction. Or from the PC:

```sh
tools/cmd.py --host <controller-ip> "fx fire 64"
tools/cmd.py --host <controller-ip> "txt MERRY CHRISTMAS"
tools/cmd.py --host <controller-ip> "fx text"
tools/cmd.py --host <controller-ip> "fx off"
```

Effects: `fire`, `rainbow`, `across`, `snow`, `red`, `purple`, `confetti`, `clock`, `text`, `off`. The choice
is saved on the controller and comes back after a power cut. On the DOMRAEM board `fx off` also switches the
LEDs' power off with the relay; it comes back on by itself when something is shown again. If some LEDs get
stuck on one colour and ignore data, `power 3` cuts their power for 3 seconds.

## 9. Draw on the tree

In **Xmas FX**, tap **Draw live**. The screen shows your map as a canvas, and whatever you paint shows up on
the tree right away (the phone streams the canvas to the controller on UDP 4212).

- **One finger** paints the side of the tree facing you. **Two fingers sideways** walk around the tree,
  **pinch** zooms. Painting starts after a short pause, so the first finger of a pinch leaves no mark.
  **Hide the back** hides the far side of the tree.
- The **colour slider** goes through the rainbow to white at the far right. The **size slider** sets the brush.
- The **paints** decide how the paint moves: plain, glitter, pulse, rainbow, fire, snow, **magic stroke**
  (draw a line, and a light runs along it at the speed you drew, over and over) and the eraser.
  The controller animates the paint itself, so the phone can be put away.
- The **diskette** menu starts a new drawing and saves, opens and deletes drawings on the phone. The canvas is
  also kept when you leave the screen. On the controller it is saved to flash and comes back after a power cut,
  until you pick an effect.
- **Flip book** (in the same menu): pick up to 6 saved drawings and a speed. They are uploaded to the controller,
  which then plays them with a cross-fade on its own. Touch the tree on the screen to go back to drawing.

![The paints on the example map, rendered with fx_preview](images/paints.png)

From the PC, `tools/drawsend.py` shows a saved drawing (the app's JSON), plays a flip book, or fills the
whole tree with one paint to see how it looks:

```sh
tools/drawsend.py --host <controller-ip> examples/drawings/star.json
tools/drawsend.py --host <controller-ip> --book 6 star.json other.json
tools/drawsend.py --host <controller-ip> --test runner
```

The drawings are stored in the app's folder (`Android/data/no.mappedchristmas.mapper/files/drawings/`), so
`adb pull` copies them to the PC. A drawing belongs to its map: after a new mapping the same LED ids sit in
other places, so old drawings look scrambled.

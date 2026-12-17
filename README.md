# ChristmasMapper

**Walk around your Christmas tree once with a phone, and every light on it gets a 3D position.**

Hang addressable LEDs on a tree, point an Android phone at it and walk slowly around it. The LEDs blink
colour codes, the phone decodes them and places every LED in 3D *while you walk*, with spoken guidance
telling you where to go next. Then an ESP32 runs effects that use the real geometry of your tree: fire
rising from the bottom, rainbow bands sweeping through it, snow piling up, text running around it.

![A 2000-LED tree mapped with the app: 5 curtains of 400 on a 2.25 m spruce](docs/images/map3d-example.png)

*A real map (`examples/map3d-2000.json`): 2000 LEDs, 5 curtains of 400 on a 2.25 m spruce, median
reprojection error 0.8 px.*

![Effects rendered by the firmware's own code on that map](docs/images/effects.png)

*The firmware's effects on that map, rendered on a PC with `fx_preview` (fire, rainbow, across, snow, confetti).*

![The living paints for drawing on the tree](docs/images/paints.png)

*The paints of "Draw live" on the same map, rendered with `paint.h` (glitter, pulse, rainbow, fire, snow, magic stroke).*

## How it works

```mermaid
flowchart LR
    subgraph Phone["Android app"]
        CAM[Camera 30 fps] --> DET[Spot detector]
        DET --> ENG[Live engine, C++<br/>track, decode, pose,<br/>triangulate, bundle-adjust]
        IMU[Gyro + rotation] --> ENG
        ENG --> PLAN[Planner<br/>which LEDs blink]
        ENG --> VOICE[Spoken guidance]
        ENG --> MAP[(map3d.json)]
    end
    subgraph ESP["ESP32 controller (firmware/livemap)"]
        CODE[Golay colour codes<br/>on up to 8 chains]
        FX[3D effects<br/>fx.h + treemap.h]
    end
    PLAN -- "UDP 4210: M / K / V ..." --> CODE
    CODE -- light --> CAM
    MAP -- "tools/map2fx.py" --> FX
```

1. Every LED has a 12-symbol codeword over {red, green, blue} from the extended ternary Golay code
   (729 words, any two differ in at least 6 symbols). Each code cycle starts with three sync slots
   (all red, all green, all blue) that give the phone the timing and the colour model.
2. The phone tracks light spots frame to frame, fits the controller's slot clock online and decodes each
   track softly until one LED wins by a clear margin.
3. Decoded LEDs give the camera pose (PnP against LEDs already mapped), new LEDs are triangulated, and
   local and global bundle adjustment run on a worker thread. Gravity comes from the phone's rotation
   sensor, and the metric scale comes from the known spacing between neighbouring LEDs on the wire.
4. A planner decides which LEDs blink: a few well-placed "anchor" LEDs keep the pose locked, the unmapped
   ones rotate through in pages, and mapped ones are switched off so the scene gets sparser as you go.
   At the end it sends you to the stubborn ones ("Film the top", "Go to the other side").
5. The finished map is compiled into the firmware, and the effects run on the controller.

More detail: [docs/architecture.md](docs/architecture.md) and [docs/mapper-design.md](docs/mapper-design.md).

## Features

- **One-button live 3D mapping** on the phone. No ARCore, no PC, no markers: the pose comes from the LEDs
  themselves plus the phone's rotation sensor.
- **Self-calibration** in under 10 s: exposure, ISO, LED level, detection threshold and the colour model.
- **Spoken guidance** (Android text-to-speech) and live views: the camera with a ring on every spot, the map
  rendered from the phone's own pose, and a top-down view with your walked path.
- **Thousands of LEDs**: codewords are reused across LEDs and the planner never lights two LEDs with the
  same word at once. The default code plan covers 2000 LEDs.
- **Phone-only controller setup**: the app flashes the ESP32 over a USB-C cable (its own ESP32 ROM loader),
  sets the WiFi and configures the chains.
- **Effects on the 3D map** in the firmware: fire, rainbow, across, snow, red/purple breathing, confetti,
  a clock and scrolling text around the tree. A separate "Xmas FX" launcher icon picks them.
- **Draw live** on the tree from the phone, with "living paint": glitter, pulse, rainbow, fire, snow and a
  magic stroke that replays the way you drew it. The controller animates the paint itself (`paint.h`, the same
  code renders the phone's preview), keeps the drawing after a power cut, and plays saved drawings as a
  **flip book** with cross-fades.
- **Deterministic PC tooling**: the same engine code builds on the PC, with a closed-loop simulator, a replay
  tool for real recordings and unit tests.

## Results

| | |
|---|---|
| Real spruce, 2000 LEDs (5 curtains of 400) | all 2000 positioned: 1751 precise, 144 approximate or glimpsed, 105 interpolated from wire neighbours; median reprojection error 0.8 px (`examples/map3d-2000.json`) |
| Real spruce, 2.36 m, 3 chains of 400 | **1200 of 1200 LEDs** in **2 min 53 s** (1189 precise, 10 approximate, 1 interpolated) |
| Accuracy on that tree | median reprojection error **0.8 px**, median position uncertainty 2.7 mm |
| Simulator, 1600 LEDs, two walks around a cone | **99.9 %** mapped, median error **0.12 cm** for precisely mapped LEDs, ~400 LEDs/min |
| Engine cost | `frame()` about 0.2-0.3 ms per camera frame on a PC |

Tested hardware: Samsung Galaxy A56 (phone), ESP32 DevKit (30-pin), a 4-channel "DOMRAEM" WLED-style ESP32
controller with Ethernet (LAN8720), 5 V LED curtains (20 x 20 fairy-light LEDs with factory addresses that
read a WS2812 stream, RGB order) and 12 V WS2811 strings.

## Quick start without hardware

You only need `g++` (C++17) and `python3`. The repository contains a real recording of a mapping walk
(`examples/live-20261020-192954.rec`, 1200 LEDs on a spruce) and the 2000-LED map shown above
(`examples/map3d-2000.json`).

```sh
# Build the PC tools (simulator, replay, unit tests). Takes a few minutes the first time.
mapping/native/build.sh
mkdir -p build

# Unit tests
mapping/native/tests/live_tests

# A simulated phone walks twice around a simulated tree with 1600 LEDs (about 15 s)
mapping/native/live_sim

# Run the engine on the real recording and compare with the reference map (about 6 s)
mapping/native/live_replay examples/codeplan-tree1200.json examples/live-20261020-192954.rec \
    --batch examples/map3d-20261020-v11.json --json build/replay-map.json \
    --min-mapped 1050 --max-lost 5
# (--min-mapped/--max-lost set the pass line for this long recording; the default is made for
#  short 400-LED recordings and would print FAIL)

# Everything: unit tests, five simulations and the replay (about 2-3 minutes)
mapping/native/tests/run_tests.sh
```

Then look at the effects on that map:

```sh
python3 tools/map2fx.py build/replay-map.json --out build/treemap.h   # map -> firmware table
mkdir -p build/fx && cp firmware/livemap/fx.h firmware/livemap/fxfont.h firmware/livemap/paint.h build/   # + your map
g++ -O2 -std=c++17 -I build mapping/native/fx_preview.cpp -o build/fx_preview
build/fx_preview build/fx        # PPM images per effect: front view | side view
```

(Or simply `g++ -O2 -std=c++17 -I firmware/livemap mapping/native/fx_preview.cpp -o build/fx_preview` to use
the map that is already compiled into the firmware, `examples/map3d-2000.json`.)

## Building the real thing

See **[docs/getting-started.md](docs/getting-started.md)**: hardware, wiring and power safety, firmware,
the Android app, controller setup, the mapping walk, and putting the map into the firmware.

## Repository layout

| path | what |
|---|---|
| `mapper/` | Android app (Java + C++ via JNI): setup, controller guide (USB flashing), live mapping, 3D viewer, "Xmas FX", "Draw live" |
| `mapper/app/src/main/cpp/live/` | the live mapping engine (C++17 + Eigen), contract in `live.hpp` |
| `mapper/app/src/main/cpp/map3d/` | geometry shared with the engine (five-point, PnP, triangulation) and the older batch pipeline |
| `firmware/livemap/` | ESP32 firmware: code playback, chains, commands, effects (`fx.h`), living paint (`paint.h`), compiled map (`treemap.h`) |
| `firmware/libraries/MappedNet/` | WiFi/Ethernet, mDNS, OTA, UDP commands, discovery beacon |
| `mapping/native/` | PC builds of the engine: `live_sim`, `live_replay`, unit tests, `fx_preview` |
| `mapping/rec.py` | reader for the app's recordings (`*.rec`) |
| `tools/` | `fw.sh` (build/flash/bundle firmware), `gen_codes.py` (code plan), `map2fx.py` (map to firmware), `cmd.py` (send commands), `drawsend.py` (send drawings) |
| `examples/` | a real recording, its code plan, a reference map and an example drawing |
| `docs/` | architecture, getting started, design, controller protocol |

## Status and limitations

This is a hobby project that mapped a real tree for Christmas 2026. It works, but be aware:

- Only the **Samsung Galaxy A56** has been used for mapping. Other Android phones with a Camera2 API that
  allows manual exposure and ISO should work, but the auto-calibration has not been tried elsewhere.
  The app is built for `arm64-v8a` only.
- The **spoken guidance now uses Android text-to-speech** (earlier builds used recorded clips). The TTS
  version has not been tested on a device yet.
- The controller firmware targets the classic **ESP32** (not S2/S3/C3). The in-app flasher only knows the
  classic ESP32 ROM loader.
- The metric scale assumes the wire between neighbouring LEDs is taut. A sagging or looped wire makes the
  map a bit too large.
- LEDs deep inside dense foliage, seen only as a glow, are placed less precisely ("approx"); the glow rule
  comes from physics and the simulator rather than from measured data.
- The firmware does **not** cap the current; the brightness settings, your power supply's current limit
  and fuses are the protection (see the power section of the getting-started guide).
- Switching a DOMRAEM board from WiFi to Ethernet works; recovering WiFi after pulling the cable is
  implemented but has not been tested.
- **Draw live**: the controller side (the canvas protocol, the flip book with CRC checks, resuming after a
  reboot) has been tested against the real tree from the PC. The drawing screen with the living paints has not
  been tried on a phone yet, and the paints have not been judged on real LEDs.

## License

MIT, see [LICENSE](LICENSE). Third-party code and dependencies are listed in [THIRD_PARTY.md](THIRD_PARTY.md).
Contributions are welcome, see [CONTRIBUTING.md](CONTRIBUTING.md).

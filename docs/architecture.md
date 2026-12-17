# Architecture

ChristmasMapper has three parts that talk to each other over the network and a USB cable:

```
 ┌───────────────────────────── Android phone (mapper/) ─────────────────────────────┐
 │ SetupActivity      controller address, chains, LED spacing, walk mode, Start      │
 │ ControllerActivity USB guide: flash firmware, set WiFi, set chains                │
 │ MapActivity        camera → detector → live engine (C++) → views + voice          │
 │ ViewerActivity     the saved 3D map                                               │
 │ FxActivity         "Xmas FX": pick effects, text, colours                         │
 └──────┬───────────────────────────────┬────────────────────────────────────────────┘
        │ USB serial (115200,           │ UDP 4210 commands / replies
        │ ROM loader for flashing)      │ UDP 4211 discovery beacon (from the controller)
 ┌──────▼───────────────────────────────▼────────────────────────────────────────────┐
 │ ESP32 controller (firmware/livemap + MappedNet)                                    │
 │ up to 8 LED chains · code playback (codeplan.h) · effects (fx.h on treemap.h)      │
 └────────────────────────────────────────────────────────────────────────────────────┘
        ▲
        │ tools/fw.sh (arduino-cli, USB or OTA) · tools/gen_codes.py · tools/map2fx.py
 ┌──────┴──────────── PC ────────────────────────────────────────────────────────────┐
 │ firmware builds, code plan, map → firmware, live_sim / live_replay / tests         │
 └────────────────────────────────────────────────────────────────────────────────────┘
```

## What runs where

| piece | where | language |
|---|---|---|
| Spot detection (YUV image → bright spots with position, radius, chroma, peak) | phone, camera thread | C++ (`cpp/detector.cpp`) |
| Live engine: tracking, timing, decoding, pose, triangulation, bundle adjustment, planner, voice advisor | phone (camera thread + worker thread); PC for tests | C++17 + Eigen (`cpp/live/`) |
| Auto-calibration, camera control, UI, UDP, text-to-speech, recording | phone | Java |
| Code playback, chain output, effects, living paint, network, OTA | ESP32 | Arduino C++ (`firmware/`) |
| "Draw live" preview: the firmware's own `paint.h` | phone, GL thread | C++ (`cpp/paint/jni_paint.cpp` → `libpaint`) |
| Code plan generation, map → firmware table, firmware builds | PC | Python, shell |
| Simulator, replay of recordings, unit tests, effect previews | PC | C++ (`mapping/native/`) |

The engine is the same source on the phone and the PC (`mapping/native/build.sh` compiles the app's
`cpp/live/*.cpp`), so a recording replayed on the PC gives the phone's result.

## Phone ↔ controller

All commands are plain text, one per line (serial) or one per UDP datagram, and every command gets a one-line
reply. The full list is in [protocol.md](protocol.md).

- **USB serial** (115200 baud). Used by the controller guide (`ControllerActivity`) to read the board (`v`,
  `st`), set the WiFi (`wifi ssid=<b64>;pass=<b64>`), pick the board type (`board devkit|domraem`) and the
  chains (`cfg 16:400,17:400`). For flashing, the app resets the ESP32 into its ROM bootloader with DTR/RTS
  and writes the firmware bundle itself (`esp/EspFlasher`, `esp/RomLoader`; no stub loader, MD5 check of every
  region). USB serial chips: CH340, CP210x, FTDI and others via
  [usb-serial-for-android](https://github.com/mik3y/usb-serial-for-android).
- **UDP 4210**: commands while mapping (`M<b64>` lit set, `K10` start the code, `V<level>`, `Y<r|g|b|0>`) and
  for the effects (`fx`, `fxb`, `txt`, `fxc`, `time`) and drawing (`draw`, `page`, `book`). The reply goes back to the sender. Commands are safe to
  repeat, so clients simply retry.
- **UDP 4212**: binary canvas packets from "Draw live" (`DrawSender`), no replies.
- **UDP 4211**: the controller broadcasts `MC <host> <ip> <rssi> <fw> <build>` every 2 s. The app listens
  for it when the saved address does not answer.
- **mDNS / OTA**: the controller is also `<host>.local` and accepts Arduino OTA updates (port 3232), which
  `tools/fw.sh ota` uses.

The firmware bundle the app flashes lives in `mapper/app/src/main/assets/firmware/` (bootloader, partition
table, boot_app0, app, and `manifest.json` with offsets and the build id). `tools/fw.sh bundle livemap` puts
it there; the binaries are not in the repository because they contain your compiled-in WiFi defaults and OTA
password.

## The code plan

`tools/gen_codes.py` makes the code book and assigns a codeword to every LED id:

- The extended ternary Golay code [12, 6, 6]: 729 words of 12 symbols over {R, G, B}, any two differing in at
  least 6 positions. The words are shifted by a fixed vector so the colours are balanced.
- With more than 729 LEDs the words are reused: LED `id` gets `codebook[code_index[id - 1]]`, where
  `code_index` is a random permutation modulo 729, so LEDs sharing a word are spread over the tree.
- It writes the same plan twice: `firmware/livemap/codeplan.h` (`CODE_COUNT`, the words) and
  `mapper/app/src/main/assets/codeplan.json` (`n_leds`, `codes`, `code_index`, `chains`, `column_len`).
  **The firmware and the app must use the same plan**; rebuild both after changing it.

`CODE_COUNT` is also the maximum number of LEDs the firmware drives. The plan is deterministic but depends
on `--leds`: the 1200-LED plan is not a prefix of the 2000-LED plan (the example recording uses
`examples/codeplan-tree1200.json`).

On the wire, one code cycle is 15 slots at 10 slots/s: 3 sync slots where every lit LED shows R, then G, then
B, then the LED's 12 data symbols. The colour level (`V`) is kept very low (1-5 of 255) while mapping, so LEDs
look like small dots to the camera and glow less through the branches.

## The live engine

Contract: `mapper/app/src/main/cpp/live/live.hpp`. Design: [mapper-design.md](mapper-design.md). Measurements
and decisions: [`mapping/native/NOTES.md`](../mapping/native/NOTES.md).

```
 camera thread, per frame (30 fps)               worker thread
 ─────────────────────────────────               ─────────────
 spots → noise filter → colour evidence          slot clock refit (every cycle)
       → tracker (gyro-predicted 2D tracks)      colour model refit
       → soft decoder per track                  bootstrap (five-point) when there is no map yet
       → pose (PnP vs mapped LEDs, RANSAC)       local BA (~1 s), global BA (~30 s, refines f and k1)
       → keyframes (5/s) → triangulation         tree frame: gravity up, origin at the trunk, scale
                                                 planner (lit set every 500 ms), voice advisor
```

- **Timing**: the phone knows roughly when it sent `K10`; the slot clock (start, slot length, rolling-shutter
  readout) is then fitted online and tracks the controller's clock drift.
- **Decoding** is soft and continuous: each track accumulates log-probabilities per data slot; an LED is
  identified when the best code beats the second by a clear margin over enough slots. Two LEDs merged into
  one blob are detected and never decoded.
- **Status per LED**: `mapped` (≥ 3 agreeing views), `approx` (glow through foliage, looser thresholds),
  `glimpse` (only short glimpses), `interp` (never seen; placed between its wire neighbours at the end).
- **Scale**: the median distance between consecutive ids within a column (`column_len` LEDs per column in the
  plan) is set to the LED spacing from the setup screen (default 10 cm).
- **Planner**: up to 600 LEDs lit at once; ≤ 120 anchors stay lit, unmapped LEDs rotate in pages every 4 s,
  then a "stubborn" phase and a "hunt" mode for LEDs deep in the tree, with the advisor steering the user.

Every session is also recorded as a `.rec` file (all spots, gyro, orientation, commands and replies, the
calibration) in the app's files folder; `live_replay` re-runs the engine on it. Format: `mapping/rec.py`.

## The map file (`map3d.json`)

Written by the app at the end of a mapping (and by `live_replay --json`). Example: `examples/map3d-2000.json`.

```json
{
 "units": "metres, z up, trunk at x = y = 0",
 "leds":   { "1": [-0.4244, -0.2089, 2.1337], "2": [-0.4703, -0.1452, 2.0676], ... },
 "views":  { "1": 42, "2": 18, ... },
 "status": { "1": "mapped", "2": "mapped", ... },
 "tier":   { "1": "mapped", "2": "mapped", ... },
 "sigma":  { "1": 0.0007, "2": 0.0019, ... },
 "missing": [],
 "total": 2000,
 "scale_m": 1.0,
 "median_error_px": 0.78,
 "focal_px": 1343.5,
 "k1": 0.041
}
```

- Keys are 1-based LED ids as strings; positions in metres, z up, z = 0 at the lowest LED, x = y = 0 at the
  trunk (median of the mapped LEDs).
- `views`: keyframes that saw the LED; `sigma`: position uncertainty (m); `missing`: ids without a position.
- If the scale could not be found, `units` says the lowest-to-highest height is 1 instead of metres.
- `focal_px`, `k1`: the camera intrinsics refined by the bundle adjustment.

The phone keeps it as `map3d.json` in the app's external files folder
(`Android/data/no.mappedchristmas.mapper/files/`), next to the recordings; `ViewerActivity` shows it.

## From map to effects

```
 map3d.json ──tools/map2fx.py──▶ firmware/livemap/treemap.h ──tools/fw.sh──▶ ESP32
```

- `tools/map2fx.py <map3d.json> [--leds 2000]` writes a table of int16 millimetre positions for ids
  1..`--leds` (keep it equal to `CODE_COUNT`), plus the bounding box. Ids without a position get `TREE_NONE`
  and stay dark in the effects.
- `firmware/livemap/fx.h` is plain C++ (no Arduino), with `fxfont.h` for the 5x7 font. The same file is
  compiled by `mapping/native/fx_preview.cpp` on the PC to render previews.
- Effects: `fire`, `rainbow`, `across`, `red`, `purple`, `snow`, `clock`, `text`, `confetti` (does not need
  the map), `off`. The chosen effect, brightness, text and style are saved in flash and resume after a reboot.
  Any mapping command takes over.

Clock and text are drawn on a band around the middle half of the tree and run around it:

![Text running around the tree, unrolled](images/text-unrolled.png)

## Live drawing (living paint)

"Draw live" (`DrawActivity` + `DrawView`, opened from Xmas FX) shows the map as a canvas: a level camera that
walks around the tree, one finger paints the half facing you. Every LED has a 6-byte cell (`r g b type a b`)
and a paint type: solid, glitter, pulse, rainbow, fire, snow, or the "magic stroke" (a light that runs along the
stroke in the tempo it was drawn).

```
 DrawView ──cells──▶ DrawSender ──UDP 4212 "DP"──▶ livemap canvas ──paint.h──▶ LEDs
    └──cells──▶ PaintNative (JNI, libpaint) ──paint.h──▶ preview on the phone
```

- `firmware/livemap/paint.h` is plain C++ (no Arduino, no state): the colour of a cell is a pure function of
  (cell, LED, position, time). The firmware renders it, and the app compiles **the same file** into `libpaint`
  (CMake target `paint`, `cpp/paint/jni_paint.cpp`) for the preview, so the screen and the tree move the same
  way. `mapping/native/fx_preview.cpp` also renders it on the PC.
- The phone only sends the canvas. The controller animates it, writes it to LittleFS (`/draw.bin`) and resumes
  it after a reboot.
- Saved drawings are JSON files in the app's `files/drawings/` folder (`DrawStore`). Up to 6 of them can be
  uploaded as a **flip book** (slots 1-6 + `page <k>`, checked with CRC-32). The controller stores the pages
  in flash and plays them with a cross-fade (`book <n> <sec>`), without the phone.

Protocol details are in [protocol.md](protocol.md#live-drawing-draw-live-udp-4212).

## Boards

`firmware/livemap` runs on any classic ESP32 with 4 MB flash (partition scheme `min_spiffs`, two OTA slots).
The board type is chosen at runtime and saved in flash:

- `devkit` (default): a chain may use GPIO 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 13, 14.
  Default chain list `16:400`.
- `domraem`: a 4-channel WLED-style controller (DOM-Z-102, ESP32-WROOM-32E) with a LAN8720 Ethernet PHY
  (power GPIO5, MDC 23, MDIO 33, 50 MHz clock in on GPIO0), outputs IO18, IO16, IO14, IO2 and a spare IO13,
  and a relay on GPIO12 that switches V+ to the outputs. With a cable connected, Ethernet is used and the
  WiFi radio is switched off after 20 s; `fx off` also opens the relay.

LED type and colour order are compile-time settings in `livemap.ino` (`LED_TYPE WS2812B`, `COLOR_ORDER RGB`).

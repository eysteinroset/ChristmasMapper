# Controller protocol (firmware `livemap`)

The ESP32 controller (`firmware/livemap` + `firmware/libraries/MappedNet`) takes plain-text commands, one per
line or one per UDP packet, and answers each with one text line (some answers are JSON). The same commands work
on all transports:

| transport | details |
|---|---|
| USB serial | 115200 baud, 8N1, commands end with `\n`. Replies are printed to serial. This is how the app sets a fresh board up (flash, WiFi, chains). |
| UDP 4210 | one command per datagram (max 1459 bytes). The reply goes back to the sender's address and port. |
| UDP 4211 | discovery beacon, sent by the controller every 2 s to the subnet broadcast address. |
| UDP 4212 | binary canvas packets for live drawing (no reply), see [Live drawing](#live-drawing-draw-live-udp-4212). |

Replies to UDP commands are also printed on serial. UDP can drop packets, so clients retry; every command is
safe to repeat (a repeated `K` does not restart the running code). `tools/cmd.py` is a small client:

    tools/cmd.py st                      # one command (host: $XMAS_HOST or xmaslights.local)
    tools/cmd.py --host 192.0.2.50       # interactive

LED ids are 1-based and consecutive across the chains: chain 1 = ids 1..n1, chain 2 = n1+1..n1+n2, and so on.

## Discovery beacon (UDP 4211)

    MC <host> <ip> <rssi> <fw> <build>

e.g. `MC xmaslights 192.0.2.50 -61 livemap 20261203-012200`. `ip` is the address to use (Ethernet if it is up,
otherwise WiFi), `rssi` is 0 when WiFi is not in use, `build` is the UTC build id set by `tools/fw.sh` (`dev`
for builds without it).

## Network and board setup (MappedNet built-ins)

| command | reply / effect |
|---|---|
| `i` | one line: reset reason, uptime, network, IP, RSSI, free heap, build |
| `st` | status JSON, see below |
| `scan` | `{"networks":[{"ssid":"...","rssi":-60},...]}`, up to 12, strongest first. Blocks ~3 s. |
| `wifi ssid=<b64>;pass=<b64>[;host=<name>]` | saves the WiFi network (base64-encoded SSID and password, UTF-8) and the optional host name in flash, then joins. Immediate reply `WiFi: connecting to "<ssid>"`, later one of `WiFi OK: <ip>  ->  <host>.local`, `ETH OK: <ip>  ->  <host>.local` or `WiFi FAIL: <reason>` (`network not found`, `wrong password?`, `no connection after 30 s ...`, `joined "<x>" instead of "<y>" - try again`). The result also goes to the UDP sender of the command. |

Credentials saved with `wifi` win over the compiled-in ones from `firmware/secrets.h`. The default host name is
`MAPPED_HOSTNAME` (`xmaslights` in the example), reachable as `<host>.local` (mDNS). OTA updates use the same
name (port 3232, password `MAPPED_OTA_PASSWORD`).

### `st` status JSON

    {"fw":"livemap","build":"20261203-012200","ssid":"...","ip":"192.0.2.50","rssi":-61,"host":"xmaslights",
     "net":"wifi","wifi_ip":"192.0.2.50","wifi":"on",
     "eth":{"phy":true,"link":true,"ip":"...","clock":"GPIO0 in"},          (only with Ethernet enabled)
     "uptime":1234,"reset":"power-on",
     "board":"devkit","chains":[{"pin":16,"n":400},{"pin":17,"n":400}],"total":800,"max":2000,
     "max_chains":8,"pins":[16,17,18,19,21,22,23,25,26,27,32,33,13,14]}

- `ip`: the address to use (Ethernet first), empty when not connected. `net`: `eth`, `wifi` or empty.
- `wifi`: `on`, `joining`, or `off` (parked: on a board with Ethernet the radio is switched off 20 s after the
  cable has an address, and comes back when the cable has been gone for 15 s).
- `board`, `chains`, `total`, `max` (= `CODE_COUNT` of the compiled code plan), `max_chains` and `pins`
  (the pins a chain may use on this board) come from `livemap`; `cfg` returns the same fields on their own.

### Board and chains (livemap)

| command | reply / effect |
|---|---|
| `cfg` | `{"board":...,"chains":[...],"total":...,"max":...,"max_chains":8,"pins":[...]}` |
| `cfg <pin>:<count>,<pin>:<count>,...` | saves the chain list in flash, replies `Config saved: ... - restarting` and restarts. Pins that are not in `pins` and chains past `max` LEDs are ignored at boot. Default: `16:400` (devkit), `18:400,16:400,14:400,2:400,13:400` (domraem). |
| `board` | `board devkit (devkit or domraem)` |
| `board devkit\|domraem` | saves the board type and restarts (switching board resets the chain list to that board's default). `domraem` = DOMRAEM DOM-Z-102 4-channel controller: LAN8720 Ethernet (power GPIO5, MDC 23, MDIO 33, 50 MHz clock on GPIO0), outputs IO18/16/14/2 + spare IO13, output relay on GPIO12. |
| `v` | `livemap <build> built <date> <time>, <n> LEDs on <k> chains` |

## Mapping commands

Every LED has a fixed 12-symbol codeword over {R, G, B} (`codeplan.h`, made by `tools/gen_codes.py`; the app
must use the same plan). A code cycle is 15 slots: 3 sync slots where every lit LED shows R, then G, then B,
then the 12 data slots of the LED's own word. Two LEDs with the same word must never be lit at the same time;
the app's planner guarantees that.

| command | reply | effect |
|---|---|---|
| `M<b64>` | `Set: <n> LEDs` | the lit set: a bitmask, byte `(id-1)/8`, bit `(id-1)%8`, standard base64 (`=` padding optional). Bits past the configured LED count are ignored. Clears the hunt set. A running code keeps running (its clock is not restarted). |
| `M<b64>;H<b64>` | `Set: <n> LEDs, hunt <h>` | lit set + hunt set in one packet (same layout). A hunt LED is lit even if it is not in M, never shows the sync slots (it shows `word[slot % 12]` all the time, counted from the `K`) and uses the hunt level. Both masks are taken or neither (`Bad mask`). |
| `Z:<id>,<id>,...` | `Set: <n> LEDs` | lit set as a list of ids (clears the hunt set) |
| `A` | `Set: <n> LEDs` | all LEDs lit (clears the hunt set) |
| `K<hz>` | `Code: <n> LEDs, <hz> Hz, level <v>` | start the code at `<hz>` slots per second (1-30, default 10; `K` alone keeps the rate). A repeated `K` with the same rate while the code runs does not restart it. |
| `V<level>` | `Level <v>` | colour level 1-255 of the code and the steady colours (default 2) |
| `W<level>` | `Hunt level <v>` | colour level of the hunt LEDs (default 8) |
| `Y<r\|g\|b\|0>` | `Steady <c>: <n> LEDs, level <v>` | the lit set shows steady red / green / blue at the colour level, or is off (`Y0`). Used by the app's calibration. |

## Simple commands (testing, inspecting the lights)

| command | reply | effect |
|---|---|---|
| `#RRGGBB` | `All #RRGGBB` | every LED in this colour at full brightness |
| `0` | `Off` | all off |
| `<n>` | `LED <n>` | only LED n, white (`LED must be 1-<N>` if out of range) |
| `r` `g` `b` `w` | `OK <c>` | all red / green / blue / white at the simple brightness |
| `c` | `OK c` | chase: one white LED runs along all chains |
| `=<n>` | `Brightness <n>` | brightness 0-255 of the simple commands (default 50) |

Any other text: `Unknown command '<text>'`.

## Effects on the 3D map

The effects run in the firmware (`firmware/livemap/fx.h`) on the map compiled in as `treemap.h`
(`tools/map2fx.py <map3d.json>`). LEDs without a position stay dark (except in `confetti`).

| command | reply | effect |
|---|---|---|
| `fx` | `fx <name> brightness <b> (<all names>)` | what runs now |
| `fx <name> [b]` | `fx <name> brightness <b>, <n> LEDs` | start an effect, optionally with brightness 1-255 (default 64) |
| `fxb <b>` | `fx <name> brightness <b>` | brightness only |
| `txt <text>` | `Text: <text>` | the text for `text` (UTF-8; A-Z, digits, the Nordic letters U+00C6 U+00D8 U+00C5, `.,:!?-+'/()*=<>` and ♥; lower case is shown as upper case) |
| `fxc` | `fxc <mode> <r> <g> <b> <mirror> <cell_rad> <speed>` | current clock/text style |
| `fxc <mode> <r> <g> <b> [mirror] [cell_rad] [speed]` | `fxc mode ... ` | clock/text colour: mode 0 = the colour, 1 = rainbow following the text, 2 = rainbow fixed on the tree, 3 = rainbow moving down; `mirror` 1 flips the writing direction; `cell_rad` = width of one font column in radians (default 0.18); `speed` = rotation in rad/s (default 0.35) |
| `time <epoch>` | `Time: hh:mm:ss` | sets the clock (UTC seconds). Shown in local time (`MAPPED_TZ`, default Central European Time). NTP is tried as well. |

Effects: `off`, `fire` (flames rising from the bottom), `rainbow` (bands moving down), `across` (bands moving
sideways, slowly turning), `red` / `purple` (every LED breathing between levels 1 and 5; ignores the brightness),
`snow` (flakes sliding down and piling up), `clock` and `text` (5x7 letters running around the middle half of
the tree), `confetti` (random colours, every chain at its own random frame rate; does not need the map).

The effect, its brightness, the text and the style are saved in flash and resume after a reboot. Any mapping or
simple command (`K`, `Y`, `#`, digits, `r g b w c`) takes over and clears the saved effect.

## Live drawing ("Draw live", UDP 4212)

The app's "Draw live" screen paints on the 3D map, and the controller shows the canvas. Every LED has a
6-byte cell, and the controller animates it with `firmware/livemap/paint.h` at about 40 frames/s. The phone's
preview runs the same file, so both show the same thing.

**Cell** (6 bytes per LED, index = id - 1): `r g b type a b`

| type | name | what it does |
|---|---|---|
| 0 | solid | the colour |
| 1 | glitter | the colour dimmed, with random white sparkles |
| 2 | pulse | the colour breathes (2.6 s period, all pulse paint in step) |
| 3 | rainbow | the hue wanders down the tree (6 s cycle); r g b are ignored |
| 4 | fire | the colour flickers like embers |
| 5 | snow | drops of the colour fall down through the painted area |
| 6 | runner | "magic stroke": a light runs along a stroke. `b` = loop length in 0.1 s (0 = not finished: shown solid), `a` = when the brush passed this LED, in 1/256 of the loop |

An all-zero cell is dark. For types 0-5 `a` and `b` are 0.

**Text commands** (UDP 4210 / serial):

| command | reply | effect |
|---|---|---|
| `draw [b]` | `draw brightness <b>, <n> LEDs, UDP 4212` | switch to drawing (the canvas starts black unless a drawing is already showing); `b` = brightness 1-255 (default: the effect brightness) |
| `page <k>` | `page <k> ok crc=<crc32>` (or `FAIL`) | store the upload buffer as flip-book page k (1-6, file `/page<k>.bin`). The CRC-32 (zlib/IEEE) is over `n` x 6 bytes, so the sender can check the upload |
| `book <n> [sec]` | `book n=<n> sec=<sec>` | play pages 1..n, `sec` seconds each (1-250, default 6), with a 1 s cross-fade (half the period if it is under 2 s). Fails with `book FAIL: a page is missing` |
| `book` | `book n=<n> sec=<s> (now: book\|drawing\|something else, at boot: book\|drawing\|nothing)` | what plays |

**Binary packets** (UDP 4212, no reply; at most 1472 bytes are read per datagram):

    "DP" <slot u8> <0> <offset u16 LE> <count u16 LE> <count x 6-byte cells>
    "DL"               <offset u16 LE> <count u16 LE> <count x r g b>          (older: plain colours, slot 0)

`offset` is the index of the first cell (id - 1). `count` is clipped to the payload and to the number of LEDs.
Packets with an offset past the end or a slot above 6 are ignored.

- **Slot 0** is the live canvas. A slot-0 packet also switches to drawing (like `draw`), so the tree follows the
  phone even if something else was running. The app sends changed 200-LED blocks (1208-byte packets) at most
  every 20 ms, and every block once a second, so a lost packet heals itself.
- **Slots 1-6** fill a single upload buffer, which stops a playing flip book. Upload one page, send `page <k>`,
  then the next. The app and `tools/drawsend.py` send each page twice, 12 ms between packets, and retry when the CRC
  does not match.

**Persistence.** The live canvas is written to LittleFS (`/draw.bin`) 4 s after the last change. After a reboot
the board resumes the drawing or the flip book, whichever ran last. A saved effect (`fx`) wins. Any effect or
mapping/simple command takes over and clears the resume flag. The pages stay in flash. With the `min_spiffs`
partition scheme the LittleFS partition is 128 kB, and a page for 2000 LEDs is 12 kB.

`tools/drawsend.py` sends a saved drawing, a flip book or a test paint from the PC:

    tools/drawsend.py examples/drawings/star.json
    tools/drawsend.py --book 6 a.json b.json c.json
    tools/drawsend.py --test glitter

The JSON is what the app saves: `{"name": .., "leds": n, "rgb": "rrggbb" x n, "paint": "ttaabb" x n}`, by
id - 1, with `paint` = type, a, b.

## Power relay (DOMRAEM board only)

| command | reply | effect |
|---|---|---|
| `power` | `power on` / `power off` | relay state |
| `power off` | `power off` | opens the output relay (GPIO12): the LEDs lose V+; no data is sent while off |
| `power on` | `power on` | closes it again (the LEDs get 150 ms to wake up before the next frame) |
| `power <sec>` | `power off for <s> s` | off for 1-30 s, then on again (resets LEDs that have latched up and ignore data) |

`fx off` also opens the relay on this board, and power comes back by itself as soon as something is to be shown
(an effect, a drawing or a mapping/simple command). After a reboot the relay is always on. On other boards `power` replies
`power: only the DOMRAEM board has an output relay`.

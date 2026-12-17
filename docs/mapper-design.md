# Live 3D mapper – design

Goal: **one button**. Point the phone at the tree, press *Start*, walk slowly around it (≈2 rounds), and watch
every LED get placed live in 3D. Target: 1600–2000 LEDs, ≥98 % mapped in ~5 minutes, ±2 cm for directly visible
LEDs, ±5 cm for the ones deep in the tree. The app talks to the user with short voice prompts. No ARCore:
the pose comes from the LEDs themselves plus the phone's rotation sensor.

Proven on a real spruce: 1200 of 1200 LEDs (3 chains of 400) mapped in 2 min 53 s, median σ 2.7 mm,
median reprojection error 0.8 px.

The live mapper grew out of an earlier batch pipeline (record, then decode and solve on a PC). What it keeps
from it is the *knowledge*: the code scheme (3 sync + 12 Golay data slots at 10 Hz), the rolling-shutter-aware
timing fit, the Cr/Cb colour model, the five-point/PnP/triangulation/Schur-BA geometry (`map3d/geom.cpp`),
and the lessons from real data. Engineering notes and measurements: `mapping/native/NOTES.md`.
Firmware commands: `docs/protocol.md`.

## What the first real recordings taught us (a flat 400-LED curtain, 200 lit)

- 30.0 fps rock steady (dt 33.3 ms, p95 33.4), 1920×1440, exposure 1 ms, ISO 3200, LED level 2.
- 200 lit LEDs → 150–210 spots/frame. Spot radius median 3 px; peak luma median 70.
- **A quarter of all spots are noise**: peak 20–22 (= threshold) and chroma ≈ (128,128) grey. ~57 % of all spots
  sit in a grey cluster. Decoding must ignore grey spots (no evidence) instead of letting them vote.
- Colour clusters in (cr, cb): R ≈ (156, 118), G ≈ (114, 117), B ≈ (128, 150); spread σ ≈ 4–7.
- Timing fit: sync score 0.77–0.87, colour accuracy 77–87 %, readout 8–36 ms (!), drift ±40 ppm.
- Only ~40 % of 3 s track chunks decoded → tracks break and evidence is thrown away between chunks. The live
  decoder keeps evidence per track continuously instead.
- Gyro rate while walking: median 14°/s, max 92°/s.
- The batch solver (305 keyframes, 365 LEDs) takes 2.3 s on the PC, ~8 s on a mid-range phone: incremental
  solving is cheap. Reprojection median 1.0 px with f and k1 refined.

## Architecture

```
 camera thread (30 fps)                 engine worker thread                 UI thread (30 Hz)
 ───────────────────────                ────────────────────                 ─────────────────
 YUV image → detector.cpp               local BA (1 s), global BA (30 s)     snapshot() → 3 views + counter
   → Engine::frame(t, exp, spots)       planner: lit set, phases, anchors    take_commands() → UDP → ESP32
       tracker (2D, gyro predicted)     advisor: voice phrases               take_phrases() → Voice
       timing (online slot clock)       tree frame (gravity, scale)
       decoder (soft, per track)
       pose (PnP vs mapped LEDs)
       triangulation of new LEDs
       keyframes (5/s)
```

Everything in `mapper/app/src/main/cpp/live/` is plain C++17 + Eigen, built for the phone (JNI) and the PC
(`mapping/native/`), bit-for-bit the same code. The Java side only does camera, UI, UDP, audio, recording.

### The LED side (firmware `firmware/livemap`, one ESP32, N channels)

- Channels = (pin, count) list; ids are consecutive across channels (chain 1 = 1..400, chain 2 = 401..800 …).
  Runtime config `cfg <pin>:<count>,<pin>:<count>,...` saved in NVS; the candidate pins are compiled in.
- Code: every lit LED shows the same 3 sync slots (all R, all G, all B) then its 12-slot Golay word; 10 slots/s.
  Codebook = 729 words, d ≥ 6. With > 729 LEDs the codebook is reused: LED i gets `codebook[code_index[i]]`
  where `code_index` is a random permutation mod 729 (so LEDs sharing a word are spread all over the tree).
  **Rule: two LEDs with the same word are never lit at the same time** – the planner guarantees it.
- Commands (UDP 4210, MappedNet): `M<base64 bitmask>` = exactly these LEDs are lit (the code keeps running,
  its clock is not restarted), `M<b64>;H<b64>` lit set + hunt set, `K<hz>` start/keep the code, `V<level>`,
  `W<level>` (hunt level), `Y<r|g|b|0>` steady colour of the set, `#RRGGBB` all LEDs, `0` off, `cfg`, `st`.
  The full list is in `docs/protocol.md`.
- All channels are shown in parallel (ESP32 RMT), so a slot edge is ≤ 12 ms wide for 400 LEDs/channel.

### The phone side

**Setup screen** (`SetupActivity`): controller address (+ *Test* button), chains list (pin, LED count, `+` row),
LED spacing (cm), walk mode (all around / 180° / 90°), a *light all* switch with R/G/B sliders (sends `#RRGGBB`)
and *off*, and the one big **Start mapping** button. Everything is remembered.

**Mapping screen** (`MapActivity`): top half = camera (rings on every spot, coloured by state), the counter
`1234 / 1600` and a progress bar; bottom left = the 3D map rendered from the phone's own pose (it should look
like the camera image above – the user sees immediately whether tracking is right); bottom right = top-down view
(z up) with mapped LEDs, expected positions of missing ones, the walked trail, a camera cone, and the covered
azimuth arc. A thin status line shows the last spoken phrase as text. *Stop* / *Done* buttons.

**Auto-calibration** (`AutoCalibrator`, ≤ 10 s, Java, uses the detector):
1. Lights all LEDs steady red at level 2 (`V2`, `Yr` with `M` = all); AF once on the lit tree, then lock focus.
2. Off frame (`Y0`): background spots → threshold = max(24, 1.5 × background peak).
3. Brightness search on one axis `gain = level × ISO × exposure`: start 1 ms / ISO 1600 / level 2; measure the
   median peak and the saturated fraction of the spots; 3–4 bisection steps towards median peak ≈ 150 and
   saturated < 10 %, preferring the lowest LED level (less bleeding in the foliage) at ISO ≤ 3200, exposure ≤ 2 ms;
   in daylight the level goes up and exposure/ISO down (exposure down to 0.1 ms, level up to 255).
4. One frame each of R, G, B at the chosen setting → chroma Gaussians (+ a grey class from the dim spots) and the
   nearest-mean accuracy; if < 90 % retry once with a different AWB lock. Result → `Engine::set_colour_model`.
5. Says "Ready" and starts the engine (`start()`), which sends `K10` through the planner.

**Voice** (`Voice`): Android text-to-speech (English), a queue with priorities and a per-phrase cooldown; the
text is also shown in the status line. The phrase list is the `live::Phrase` enum in `live.hpp`, the spoken
text is in `Voice.TEXT`.

**Recording**: the whole session is still written as a `.rec` (spots, gyro, rotation, every command + reply, the
calibration result in the header) so that `live_replay` can re-run the engine on the PC on real data.

## The engine (`live/`), piece by piece

### Tracker (2D)
Spots → tracks, frame to frame. Prediction = last position + global image motion (from the rotation sensor:
relative rotation between frames → homography-induced flow; plus median residual flow) + per-track residual
velocity. Gates 6 px (tight when the global motion fit is good, up to 15 px right after a jump). Only
unambiguous matches (nearest-2 ratio both ways). A track keeps a ring of its last 90
observations (frame index, x, y, chroma evidence). Grey spots (no chroma) are tracked but give no colour evidence.

### Timing (online slot clock)
`t0` (code start), `slot` (slot length) and `readout` (rolling shutter). The phone sent `K10` and got the reply at time `t_k`, so t0 is known
to ±60 ms from the start (search ±250 ms instead of the whole cycle). The coarse search (`coarse_scores`) runs
once over the first 3 s of spots; afterwards a refinement every cycle over a 4.5 s window tracks drift and
readout. A frame's spot is "clean" for a slot exactly as in `Timing::clean`. The transition ±120 ms around a lit-set
change (`command_done` of an `M` command) is ignored for evidence.

### Colour
Gaussians in (cr, cb) for R, G, B and grey from calibration; refined every 5 s from clean sync-slot spots.
Evidence per spot: `w · log p(c | cr, cb)` with `w = 1 − p(grey)`.

### Decoder (soft, continuous)
Per track, per absolute data slot: accumulated (sum log-prob R/G/B, n). Candidates = LEDs lit at that time
(the planner's lit set), so ≤ 600 and codes are unique. Score(c) = Σ_slots mean-log-prob of `code_c[slot]`;
identified when best − second ≥ 8 over ≥ 8 distinct data slots and the sync slots agree. Evidence lives in a
sliding window of two cycles, so a track that jumps to a neighbour changes its answer within 1.5 s → the
track is split (observations since the change are discarded). A long track with good sync evidence but no
winner after 2 cycles = **merged blob** (two LEDs in one spot); it is triangulated anonymously (so the app
knows "something unmapped is at X") and counted as *seen but not mapped*.

### Pose
Per frame: predict rotation from the rotation sensor, translation constant; project the lit mapped LEDs; associate
to spots with a tight gate; `refine_pose` (LM, Huber) from the prediction; RANSAC (2-point t for a seed R)
if < 70 % inliers. ≥ 6 inliers → valid. Mapped LEDs seen in a frame are also code-verified
(the track's evidence must not favour another code) – a mismatch breaks the association, 3 mismatches demote the LED.
Lost for > 1 s → relocalise from decoded tracks that are mapped (needs ≥ 6). No map yet → **bootstrap**: decode
tracks while the user walks; when ≥ 30 decoded tracks span ≥ 4° median parallax between a frame now and one
2–3 s back → five-point init → first landmarks → BA.

### Landmarks and keyframes
Every 6th frame with a valid pose and ≥ 10 identified observations is a keyframe (5/s, ≤ 1500). A decoded
track's *past* observations are attached to the keyframes retroactively (a 4 s ring of frame poses is kept).
An identified LED with ≥ 2 keyframe views and ≥ 2° parallax is triangulated (DLT + reprojection check) → status
*Seen* → *Mapped* when ≥ 3 views agree within 4 px (and 60 % of its views); *Approx* when it only passes 8 px /
1.5° (glow). Uncertainty σ ≈ σ_px · z² / (f · baseline), shown in cm once the scale is known.
Structure-only refinement of a landmark is run whenever it gets 3 new views (3 unknowns, trivial).
**Local BA** (worker thread, every ~1 s): the last 20 keyframes + their landmarks, older keyframes fixed.
**Global BA** (every 30 s and at finish): ≤ 500 keyframes (subsampled evenly), f and k1 refined; results are
swapped in atomically while tracking continues.

### Tree frame, scale, export
Up = mean of the sensor's gravity axis seen through registered poses. Origin = median x, y of
mapped LEDs, z = 0 at the lowest. Scale: median distance between consecutive ids within a column
(`column_len`) ≡ `led_spacing_m`. Export = `map3d.json` format + `status`, `sigma`, `scale_m`.

### Planner (lit set, phases) – runs every 500 ms on the worker thread
- **Anchors**: ≤ 120 well-conditioned mapped LEDs (≥ 8 views, residual < 2 px, view spread ≥ 10°), farthest-point
  sampled in 3D, re-chosen every 10 s. They stay lit (blinking their codes) so the pose never loses its bearings.
  Mapped LEDs that are not anchors are turned **off**: the scene gets sparser as mapping progresses, which is
  exactly what the hard LEDs need.
- **Pages**: the unmapped LEDs are split into pages of ≤ `max_lit − |anchors|` (random, fixed, respecting code
  uniqueness vs. each other and vs. the anchors). Pages rotate round-robin every 4 s (≈ 2.7 cycles: a decode plus
  the baseline it needs comes "for free" from the track's past observations). Mapped LEDs leave their page, pages
  merge when they shrink, and in the end the remaining LEDs are lit continuously.
- **Phase Bootstrap → Mapping**: the first page is lit from the start; when the map exists the anchors kick in.
- **Phase Stubborn**: starts when the walk is complete (covered azimuth ≥ mode arc − 20°, ≥ 40 s) and either
  < 15 % are unmapped or the yield has been 0 for 20 s. Lit = anchors + the remaining set; if more than 30 remain,
  random halves alternate every 4 s (so merged pairs get separated). Expected positions of the remaining LEDs come
  from the strand prior (midpoint of mapped neighbours k±1 in the column, or neighbour + strand direction ×
  spacing). The advisor steers the user there. Thresholds are eased (Approx).
- **Finish**: everything mapped, or 2 stubborn passes without progress, or the user presses *Done* →
  global BA, remaining LEDs interpolated from strand neighbours (*Interp*), export, "Done".
- **Hunt** (part of the stubborn phase, for LEDs deep in the foliage): the remaining LEDs are grouped into
  regions along their wire; the advisor sends the user close to one region at a time, and those LEDs blink
  their data words only (the "hunt set", `H` mask) so a short glimpse through the branches is enough to decode.
  Details in `mapping/native/NOTES.md`.

### Advisor (voice) – evaluated every 500 ms, rate-limited per phrase
`Ready`, `WalkLeft` at start; `Slower` when the gyro rate > 45°/s for 1 s or the camera speed > 0.35 m/s;
`PointAtLights` when the pose is lost > 2 s; `KeepGoing` when the pose is valid but the baseline stalls 5 s while
decoded-unmapped > 10; `TurnBack` when the covered azimuth stops growing for 6 s (wall) in 180°/90° modes;
`OtherSide` / `FilmTop` / `FilmBottom` / `Closer` from the expected positions of the remaining LEDs (stubborn phase);
`Half`, `AlmostDone`, `Done`/`DoneMissing`; `NoContact` from the app when UDP fails.

## Simulator and tests (PC, `mapping/native/`)

`live_sim`: a dense cone (2 m high, 0.8 m base radius), 4 curtains of 20×20 draped over it (columns vertical,
10 cm spacing), each LED with a depth into the foliage: P(direct) falls with depth and with the viewing angle;
not-direct-but-shallow LEDs are seen as **glow** (centroid biased 2–6 cm, bigger radius, dimmer, greyer chroma);
deep LEDs are invisible from most directions. Camera: the real intrinsics (f 1300, k1 0.03 unknown to the engine),
rolling shutter 20 ms, 1 ms exposure, 30 fps with 5 % dropped frames, hand shake, chroma noise like the real
camera (+25 % grey noise spots, false spots), ESP32 drift 30 ppm, **closed loop**: the engine's `M` commands take
effect after 60 ms. Walk: circle r = 2.0–2.8 m at 0.12 m/s, up/down tilt, 2 rounds (≈ 5 min of simulated time);
also a 180° back-and-forth variant.

Acceptance (the "I'm confident" bar):
1. ≥ 98 % Mapped+Approx+Interp at the end of 2 rounds, ≥ 95 % Mapped+Approx; median error (after similarity
   alignment to the truth) < 2 cm for Mapped, < 5 cm for Approx; ≥ 250 LEDs/min average over the first 4 minutes.
2. Engine `frame()` < 15 ms on the PC single-threaded at 400 spots (the phone has ~25 ms budget with the detector).
3. `live_replay` on real recordings: ≥ 170 LEDs mapped per 400-LED recording, pose never lost for more than
   2 s (the bundled 1200-LED example uses `--min-mapped 1050 --max-lost 5`).
4. Unit tests: timing fit on synthetic spots (t0 within 3 ms, drift within 10 ppm), decoder margin behaviour
   (merged blob never decodes), PnP/triangulation on synthetic poses, planner code-uniqueness and page rotation,
   base64 bitmask round trip.

## Running the tests

    mapping/native/build.sh                     # live_sim, live_replay, tests/live_tests
    mapping/native/tests/run_tests.sh --quick   # unit tests, one simulation, the example replay
    mapping/native/tests/run_tests.sh           # + hard tree, half/quarter walks, 400 LEDs, threaded

## Ideas for later

Several ESP32s: the app's chain list gets a "controller" column; the planner's bitmask is split per controller;
`code_index` stays global.

# Live mapper engine – engineering notes

Design decisions, measurements and known weaknesses of the live engine. The overall design is in
`docs/mapper-design.md`; the firmware protocol in `docs/protocol.md`.

Engine: `mapper/app/src/main/cpp/live/` (contract `live.hpp`). PC tools: `live_sim`, `live_replay`,
`tests/live_tests`, all built by `build.sh`; `tests/run_tests.sh` runs everything (exit code = pass/fail).
`fx_preview.cpp` renders the firmware's effects (`firmware/livemap/fx.h`) on the PC:

    g++ -O2 -std=c++17 -I firmware/livemap mapping/native/fx_preview.cpp -o build/fx_preview
    build/fx_preview OUTDIR        # OUTDIR/<effect>-<k>.ppm, front view | side view

Replay of the bundled example recording (1200 LEDs on a spruce, 3 chains of 400):

    mapping/native/live_replay examples/codeplan-tree1200.json examples/live-20261020-192954.rec \
        --batch examples/map3d-20261020-v11.json

gives 1069 Mapped + 1 Approx of 1200 in ~6 s. The reference map was made from the same recording by an
earlier engine version (1064 mapped + 4 approx + 132 interpolated); median distance to it 0.09 % of the
tree height. The pose is lost for 8 s in total
(longest 4.4 s), so the default acceptance line (made for short 400-LED recordings) says FAIL;
`run_tests.sh` uses `--min-mapped 1050 --max-lost 5` for it.

The notes below refer to recordings that are not in the repository (r1–r3: a flat 400-LED curtain;
the 1200- and 2000-LED tree recordings) and to the earlier batch pipeline (`map3d/`, decode/sfm), whose
knowledge the live engine reuses.

## Layout of `live/`

| file | what |
|---|---|
| `engine.cpp` | `Engine` API, worker thread, commands, snapshot, sensor buffers |
| `engine_frame.cpp` | camera thread: noise filter, colour, tracker, evidence, decoding, pose, keyframes, triangulation |
| `engine_worker.cpp` | worker: timing fit, colour refit, bootstrap, local/global BA, tree frame, planner, advisor, interpolation |
| `engine_impl.hpp` | `Engine::Impl` state (one mutex `m`; `task_m` serialises worker tasks with `finish()`) |
| `timing.*` | online slot clock (coarse search, edge-ramp fit, GLS line with step detection) |
| `colour.*` | hue-ray colour evidence derived from the contract's Gaussians |
| `tracker.*`, `grid.hpp` | 2D tracks (sensor-predicted motion + global shift + similarity RANSAC) |
| `decoder.*` | sliding-window soft decoder, identity checks, merged-blob rule |
| `geometry.*`, `ba.*` | triangulation, PnP (refine + seeded 2-point RANSAC), two-view start, BA (LM + iterative Schur/PCG) |
| `planner.*`, `advisor.*`, `treeframe.*`, `export.cpp` | lit sets/phases, voice, tree frame/strands, JSON |
| `engine_opts.hpp` | PC-only knobs (synchronous worker for deterministic runs, logging) + `engine_internals()` |

## What the first real recordings (r1–r3, flat curtain, 200 lit) taught

* **Chroma is a set of hue rays, not blobs.** Clean sync-slot spots: R at −20°, G at ±175°, B at 105–130°
  around the grey point; saturation grows with brightness (R: 28 at peak 25–60 → 96 at peak ≥ 120) and
  dim spots keep their hue. The batch Gaussians are long streaks along the rays (R cov
  [[1200, −450], [−450, 185]]). The engine therefore uses the Gaussians as hue rays: class = angle to the
  ray (spread from the covariance across the ray + chroma noise / saturation), weight w from the
  saturation against the grey noise (0 below 2σ_n, 1 above 5σ_n). Defaults = batch-learned r1/r2 models.
* **Noise specks:** peak at the threshold, r ≈ 1 px, grey. In r1 (17.5–26 s) a burst of 400–640
  spots/frame (60 % specks) broke the tracker and the pose for 6–11 s. They are now dropped before tracking
  (peak < T + 4, r < 1.8 px, w < 0.5; T = 2nd percentile of peaks) → pose never lost on r1–r3.
* **The code's phase stepped 16.5 ms in the middle of r1** (between 10–17 s and 24–33 s; also seen by
  batch-style sub-window fits). The batch decoder's single global fit only scored 0.78 on r1 because of it.
  The slot clock detects steps (3 windows in a row off the line by > max(5 ms, 4σ)) and restarts the line.
* **Readout is barely observable.** 30 fps vs 10 slots/s puts the frames at 3 fixed phases per slot. On the
  real data the sync hit rate is saturated (0.996+) for t0 anywhere in ±10 ms and any readout: no spot lands
  inside a transition, the edges are only bracketed. Harmless for decoding; the clock keeps a prior
  (20 ± 10 ms) and treats windows whose fit hits the search bound as uninformative. Estimates on r1–r3 now
  20/20/34 ms and drift −13/−4/−9 ppm (before: ±200 ppm runaways).
* **Blob width:** σ_eff = r / √(2 ln(peak / T)) of direct LEDs: median 2.5 px, 90 % < 4.3 px, 99 % < 6.5.
* **Blended colours** (off every ray by > 3σ): 0 % of clean sync-slot spots, 0.2–0.6 % of data-slot
  spots for single LEDs.
* **Rotation sensor vs. image motion.** The axes of r_dev_cam() are right (regressing the median image
  flow on the integrated gyro gives dx ≈ +k·ω_x, dy ≈ −k·ω_y, best at +5…+10 ms ≈ mid-exposure), but
  k ≈ 0.5·f: walking around the tree while keeping it centred, the translation cancels about half of the
  rotation's image motion. Predicting the next frame's median flow (r1/r2/r3): no model 10.9/12.1/11.9 px,
  rotation only 10.6/10.7/12.2 (useless; the 50 Hz rotation vector resampled at 30 fps is worse still),
  constant velocity 7.6/7.7/7.4, constant velocity + f·(change of the gyro rotation) 7.1/7.3/7.3. The
  tracker uses the last one (it is decode.cpp's proven model when there is no gyro). The rotation vector
  is still used for the pose prediction, PnP seed rotations and gravity.
* **Clocks:** the K reply (202866.803) and the fitted code start (202866.79–.81) agree within ±10 ms, so
  the command times and the camera timestamps share the clock (header ts_source 1) as documented.

## Decisions and the numbers behind them

* **Tracker duplicate cascade (biggest single fix).** A broken track and its successor both coasted onto
  the same spot, the both-ways unambiguity test rejected it, a third track was born, … Only ~35 % of spots
  were matched per frame (850 live tracks for 290 spots). Fix: several tracks wanting one spot → the best
  (seen last frame, most hits) gets it, the others within 3 px are retired. Matched 35 % → 75 % (the rest
  are the deliberately random noise spots); sim 86 % → 99.9 % Mapped+Approx. Established tracks (≥ 10
  hits) coast 6 frames (a dim colour can drop out for a slot), new ones 3.
* **Merged blobs** decoded in 46/60 synthetic cases (the margin fluctuates around 0 and is tested every
  slot). Gate: share of blended (off-ray) frames in the window ≥ 15 % → never identified, flagged merged.
  Now 0/60 decoded, 60/60 flagged; real single LEDs show < 1 % blended frames.
* **Slot clock:** per 4.5 s window (every cycle) an edge-ramp maximum likelihood (every LED switches within
  12 ms after the edge — its place on the chain) over (mid-row offset, readout), covariance from the
  curvature; a generalised least-squares line over all windows for t0, slot length and readout with priors
  (drift 0 ± 40 ppm, readout 20 ± 10 ms), covariances ×3 (windows overlap 3×) with floors 1 ms / 3 ms.
  Synthetic (20 ms readout, ±30 ppm): edges within 0.4 ms, drift within 1.3 ppm, readout within 0.3 ms;
  worst case readout 32 ms ≈ one frame: edges 3.7 ms, drift 8 ppm. Coarse lock: ±250 ms around the K reply
  vs the whole cycle (if the whole cycle is > 0.03 better, the K did not restart a running code).
* **Grey-model feedback loop:** refitting the grey class from low-weight spots (glow, dim colours) made it
  wider, which made more spots grey … σ_n 4 → 33 in 130 s and the timing lost lock (hard sim 99 % → 78 %).
  Grey is now refit only from the dropped noise specks, slowly and bounded (±20 % per refit, σ 2–15).
* **Glow → Approx:** an LED whose inlier views have median σ_eff > 4 px is capped at Approx. In the sim
  that moves the glow-only LEDs from "Mapped with 3.5 cm error" to Approx; on the real curtain (no foliage)
  Approx dropped from ~30 to 19/6/4 per recording.
* **Planner:** a fixed random partition into pages was reshuffled whenever the page count changed and
  anchors blocked LEDs sharing their code word (68 of 91 stale LEDs). Now: each page takes the least
  recently lit unmapped LEDs (code-unique), then anchors from a 200-candidate farthest-point pool skipping
  the page's codes → no LED waits more than one rotation.
* **Bundle adjustment cost:** local BA (20 free + ≤ 40 fixed keyframes) 4 ms mean, 10 ms max; global BA
  with ≤ 500 keyframes / 1580 LEDs / 45k observations 0.1–0.6 s (12 inexact LM steps, CG to 1e-3),
  the final one at finish 1.3 s (30 steps, CG 1e-5). Before the inexact steps: up to 2.4 s each.
* **Bundle adjustment** eliminates the points and solves the reduced camera system with block-Jacobi PCG
  (sfm.cpp's dense point Schur would be 4802² doubles = 184 MB for 1600 LEDs). Global BA: ≤ 500 evenly
  subsampled keyframes + the last 20, first one fixed, f and k1 refined, then aligned back to the previous
  gauge (Umeyama on the points) so tracking does not jump; the other keyframes get a motion-only refine.
  Sim: f 1300 → 1321–1324 (true 1320), k1 0 → 0.030 (true 0.03). Real: f 1326–1330, k1 0.03–0.05 (batch:
  1302.7 / 0.031 over six recordings).

## Simulator model (live_sim)

* Cone 2 m × 0.8 m; columns are straight lines in the unrolled cone (spiralling geodesics), 10 cm of wire
  between consecutive LEDs **including** the change of foliage depth (an earlier version placed them > 10 cm
  apart in 3D and biased the metric scale by 2 %). Depth: 55 % 0–2 cm, 30 % 2–6 cm, 15 % 6–15 cm (hard:
  40/35/25). P(direct) = exp(−depth / cos(view) / 6 cm) against a fixed per-LED threshold (a branch stays
  put); otherwise glow up to 15 cm of foliage: centroid +2–6 cm (fixed per LED) + 0.4 · depth · view
  tangent, 0.2–0.45 of the brightness, 0.4 of the saturation, blob σ 4.5–7 px (direct 2.5 px · e^N(0,0.2)).
* Colours like the real camera (hue rays, saturation ∝ brightness, per-LED hue offsets), equal-ish
  brightness per colour (the real recordings see about as many spots in R, G and B sync slots), 25 % grey
  noise spots, persistent coloured false spots, merges within 4 px, rolling shutter 20 ms, 1 ms exposure,
  5 % dropped frames, ESP32 drift 30 ppm (hard 45), 12 ms update spread along each chain, commands effective
  after 60 ms, replies 10 ms later (hard: 2 % of "M" never answered).
* Half/quarter walks: the wall side has no LEDs (the columns cover 220° / 130° of azimuth).
* `--speed X --threaded` paces the camera so the worker thread gets a realistic share of time.

## Results (first version)

* `live_sim` normal 1600 LEDs: 99.9 % Mapped+Approx (50 % Mapped), Mapped median 0.16 cm (p95 3.8),
  Approx 4.0 cm, 400 LEDs/min (all done within ~4 min), frame() 0.16 ms mean / 2.8 ms max, snapshot
  0.04 ms. Seeds 1, 2, 3, 5, 7, 11 all pass the full bar (99.8–100 %, Mapped 0.12–0.26 cm, Approx
  3.8–4.1 cm).
* Threaded (`--threaded --speed 4`): passes the full bar too (206 local + 9 global BAs).
* `--hard`: 99.6–99.8 %, Mapped 0.4 cm, Approx 3.8–3.9 cm. `--walk half` 99.9 %, `--walk quarter` 99.6 %.
* 400–500 spots/frame: frame() 0.36 ms mean, 1.1 ms max; 500+ spots: 0.96 ms mean, 2.7 ms max.
* `live_replay` r1/r2/r3 (200 lit): 175+20 / 184+5 / 191+4 Mapped+Approx, pose never lost, frame()
  0.3–0.4 ms mean; vs the batch map (6 recordings): median 0.1 % of the tree height, p95 0.4–0.6 %.
* `live_replay --joint` (one session over r1→r2→r3, like the batch solver): 365 Mapped + 19 Approx of
  400 (batch: 365). Pose lost 1.2 s at r2's start and 5 s at r3's: r3 starts on a part of the curtain the
  map does not have yet (5 decoded mapped LEDs in view, relocalisation needs 6).
* ThreadSanitizer (threaded sim) and ASan/UBSan (sim + replay): clean.

## Known weaknesses / open points

* Real glow has never been recorded: the σ_eff > 4 px rule is physics + simulator, not data.
* Metric scale = median distance of consecutive ids in a column; a sagging or looped wire makes LEDs
  closer than the spacing and the map too large by that ratio.
* Readout (rolling shutter) is weakly observable; it only matters for the clean-slot guard at extreme rows.
* Rolling-shutter geometry is not modelled in the pose/BA (fine at walking rotation rates; the gyro could
  unroll it if fast pans turn out to matter).
* Relocalisation needs ≥ 6 decoded tracks of mapped LEDs (+ sensor seed rotations); there is no
  appearance-based relocalisation and no second map that is merged later (lost while looking at an
  unmapped part → wait until mapped LEDs come into view; the advisor says "Point at the lights").
* Identity conflicts are frequent on the real data (two live tracks decoding to one LED, ~500 per joint
  replay; reflections or split blobs): the established track wins, the other is ignored.
* `live_replay` compares only to the batch map of the old flat curtain; the tree geometry is untested on
  real data.

## Hard mode, part 1: 2000 LEDs, deep in a spruce

A 2000-LED recording (5 curtains on a spruce, many LEDs deep inside, crooked
wire). Phone: 1360 mapped + 9 approx + 631 interp. Diagnosis: the 640 were lost in 2D (602 never decoded,
although lit ~99 s each); the walk (2.4-3.1 m, pitch -27..0°) never saw most of them.

* **live_replay used the wrong colour model.** It looked for a top-level `"colour"` array; the app writes
  `calibration.colour {r,g,b,grey}`, so every replay of a phone recording ran with the built-in batch
  model. Fixed (`--default-colour` gives the old behaviour). With the real model the synchronous replay
  gives 1351+9 (phone 1360+9); `--threaded --speed 1` 1337-1345 (the worker's timing differs run to run, as
  on the phone). The spacing now comes from the header's config. New: `--fate file.tsv` (per LED: status
  after the walk, views, lit seconds, frames identified, first id), the "fate" line (done before finish,
  orphans, dropped at finish, glimpse, identified-not-placed, never identified, rings per frame), `--log`,
  and `GLIMPSE_DEBUG=1` (per glimpse point on stderr).
* **Regression set** (synchronous, calibrated colour), before -> after: 2000-LED 1351+9 -> 1374+10 (+7 glimpse);
  `live-20261020-195150` 1198 -> 1196 (phone 1200); `-220649` 1197 -> 1195 (phone 1196+1); `-182634`
  976+? -> 1075+5. 182634 is not reproducible by any version of the replay (the old code with the default colour
  1068+4, the commit of that day 1073+4; phone 1189+10): it was recorded with older code and the pose is
  lost for 70-110 s in every replay, so it amplifies noise; do not tune to it.
* **Splits were an artefact (M1).** 287 of 288 splits on the 2000-LED recording: when a lit set changes, an
  identified LED that went dark was decoded against candidates that no longer include it and "split" to
  another code, taking up to 3 s of observations with it (right after the bootstrap: all bootstrap
  LEDs). An identified track whose LED is not lit is no longer judged (splits 288 -> 1). This also
  produced most of the **orphans**: LEDs still "Mapped" with 0-2 views and a stale position (33 on the
  replay). Now any done LED that falls below 3 views is unplaced (`unplace`, status Seen, lit again).
* **Conflicts are duplicate spots (M1).** 93 % are a second, dimmer spot ~9 px from the identified one
  (needles, split glow). Within `DUP_PX` = 20 px the established track keeps the identity and its
  observations (before: the higher margin won and the loser's observations were deleted).
* **Gauge after the final BA (M1).** A few landmarks that the BA moved a lot shrank the whole map 3.3x in
  the Umeyama step; points outside the BA (the orphans) then sat off their wire and the final strand
  check dropped 32. The gauge is now fitted on done points with >= 3 observations, trimmed to the best
  80 % (`umeyama_trimmed`). Dropped at finish: 32 -> 0-1.
* **Rings / "ours" (M2).** Sync-slot evidence separates our LEDs from steady lights: identified tracks
  score sync_mean -0.31..-0.08 (p5..p90), associated ones p5 -0.69, anonymous coloured ones median
  -1.48 (p10 -2.2). `TrackState::ours` = identified / associated / merged / (decoding and sync_mean >
  log 0.5 over >= 1.5 weight); `Static` = coloured, >= 1.5 s, sync_mean < log 0.3 over >= 2.5 weight.
  Rings per frame (median, 2000-LED recording): 392 drawn before -> 44 (6 of them not yet identified).
  Static tracks are rare (~1 per frame): most non-LED spots are grey-ish (w 0.25-0.5), not coloured.
* **Envelope gating (M2), measured: little effect.** Spots outside the predicted projection of the mapped
  LEDs + margin are dropped after the first lap. With a 15 % + 40 px margin it cost 12 LEDs on the
  2000-LED recording (unmapped LEDs at the edges); with 30 % + 80 px it drops only ~1.3 % of the spots
  (the horizon sits right behind the tree, inside the margin) and is neutral on the 1200 recordings.
  Kept at 30 % + 80 px (`GATE_REL`, `GATE_PX`); it does not reduce the tracker load in practice.
* **Re-linking (M3), measured: not worth it; OFF.** `Tracker::grave_frames` keeps dead tracks for N
  frames and continues them when a spot appears where they would be. At 9 frames / 8 px it re-linked
  ~9 tracks per frame, gained +8 LEDs on the 2000-LED recording and lost 84 on 182634 (1-2 on the others).
* **Glimpses (M3).** `glimpse.*`: anonymous coloured fragments with a valid pose become rays (flushed when
  the track dies or every 30 frames); rays that cross (>= 5°, within 0.15 spacing, near placed LEDs)
  make a point that pools the fragments' slot evidence. A point is decoded against every LED that was
  lit (`LitHistory`) for >= 90 % of its evidence slots, margin >= 8 over >= 8 of 12 positions. Measured
  precision: of the points that decoded as an LED that was placed anyway, 21 % sat > 1 spacing from it;
  with margin >= 12 and a wire check against placed id-neighbours 6 %. So a glimpse places an LED
  (status `Glimpse`, tier "glimpse", kept by the interpolation) only with margin >= 12 and the wire check.
  Result: 7-10 LEDs on the 2000-LED recording - the fragments are dim (mean peak 82 vs 178 for decoded
  LEDs, w lower) and their evidence pooled over ~1 cycle rarely separates 600 candidates. Costs ~1 ms per
  frame on the PC (linear scans over <= 4000 points).
* **live_sim --deep** (hard tree): 30 % of the LEDs 15-35 cm deep, visible only in a narrow cone (8-22°,
  30 % only from below, 15 % only from above) and there only through gaps; crooked wire (random turn
  25° per LED); 220 steady far lights / sky patches; 10 % of the LEDs with a reflection 6-14 px away.
  2000 LEDs, walk all: 75.8 % mapped+approx (438 lit but never visible, 43 visible but never decoded) -
  the walk around the tree cannot see them, as on the real tree. The close-up walk is job 2 (M4).

## Hard mode, part 2: the hunt (M5), pose at close range (M4), final map rules (M6)

**Simulator `live_sim --hunt`** (implies `--deep`; `--laps 2 --lap-speed 0.2 --total 480 --cone lo,hi`):
two laps at 0.2 m/s, then the walker follows the engine's `HuntTarget` (read through a similarity
fitted between the engine's tree frame and the truth every 5 s): it goes there at <= 0.35 m/s and films
the region from 0.5-1.1 m in a raster, +-60 deg sideways (14 s) and +-55 deg up/down (50 s, i.e. from
below looking up and from above looking down). The ESP32 model honours `M<b64>;H<b64>` and `W<n>` exactly
like the firmware (hunt LEDs: no sync, `word[slot % 12]`, at the hunt level). New metrics: glimpse-tier
error, wrong identities (placed > 20 cm from the truth), keyframes with a wrong pose (> 10 cm), pose
valid / dead-reckoned at close range (0.5-1.5 m from the nearest LED), and for the LEDs left: how long
the camera *could* have seen them (deep LEDs: cone, gaps, in the image) and how long they were visible
while in the hunt set; `--debug-led N` also prints the hunt decoder and the predicted vs true hunt
symbol. Hunt bar: >= 98 % mapped+approx+glimpse, <= 0.5 % wrong ids, close-range pose >= 95 %, no
wrong-pose keyframe. `SIM_KF_DEBUG=1`, `SIM_HUNT_DEBUG=1` print the offending keyframes / hunt tracks.

**Hunt (M5)** - `hunt.cpp`, `planner.cpp`, `engine_frame.cpp`:
* Wire regions: every not-done LED gets a ball from the placed LEDs of its column (both sides: the
  point between them weighted by the wire lengths, radius = the shorter wire; one side: the placed LED,
  radius = steps x spacing; Glimpse: its position, one spacing). Regions = greedy 0.35 m clusters of
  the ball centres (balls <= 6 spacings) -> `Snapshot::regions` (state 2 = hunted now, 1 = some seen).
* The hunt phase (`Phase::Stubborn`) starts after 1.75 x the walk's arc of walked azimuth once the
  yield drops (<= max(2, 1 %) LEDs in 20 s), or as before. It never finishes on its own (the user ends it).
  The target = the biggest region (not one given up within 90 s); kept while it pays; given up after
  45 s without a new LED or 60 s in all. `HuntTarget.view` = 0.8 m out from the region, horizontally
  away from the trunk; `look` = back at it.
* The hunt set: when close (< 1.3 m from the nearest mapped LED) or hunting, the unmapped LEDs whose
  ball centre projects into the view (<= 2.5 m away; the target region first, least recently hunted
  first), up to `max_hunt`. **Any two Golay words differ in >= 2 symbols in every 8-slot window**
  (d >= 6 over 12), so with an 8-position decode the set needs no code rule at all: `max_hunt` is now
  250 (the 6-slot rule allowed only ~40). Re-chosen every 3 s with the anchors; no page when close.
* Hunt decoder (`hunt_decode`): an anonymous track's evidence since the last lit-set change, scored
  against the hunt words at `(abs + k_offset) % 12` **and** against the normal lit LEDs (sync + word):
  >= 8 positions, margin >= 6 over every other candidate, mean log P >= log 0.35, at least two colours
  (each clearly in >= 2 slots: a lamp or the sky has one), not a Static track. Identified -> the normal
  path (keyframe observations, triangulation). Hunt tracks are checked per slot against their word
  (`hunt_check`, 2 misses in 4 -> split) and give keyframe observations only from colour-verified frames.
* **`k_offset`**: the slot clock's t0 is a period start but moves on whenever the clock re-anchors, so
  its abs index is not the firmware's slot count since the K; hunt positions are taken modulo 12 after
  adding `15 * round((t0 - t_K) / (15 slots))` (exact as long as the K reply is < 7 slots late).
  Before this fix the hunt decoder matched almost nothing.
* Finish: a hunt-identified LED without two good views is placed on its stored viewing ray at the point
  nearest its wire region (Glimpse), if the ray passes within the region.
* Phrases: `HuntHere` when the target changes (>= 20 s apart), `FoundSome` at >= 3 new LEDs in 10 s
  (>= 20 s apart), `FilmFromBelow` / `FilmFromAbove` alternating after 20 s at a target (>= 25 s each).
  The stubborn-phase level boost (V x 2) is off when a hunt set is available (anchors would bloom).

**Pose at close range (M4)** - `track_pose`, `tracker.cpp`:
* Prediction (sensor rotation, centre held after 0.3 s) up to `DR_S` = 3 s after the last pose; while
  dead reckoning, projection matches must show the colour that LED shows in this slot (`spot_symbol`)
  and the pose needs >= 8 inliers. The snapshot then shows the predicted pose with `dead_reckoned`.
* Pose by verification (`acquire_pose`): rotation from the sensor (trusted 120 s after the last pose),
  translation by 2-point RANSAC over track/LED pairs whose last >= 3 clear slots match the lit mapped
  LED's code (<= 4 candidates per track), >= 5 agreeing, then refined; accepted with >= 8 inliers.
* Keyframes only from poses with >= 8 inliers (close: >= 6 observations instead of 10).
* Tracker: when close (`Tracker::wide`), the gate widens to 0.3 x the median spot spacing (<= 30 px):
  at 0.5 m the LEDs move 10-40 px per frame with their own parallax and every track broke after one
  frame. Beyond 9 px a coloured track never continues on a grey speck. (Only when close: on the 1200
  recordings the wide gate cost 11-14 LEDs.)
* Anchors: when close or hunting, up to 60 (120 close) mapped LEDs in view (farthest-point), then the
  global pool. Lost close to the tree: the mapped LEDs that were in view (last pose <= 10 s) are lit,
  and the hunt set stays.
* Two bugs found on the way: keyframes outside the global BA's selection with < 6 points kept the old
  gauge (their poses are now transformed with the BA's similarity), and a **global BA that wandered off
  in scale** (hard tree with wide cones, 79 s: gauge 0.0001, 3429 "outliers"; the map shrank 4700x and
  every glimpse placed earlier ended up kilometres away) - such a BA is now rejected (gauge outside
  0.8..1.25) and the next one tries again.

**Final map (M6)** - `interpolate_remaining_locked` (tree frame): never outward. Two-sided runs on the
chord with an inward bow h = sqrt(3 c (L - c) / 8) (parabola with wire length L over chord c, <= L/2);
a chord longer than the wire -> the end with fewer views is not trusted (one-sided); one-sided ends hang
inward and down (up for the top) by 0.8 x the wire; columns without a placed LED from the neighbouring
columns' same row; everything clamped into the envelope (largest radius of the mapped LEDs per height
band, +-1 band, + 10 %) and the mapped height range. Glimpse LEDs keep their position.

**Numbers**, hard tree 2000 LEDs, 480 s (2 laps + 5.4 min hunt), seed 1 / 2 / wide cones:
mapped+approx+glimpse 76.0 / 73.6 / 85.2 % (laps alone, M0: 75.0-75.8 %); wrong ids 0.46 / 0.34 / 0.53 %;
glimpse error median 12.9 / 0.5 / 1.2 cm; wrong-pose keyframes 0 / 0 / 2; close-range pose valid
84 / 84 / 72 % (+15-24 % dead-reckoned); estimated tier error median 18.5 cm (p95 29 cm). The ceiling
is visibility: of the LEDs left at the end, 352 / 420 / 184 deep LEDs could not have been seen by the
camera at all during the hunt (cone, gaps); only 59-83 were visible > 2 s and still not placed. The
hunt decoder itself is clean (97 % of hunt-identified track frames on the right LED). Replays: 2000-LED
1377+13 (+12 glimpse) with pose lost 15.1 s (was 23), rings 44/frame; 195150 1196; 220649 1195; frame()
2.0-2.6 ms on the 2000-LED replay.

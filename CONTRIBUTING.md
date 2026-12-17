# Contributing

Thanks for wanting to help! Bug reports, field reports from your own tree, and pull requests are welcome.

- **Report results.** A mapping that went badly is most useful with its recording (`live-*.rec`) and the code
  plan, since `live_replay` reproduces the phone's result on a PC. Recordings can be large; link to them
  rather than attaching them to an issue.
- **Engine changes** (`mapper/app/src/main/cpp/live/`) must keep the tests green:
  `mapping/native/tests/run_tests.sh` (about 2-3 minutes; `--quick` while iterating). Mention what changed in
  the numbers (mapped %, error, LEDs/min) for the simulator and the example replay.
- **App changes**: `cd mapper && ./gradlew assembleDebug testDebugUnitTest`, and say which phone you tried.
- **Firmware changes**: `tools/fw.sh build livemap` must compile, and new commands go into
  [docs/protocol.md](docs/protocol.md).
- The phone (`live/`) and PC builds share the same engine sources; keep it plain C++17 + Eigen, with no
  Android or platform calls.
- Keep pull requests focused, follow the style of the surrounding code, and never commit
  `firmware/secrets.h`, `local.properties` or built firmware binaries.
- Anything touching power or wiring advice: err on the side of safety.

By contributing you agree that your contribution is licensed under the MIT license of this project.

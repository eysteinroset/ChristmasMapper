// Options for the PC tools (live_sim, live_replay, tests). Not used by the app: the defaults are
// what the phone runs. Set them before constructing an Engine.
#pragma once
#include <cstdio>

namespace live {

struct EngineOptions {
    bool synchronous = false;   // run the worker's tasks inline at the end of frame() (deterministic)
    bool verbose = false;       // log to `log`
    FILE *log = nullptr;
    bool no_sensor_tracking = false;   // tracker ignores the rotation sensor (for comparisons)
};

EngineOptions &engine_options();   // global defaults, read by Engine's constructor

// PC tools: the internals of an engine (include engine_impl.hpp to use them). Null if unknown.
class Engine;
void *engine_internals(const Engine &e);

}  // namespace live

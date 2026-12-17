// A small random generator that gives the same numbers on every platform (std::
// distributions differ between libstdc++ and Android's libc++), so the phone and the PC
// build compute exactly the same map.
#pragma once
#include <cstdint>

namespace m3d {

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint32_t next() {   // splitmix64
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return uint32_t((z ^ (z >> 31)) >> 32);
    }
    int below(int n) { return int((uint64_t(next()) * uint32_t(n)) >> 32); }   // 0 .. n-1
};

}  // namespace m3d

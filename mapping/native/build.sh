#!/bin/sh
# Builds the PC tools of the phone's native code:
#   live_sim      - closed-loop simulation of the live engine (mapper/app/src/main/cpp/live)
#   live_replay   - the live engine on real recordings (*.rec)
#   tests/live_tests - unit tests of the live engine
# Usage: mapping/native/build.sh [extra g++ flags]
# Needs g++ (C++17). The live engine uses map3d/geom.*, map3d/json.hpp, map3d/rng.hpp and the
# bundled Eigen (mapper/app/src/main/cpp/third_party/eigen).
set -e
cd "$(dirname "$0")"
CPP=../../mapper/app/src/main/cpp
S=$CPP/map3d
L=$CPP/live
FLAGS="-O3 -march=native -ffp-contract=off -std=c++17 -Wall -DNDEBUG -DEIGEN_NO_DEBUG"
INC="-I$S -I$L -I$CPP/third_party/eigen -I."

# The live engine: every live/*.cpp except the JNI glue, plus map3d/geom.cpp (as the app's CMake).
OBJ=obj
mkdir -p $OBJ
OBJS=""
PIDS=""
JOBS=${JOBS:-4}   # Eigen-heavy files take ~1 GB each to compile
RUNNING=0
for f in $L/*.cpp $S/geom.cpp; do
    case "$f" in */jni_live.cpp) continue ;; esac
    o=$OBJ/$(basename "$f" .cpp).o
    OBJS="$OBJS $o"
    if [ ! -f "$o" ] || [ "$f" -nt "$o" ] || [ -n "$(find $L $S -name '*.hpp' -newer "$o" 2>/dev/null | head -n 1)" ]; then
        g++ $FLAGS $INC "$@" -c "$f" -o "$o" &
        PIDS="$PIDS $!"
        RUNNING=$((RUNNING + 1))
        if [ $RUNNING -ge $JOBS ]; then
            for p in $PIDS; do wait $p || exit 1; done
            PIDS=""
            RUNNING=0
        fi
    fi
done
for p in $PIDS; do wait $p || exit 1; done
g++ $FLAGS $INC "$@" live_sim.cpp $OBJS -o live_sim -lpthread &
P1=$!
g++ $FLAGS $INC "$@" live_replay.cpp $OBJS -o live_replay -lpthread &
P2=$!
g++ $FLAGS $INC "$@" tests/live_tests.cpp $OBJS -o tests/live_tests -lpthread &
P3=$!
wait $P1 || exit 1
wait $P2 || exit 1
wait $P3 || exit 1

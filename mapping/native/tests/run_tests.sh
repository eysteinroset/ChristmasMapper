#!/bin/sh
# Builds and runs every test of the live engine. Exit code 0 = all passed.
#   mapping/native/tests/run_tests.sh [--quick]   (--quick: unit tests, the normal simulation and the replay)
cd "$(dirname "$0")/../../.." || exit 2
ROOT=$(pwd)
N=mapping/native
QUICK=0
[ "$1" = "--quick" ] && QUICK=1
FAILED=""
step() {   # name, command...
    name=$1
    shift
    printf '\n===== %s\n' "$name"
    if "$@"; then
        echo "----- $name: PASS"
    else
        echo "----- $name: FAIL"
        FAILED="$FAILED $name"
    fi
}

step build sh $N/build.sh || exit 1
[ -n "$FAILED" ] && { echo "build failed"; exit 1; }

step unit $N/tests/live_tests
step sim-normal $N/live_sim --quiet
# The bundled real recording (1200 LEDs on a spruce, 3 chains): >= 1050 mapped, pose never lost > 5 s.
E=examples
if [ -f $E/live-20261020-192954.rec ]; then
    step replay $N/live_replay $E/codeplan-tree1200.json $E/live-20261020-192954.rec \
        --batch $E/map3d-20261020-v11.json --min-mapped 1050 --max-lost 5
fi
if [ $QUICK = 0 ]; then
    step sim-hard $N/live_sim --quiet --hard
    step sim-half $N/live_sim --quiet --walk half
    step sim-quarter $N/live_sim --quiet --walk quarter --seed 2
    step sim-400 $N/live_sim --quiet --leds 400 --seed 3
    step sim-threaded $N/live_sim --quiet --threaded --speed 4 --seed 4
fi

echo
if [ -n "$FAILED" ]; then
    echo "FAILED:$FAILED"
    exit 1
fi
echo "ALL PASSED"
exit 0

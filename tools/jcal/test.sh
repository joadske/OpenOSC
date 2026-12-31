#!/bin/bash
# jCal regression tests, three builds of tools/jcal/test.cpp against the production sources:
#   1. ZT706S with -DOPENOSC_JCAL=1 (the Gru edition firmware's configuration): the trims in force.
#   2. ZT706S without the flag (upstream's host-test configuration): no trim anywhere.
#   3. ZT703S with the flag: the trims belong to the 66000-count tables only, nothing changes.
set -eu
cd "$(dirname "$0")/../.."
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
sources="tools/jcal/test.cpp
    src/measurement/dmm/decoder.cpp src/measurement/dmm/packet.cpp src/measurement/dmm/function.cpp
    src/measurement/dmm/ranges.cpp src/measurement/dmm/session.cpp src/measurement/dmm/statistics.cpp
    src/measurement/dmm/thermocouple.cpp src/measurement/dmm/hold.cpp src/measurement/dmm/current_loop.cpp
    src/data/units.cpp src/data/decimal.cpp src/data/fixed_decimal.cpp src/data/csv.cpp src/data/session_log.cpp
    src/acquisition/frame.cpp"
run() {
    local name=$1; shift
    echo "== $name"
    # shellcheck disable=SC2086
    "${CXX:-c++}" -std=c++17 -O1 -Wall -Wextra -Wno-unused-private-field -Wno-bitwise-instead-of-logical -Iinclude -Itest "$@" $sources -o "$d/$name"
    "$d/$name"
}
run zt706s_jcal -DOPENOSC_BOARD=706 -DOPENOSC_JCAL=1
run zt706s_plain -DOPENOSC_BOARD=706
run zt703s_flag -DOPENOSC_BOARD=703 -DOPENOSC_JCAL=1
echo "jCal tests OK"

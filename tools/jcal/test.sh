#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
"${CXX:-c++}" -std=c++17 -DOPENOSC_BOARD=706 -Iinclude tools/jcal/test.cpp \
    src/measurement/dmm/{decoder,packet,function,ranges,session,statistics,thermocouple,hold,current_loop}.cpp \
    src/data/{units,decimal,fixed_decimal}.cpp -o "$d/test"
"$d/test"

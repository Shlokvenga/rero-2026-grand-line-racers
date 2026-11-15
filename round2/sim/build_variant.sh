#!/bin/bash
# usage: sim/build_variant.sh <name> <odo> <hdg> <circles>   -> sim/run_<name>, from user_code.cpp
set -e
cd "$(dirname "$0")/.."
sed -e "s/^static const float START_ODO_MM  = 0.0f;/static const float START_ODO_MM  = $2f;/" \
    -e "s/^static const float START_HDG_DEG = 0.0f;/static const float START_HDG_DEG = $3f;/" \
    -e "s/^static const int   START_CIRCLES = 0;/static const int   START_CIRCLES = $4;/" user_code.cpp > sim/uc_$1.cpp
grep -q "START_ODO_MM  = $2f" sim/uc_$1.cpp
g++ -std=gnu++17 -O2 -I sim sim/uc_$1.cpp sim/sim.cpp -o sim/run_$1

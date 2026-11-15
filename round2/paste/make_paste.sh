#!/bin/bash
# Regenerates every paste file from user_code.cpp. Run from round2/: bash paste/make_paste.sh
set -e
cd "$(dirname "$0")/.."
v() {  # name odo hdg circles
  sed -e "s/^static const float START_ODO_MM  = 0.0f;/static const float START_ODO_MM  = $2f;/" \
      -e "s/^static const float START_HDG_DEG = 0.0f;/static const float START_HDG_DEG = $3f;/" \
      -e "s/^static const int   START_CIRCLES = 0;/static const int   START_CIRCLES = $4;/" user_code.cpp > paste/$1.cpp
}
cp user_code.cpp paste/mode0_race.cpp
v mode0_placed_zigzag 3300.0 -180.0 0
v mode0_placed_loop   6600.0 -180.0 0
v mode0_placed_dashes 9300.0 0.0 0
v mode0_placed_circles 12500.0 0.0 1
v mode0_placed_strip  16000.0 0.0 0
sed 's/^#define MODE 0/#define MODE 1/' user_code.cpp > paste/mode1_sensor_check.cpp
sed 's/^#define MODE 0/#define MODE 2/' user_code.cpp > paste/mode2_geometry.cpp
for f in paste/*.cpp; do
  grep -q '^#include <UserAPI.h>' $f
  n=$(grep -c '^#include' $f); [ "$n" = 1 ] || { echo "bad includes in $f"; exit 1; }
  g++ -std=gnu++17 -O2 -I sim -c $f -o /tmp/pc_$$.o 2>&1 | grep -i error && exit 1
done
rm -f /tmp/pc_$$.o
for f in paste/*.cpp; do echo "$f: $(diff user_code.cpp $f | grep -c '^>') line(s) differ"; done

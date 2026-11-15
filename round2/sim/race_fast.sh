#!/bin/bash
cd "$(dirname "$0")/.."
R="SIM_SPAN=900 SIM_NOISE=20 SIM_STRIP=2500 SIM_WLINE=10"
for v in "base 50 35 35 30 30" "f1 60 45 40 35 35" "f2 68 50 45 40 40" "f3 60 45 40 30 30" "f4 68 50 45 30 30"; do
  set -- $v; n=$1; shift
  sim/make_fast.sh sim/uc_$n.cpp "$@" && g++ -std=gnu++17 -O2 -I sim sim/uc_$n.cpp sim/sim.cpp -o sim/run_$n || exit 1
done
for n in base f1 f2 f3 f4; do
  for c in "" "$R" "$R SIM_AHEAD=135" "$R SIM_TAU=0.15"; do
    for sd in 1 2; do echo "$n [$c] s$sd $(env $c ./sim/run_$n sim/real.txt $sd - q | cut -c1-48)"; done
  done
done

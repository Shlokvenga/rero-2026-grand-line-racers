#!/bin/bash
cd "$(dirname "$0")/.."
R="SIM_SPAN=900 SIM_NOISE=20 SIM_STRIP=2500 SIM_WLINE=10"
for c in "" "$R" "$R SIM_NOISE=30" "$R SIM_AHEAD=135" "$R SIM_AHEAD=120" "$R SIM_TRACK=135" "$R SIM_D=76" "$R SIM_TAU=0.15" "$R SIM_EDGE=2325" "$R SIM_READMS=4"; do
  for sd in 1 2 3 4 5; do echo "base [${c#$R}] s$sd $(env $c ./sim/run_base sim/real.txt $sd - q | cut -c1-60)"; done
done

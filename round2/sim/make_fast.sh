#!/bin/bash
# usage: sim/make_fast.sh <out.cpp> VMAX STRIP GAP ADV PIVOT [WIDE]   (from user_code.cpp)
in=user_code.cpp; o=$1; W=${7:-30}
sed -e "s/^static const float V_MAX     = 50.0f;/static const float V_MAX     = $2.0f;/" \
    -e "s/^static const float STRIP_RPM     = 35.0f;/static const float STRIP_RPM     = $3.0f;/" \
    -e "s/^static const float GAP_RPM       = 35.0f;/static const float GAP_RPM       = $4.0f;/" \
    -e "s/^static const float ADV_RPM       = 30.0f;/static const float ADV_RPM       = $5.0f;/" \
    -e "s/^static const float PIVOT_RPM     = 30.0f;/static const float PIVOT_RPM     = $6.0f;/" \
    -e "s/^static const float WIDE_RPM      = 30.0f;/static const float WIDE_RPM      = $W.0f;/" $in > $o
for k in "V_MAX     = $2.0f" "STRIP_RPM     = $3.0f" "GAP_RPM       = $4.0f" "ADV_RPM       = $5.0f" "PIVOT_RPM     = $6.0f" "WIDE_RPM      = $W.0f"; do grep -q "$k" $o || { echo "sed miss: $k"; exit 1; }; done

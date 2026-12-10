#!/bin/bash
cd "$(dirname "$0")/../.."
for sp in 1.0 0.5; do for r in 1 2 4; do
for c in "0,1,0|0 0" "0,-1,0|1.4 -1.27" "0.960,0.029,0.254|0 0" "-0.857,-0.029,-0.521|0 0" "1,0,0|-0.8 -0.6" "0.3,-0.8,0.5|0.7 0.8" "-0.5,0.6,0.2|1.4 -1.27"; do
 IFS='|' read up q <<< "$c"
 .venv-sim/bin/python tools/sim/repro_trial1.py --lo -1.51 -1.27 --hi 1.40 1.55 --speed_scale $sp --secs 16 --up=$up --q0 $q --neutral_rate $r --tag "sp$sp r$r up=$up q0=$q" 2>&1 | grep NEUTRAL | cut -c1-200
done; done; done

#!/bin/bash
# sweep start orientation x initial joint config, real limits, closed loop
cd "$(dirname "$0")/../.."
for sp in 1.0 0.5; do
for up in "0,-1,0" "0,1,0" "-0.857,-0.029,-0.521" "0.960,0.029,0.254" "1,0,0" "-1,0,0" "0,0,-1" "0.5,0.5,-0.7" "-0.5,0.6,0.2" "0.3,-0.8,0.5"; do
for q in "0 0" "1.4 -1.27" "1.4 1.55" "-1.51 -1.27" "-1.51 1.55" "0.7 0.8" "-0.8 -0.6"; do
 out=$(.venv-sim/bin/python tools/sim/repro_trial1.py --lo -1.51 -1.27 --hi 1.40 1.55 --speed_scale $sp --secs 6 --up=$up --q0 $q --tag "sp$sp up=$up q0=$q" 2>&1 | grep SUMMARY)
 echo "$out" | cut -c1-140
done; done; done

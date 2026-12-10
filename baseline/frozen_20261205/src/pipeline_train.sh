#!/usr/bin/env bash
# Phase A: nominal PPO, 3 seeds in parallel. Phase B: robust DR PPO, 3 seeds in parallel. N=2048 (selected by sweep).
R="$(cd "$(dirname "$0")/.." && pwd)"
for s in 0 1 2; do $R/src/run.sh nominal_s$s --run nominal_s$s --ranges nominal --n-envs 2048 --steps 30e6 --seed $s & done; wait
echo PHASE_A_DONE > $R/logs/phaseA.done
for s in 0 1 2; do $R/src/run.sh robust_s$s --run robust_s$s --ranges robust --n-envs 2048 --steps 100e6 --seed $s & done; wait
echo PHASE_B_DONE > $R/logs/phaseB.done

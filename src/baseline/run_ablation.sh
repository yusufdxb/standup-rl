#!/usr/bin/env bash
# Train all arms of the domain-randomization ablation (about 3 h with 3 threads); finished runs are skipped.
set -eu
cd "$(dirname "$0")/../.."
PY=${SIM_PY:-.venv-sim/bin/python}; OUT=${OUT:-checkpoints/ablation}; STEPS=${STEPS:-30e6}; THREADS=${THREADS:-3}
for seed in 1 2 3; do
  for arm in none half full; do
    [ -f "$OUT/${arm}_s$seed.json" ] || "$PY" src/baseline/train_ppo_cpu.py --arm $arm --seed $seed --steps "$STEPS" \
        --threads "$THREADS" --out "$OUT"
  done
done

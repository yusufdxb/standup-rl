#!/usr/bin/env bash
# Learning efficiency vs parallel env count (nominal, 30M control steps, seed 0), run sequentially.
for N in 1024 2048 4096 8192; do
  <repo root>/src/run.sh envsweep_n$N --run envsweep_n$N --ranges nominal --n-envs $N --steps 30e6 --seed 0 --ckpt-every 1000
done
echo SWEEP_DONE > <repo root>/logs/envsweep.done

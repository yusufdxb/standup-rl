#!/usr/bin/env bash
# Throughput sweep over parallel env counts (robust DR, full PPO iterations). Output: bench/bench_<N>.json
. .venv/bin/activate   # from the repository root
for N in 256 512 1024 2048 4096 8192; do
  python -I src/train_ppo.py --root "$PWD" --bench --ranges robust --n-envs $N --iters 22 > bench/bench_$N.log 2>&1
  grep BENCH bench/bench_$N.log | sed 's/^BENCH //' > bench/bench_$N.json
  echo "N=$N $(cat bench/bench_$N.json)"
done
echo BENCH_DONE

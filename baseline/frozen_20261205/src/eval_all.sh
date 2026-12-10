#!/usr/bin/env bash
# Post-training: GPU screening of each run's checkpoints, then CPU full-hull held-out evaluation of the chosen
# nominal and robust policies, videos and ESP32 export.  usage: eval_all.sh <robust_run> <nominal_run> [episodes]
set -u
. .venv/bin/activate   # from the repository root
export MUJOCO_GL=egl
RB=$1; NM=$2; EP=${3:-200}
for run in $RB $NM; do
  for c in best last; do
    python -I src/evaluate.py --root "$PWD" --ckpt checkpoints/$run/$c.pt --backend gpu --episodes 1000 --out eval/$run/$c 2>&1 | grep -v "^Module\|^Warp\|^   " | tail -12
  done
done
python -I src/evaluate.py --root "$PWD" --ckpt checkpoints/$RB/best.pt --backend cpu --episodes $EP --workers 7 --out eval/$RB/best
python -I src/evaluate.py --root "$PWD" --ckpt checkpoints/$NM/best.pt --backend cpu --episodes 100 --workers 7 --out eval/$NM/best \
  --sets nominal,robust_no_push,robust_in_dist,upside_down,on_side
for s in robust_in_dist upside_down weak_slow_servo low_friction; do
  python -I src/render.py --root "$PWD" --ckpt checkpoints/$RB/best.pt --out videos/$RB --set $s --tries 60 --keep 2
done
python -I src/render.py --root "$PWD" --ckpt checkpoints/$NM/best.pt --out videos/$NM --set robust_in_dist --tries 30 --keep 2
python -I src/export_esp32.py --root "$PWD" --ckpt checkpoints/$RB/best.pt --out export/$RB
echo EVAL_ALL_DONE

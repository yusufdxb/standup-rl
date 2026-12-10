#!/usr/bin/env bash
# usage: run.sh <logname> <train_ppo args...>
. .venv/bin/activate   # from the repository root
name=$1; shift
python -I src/train_ppo.py --root "$PWD" "$@" > logs/$name.log 2>&1
echo "EXIT=$?" >> logs/$name.log

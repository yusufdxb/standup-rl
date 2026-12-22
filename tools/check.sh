#!/usr/bin/env bash
# Smoke tests for a clean checkout. No robot, network service or GPU is needed.
#
#   tools/check.sh            # all steps whose tools are present
#   tools/check.sh --no-fw    # skip PlatformIO steps
#   tools/check.sh --fw-build # also compile the ESP32-C3 firmware (first run downloads the toolchain)
#
# Expects the environments from docs/QUICKSTART.md: .venv-sim (env/requirements-sim.txt) and
# robot/.venv (robot/requirements.lock). Each step prints PASS/FAIL/SKIP; exit status 1 if any step failed.
set -u
unset PYTHONPATH   # a sourced ROS environment would add its own Python packages to the tests
cd "$(dirname "$0")/.."
ROOT=$PWD
SIM=${SIM_PY:-$ROOT/.venv-sim/bin/python}
ROB=${ROBOT_PY:-$ROOT/robot/.venv/bin/python}
FW=1; FWBUILD=0
for a in "$@"; do
  case $a in --no-fw) FW=0 ;; --fw-build) FWBUILD=1 ;; *) echo "unknown option $a"; exit 2 ;; esac
done
TMP=$(mktemp -d "${TMPDIR:-/tmp}/standup-check.XXXXXX")
trap 'rm -rf "$TMP"' EXIT
FAILED=0
step() {  # step NAME CMD...
  local name=$1; shift
  local t0=$SECONDS
  if "$@" >"$TMP/$name.log" 2>&1; then
    echo "PASS  $name ($((SECONDS - t0)) s)"
  else
    echo "FAIL  $name ($((SECONDS - t0)) s), last lines:"; tail -n 15 "$TMP/$name.log" | sed 's/^/      /'
    FAILED=1
  fi
}
skip() { echo "SKIP  $1: $2"; }

# 1. Checksums of release artifacts, model copies and records (standard library only).
step checksums python3 -I tools/verify_artifacts.py

# 2. Firmware host unit tests (C++ core) and optional ESP32-C3 build.
if [ $FW = 1 ] && command -v pio >/dev/null; then
  step firmware_native bash -c "cd firmware && pio test -e native"
  [ $FWBUILD = 1 ] && step firmware_build bash -c "cd firmware && pio run -e c3"
else
  skip firmware "pio not found or --no-fw"
fi

# 3. Host tools unit tests.
if [ -x "$ROB" ]; then step robot_tests "$ROB" -m pytest -q robot/tests; else skip robot_tests "no $ROB"; fi

if [ -x "$SIM" ]; then
  # 4. Policy export reproduces the deployed Q8 SPOL content.
  step export_check "$SIM" -I tools/verify_artifacts.py --export
  # 5. Pretrained policy, short closed-loop CPU evaluation on the full-hull reference model.
  step policy_eval bash -c "'$SIM' -I src/evaluate.py --root '$ROOT' --ckpt export/ft4_s0/actor_only.pt \
      --episodes 10 --sets nominal,on_side,upside_down --workers 3 --out '$TMP/eval' && \
      '$SIM' -I -c \"import json,sys; s=json.load(open('$TMP/eval/heldout_cpu.json'))['summary']; \
r={k: v['success_rate'] for k, v in s.items()}; print(r); sys.exit(0 if min(r.values()) >= 0.9 else 1)\""
  # 6. Native stepper parity, scripted baseline, hardware start faces, servo identification tools; result tables.
  step sim_tests "$SIM" -m pytest -q tests
  step result_tables "$SIM" -I src/baseline/report.py --check
  # 7. Figures regenerate from the raw records and the generated text/data checks match the committed ones.
  step figures bash -c "'$SIM' -I analysis/make_figures.py --root . --out '$TMP/fig' && \
      cmp docs/figures/FIGURES.md '$TMP/fig/FIGURES.md' && cmp docs/figures/data_checks.json '$TMP/fig/data_checks.json'"
else
  skip sim "no $SIM (see docs/QUICKSTART.md)"
fi

[ $FAILED = 0 ] && echo "check: all run steps passed" || echo "check: FAILURES above"
exit $FAILED

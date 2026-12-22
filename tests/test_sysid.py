"""Servo identification tools on synthetic data: recovery, refusal, log round trip, session limits, sketch syntax."""
import json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/sysid"))
from bench import NAMES, measure, simulate, test_segments as bench_segments  # noqa: E402
from fit_servo import fit, load  # noqa: E402
from make_sequence import MAX_TORQUE, US_MAX, US_MIN, session  # noqa: E402

TRUE = np.array([662, 1500, 7.2, 0.8, 0.17, 550, 4e-5, 0.008, 22.0])


def write_log(d, seg, ang):
    raw = np.round((ang + np.radians(200)) * 4096 / (2 * np.pi)).astype(int) % 4096
    with open(d / "log.csv", "w") as f:
        f.write("segment,t_us,cmd_us,angle_raw,supply_mv,current_ma\n")
        for s in range(len(seg)):
            f.writelines(f"{s},{k * 1000 + 7},{seg.cmd_us[s, k]:.0f},{raw[s, k]},5000,100\n" for k in range(raw.shape[1]))
    (d / "log.json").write_text(json.dumps(dict(encoder_zero_raw=200 * 4096 / 360, encoder_sign=1, lever_m=seg.lever_m,
        lever_inertia_kgm2=seg.lever_inertia, lever_mgl_nm=seg.lever_mgl, segment_mass_kg={str(i): m for i, m in enumerate(seg.mass_kg)})))


def test_recovers_known_parameters_through_the_log_format(tmp_path):
    rng = np.random.default_rng(0)
    seg = bench_segments(rng); seg.cmd_us = np.round(seg.cmd_us)
    write_log(tmp_path, seg, measure(simulate(TRUE, seg)[0], rng))
    r = fit(*load(tmp_path / "log.csv"), starts=2)["parameters"]
    tol = dict(us_per_rad=5, neutral_us=5, kp_duty=0.6, deadband_deg=0.2, peak_torque=0.005, no_load_speed_deg=15, armature=8e-6,
               frictionloss=0.002, latency_ms=1.0)
    for n, t in zip(NAMES, TRUE):
        assert r[n]["identified"] and abs(r[n]["value"] - t) < tol[n], (n, r[n], t)


def test_refuses_what_unloaded_data_cannot_separate():
    rng = np.random.default_rng(1)
    seg = bench_segments(rng, masses=(0.0,), repeats=3); seg.lever_inertia = seg.lever_mgl = 0.0
    r = fit(seg, measure(simulate(TRUE, seg)[0], rng, repeat_deg=0.2), starts=2)["parameters"]
    for n in ("peak_torque", "armature", "frictionloss"):
        assert not r[n]["identified"] and "value" not in r[n]


def test_sessions_are_randomized_and_inside_the_limits():
    a, b = session(1), session(2)
    key = lambda s: [(x["supply_v"], x["mass_kg"]) for x in s]
    assert sorted(key(a)) == sorted(key(b)) and key(a) != key(b) and key(a) == key(session(1))
    f = np.array([x["frames_us"] for x in a])
    assert f.min() >= US_MIN and f.max() <= US_MAX
    with pytest.raises(ValueError):
        session(1, masses=(0.0, 1.05 * MAX_TORQUE / (9.81 * 0.10)))


@pytest.mark.skipif(shutil.which("g++") is None, reason="no g++")
def test_bench_sketch_parses(tmp_path):
    """Syntax and types only, against stub headers. The sketch has not been built for or run on a board."""
    (tmp_path / "Wire.h").write_text("")
    (tmp_path / "Arduino.h").write_text("""#pragma once
#include <algorithm>
#include <cstdint>
using std::max;
struct S { void begin(int); int read(); void println(const char*); void printf(const char*, ...) __attribute__((format(printf,2,3))); };
struct W { void beginTransmission(int); void write(int); int endTransmission(bool); int requestFrom(int, int); int read(); void begin(int, int, int); };
extern S Serial; extern W Wire;
struct rmt_data_t { uint32_t duration0:15, level0:1, duration1:15, level1:1; };
enum { RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1 };
bool rmtInit(int, int, int, uint32_t); bool rmtWriteAsync(int, rmt_data_t*, size_t);
uint32_t micros(); void delay(int); int analogRead(int);
""")
    subprocess.run([sys.executable, str(ROOT / "src/sysid/make_sequence.py"), "--unit", "T", "--seed", "3", "--out", str(tmp_path)], check=True)
    r = subprocess.run(["g++", "-std=gnu++17", "-Wall", "-Werror", "-fsyntax-only", "-I", str(tmp_path), "-x", "c++",
                        str(ROOT / "tools/servo_bench/servo_bench.ino")], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr

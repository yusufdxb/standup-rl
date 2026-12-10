"""Hardware-in-the-loop tests against the physical ESP32-C3 (mock IMU/servo backends, no actuators).

    STANDUP_HOST=standup.local robot/.venv/bin/python -m pytest -v robot/hil
These reconfigure the robot into mock mode and reboot it several times.
"""
import json
import time
import urllib.request

import numpy as np
import pytest

from standup_robot.client import Robot, RobotError, decode_log
from standup_robot.policy_format import random_policy

from standup_robot.hil_common import MOCK_CFG


@pytest.fixture(scope="module")
def r():
    rb = Robot()
    rb.disarm()
    st = rb.status()
    res = rb.set_config(MOCK_CFG)
    if res["reboot_required"] or not st["sim"]:
        rb.reboot()
        rb.wait_rebooted(st["sys"]["uptime_s"])
    rb.inject("none")
    rb.clear_faults()
    return rb


def wait_state(r, pred, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        t = r.telemetry()
        if pred(t):
            return t
        time.sleep(0.05)
    raise AssertionError(f"timeout; last {t['state']} faults={t['faults']}")


def reset(r):
    r.stop_heartbeat()
    r.disarm()
    r.inject("none")
    time.sleep(0.3)
    r.clear_faults()


def test_mock_mode_and_versions(r):
    s = r.status()
    assert s["sim"] and s["state"] == "DISARMED" and s["fw"]["contract_id"] == 2
    assert s["hw"]["servo_physical"] is False and s["hw"]["imu_physical"] is False
    assert s["hw"]["servo_feedback"] is False


def test_auth_required_but_disarm_is_open(r):
    anon = Robot(r.host, token="wrong")
    for call in (anon.arm, anon.start, lambda: anon.set_config({"control_hz": 50}), anon.reboot,
                 lambda: anon.upload_policy(b"x")):
        with pytest.raises(RobotError, match="401"):
            call()
    assert anon.disarm()["ok"]


def test_config_validation(r):
    with pytest.raises(RobotError, match="mock IMU cannot drive physical"):
        r.set_config({"servo_backend": "pwm"})
    with pytest.raises(RobotError, match="USB"):
        r.set_config({"i2c_sda": 18})
    with pytest.raises(RobotError, match="flash"):
        r.set_config({"servo": [{"pin": 12}]})
    with pytest.raises(RobotError, match="control_hz"):
        r.set_config({"control_hz": 33})
    assert r.config()["servo_backend"] == "mock"


def test_arm_needs_valid_nonce(r):
    r._post("/api/arm")
    with pytest.raises(RobotError, match="nonce"):
        r._post("/api/arm/confirm", {"nonce": 12345})
    assert r.telemetry()["state"] == "DISARMED"


def test_policy_upload_rollback_and_rejection(r):
    a = random_policy((64, 64), seed=1, name="hil-A").to_bytes()
    b = random_policy((64, 64), seed=2, name="hil-B-q8", quantized=True).to_bytes()
    from standup_robot.policy_format import sha256
    assert r.upload_policy(a)["ok"]
    assert r.upload_policy(b)["ok"]
    p = r.policy()
    assert p["active"]["sha256"] == sha256(b) and p["files"]["previous"]["sha256"] == sha256(a)
    assert p["active"]["selftest_ok"] and p["active"]["selftest_max_err"] < 1e-4
    assert r.rollback_policy()["ok"]
    assert r.policy()["active"]["sha256"] == sha256(a)
    bad = bytearray(b)
    bad[300] ^= 0xFF
    with pytest.raises(RobotError, match="CRC"):
        r.upload_policy(bytes(bad))
    wrong = random_policy((16,), seed=3, contract_id=1).to_bytes()
    with pytest.raises(RobotError, match="contract_id"):
        r.upload_policy(wrong)
    assert r.policy()["active"]["sha256"] == sha256(a)  # unchanged after rejections
    assert r.rollback_policy()["ok"]  # back to B (Q8) for the run tests


def test_start_requires_arm_and_runs_pipeline(r):
    reset(r)
    with pytest.raises(RobotError, match="ARMED_HOLD"):
        r.start()
    r.start_heartbeat()
    r.arm()
    r.start()
    frames = r.stream(4.0, heartbeat=True)
    reset(r)
    run = [f for f in frames if f["state"] == "RUNNING"]
    assert len(run) > 50
    assert all(f["obs_ok"] and f["imu_ok"] and f["sim"] for f in run)
    acts = np.array([f["act"] for f in run])
    assert np.isfinite(acts).all() and acts.std() > 0
    assert max(f["inf_us"] for f in run) < 20000
    assert all(f["faults"] == "" for f in run)


def test_comm_loss_disarms(r):
    reset(r)
    r.arm()
    t0 = time.time()
    t = wait_state(r, lambda t: t["state"] == "DISARMED", 3.0)
    assert "COMM" in t["faults"] and time.time() - t0 < 2.5
    with pytest.raises(RobotError, match="faults latched"):
        r.arm()
    reset(r)


@pytest.mark.parametrize("fault,expect", [("nan", "OBS"), ("dropout", "IMU"), ("freeze", "IMU"),
                                          ("saturate", "OBS")])
def test_sensor_faults_disarm(r, fault, expect):
    reset(r)
    r.start_heartbeat()
    r.arm()
    r.start()
    time.sleep(0.5)
    r.inject(fault)
    t = wait_state(r, lambda t: t["state"] == "DISARMED", 3.0)
    assert expect in t["faults"], t["faults"]
    if expect == "IMU":  # cause still active -> clear refused
        with pytest.raises(RobotError):
            r.clear_faults()
    reset(r)
    assert r.telemetry()["faults"] == ""


def test_websocket_estop(r):
    import websocket
    reset(r)
    r.start_heartbeat()
    r.arm()
    ws = websocket.create_connection(f"ws://{r.host}:81/", timeout=5)
    ws.send("estop")  # no authentication needed
    ws.close()
    t = wait_state(r, lambda t: t["state"] == "DISARMED", 2.0)
    assert "ESTOP" in t["faults"]
    reset(r)


def test_ota_and_config_refused_while_armed(r):
    reset(r)
    r.start_heartbeat()
    r.arm()
    with pytest.raises(RobotError, match="armed"):
        r.ota(b"\xe9" + b"\0" * 1000)
    with pytest.raises(RobotError, match="armed"):
        r.set_config({"control_hz": 50})
    with pytest.raises(RobotError, match="armed"):
        r.upload_policy(random_policy((16,), seed=9).to_bytes())
    reset(r)


def test_deadline_monitor(r):
    reset(r)
    r.start_heartbeat()
    r.arm()
    r.inject("slow")
    t = wait_state(r, lambda t: t["state"] == "DISARMED", 5.0)
    assert "DEADLINE" in t["faults"]
    reset(r)


def test_recording_and_logs(r):
    reset(r)
    r.record_start()
    r.start_heartbeat()
    r.arm()
    r.start()
    time.sleep(3)
    reset(r)
    name = r.record_stop()["name"]
    rec = decode_log(r.download_log(name))
    assert len(rec) > 100 and (rec["state"] == 2).any() and (rec["flags"] & 4).all()  # SIM flag on every sample
    dt = np.diff(rec["t_us"].astype(np.int64)) / 1000
    assert abs(np.median(dt) - 20) < 0.5
    csv = r.download_log(name, "csv").decode()
    assert csv.startswith("t_us,state") and len(csv.splitlines()) == len(rec) + 1
    r.delete_log(name)


def test_watchdog_reboot_recovers_disarmed(r):
    reset(r)
    r.start_heartbeat()
    r.arm()
    up = r.status()["sys"]["uptime_s"]
    try:
        r.inject("hang")
    except Exception:
        pass
    r.stop_heartbeat()
    s = r.wait_rebooted(up, timeout=60)
    assert s["state"] == "DISARMED"
    assert s["sys"]["reset_reason"] in (4, 5, 6, 7)  # panic / int wdt / task wdt / wdt
    assert "RESET" in s["faults"]
    assert r.status()["policy"]["loaded"]  # policy restored from flash
    r.clear_faults()
    assert r.status()["faults"] == ""


# ---------------------------------------------------------------------------------------------
# NOT YET RUN ON THE BOARD (added 2026-12-05 with SHADOW mode, self-righting supervision and
# fault_response). Run them with the rest of this file once the new firmware is flashed:
#     STANDUP_HOST=... robot/.venv/bin/python -m pytest -v robot/hil -k "shadow or fault_response"
# ---------------------------------------------------------------------------------------------

def test_shadow_mode_runs_pipeline_without_pwm(r):
    reset(r)
    res = r.shadow()
    assert res["ok"], res
    frames = r.stream(3.0)  # no heartbeat needed: comm-loss watchdog does not apply in SHADOW
    sh = [f for f in frames if f["state"] == "SHADOW"]
    assert len(sh) > 30
    assert all(f["mode"] == "SHADOW_INFERENCE" for f in sh)
    assert all(f["pwm_on"] is False for f in sh)          # outputs never attached
    assert all(f["shadow_refused"] == 0 for f in sh)      # no write was even attempted
    acts = np.array([f["act"] for f in sh])
    us = np.array([f["us_cmd"] for f in sh], dtype=float)
    assert np.isfinite(acts).all() and np.isfinite(us).all()  # would-be pulses reported
    assert all(f["pol_id"] and f["inf_mean"] > 0 for f in sh)
    # Arming, OTA and config are refused while in SHADOW; stop returns to DISARMED.
    with pytest.raises(RobotError, match="409"):
        r.set_config({"telemetry_hz": 20})
    r.stop()
    wait_state(r, lambda t: t["state"] == "DISARMED" and t["mode"] == "DISARMED")
    reset(r)


def test_shadow_exits_on_fault_and_disarm(r):
    reset(r)
    assert r.shadow()["ok"]
    r.inject("nan")
    t = wait_state(r, lambda t: t["state"] == "DISARMED", 3.0)
    assert "OBS" in t["faults"] and t["mode"] == "FAULT" and t["pwm_on"] is False
    reset(r)
    assert r.shadow()["ok"]
    r.disarm()
    wait_state(r, lambda t: t["state"] == "DISARMED")
    reset(r)


@pytest.mark.parametrize("resp", ["limp", "hold"])
def test_fault_response(r, resp):
    reset(r)
    r.set_config({"fault_response": resp})
    try:
        r.start_heartbeat()
        r.arm()
        r.start()
        wait_state(r, lambda t: t["state"] == "RUNNING")
        r.inject("nan")  # OBS fault
        t = wait_state(r, lambda t: t["state"] == "DISARMED", 3.0)
        assert "OBS" in t["faults"]
        if resp == "hold":
            assert t["holding"] and t["pwm_on"]
            with pytest.raises(RobotError, match="DISARM first"):
                r.clear_faults()
            r.disarm()  # explicit DISARM always releases the hold (limp)
            t = wait_state(r, lambda t: not t["holding"])
        assert t["pwm_on"] is False and t["holding"] is False
    finally:
        reset(r)
        r.set_config({"fault_response": "limp"})

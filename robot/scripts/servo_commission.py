"""Guided servo commissioning for the Standup C3 R3d: pin check, centering, horn mounting, neutral trim.

Uses the existing firmware SERVO_CALIBRATION state (arm_calib + /api/servo/jog): pulses are clamped to
calib_min_us..calib_max_us and slewed at calib_rate_us_s by the firmware, a heartbeat keeps the comm-loss
watchdog fed, and the robot is DISARMED on exit, Ctrl-C or any error. In CALIB both PWM channels output
their neutral pulse, so commission one servo at a time with ONLY that servo's connector plugged in.

  servo_commission.py check                      pins/backend vs the wiring design; no changes
  servo_commission.py prepare [--apply]          set servo_backend=pwm, pins 4/3, neutral 1500 (reboots, PWM stays off)
  servo_commission.py [--gateway SSH_HOST] --host IP session --ctrl F [--max-s N]
                                                 CALIB session driven by ctrl-file lines (`jog I US`, `disarm`);
                                                 --gateway runs it on a host with a steadier link, same interface
  servo_commission.py center lower|upper         power one servo, hold neutral, mount the horn, trim and save neutral_us

CAD zero (src/build_model.py, docs/ASSUMPTIONS.md): j_lower (servo[0], axis chassis +X): middle link straight up
from the chassis; j_upper (servo[1], axis middle-link +Y): arm straight up along the middle link. The policy
assumes 1500 us = joint zero with +-90 deg travel (src/standup/config.py CMD_LIMIT).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from standup_robot.client import Robot  # noqa: E402

WIRING = {"servo0_pin": 4, "servo1_pin": 3, "i2c_sda": 6, "i2c_scl": 7}   # docs/robot/WIRING_TEMPLATE.md
NAMES = {"lower": 0, "upper": 1}
ZERO = {0: "the middle link stands straight up from the chassis (lower joint, rotates about chassis +X)",
        1: "the arm points straight up, in line with the middle link (upper joint, rotates about middle-link +Y)"}


def check(r: Robot):
    s, c = r.status(), r.config()
    have = {"servo0_pin": c["servo"][0]["pin"], "servo1_pin": c["servo"][1]["pin"],
            "i2c_sda": c["i2c_sda"], "i2c_scl": c["i2c_scl"]}
    for k, want in WIRING.items():
        print(f"{k:11s} config {have[k]:>3}  wiring design {want:>3}  {'OK' if have[k] == want else 'DIFFERENT'}")
    print(f"backend imu={c['imu_backend']} servo={c['servo_backend']}  state={s['state']} faults={s['faults']!r}  "
          f"pwm_on={r.telemetry()['pwm_on']}  hw_checklist_ack={c.get('hw_checklist_ack')}")
    for i, sv in enumerate(c["servo"]):
        print(f"servo[{i}] neutral_us={sv['neutral_us']} dir={sv['dir']} us_per_rad={sv['us_per_rad']} "
              f"limits {sv['min_rad']}..{sv['max_rad']} rad calibrated={sv['calibrated']}")
    print(f"calib jog window {c['calib_min_us']}..{c['calib_max_us']} us at {c['calib_rate_us_s']} us/s")
    return s, c


def prepare(r: Robot, apply: bool):
    s, c = check(r)
    patch = {"servo_backend": "pwm", "servo": [{"pin": WIRING["servo0_pin"], "neutral_us": 1500},
                                               {"pin": WIRING["servo1_pin"], "neutral_us": 1500}]}
    print(f"\npatch: {patch}")
    if not apply:
        print("dry run; pass --apply to write it")
        return
    if s["state"] != "DISARMED":
        raise SystemExit("not DISARMED")
    res = r.set_config(patch)
    if not res.get("ok"):
        raise SystemExit(f"refused: {res}")
    up = r.status()["sys"]["uptime_s"]
    r.reboot()
    r.wait_rebooted(up)
    print("\nafter reboot:")
    s, _ = check(r)
    if s["state"] != "DISARMED" or r.telemetry()["pwm_on"]:
        raise SystemExit("ABORT: expected DISARMED with PWM off")


def center(r: Robot, name: str):
    i = NAMES[name]
    s, c = check(r)
    if c["servo_backend"] != "pwm" or c["servo"][i]["pin"] != WIRING[f"servo{i}_pin"]:
        raise SystemExit("run `prepare --apply` first")
    if s["state"] != "DISARMED" or s["faults"]:
        raise SystemExit(f"need DISARMED without faults (state {s['state']}, faults {s['faults']!r})")
    other = 1 - i
    print(f"\nCommissioning servo[{i}] ({name}) on GPIO{c['servo'][i]['pin']}.")
    print(f"  1. Unplug servo[{other}] ({[k for k, v in NAMES.items() if v == other][0]}); plug in only {name}.")
    print("  2. Remove the horn (or leave the linkage free). Servo power on. Hand on the power switch.")
    if input("Type 'go' when ready (anything else aborts): ").strip() != "go":
        return
    us = float(c["servo"][i]["neutral_us"])
    lo, hi = c["calib_min_us"], c["calib_max_us"]
    try:
        r.arm(calib=True)
        r.start_heartbeat()
        r.jog(i, us)
        print(f"\nCALIB armed: servo[{i}] holds {us:.0f} us (neutral). The other channel outputs its neutral too.")
        print(f"Mount the horn so that {ZERO[i]}. Pick the spline tooth closest to that, screw it down.")
        print(f"Trim: '+'/'-' = 5 us, '++'/'--' = 20 us, a number = absolute us ({lo}..{hi}), "
              "'s' = save this as neutral and exit, 'q' = exit without saving. Disarms on exit.")
        while True:
            t = r.telemetry()
            if t["state"] != "CALIB":
                raise SystemExit(f"left CALIB (state {t['state']}, faults {t['faults']!r}); disarmed by firmware")
            cmd = input(f"[{us:.0f} us] > ").strip()
            step = {"+": 5, "-": -5, "++": 20, "--": -20}.get(cmd)
            if step is not None:
                us += step
            elif cmd == "s":
                break
            elif cmd == "q":
                return
            else:
                try:
                    v = float(cmd)
                except ValueError:
                    continue
                if abs(v - us) > 50:
                    print("refused: step larger than 50 us; move in smaller steps")
                    continue
                us = v
            us = min(max(us, lo), hi)
            print(r.jog(i, us).get("msg", ""))
    finally:
        r.disarm()
        r.stop_heartbeat()
        print(f"DISARMED. pwm_on={r.telemetry()['pwm_on']}")
    servo = [{}, {}]
    servo[i] = {"neutral_us": round(us)}
    res = r.set_config({"servo": servo})
    print(f"saved servo[{i}].neutral_us={round(us)}: ok={res.get('ok')} "
          f"(read back {r.config()['servo'][i]['neutral_us']})")


def session(r: Robot, ctrl: Path, max_s: float):
    """Unattended CALIB session driven by a control file (one command per line: `jog I US` or `disarm`).
    Monitors state, faults, reboots (t_ms going backwards), IMU errors, overruns and loop rate; prints a
    line per event and a summary every 2 s. Disarms on exit, any anomaly, or after max_s."""
    import signal
    import time

    def _stop(*_):  # SIGTERM/SIGHUP (gateway link lost, kill) -> run the finally below, which disarms
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGHUP, _stop)
    s = r.status()
    if s["state"] != "DISARMED" or s["faults"]:
        raise SystemExit(f"need DISARMED without faults (state {s['state']}, faults {s['faults']!r})")
    boots0 = s["sys"]["reset_history"]["boots"]
    ctrl.unlink(missing_ok=True)
    t0 = time.time()
    first = r.telemetry()
    last_t, err0, ovr0 = first["t_ms"], first["imu_err"], first["overruns"]
    hz_min, last_sum = 99.0, 0.0
    log = lambda m: print(f"{time.time() - t0:7.1f}s {m}", flush=True)
    import json as _json
    import threading
    import websocket
    hb_stop = threading.Event()
    last = {"t": first}
    # Heartbeat over one persistent WebSocket (no per-request TCP setup, which can stall > 1 s on
    # Wi-Fi); the same socket carries telemetry, so the session needs no HTTP polling.
    ws = websocket.create_connection(f"ws://{r.host}:81/", timeout=0.2)
    ws.send('{"auth":"' + r.token + '"}')

    def hb():
        nxt = 0.0
        while not hb_stop.is_set():
            if time.time() >= nxt:
                try:
                    ws.send("hb")
                except Exception:
                    pass
                nxt = time.time() + 0.1
            try:
                m = _json.loads(ws.recv())
                if m.get("type") == "t":
                    last["t"] = m
                elif m.get("type") == "auth" and not m.get("ok"):
                    print("WS auth refused", flush=True)
            except Exception:
                pass
    threading.Thread(target=hb, daemon=True).start()
    time.sleep(0.3)
    r.telemetry = lambda: last["t"]  # session reads WS telemetry from here on
    try:
        r.arm(calib=True)
        t_arm = time.time()
        while last["t"]["state"] != "CALIB" and time.time() - t_arm < 1.0:
            time.sleep(0.02)   # wait for the first WS frame after arming
        log(f"CALIB armed (boots={boots0}); both channels at neutral {[sv['neutral_us'] for sv in r.config()['servo']]} us")
        while time.time() - t0 < max_s:
            t = r.telemetry()
            if t["t_ms"] < last_t:
                log("ABORT: ESP32 rebooted during session"); break
            last_t = t["t_ms"]
            if t["state"] != "CALIB" or t["faults"]:
                log(f"ABORT: state {t['state']} faults {t['faults']!r} comm_age={t.get('comm_age')} ms"); break
            if t["imu_err"] != err0 or not t["imu_ok"]:
                log(f"WARN imu_err {err0}->{t['imu_err']} imu_ok={t['imu_ok']} reason={t['imu_reason']}"); err0 = t["imu_err"]
            if t["overruns"] != ovr0:
                log(f"WARN overruns {ovr0}->{t['overruns']} exec_max={t['exec_max']}us"); ovr0 = t["overruns"]
            hz_min = min(hz_min, t["loop_hz"])
            if ctrl.exists():
                lines = ctrl.read_text().splitlines(); ctrl.unlink()
                stop = False
                for ln in lines:
                    p = ln.split()
                    if p[:1] == ["disarm"]:
                        stop = True
                    elif len(p) == 3 and p[0] == "jog" and p[1] in ("0", "1"):
                        log(f"jog servo[{p[1]}] -> {float(p[2]):.0f} us: {r.jog(int(p[1]), float(p[2])).get('msg', '')}")
                if stop:
                    log("disarm requested"); break
            if time.time() - last_sum > 2:
                log(f"us_cmd={t['us_cmd']} loop_hz={t['loop_hz']} imu_err={t['imu_err']} overruns={t['overruns']} "
                    f"heap={t['heap']} rssi={t['rssi']} pwm_on={t['pwm_on']}")
                last_sum = time.time()
            time.sleep(0.2)
        else:
            log(f"time limit {max_s:.0f} s reached")
    finally:
        try:
            r.disarm()
        finally:
            hb_stop.set()
            time.sleep(0.3)
            ws.close()
            del r.telemetry
        time.sleep(0.5)
        s = r.status()
        log(f"DISARMED: state={s['state']} pwm_on={r.telemetry()['pwm_on']} faults={s['faults']!r} "
            f"boots {boots0}->{s['sys']['reset_history']['boots']} min loop_hz={hz_min}")


GATEWAY_REMOTE = r"""read -r STANDUP_TOKEN; export STANDUP_TOKEN; exec 3<&0; cd "$1" || exit 2
test -x .venv/bin/python || { echo "gateway: no $1/.venv (needs numpy, websocket-client)"; exit 2; }
case $3 in /*) C=$3;; *) C=$HOME/$3;; esac  # ctrl path is relative to ~, like the forwarder's
.venv/bin/python -u robot/scripts/servo_commission.py --host "$2" session --ctrl "$C" --max-s "$4" &
P=$!
( cat <&3 >/dev/null; kill -TERM $P 2>/dev/null ) &  # ssh stdin EOF = link lost
W=$!
wait $P; rc=$?
pkill -P $W 2>/dev/null; kill $W 2>/dev/null
exit $rc"""


def session_via_gateway(gw: str, gw_dir: str, host: str, ctrl: Path, max_s: float):
    """Run `session` on a gateway machine (better Wi-Fi link to the robot) with the same ctrl-file interface.
    The mode is fixed for the whole session; there is no fallback or switch while armed. The token goes over
    ssh stdin as STANDUP_TOKEN and is not stored on the gateway. If the ssh link drops, the remote session
    gets SIGTERM and disarms; the firmware comm-loss watchdog (heartbeat stops) remains the backstop."""
    import shlex
    import subprocess
    import threading
    import time
    from standup_robot.client import load_token
    if not host:
        raise SystemExit("--gateway needs an explicit --host <robot ip>")
    ssh = ["ssh", "-o", "BatchMode=yes", "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=3", gw]
    src = str(ROOT / "robot") + "/"
    subprocess.run(["rsync", "-a", "--delete", "--exclude", ".venv", "--exclude", "__pycache__", "-e",
                    " ".join(ssh[:-1]), src, f"{gw}:{gw_dir}/robot/"], check=True)
    rctrl = f"{gw_dir}/scratch/session.ctrl"
    args = " ".join(shlex.quote(x) for x in (gw_dir, host, rctrl, str(max_s)))
    proc = subprocess.Popen(ssh + [f"bash -c {shlex.quote(GATEWAY_REMOTE)} _ {args}"],
                            stdin=subprocess.PIPE, text=True)
    proc.stdin.write(load_token() + "\n"); proc.stdin.flush()
    ctrl.unlink(missing_ok=True)

    def forward():
        while proc.poll() is None:
            if ctrl.exists():
                lines = ctrl.read_text(); ctrl.unlink()
                subprocess.run(ssh + [f"mkdir -p {shlex.quote(gw_dir)}/scratch && cat >> {shlex.quote(rctrl)}"],
                               input=lines, text=True)
            time.sleep(0.1)
    threading.Thread(target=forward, daemon=True).start()
    try:
        rc = proc.wait()
    except KeyboardInterrupt:
        subprocess.run(ssh + [f"echo disarm >> {shlex.quote(rctrl)}"])
        rc = proc.wait()
    finally:
        proc.stdin.close()
    raise SystemExit(rc)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=None)
    ap.add_argument("--gateway", default=None,
                    help="session only: run it on this ssh host (e.g. a Linux workstation) instead of locally; chosen before arming")
    ap.add_argument("--gateway-dir", default="Projects/standup-rl", help="repo dir on the gateway (relative to ~)")
    sp = ap.add_subparsers(dest="cmd", required=True)
    sp.add_parser("check")
    p = sp.add_parser("prepare"); p.add_argument("--apply", action="store_true")
    p = sp.add_parser("center"); p.add_argument("servo", choices=list(NAMES))
    p = sp.add_parser("session"); p.add_argument("--ctrl", required=True, type=Path)
    p.add_argument("--max-s", type=float, default=600)
    a = ap.parse_args()
    if a.gateway:
        if a.cmd != "session":
            raise SystemExit("--gateway applies to `session` only")
        return session_via_gateway(a.gateway, a.gateway_dir, a.host, a.ctrl, a.max_s)
    r = Robot(a.host)
    if a.cmd == "check":
        check(r)
    elif a.cmd == "prepare":
        prepare(r, a.apply)
    elif a.cmd == "session":
        session(r, a.ctrl, a.max_s)
    else:
        center(r, a.servo)


if __name__ == "__main__":
    main()

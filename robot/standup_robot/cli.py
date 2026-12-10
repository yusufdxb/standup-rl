"""standup: command line for the Standup C3 R3d robot.

  standup status                       firmware/policy versions, readiness, network
  standup deploy-policy p.spol         verify locally, upload, check the robot's self-test and hash
  standup policy | rollback-policy | validate-policy SHA
  standup ota firmware.bin             authenticated HTTP OTA, waits for reboot, checks version
  standup ota-rollback
  standup arm [--calib] | disarm | start | stop | clear-faults
  standup experiment --seconds 10      record + run the active policy, download the log (needs authorization)
  standup logs | pull-log NAME [-o out.bin|.csv]
  standup bench [--iters N]
  standup compare robot.bin sim.npz
  standup replay-check ep0.npz [--steps N]   mock-IMU replay through SHADOW, compare with the recording
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from . import compare as cmp
from .client import Robot, RobotError
from .policy_format import read, sha256


def pj(x):
    print(json.dumps(x, indent=2))


def deploy_policy(r: Robot, path: Path):
    blob = path.read_bytes()
    p, tin, tout = read(blob)  # local integrity + format check
    for o, e in zip(tin, tout):
        if abs(p.infer(o) - e).max() > 1e-5:
            raise RobotError("embedded test vectors do not match local reference inference")
    sha = sha256(blob)
    res = r.upload_policy(blob)
    active = r.policy()["active"]
    if active.get("sha256") != sha:
        raise RobotError(f"robot reports sha {active.get('sha256')} != uploaded {sha}")
    return {"upload": res, "sha256": sha, "selftest_max_err": active["selftest_max_err"],
            "selftest_n": active["selftest_n"], "validated": active["validated"]}


def ota(r: Robot, path: Path):
    blob = path.read_bytes()
    before = r.status()
    res = r.ota(blob)
    after = r.wait_rebooted(before["sys"]["uptime_s"])
    return {"upload": res, "before": before["fw"]["running"], "after": after["fw"]["running"],
            "other_slot": after["fw"]["other"]}


def experiment(r: Robot, seconds: float, out: Path | None):
    st = r.status()
    if not st["sim"]:
        ans = input("Robot is NOT in simulation mode: physical actuators will move. Type 'yes' to continue: ")
        if ans.strip() != "yes":
            raise SystemExit("aborted")
    r.start_heartbeat()
    try:
        r.record_start()
        r.arm()
        r.start()
        time.sleep(seconds)
    finally:
        r.disarm()
        r.stop_heartbeat()
    name = r.record_stop()["name"]
    blob = r.download_log(name)
    out = out or Path(name)
    out.write_bytes(blob)
    return {"log": str(out), "bytes": len(blob), "status": r.status()["state"]}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", help="IP or name (default STANDUP_HOST or standup.local)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for c in ["status", "telemetry", "config", "policy", "rollback-policy", "ota-rollback", "disarm", "start",
              "stop", "clear-faults", "logs", "reboot", "record-start", "record-stop"]:
        sub.add_parser(c)
    sub.add_parser("deploy-policy").add_argument("file", type=Path)
    sub.add_parser("validate-policy").add_argument("sha256")
    sub.add_parser("ota").add_argument("file", type=Path)
    sub.add_parser("set-config").add_argument("json")
    sub.add_parser("arm").add_argument("--calib", action="store_true")
    e = sub.add_parser("experiment")
    e.add_argument("--seconds", type=float, default=10)
    e.add_argument("-o", "--out", type=Path)
    pl = sub.add_parser("pull-log")
    pl.add_argument("name")
    pl.add_argument("-o", "--out", type=Path)
    sub.add_parser("bench").add_argument("--iters", type=int, default=200)
    c = sub.add_parser("compare")
    c.add_argument("robot_log")
    c.add_argument("sim")
    rc = sub.add_parser("replay-check")
    rc.add_argument("episode", type=Path)
    rc.add_argument("--steps", type=int)
    rc.add_argument("--keep-replay", action="store_true")
    rc.add_argument("--log-out", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "compare":
        return cmp.main([a.robot_log, a.sim])
    r = Robot(a.host)
    try:
        simple = {"status": r.status, "telemetry": r.telemetry, "config": r.config, "policy": r.policy,
                  "rollback-policy": r.rollback_policy, "ota-rollback": r.ota_rollback, "disarm": r.disarm,
                  "start": r.start, "stop": r.stop, "clear-faults": r.clear_faults, "logs": r.logs,
                  "reboot": r.reboot, "record-start": r.record_start, "record-stop": r.record_stop}
        if a.cmd in simple:
            pj(simple[a.cmd]())
        elif a.cmd == "deploy-policy":
            pj(deploy_policy(r, a.file))
        elif a.cmd == "validate-policy":
            pj(r.validate_policy(a.sha256))
        elif a.cmd == "ota":
            pj(ota(r, a.file))
        elif a.cmd == "set-config":
            pj(r.set_config(json.loads(a.json)))
        elif a.cmd == "arm":
            pj(r.arm(a.calib))
        elif a.cmd == "experiment":
            pj(experiment(r, a.seconds, a.out))
        elif a.cmd == "pull-log":
            fmt = "csv" if a.out and a.out.suffix == ".csv" else "bin"
            out = a.out or Path(a.name)
            out.write_bytes(r.download_log(a.name, fmt))
            print(out)
        elif a.cmd == "bench":
            pj(r.bench(a.iters))
        elif a.cmd == "replay-check":
            from . import replay
            pj(replay.run_on_robot(r, replay.load_episode(a.episode, a.steps), a.keep_replay, a.log_out))
    except RobotError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

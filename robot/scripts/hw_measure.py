"""Guided hardware measurement recorder for the Standup C3 R3d (no robot motion is commanded by this tool).

Records operator measurements into one JSON file, compares them with the simulation model
(model/rl/mass_properties.json, src/standup/config.py) and lists what is still missing.

  python3 robot/scripts/hw_measure.py mass      [--file docs/measurements/hw_measurements.json]
  python3 robot/scripts/hw_measure.py com
  python3 robot/scripts/hw_measure.py servo     (speed from slow-motion video frame counts)
  python3 robot/scripts/hw_measure.py travel    (calibrated pulse widths at the mechanical/safe limits)
  python3 robot/scripts/hw_measure.py backlash  (play at the horn, dial or video)
  python3 robot/scripts/hw_measure.py supply    (multimeter / scope readings)
  python3 robot/scripts/hw_measure.py report

Instruments: 0.1 g scale (mass), knife edge or thin rod + ruler (CoM), phone slow-motion video >= 240 fps
(servo speed, latency), protractor or printed angle gauge (travel, backlash), multimeter (static supply),
oscilloscope or logging INA219 (supply sag under stall). Every value is entered by a person: nothing here
is measured automatically, so the JSON records who entered it and when.
Servo motion during `servo`, `travel` and `backlash` is commanded from the dashboard SERVO_CALIBRATION jog,
under the owner's explicit approval and the procedure in docs/HARDWARE_QUALIFICATION.md (stage C).
"""
from __future__ import annotations

import argparse
import getpass
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT = ROOT / "docs/measurements/hw_measurements.json"
MASS_MODEL = ROOT / "pulled/standup-rl/model/rl/mass_properties.json"
if not MASS_MODEL.exists():
    MASS_MODEL = ROOT / "baseline/frozen_20261205/model_rl/mass_properties.json"

# Simulation assumptions the measurements are checked against (src/standup/config.py, ROBUST2 ranges).
SIM = dict(total_mass_g=(90.0, 115.0), peak_torque_Nm=(0.12, 0.19), no_load_speed_deg_s=(400.0, 600.0),
           latency_ms=(10.0, 40.0), travel_deg=(60.0, 90.0), backlash_total_deg=(0.0, 4.0))


def load(p: Path) -> dict:
    return json.loads(p.read_text()) if p.exists() else {"schema": 1, "entries": {}}


def save(p: Path, d: dict):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(d, indent=1))
    print(f"saved {p}")


def ask(prompt: str, unit: str = "", allow_skip=True):
    s = input(f"{prompt}{' [' + unit + ']' if unit else ''} (blank = skip): ").strip()
    if not s and allow_skip:
        return None
    return float(s)


def stamp(d: dict, key: str, value):
    d["entries"][key] = {"value": value, "by": getpass.getuser(), "unix": int(time.time())}


def check(name, v, lo_hi):
    lo, hi = lo_hi
    flag = "inside" if lo <= v <= hi else "OUTSIDE"
    print(f"  {name}: {v:.4g} vs simulation range [{lo}, {hi}] -> {flag}")
    return flag == "inside"


def cmd_mass(d):
    model = json.loads(MASS_MODEL.read_text())
    tot = 0.0
    print("Weigh each part on a 0.1 g scale. Model values shown for reference.")
    for body, bd in model["bodies"].items():
        for c in bd["components"]:
            v = ask(f"{body}/{c['name']} (model {c['mass_g']:.1f} g, {c.get('kind', '')})", "g")
            if v is not None:
                stamp(d, f"mass/{body}/{c['name']}", v)
    v = ask("Fully assembled robot incl. horns, screws, wiring, PCB", "g")
    if v is not None:
        stamp(d, "mass/total", v)
        check("total mass g", v, SIM["total_mass_g"])
        tot = v
    return tot


def cmd_com(d):
    print("Chassis CoM (servo horns at the CAD pose, both joints 0). Balance the robot on a knife edge parallel to\n"
          "the chassis y axis and measure the edge position from the base centre along x; repeat along y.\n"
          "Model chassis+subtree CoM is in model/rl/mass_properties.json (mm, chassis frame).")
    for ax in ("x", "y"):
        v = ask(f"balance line offset along {ax} from base centre", "mm")
        if v is not None:
            stamp(d, f"com/{ax}_mm", v)
    v = ask("height of CoM (tilt-table method: tip angle where it falls, see qualification doc)", "mm")
    if v is not None:
        stamp(d, "com/z_mm", v)


def cmd_servo(d):
    print("Servo speed: film a jog step of known size (e.g. 60 deg) at >= 240 fps, count frames from command\n"
          "LED/dashboard click to motion start (latency) and from motion start to stop (travel time).")
    for j in ("lower", "upper"):
        fps = ask(f"{j}: video frame rate", "fps")
        if fps is None:
            continue
        step = ask(f"{j}: step size", "deg")
        f_lat = ask(f"{j}: frames command->motion start")
        f_mov = ask(f"{j}: frames motion start->stop")
        load_desc = input(f"{j}: load condition (e.g. horn only / arm attached, chassis clamped): ").strip()
        if None in (step, f_mov):
            continue
        speed = step / (f_mov / fps)
        stamp(d, f"servo/{j}/avg_speed_deg_s", speed)
        stamp(d, f"servo/{j}/load", load_desc)
        print(f"  average speed {speed:.0f} deg/s (no-load peak is higher than the average)")
        check("average speed deg/s (should be below no-load peak)", speed, (0.5 * SIM["no_load_speed_deg_s"][0],
                                                                              SIM["no_load_speed_deg_s"][1]))
        if f_lat is not None:
            lat = 1000 * f_lat / fps
            stamp(d, f"servo/{j}/latency_ms", lat)
            check("command latency ms (video includes Wi-Fi/dashboard delay)", lat, SIM["latency_ms"])


def cmd_travel(d):
    print("Travel: with SERVO_CALIBRATION jog in small steps (<= 20 us), record the pulse width and angle where\n"
          "the joint first touches anything (mechanical limit), then back off 5 deg for the safe limit.")
    for j in ("lower", "upper"):
        for side in ("neg", "pos"):
            us = ask(f"{j} {side}: pulse at first contact", "us")
            ang = ask(f"{j} {side}: joint angle at first contact (from CAD zero)", "deg")
            if us is not None:
                stamp(d, f"travel/{j}/{side}/contact_us", us)
            if ang is not None:
                stamp(d, f"travel/{j}/{side}/contact_deg", ang)
                check(f"{j} {side} travel deg", abs(ang) - 5, SIM["travel_deg"])
        n_us = ask(f"{j}: neutral pulse that puts the joint at the CAD pose", "us")
        if n_us is not None:
            stamp(d, f"servo/{j}/neutral_us", n_us)


def cmd_backlash(d):
    for j in ("lower", "upper"):
        v = ask(f"{j}: total play at the output (servo powered and holding, rock the link by hand)", "deg")
        if v is not None:
            stamp(d, f"backlash/{j}_total_deg", v)
            check(f"{j} backlash deg", v, SIM["backlash_total_deg"])


def cmd_supply(d):
    print("Servo rail at the servo connector, ESP32 3V3 rail. Scope or INA219 for transients (min over the event).")
    for k, unit in (("rail_idle_V", "V"), ("rail_one_stall_min_V", "V"), ("rail_both_stall_min_V", "V"),
                    ("rail_selfright_min_V", "V"), ("both_stall_current_A", "A"), ("esp32_3v3_min_V", "V")):
        v = ask(k, unit)
        if v is not None:
            stamp(d, f"supply/{k}", v)
            if k.endswith("_V") and "rail" in k and v < 4.6:
                print("  WARNING: below 4.6 V; servo torque falls roughly with voltage (simulation assumes 5 V)")
            if k == "esp32_3v3_min_V" and v < 3.0:
                print("  WARNING: ESP32-C3 brownout risk")


REQUIRED = ["mass/total", "com/x_mm", "com/y_mm", "servo/lower/neutral_us", "servo/upper/neutral_us",
            "travel/lower/neg/contact_deg", "travel/lower/pos/contact_deg", "travel/upper/neg/contact_deg",
            "travel/upper/pos/contact_deg", "servo/lower/avg_speed_deg_s", "servo/upper/avg_speed_deg_s",
            "backlash/lower_total_deg", "backlash/upper_total_deg", "supply/rail_both_stall_min_V",
            "supply/esp32_3v3_min_V"]


def cmd_report(d):
    e = d["entries"]
    have = [k for k in REQUIRED if k in e]
    print(f"{len(have)}/{len(REQUIRED)} required measurements recorded")
    for k in REQUIRED:
        print(f"  {'done   ' if k in e else 'MISSING'} {k}" + (f" = {e[k]['value']}" if k in e else ""))
    print("Not measurable with this tool (need extra instruments or a person): stall torque (spring scale +\n"
          "lever arm, chassis clamped), gear friction/back-drive torque, IMU mounting angle (precision level),\n"
          "contact restitution, floor friction of the trial surfaces (incline test).")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["mass", "com", "servo", "travel", "backlash", "supply", "report"])
    ap.add_argument("--file", type=Path, default=DEFAULT)
    a = ap.parse_args()
    d = load(a.file)
    if a.what == "report":
        return cmd_report(d)
    globals()[f"cmd_{a.what}"](d)
    save(a.file, d)


if __name__ == "__main__":
    main()

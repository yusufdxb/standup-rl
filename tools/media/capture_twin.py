#!/usr/bin/env python3
"""Screenshots of the digital-twin UI in trial-replay mode (offline, recorded data only).

    twin/.venv/bin/python tools/media/capture_twin.py C2 docs/media/twin --fall 5
    twin/.venv/bin/python tools/media/capture_twin.py J1 docs/media/twin --label J1

Starts twin/twin.py --replay-trial TRIAL on a free localhost port, opens it in the installed Google Chrome (headless,
playwright channel "chrome") at 1600x1000, device scale 2, pauses the player and renders three trial times with the
UI's own window.renderAt(t):
  fall     : FALL event + --fall-offset (default 0.10 s; supervisor has just confirmed the fall)
  recovery : FALL event + --recovery-offset (default midway to the next STOOD event; policy righting the robot)
  standing : STOOD event + 1.0 s (standing latch set)
For a fixed-pose trial without FALL events (J, L, D) the RUNNING start replaces the FALL event.
Writes <out>/<label>_<moment>.png (3200x2000 px) and prints the trial times used.
"""
import argparse
import os
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TWIN = ROOT / "twin"
from playwright.sync_api import sync_playwright  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("trial")
p.add_argument("out")
p.add_argument("--fall", type=int, default=1, help="which fall (1-based) for continuous sessions")
p.add_argument("--label", default=None)
p.add_argument("--fall-offset", type=float, default=0.10, help="s after the FALL event for the fall frame")
p.add_argument("--recovery-offset", type=float, default=None, help="s after the FALL event for the recovery frame (default: midway to STOOD)")
p.add_argument("--win", type=float, default=10.0, help="plot window (s)")
a = p.parse_args()
label = a.label or a.trial

with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
srv = subprocess.Popen([sys.executable, str(TWIN / "twin.py"), "--replay-trial", a.trial, "--port", str(port)],
                       cwd=TWIN, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
url = f"http://127.0.0.1:{port}"
try:
    for _ in range(600):
        try:
            urllib.request.urlopen(url + "/api/meta", timeout=1)
            break
        except OSError:
            if srv.poll() is not None:
                raise SystemExit(srv.stdout.read())
            time.sleep(0.2)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", headless=True, args=["--use-angle=metal", "--ignore-gpu-blocklist"])
        pg = b.new_page(viewport={"width": 1600, "height": 1000}, device_scale_factor=2)
        errors = []
        pg.on("pageerror", lambda e: errors.append(str(e)))
        pg.goto(f"{url}/?win={a.win}")
        pg.wait_for_function("window.twinReady === true", timeout=120000)
        pg.click("#play")  # pause the player so renderAt() is not overwritten
        info = pg.evaluate("window.trialInfo")
        ev = info["events"]
        falls = [e["t"] for e in ev if e["kind"] == "fall"]
        stood = [e["t"] for e in ev if e["kind"] == "stood"]
        if falls:
            t0 = falls[a.fall - 1]
        else:
            run = [e["t"] for e in ev if e["kind"] == "state" and "RUNNING" in e.get("text", "")]
            t0 = run[0] if run else 0.0
        t_st = min([t for t in stood if t > t0], default=min(t0 + 2.0, info["duration"]))
        t_rec = t0 + (a.recovery_offset if a.recovery_offset is not None else 0.5 * (t_st - t0))
        moments = {"fall": t0 + a.fall_offset, "recovery": t_rec, "standing": min(t_st + 1.0, info["duration"])}
        for name, t in moments.items():
            pg.evaluate(f"window.renderAt({t:.4f}, 1)")
            pg.wait_for_timeout(300)
            pg.evaluate(f"window.renderAt({t:.4f}, 1)")
            f = out / f"{label}_{name}.png"
            pg.screenshot(path=str(f), type="png")
            print(f"{f}: trial t = {t:.2f} s ({name})")
        b.close()
    for e in errors:
        print("page error:", e)
    sys.exit(1 if errors else 0)
finally:
    srv.terminate()

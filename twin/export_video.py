"""Headless 1080p video export of a trial replay (presentation media). Offline only: starts the twin in --replay-trial
mode on localhost and renders deterministic frames with the installed Google Chrome (playwright channel "chrome").

Usage:
  twin/.venv/bin/python twin/export_video.py TRIAL OUT.mp4 [--speed 10] [--t0 0] [--t1 END] [--fps 30] [--win 30]
TRIAL is a records/trials/<stamp> dir or a series.jsonl label (C2, J1, ...). Frames are piped to ffmpeg (libx264,
yuv420p). Without ffmpeg the PNG frames are written to OUT_frames/ and the ffmpeg command is printed.
"""
import argparse
import os
import shutil
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ.setdefault("PLAYWRIGHT_BROWSERS_PATH", str(HERE / ".venv" / "pw-browsers"))
from playwright.sync_api import sync_playwright  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("trial")
p.add_argument("out")
p.add_argument("--speed", type=float, default=1.0, help="trial seconds per video second")
p.add_argument("--t0", type=float, default=0.0)
p.add_argument("--t1", type=float, default=None)
p.add_argument("--fps", type=int, default=30)
p.add_argument("--win", type=float, default=10.0, help="plot window (s)")
p.add_argument("--crf", type=int, default=24)
a = p.parse_args()

with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
srv = subprocess.Popen([sys.executable, str(HERE / "twin.py"), "--replay-trial", a.trial, "--port", str(port)],
                       cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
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
    out.parent.mkdir(parents=True, exist_ok=True)
    ff = shutil.which("ffmpeg")
    frames_dir = out.with_name(out.stem + "_frames")
    errors = []
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", headless=True, args=["--use-angle=metal", "--ignore-gpu-blocklist"])
        pg = b.new_page(viewport={"width": 1920, "height": 1080}, device_scale_factor=1)
        pg.on("console", lambda m: m.type == "error" and errors.append(m.text))
        pg.on("pageerror", lambda e: errors.append(str(e)))
        pg.goto(f"{url}/?export=1&win={a.win}&speed={a.speed:g}")
        pg.wait_for_function("window.twinReady === true", timeout=120000)
        info = pg.evaluate("window.trialInfo")
        t1 = min(a.t1 if a.t1 is not None else info["duration"], info["duration"])
        n = int((t1 - a.t0) * a.fps / a.speed) + 1
        if ff:
            enc = subprocess.Popen([ff, "-y", "-loglevel", "error", "-f", "image2pipe", "-framerate", str(a.fps),
                                    "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", str(a.crf),
                                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
        else:
            frames_dir.mkdir(exist_ok=True)
        tstart = time.time()
        for k in range(n):
            t = a.t0 + k * a.speed / a.fps
            pg.evaluate(f"window.renderAt({t:.4f}, {a.speed:g})")
            png = pg.screenshot(type="png")
            if ff:
                enc.stdin.write(png)
            else:
                (frames_dir / f"f{k:05d}.png").write_bytes(png)
            if k % 150 == 0:
                print(f"frame {k}/{n} t={t:.1f} s ({time.time() - tstart:.0f} s)", flush=True)
        b.close()
    if ff:
        enc.stdin.close()
        enc.wait()
        print(f"wrote {out} ({out.stat().st_size / 1e6:.1f} MB, {n} frames, {n / a.fps:.1f} s at {a.fps} fps, "
              f"trial {a.t0:.1f}-{t1:.1f} s x{a.speed:g}); console errors: {len(errors)}")
    else:
        print(f"ffmpeg not found; frames in {frames_dir}. Encode with:\n  ffmpeg -framerate {a.fps} -i "
              f"{frames_dir}/f%05d.png -c:v libx264 -preset slow -crf {a.crf} -pix_fmt yuv420p {out}")
    for e in errors:
        print("  ", e)
    sys.exit(1 if errors else 0)
finally:
    srv.terminate()

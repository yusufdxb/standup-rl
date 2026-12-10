"""Headless screenshot of the twin UI with the installed Google Chrome (no browser download).

Usage: twin/.venv/bin/python twin/screenshot.py OUT.png [--url http://127.0.0.1:8790] [--wait 6]
Prints browser console errors; exit code 1 if any.
"""
import argparse
import os
import sys
from pathlib import Path

os.environ.setdefault("PLAYWRIGHT_BROWSERS_PATH", str(Path(__file__).resolve().parent / ".venv" / "pw-browsers"))
from playwright.sync_api import sync_playwright  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("out")
p.add_argument("--url", default="http://127.0.0.1:8790")
p.add_argument("--wait", type=float, default=6.0)
a = p.parse_args()
errors = []
with sync_playwright() as pw:
    b = pw.chromium.launch(channel="chrome", headless=True, args=["--use-angle=metal", "--ignore-gpu-blocklist"])
    pg = b.new_page(viewport={"width": 1680, "height": 945}, device_scale_factor=2)
    pg.on("console", lambda m: m.type == "error" and errors.append(m.text))
    pg.on("pageerror", lambda e: errors.append(str(e)))
    pg.goto(a.url)
    pg.wait_for_timeout(a.wait * 1000)
    pg.screenshot(path=a.out)
    b.close()
print(f"screenshot {a.out}; console errors: {len(errors)}")
for e in errors:
    print("  ", e)
sys.exit(1 if errors else 0)

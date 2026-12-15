#!/usr/bin/env python3
"""Write the twin replay's body tilt track (trial time t, tilt in deg) of a recorded trial to JSON.

    twin/.venv/bin/python tools/media/twin_tilt.py records/trials/20261210_130839 OUT.json

Uses twin/trial.py build(), the same reconstruction the twin UI replays; output {"t": [...], "tilt": [...]}.
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "twin"))
from trial import build  # noqa: E402

g = build(Path(sys.argv[1]).resolve(), cache=False)["grid"]
Path(sys.argv[2]).write_text(json.dumps({"t": g["t"], "tilt": g["tilt"]}))

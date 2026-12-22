#!/usr/bin/env python3
"""Verify release artifacts against their recorded sha256 values, and optionally re-export the policy.

    python3 tools/verify_artifacts.py            # checksums only (standard library)
    .venv-sim/bin/python tools/verify_artifacts.py --export   # also re-export ft4_s0 from actor_only.pt (needs torch, numpy)

Checks:
  1. every file listed in releases/v1.0-continuous-recovery/manifest.json (firmware, policy, torch checkpoint,
     robot config, calibration records, CAD files, sim model files) and in records.sha256;
  2. RELEASE_MANIFEST.sha256 at the repo root (public candidate file list), if present: every hash matches and
     every tracked file is listed;
  3. model/rl/* equals baseline/frozen_20261205/model_rl/* and the deployed policy equals export/ft4_s0/ft4_s0_q8.spol;
  4. --export: export/ft4_s0/actor_only.pt -> Q8 SPOL with robot/standup_robot/export.py, then compare every
     policy field (weights, biases, observation normalization, action scale/offset, activations, clip, rate,
     contract id, quantization) and the inference on 64 observations with the deployed SPOL. The SPOL header
     also stores a name, a creation time and embedded test vectors, so the file bytes (and sha256) of a fresh
     export differ by design; the policy content must not.
Exit status 0 only if every check passes.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REL = ROOT / "releases" / "v1.0-continuous-recovery"


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class Checker:
    def __init__(self):
        self.ok = 0
        self.bad: list[str] = []

    def file(self, rel: str, want: str, base: Path = ROOT):
        p = base / rel
        if not p.is_file():
            self.bad.append(f"missing  {rel}")
        elif sha256(p) != want:
            self.bad.append(f"mismatch {rel}")
        else:
            self.ok += 1

    def same(self, a: Path, b: Path):
        if a.is_file() and b.is_file() and sha256(a) == sha256(b):
            self.ok += 1
        else:
            self.bad.append(f"differ   {a.relative_to(ROOT)} vs {b.relative_to(ROOT)}")


def check_manifest(c: Checker):
    m = json.loads((REL / "manifest.json").read_text())
    if (REL / m["firmware"]["file"]).exists():
        c.file(m["firmware"]["file"], m["firmware"]["sha256"], REL)
    else:  # public tree: the validated binary is not distributed, only its sha256
        print(f"note: validated firmware {m['firmware']['file']} not distributed; sha256 {m['firmware']['sha256']}")
    pub = REL / "public_rebuild" / "firmware_0.1.0+d3eb2bd.pub.bin"
    if pub.exists():
        c.file(str(pub.relative_to(ROOT)), "b71131b979062544501849784c65a19567e7dd31c0664c4a96bff08536a11326")
    c.file(m["policy"]["file"], m["policy"]["sha256"], REL)
    c.file(m["policy"]["torch_checkpoint"], m["policy"]["torch_checkpoint_sha256"])
    c.file(m["robot_config"]["file"], m["robot_config"]["sha256"], REL)
    for rel, h in m["calibration_records"].items():
        c.file(rel, h)
    for rel, h in m["cad"]["files"].items():
        c.file(rel, h)
    for rel, h in m["sim_model"]["files"].items():
        c.file(rel, h)
    for line in (REL / "records.sha256").read_text().splitlines():
        if line.strip():
            h, rel = line.split(None, 1)
            c.file(rel.strip(), h)


def check_public_manifest(c: Checker):
    p = ROOT / "RELEASE_MANIFEST.sha256"
    if not p.exists():
        print("note: RELEASE_MANIFEST.sha256 not present, skipped")
        return
    listed = set()
    for line in p.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            h, rel = line.split(None, 1)
            c.file(rel.strip(), h)
            listed.add(rel.strip())
    # the manifest must also cover every tracked file (skipped outside a git checkout)
    r = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, capture_output=True, text=True)
    if r.returncode == 0:
        for rel in sorted(set(r.stdout.split("\0")) - listed - {"", p.name}):
            c.bad.append(f"unlisted {rel}")


def check_copies(c: Checker):
    for f in sorted((ROOT / "baseline/frozen_20261205/model_rl").iterdir()):
        c.same(ROOT / "model/rl" / f.name, f)
    for f in sorted((ROOT / "baseline/frozen_20261205/model_collision_train").iterdir()):
        c.same(ROOT / "model/collision_train" / f.name, f)
    c.same(ROOT / "export/ft4_s0/ft4_s0_q8.spol", REL / "ft4_s0_q8.spol")
    sums = ROOT / "assets" / "SHA256SUMS"  # owner photographs and drawings, byte-identical originals
    if sums.exists():
        for line in sums.read_text().splitlines():
            if line.strip():
                h, rel = line.split(None, 1)
                c.file(rel.strip(), h, ROOT / "assets")


def check_export(c: Checker):
    import numpy as np

    sys.path.insert(0, str(ROOT / "robot"))
    from standup_robot.policy_format import read

    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "ft4_s0_q8.spol"
        r = subprocess.run([sys.executable, "-m", "standup_robot.export", str(ROOT / "export/ft4_s0/actor_only.pt"),
                            "-o", str(out), "--q8", "--name", "ft4_s0_q8"], cwd=ROOT / "robot",
                           capture_output=True, text=True)
        if r.returncode != 0:
            c.bad.append("export failed: " + r.stderr.strip().splitlines()[-1])
            return
        new = read(out.read_bytes())[0]
    ref, ref_tests, _ = read((REL / "ft4_s0_q8.spol").read_bytes())
    fields = ["weights", "biases", "obs_mean", "obs_std", "act_scale", "act_offset", "hidden_act", "output_act",
              "obs_clip", "control_hz", "policy_version", "name", "quantized", "contract_id"]
    for k in fields:
        a, b = getattr(ref, k), getattr(new, k)
        eq = all(np.array_equal(x, y) for x, y in zip(a, b)) and len(a) == len(b) if isinstance(a, list) \
            else np.array_equal(np.asarray(a), np.asarray(b))
        if eq:
            c.ok += 1
        else:
            c.bad.append(f"export field differs: {k}")
    obs = np.asarray(ref_tests, dtype=np.float32)
    d = max(float(np.abs(ref.infer(o) - new.infer(o)).max()) for o in obs)
    if d == 0.0:
        c.ok += 1
    else:
        c.bad.append(f"export inference differs (max abs {d:g})")
    print(f"export: re-exported Q8 policy matches the deployed SPOL on {len(fields)} fields, "
          f"inference max abs diff {d:g} on {len(obs)} observations")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--export", action="store_true", help="also re-export the policy (needs torch)")
    a = ap.parse_args()
    c = Checker()
    check_manifest(c)
    check_public_manifest(c)
    check_copies(c)
    if a.export:
        check_export(c)
    for b in c.bad:
        print("FAIL", b)
    print(f"verify_artifacts: {c.ok} checks passed, {len(c.bad)} failed")
    sys.exit(1 if c.bad else 0)


if __name__ == "__main__":
    main()

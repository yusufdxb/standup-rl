#!/usr/bin/env python3
"""Regenerate the report figures for the standup-rl hardware and sim campaign from the records.

Usage (from the repo root):
    .venv-sim/bin/python analysis/make_figures.py [--root .] [--out docs/figures]

Inputs (every one optional; a figure whose inputs are missing is skipped with a message):
  records/trials/series.jsonl, records/trials/cable_series.jsonl and the same files under
  records/campaign/<block>/ (one JSON object per trial, "dir" relative to the repo root or the block);
  per-trial dirs with run_*.bin (on-board 50 Hz log), summary.json, telemetry.jsonl,
  continuous_report.json; records/sim_checks_*/sweep_q0.log, sweep_fail18.log, neutral_sweep.log.
Unindexed early trials whose summary note starts with "trial N:" are added as label TN.

Metric definitions are those of robot/standup_robot/trial_metrics.py (tilt from the gravity vector,
upright < 15 deg, standing latch = upright and still for 1 s). Every trial with an on-board log is
recomputed from the log; index values are only a fallback and are cross-checked (see FIGURES.md).
Entries with a "discarded" key and probe-only entries are excluded from success counts.

Outputs: docs/figures/figN_*.pdf and .png (300 dpi), docs/figures/FIGURES.md, docs/figures/data_checks.json.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import re
import sys
from collections import OrderedDict
from pathlib import Path

import numpy as np

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

UPRIGHT = 15.0
RUNNING = 2
# Okabe-Ito colorblind-safe palette
C = dict(black="#000000", orange="#E69F00", sky="#56B4E9", green="#009E73", yellow="#F0E442",
         blue="#0072B2", red="#D55E00", purple="#CC79A7", grey="#8C8C8C")
COND = OrderedDict([  # label prefix -> (name, color)
    ("T", ("Early trials (T)", C["grey"])),
    ("S", ("Cable hand-supported (S)", C["sky"])),
    ("U", ("Stiff cable unsupported (U)", C["red"])),
    ("F", ("Flexible cable, lower-only (F)", C["green"])),
    ("J", ("Side-on, two-joint (J)", C["blue"])),
    ("H", ("Lower horn up, ungated (H)", C["purple"])),
    ("L", ("Lower horn up (L)", C["orange"])),
    ("D", ("Lower horn down (D)", C["black"])),
])
POSE_UP = OrderedDict([  # start pose -> body-frame up vector used in the sim sweep
    ("J", ("Side-on (J)", (0.0, -1.0, 0.0))),
    ("L", ("Lower horn up (L)", (-0.857, -0.029, -0.521))),
    ("D", ("Lower horn down (D)", (0.960, 0.029, 0.254))),
])


def style():
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9,
        "legend.fontsize": 8, "xtick.labelsize": 8, "ytick.labelsize": 8, "axes.spines.top": False,
        "axes.spines.right": False, "axes.grid": False, "legend.frameon": False, "pdf.fonttype": 42,
        "ps.fonttype": 42, "savefig.bbox": "tight", "savefig.dpi": 300, "figure.dpi": 100,
        "axes.prop_cycle": plt.cycler(color=[C[k] for k in ("blue", "orange", "green", "red", "purple", "sky", "black")]),
    })


# ---------------------------------------------------------------- data loading
class Data:
    def __init__(self, root: Path):
        self.root = root
        self.checks: list[dict] = []
        sys.path.insert(0, str(root / "robot"))
        try:
            from standup_robot.client import LOG_DTYPE
            from standup_robot.trial_metrics import metrics
            self.LOG_DTYPE, self.metrics_fn = LOG_DTYPE, metrics
        except Exception as e:  # noqa: BLE001
            print(f"[warn] cannot import robot/standup_robot ({e}); on-board logs not decoded")
            self.LOG_DTYPE = self.metrics_fn = None
        self.trials = self._load_index()

    def note(self, kind, label, msg):
        self.checks.append(dict(kind=kind, label=label, msg=msg))

    def _resolve(self, d, base):
        for p in (self.root / d, base / d, base / Path(d).name):
            if p.is_dir():
                return p
        return None

    def _load_index(self):
        idx = [(self.root / "records/trials", "series"), (self.root / "records/trials", "cable")]
        for blk in sorted(glob.glob(str(self.root / "records/campaign/*"))):
            idx += [(Path(blk), "series"), (Path(blk), "cable")]
        trials, seen = OrderedDict(), set()
        for base, kind in idx:
            f = base / ("series.jsonl" if kind == "series" else "cable_series.jsonl")
            if not f.exists():
                continue
            for ln in f.read_text().splitlines():
                if not ln.strip():
                    continue
                e = json.loads(ln)
                e["_index"] = str(f.relative_to(self.root))
                e["_path"] = self._resolve(e.get("dir", ""), base)
                key = e["label"] if e["label"] not in trials else f"{e['label']}@{base.name}"
                trials[key] = e
                if e["_path"]:
                    seen.add(e["_path"].resolve())
        # unindexed early trials "trial N: ..."
        for d in sorted(glob.glob(str(self.root / "records/trials/*/summary.json"))):
            p = Path(d).parent
            if p.resolve() in seen:
                continue
            note = json.loads(Path(d).read_text()).get("meta", {}).get("note", "") or ""
            m = re.match(r"trial (\d+):", note)
            if m:
                lab = f"T{m.group(1)}"
                s = json.loads(Path(d).read_text()).get("summary", {})
                trials[lab] = dict(label=lab, dir=str(p.relative_to(self.root)), stood=bool(s.get("stood")),
                                   _path=p, _index="unindexed (summary.json note)", note=note)
                seen.add(p.resolve())
        for d in sorted(glob.glob(str(self.root / "records/trials/2*"))):
            if Path(d).resolve() not in seen:
                self.note("unindexed", Path(d).name, "trial dir not in any index and no 'trial N' note: not plotted")
        for lab, e in trials.items():
            e["_label"] = lab
            e["_cond"] = re.match(r"[A-Z]+", e["label"]).group(0) if re.match(r"[A-Z]+", e["label"]) else "?"
            e["_probe"] = str(e.get("end", "")).startswith("probe only")
            e["_log"] = self.load_log(e)
            e["_m"] = self.metrics_fn(e["_log"]) if e["_log"] is not None and self.metrics_fn else None
            if e["_m"] is not None and not e["_m"].get("onboard_frames"):
                e["_m"] = None
            self._crosscheck(e)
        return trials

    def load_log(self, e):
        p = e.get("_path")
        if p is None or self.LOG_DTYPE is None:
            return None
        bins = sorted(p.glob("run_*.bin"))
        sj = p / "summary.json"
        if sj.exists():
            fl = json.loads(sj.read_text()).get("summary", {}).get("firmware_log")
            if fl and (p / fl).exists():
                bins = [p / fl]
        if not bins:
            return None
        b = bins[-1].read_bytes()
        n = len(b) // self.LOG_DTYPE.itemsize
        return np.frombuffer(b[: n * self.LOG_DTYPE.itemsize], self.LOG_DTYPE)

    def _crosscheck(self, e):
        m, lab = e["_m"], e["_label"]
        if e.get("profile") == "continuous" or e["_probe"]:
            return
        ref = e.get("metrics_v2")
        src = "metrics_v2" if ref else "top-level"
        ref = ref or e
        if m is None:
            if e.get("_path") is not None:
                self.note("no_onboard_log", lab, "no decodable run_*.bin; index/summary values used where available")
            return
        for k in ("t_upright_s", "t_standing_latch_s", "peak_roll_rate_rad_s"):
            a, b = m.get(k), ref.get(k)
            if k not in ref:
                continue
            if (a is None) != (b is None) or (a is not None and abs(a - b) > 0.03):
                self.note("metric_mismatch", lab, f"{k}: recomputed {a} vs index {src} {b}")
        if ref is not e.get("metrics_v2") and e.get("t_upright_s") is not None and m.get("fw_t_upright_s") is not None \
                and abs(e["t_upright_s"] - m["fw_t_upright_s"]) <= 0.03 and abs(e["t_upright_s"] - (m.get("t_upright_s") or 0)) > 0.03:
            self.note("lagged_metric_in_index", lab, f"index t_upright_s {e['t_upright_s']} equals the firmware-filter value; gravity-vector value {m['t_upright_s']}")

    # helpers
    def run_series(self, e):
        log = e["_log"]
        run = log[log["state"] == RUNNING]
        t = (run["t_us"].astype(np.int64) - int(run["t_us"][0])) / 1e6
        acc = run["acc"].astype(np.float64)
        tilt = np.degrees(np.arccos(np.clip(acc[:, 2] / np.maximum(np.linalg.norm(acc, axis=1), 1e-6), -1, 1)))
        fw = np.degrees(np.hypot(run["roll"], run["pitch"]))
        return t, tilt, fw, run

    def valid(self, e):
        return not e["_probe"] and "discarded" not in e and e.get("profile") != "continuous"

    def metric(self, e, k):
        if e["_m"] is not None and k in e["_m"]:
            return e["_m"][k]
        return (e.get("metrics_v2") or {}).get(k, e.get(k))

    def by_cond(self, cond):
        return [e for e in self.trials.values() if e["_cond"] == cond]

    def continuous(self):
        out = []
        for e in self.trials.values():
            if e.get("profile") == "continuous" and e.get("_path") and (e["_path"] / "continuous_report.json").exists():
                out.append(e)
        return out


def first_still_upright(t, tilt, run):
    ok = (tilt < UPRIGHT) & (np.abs(run["gyro"]).max(1) < 0.5)
    i = np.flatnonzero(ok)
    return float(t[i[0]]) if len(i) else None


def save(fig, out: Path, name: str, made: list):
    for ext in ("pdf", "png"):
        fig.savefig(out / f"{name}.{ext}", metadata={"CreationDate": None} if ext == "pdf" else None)  # reproducible PDFs
    plt.close(fig)
    made.append(name)
    print(f"[ok] {name}")


def skip(name, why):
    print(f"[skip] {name}: {why}")


# ---------------------------------------------------------------- figures
def fig1(D: Data, out, made, info):
    poses = [c for c in POSE_UP if any(D.valid(e) and e["stood"] and e["_m"] for e in D.by_cond(c))]
    if not poses:
        return skip("fig1", "no successful J/L/D trials with on-board logs")
    fig, axs = plt.subplots(1, len(poses), figsize=(2.6 * len(poses), 2.6), sharey=True, squeeze=False)
    info["fig1"] = {}
    for ax, c in zip(axs[0], poses):
        es = [e for e in D.by_cond(c) if D.valid(e) and e["stood"] and e["_m"]]
        tu = [D.metric(e, "t_upright_s") for e in es]
        rep = es[int(np.argsort(tu)[len(tu) // 2])]  # median time-to-upright trial
        col = COND[c][1]
        for e in es:
            t, tilt, _, _ = D.run_series(e)
            ax.plot(t, tilt, color=col, lw=0.6, alpha=0.35)
        t, tilt, _, _ = D.run_series(rep)
        ax.plot(t, tilt, color=col, lw=1.6, label=f"{rep['label']} (median)")
        la = D.metric(rep, "t_standing_latch_s")
        if la is not None:
            ax.axvline(la, color=C["grey"], ls=":", lw=0.9)
            ax.text(la + 0.05, 165, "standing\nlatch", fontsize=7, color=C["grey"], va="top")
        ax.axhline(UPRIGHT, color=C["red"], ls="--", lw=0.9)
        ax.set_xlim(0, 3.5)
        ax.set_title(f"{POSE_UP[c][0]}, n = {len(es)}")
        ax.set_xlabel("time since policy start (s)")
        ax.legend(loc="upper right")
        info["fig1"][c] = dict(rep=rep["label"], n=len(es), t_upright=[D.metric(e, "t_upright_s") for e in es],
                               t_latch=[D.metric(e, "t_standing_latch_s") for e in es])
    axs[0][0].set_ylabel("tilt from gravity vector (deg)")
    axs[0][0].text(3.45, UPRIGHT + 2, "15 deg upright", color=C["red"], fontsize=7, ha="right")
    axs[0][0].set_ylim(0, 180)
    save(fig, out, "fig1_recovery_timeseries", made)


def fig2(D: Data, out, made, info):
    rows = []
    for c in COND:
        es = [e for e in D.by_cond(c) if not e["_probe"] and e.get("profile") != "continuous"]
        if not es:
            continue
        val = [e for e in es if "discarded" not in e]
        rows.append((COND[c][0], sum(e["stood"] for e in val), len(val), [e["label"] for e in es if "discarded" in e],
                     COND[c][1], "", None))
    for e in D.continuous():
        r = json.loads((e["_path"] / "continuous_report.json").read_text())
        rows.append((f"Continuous {e['label']} (per fall)", r.get("recovered", 0), r.get("falls", 0), [], C["yellow"], "", None))
    K = load_campaign(D)
    if K:
        fb, ib, jb = K["blocks"].get("falls"), K["blocks"].get("inverted"), K["joints"]
        if fb and fb["falls"]:
            ni = fb["falls"] - fb["stood"]
            rows.append(("Falls block (per fall)", fb["stood"], fb["falls"], [], C["sky"],
                         f"{ni} interrupted by power reset" if ni else "", None))
        if ib and ib["falls"]:
            rows.append(("Hand-placed inverted attempts", ib["stood"], ib["falls"], [], C["purple"],
                         f"{ib['n_inverted']} landed inverted", None))
        if jb and jb["valid"]:
            rows.append(("Non-neutral joint starts", jb["stood"], len(jb["valid"]), [], C["green"],
                         f"{len(jb['excluded'])} excluded, {len(jb['not_run'])} not run", jb["sustained"]))
    if not rows:
        return skip("fig2", "no indexed trials")
    probes = [e["label"] for e in D.trials.values() if e["_probe"]]
    fig, ax = plt.subplots(figsize=(5.2, 0.36 * len(rows) + 1.0))
    y = np.arange(len(rows))[::-1]
    for yi, (name, k, n, disc, col, note, sus) in zip(y, rows):
        ax.barh(yi, k / n if n else 0, color=col, height=0.62, edgecolor="none")
        txt = f"{k}/{n} stood" if sus is not None else f"{k}/{n}"
        if sus is not None:  # sustained recovery (5 s hold) drawn as a hatched inner bar
            ax.barh(yi, sus / n, color="white", height=0.28, edgecolor=C["black"], hatch="////", lw=0.6)
            txt += f", {sus}/{n} held 5 s"
        txt += (f"  (+{len(disc)} discarded: {', '.join(disc)})" if disc else "") + (f"  ({note})" if note else "")
        ax.text(1.02, yi, txt, va="center", fontsize=8)
    ax.set_yticks(y, [r[0] for r in rows])
    ax.set_xlim(0, 1)
    ax.set_xlabel("success rate (stood / valid trials)")
    ax.spines["left"].set_visible(False)
    ax.tick_params(axis="y", length=0)
    foot = "Discarded trials are excluded from n (reason recorded in series.jsonl)."
    if K and K["excluded_sessions"]:
        foot += (" Hatched inner bar: sustained recovery (standing held 5 s). Campaign session without telemetry excluded: "
                 + ", ".join(Path(d).name for d, _ in K["excluded_sessions"]) + ".")
    if probes:
        foot += f" Probe-only runs without policy not counted: {', '.join(probes)}."
    fig.text(0.0, -0.02, foot, fontsize=7, color=C["grey"], ha="left", va="top", wrap=True)
    info["fig2"] = [dict(cond=r[0], stood=r[1], valid=r[2], discarded=r[3], note=r[5], sustained=r[6]) for r in rows] + [dict(probes=probes)]
    save(fig, out, "fig2_success_summary", made)


def fig3(D: Data, out, made, info):
    groups = ["T", "S", "U", "F"]
    es = [e for g in groups for e in D.by_cond(g) if not e["_probe"]]
    if not es:
        return skip("fig3", "no cable isolation trials")
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.4, 2.9), gridspec_kw=dict(width_ratios=[1.1, 1]))
    x, info["fig3"] = 0, []
    ticks = []
    for g in groups:
        for e in D.by_cond(g):
            if e["_probe"]:
                continue
            pr = D.metric(e, "peak_roll_rate_rad_s")
            src = "onboard"
            if pr is None and e.get("_path") and (e["_path"] / "summary.json").exists():
                pr = json.loads((e["_path"] / "summary.json").read_text()).get("summary", {}).get("peak_roll_rate_rad_s")
                src = "telemetry (no on-board log)"
            col = COND[g][1]
            if pr is not None:
                a.bar(x, pr, color=col if e["stood"] else "white", edgecolor=col if src == "onboard" else C["black"], lw=1.2,
                      hatch="///" if src != "onboard" else None)
            a.text(x, (pr or 0) + 0.2, "stood" if e["stood"] else "failed", rotation=90, ha="center", va="bottom", fontsize=6.5)
            ticks.append((x, e["label"]))
            info["fig3"].append(dict(label=e["label"], stood=e["stood"], peak_roll_rate=pr, source=src,
                                     t_upright=D.metric(e, "t_upright_s"), t_latch=D.metric(e, "t_standing_latch_s")))
            x += 1
        x += 0.6
    a.set_xticks([t[0] for t in ticks], [t[1] for t in ticks], fontsize=7)
    a.set_ylabel("peak roll rate (rad/s)")
    a.set_ylim(0, 12)
    a.legend(handles=[Patch(facecolor="grey", label="stood"), Patch(facecolor="white", edgecolor="grey", label="failed"),
                      Patch(facecolor="white", edgecolor="grey", hatch="///", label="telemetry value")],
             loc="upper left", ncol=3, fontsize=7)
    for g in ("S", "U", "F"):
        for e in D.by_cond(g):
            if e["_m"] is None:
                continue
            t, tilt, _, _ = D.run_series(e)
            hi = g == "U" and not e["stood"]
            b.plot(t, tilt, color=COND[g][1], lw=1.5 if hi else 0.8, alpha=1 if hi else 0.6,
                   label=None)
            if hi:
                k = np.flatnonzero((t > 0.6) & (t < 3.6))
                if len(k):
                    b.annotate(f"{e['label']}: stalled at {np.median(tilt[k]):.0f} deg", (t[k[len(k) // 2]], tilt[k[len(k) // 2]]),
                               xytext=(2.4, 55), fontsize=7, arrowprops=dict(arrowstyle="-", lw=0.6))
                    info["fig3_stall"] = dict(label=e["label"], median_tilt_0p6_3p6s=round(float(np.median(tilt[k])), 1),
                                              run_s=round(float(t[-1]), 2), faults=e.get("faults"))
    b.axhline(UPRIGHT, color=C["red"], ls="--", lw=0.9)
    b.set_xlim(0, 6.2)
    b.set_ylim(0, 100)
    b.set_xlabel("time since policy start (s)")
    b.set_ylabel("tilt from gravity vector (deg)")
    b.legend(handles=[Line2D([], [], color=COND[g][1], label=COND[g][0]) for g in ("S", "U", "F")], loc="upper right", fontsize=7)
    a.set_title("a  peak roll rate and outcome", loc="left")
    b.set_title("b  tilt during the attempt", loc="left")
    save(fig, out, "fig3_cable_isolation", made)


def load_cont_frames(p: Path):
    fr = []
    for ln in (p / "telemetry.jsonl").read_text().splitlines():
        if not ln.strip():
            continue
        f = json.loads(ln)
        if f.get("type") == "t" and f.get("state") == "RUNNING" and f.get("sr"):
            fr.append(f)
    if not fr:
        return None
    t0 = fr[0]["t_ms"]
    t = np.array([(f["t_ms"] - t0) / 1000.0 for f in fr])
    acc = np.array([f["acc"] for f in fr], float)
    tilt = np.degrees(np.arccos(np.clip(acc[:, 2] / np.maximum(np.linalg.norm(acc, axis=1), 1e-6), -1, 1)))
    q = np.array([f["q_cmd"] for f in fr], float)
    st = np.array([bool(f["sr"]["standing"]) for f in fr])
    return t, tilt, q, st


def pick_continuous(D: Data, label="C2"):
    cs = D.continuous()
    for e in cs:
        if e["label"] == label:
            return e
    return cs[-1] if cs else None


def fig4(D: Data, out, made, info):
    e = pick_continuous(D)
    if e is None or not (e["_path"] / "telemetry.jsonl").exists():
        return skip("fig4", "no continuous session with telemetry and continuous_report.json")
    r = json.loads((e["_path"] / "continuous_report.json").read_text())
    t, tilt, q, st = load_cont_frames(e["_path"])
    falls = [v for v in r["events"] if v["kind"] == "fall"]
    tz = max(v["t_fall"] + (v["t_to_standing_latch_s"] or 0) for v in r["events"]) + 4
    fig = plt.figure(figsize=(7.4, 7.0))
    gs = fig.add_gridspec(4, 2, height_ratios=[1, 1.1, 0.8, 1.2], hspace=0.65, wspace=0.3)
    a0 = fig.add_subplot(gs[0, :])
    a1 = fig.add_subplot(gs[1, :])
    a2 = fig.add_subplot(gs[2, :], sharex=a1)
    b0 = fig.add_subplot(gs[3, 0])
    b1 = fig.add_subplot(gs[3, 1])

    def shade(ax):
        edges = np.flatnonzero(np.diff(st.astype(int)))
        bounds = np.r_[0, edges + 1, len(st)]
        for i0, i1 in zip(bounds[:-1], bounds[1:]):
            if st[i0]:
                ax.axvspan(t[i0], t[i1 - 1], color=C["green"], alpha=0.12, lw=0)

    for ax in (a0, a1):
        shade(ax)
        ax.plot(t, tilt, color=C["blue"], lw=0.7)
        ax.axhline(UPRIGHT, color=C["red"], ls="--", lw=0.8)
        ax.set_ylabel("tilt (deg)")
        ax.set_ylim(0, 135)
    a0.set_xlim(0, t[-1])
    a0.axvspan(0, tz, fill=False, edgecolor=C["grey"], lw=0.8, ls=":")
    a0.set_title(f"a  {e['label']}: {r['duration_s']:.0f} s session, {r['falls']} owner tip-overs, {r['recovered']} recovered "
                 f"(shaded: supervisor STANDING)", loc="left")
    a1.set_xlim(0, tz)
    for v in falls:
        a1.plot(v["t_fall"], 128, marker="v", color=C["red"], ms=4, ls="none")
        if v["t_to_standing_latch_s"] is not None:
            a1.plot(v["t_fall"] + v["t_to_standing_latch_s"], 128, marker="^", color=C["green"], ms=4, ls="none")
    a1.legend(handles=[Line2D([], [], marker="v", color=C["red"], ls="none", label="fall detected"),
                       Line2D([], [], marker="^", color=C["green"], ls="none", label="standing latch"),
                       Line2D([], [], color=C["red"], ls="--", label="15 deg upright")], loc="center right", ncol=3, fontsize=7,
              bbox_to_anchor=(1.0, 1.08))
    a1.set_title("b  zoom on the tip-over phase", loc="left")
    shade(a2)
    a2.plot(t, q[:, 0], color=C["orange"], lw=0.8, label="joint 1 (lower) command")
    a2.plot(t, q[:, 1], color=C["purple"], lw=0.8, label="joint 2 (upper) command")
    a2.set_ylabel("q_cmd (rad)")
    a2.set_xlabel("session time (s)")
    a2.legend(loc="lower right", ncol=2, fontsize=7, bbox_to_anchor=(1.0, 1.0))
    a2.set_title("c  joint commands", loc="left")
    tu = np.array([v["t_to_upright_s"] for v in falls if v["t_to_upright_s"] is not None])
    tl = np.array([v["t_to_standing_latch_s"] for v in falls if v["t_to_standing_latch_s"] is not None])
    for ax, vals, name, col in ((b0, tu, "time to upright (s)", C["blue"]), (b1, tl, "time to standing latch (s)", C["green"])):
        ax.hist(vals, bins=np.arange(0, max(vals.max(), 1) + 0.25, 0.25), color=col, alpha=0.85, edgecolor="white")
        ax.axvline(np.median(vals), color=C["black"], ls="--", lw=0.9)
        ax.text(np.median(vals), ax.get_ylim()[1] * 0.95, f" median {np.median(vals):.2f} s", fontsize=7, va="top")
        ax.set_xlabel(name)
        ax.set_ylabel("falls")
    b0.set_title(f"d  per fall, n = {len(tu)}", loc="left")
    b1.set_title(f"e  per fall, n = {len(tl)}", loc="left")
    info["fig4"] = dict(label=e["label"], duration_s=r["duration_s"], falls=r["falls"], recovered=r["recovered"],
                        attempts=[v["attempts"] for v in falls], t_upright=tu.tolist(), t_latch=tl.tolist(),
                        last_fall_t=falls[-1]["t_fall"] if falls else None,
                        final_stand_s=(falls[-1].get("stand") or {}).get("duration_s") if falls else None,
                        excursions=r.get("standing_tilt_excursions_not_counted", []))
    save(fig, out, "fig4_continuous_session", made)


def fig5(D: Data, out, made, info):
    e = pick_continuous(D)
    if e is None:
        return skip("fig5", "no continuous_report.json")
    r = json.loads((e["_path"] / "continuous_report.json").read_text())
    falls = [v for v in r["events"] if v["kind"] == "fall"]
    if not falls:
        return skip("fig5", "no falls in the continuous report")
    fig = plt.figure(figsize=(7.8, 3.2))
    fig.subplots_adjust(wspace=0.5)
    a = fig.add_subplot(1, 2, 1, projection="polar")
    b = fig.add_subplot(1, 2, 2)
    az = np.array([math.atan2(v["start_up_body"][1], v["start_up_body"][0]) for v in falls])
    tilt0 = np.array([v["start_tilt_deg"] for v in falls])
    tu = np.array([v["t_to_upright_s"] if v["t_to_upright_s"] is not None else np.nan for v in falls])
    tl = np.array([v["t_to_standing_latch_s"] if v["t_to_standing_latch_s"] is not None else np.nan for v in falls])
    sc = a.scatter(az, tilt0, c=tl, cmap="cividis", s=28, edgecolor="black", lw=0.4, zorder=3)
    a.set_rlim(0, 130)
    a.set_rticks([30, 60, 90, 120])
    a.set_rlabel_position(100)
    a.tick_params(labelsize=7)
    a.set_title("a  hand-off up-vector azimuth in body x-y\n(radius: hand-off tilt, deg)", fontsize=9)
    cb = fig.colorbar(sc, ax=a, pad=0.12, shrink=0.75)
    cb.set_label("time to standing latch (s)", fontsize=8)
    b.scatter(tilt0, tu, color=C["blue"], s=22, label="time to upright", zorder=3)
    b.scatter(tilt0, tl, color=C["green"], marker="s", s=20, label="time to standing latch", zorder=3)
    b.set_xlabel("tilt at policy hand-off (deg)")
    b.set_ylabel("recovery time (s)")
    b.set_xlim(0, 130)
    b.set_ylim(0, max(np.nanmax(tl), 1) + 0.5)
    b.legend(loc="upper left")
    ok = ~np.isnan(tu)
    rho = float(np.corrcoef(tilt0[ok], tu[ok])[0, 1]) if ok.sum() > 2 else float("nan")
    b.set_title(f"b  recovery time vs hand-off tilt (Pearson r = {rho:.2f}, upright)", loc="left", fontsize=9)
    info["fig5"] = dict(n=len(falls), azimuth_deg=np.degrees(az).round(0).tolist(), start_tilt=tilt0.tolist(), r_tilt_tupright=round(rho, 2))
    save(fig, out, "fig5_fall_direction", made)


def tilt_of(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return math.degrees(math.acos(max(-1.0, min(1.0, v[2] / n))))


def load_campaign(D: Data):
    """records/campaign/campaign.jsonl: continuous blocks (falls, inverted) and fixed-start joints trials."""
    if hasattr(D, "_campaign"):
        return D._campaign
    f = D.root / "records/campaign/campaign.jsonl"
    D._campaign = None
    if not f.exists():
        return None
    K = dict(blocks={}, excluded_sessions=[], joints=None)
    jl = []
    for ln in f.read_text().splitlines():
        if not ln.strip():
            continue
        e = json.loads(ln)
        if e.get("block") == "joints":
            jl.append(e)
            continue
        p = D.root / e["dir"]
        rp = p / "continuous_report.json"
        if not rp.exists() or not (p / "telemetry.jsonl").exists():
            K["excluded_sessions"].append((e["dir"], "no telemetry.jsonl / continuous_report.json (session interrupted)"))
            continue
        r = json.loads(rp.read_text())
        ev = [v for v in r["events"] if v["kind"] == "fall"]
        cls = e.get("classes") or []
        if len(cls) != len(ev):
            D.note("campaign_mismatch", e["dir"], f"{len(cls)} classes in campaign.jsonl vs {len(ev)} falls in continuous_report.json")
            cls = [None] * len(ev)
        for k, a in (("falls", len(ev)), ("recovered", sum(v["outcome"] == "stood" for v in ev)),
                     ("first_attempt", sum(v["outcome"] == "stood" and v["attempts"] == 1 for v in ev))):
            if e.get(k) is not None and e[k] != a:
                D.note("campaign_mismatch", e["dir"], f"{k}: campaign.jsonl {e[k]} vs continuous_report.json {a}")
        b = K["blocks"].setdefault(e["block"], dict(events=[], sessions=[], excursions=0))
        b["sessions"].append(e["dir"])
        b["excursions"] += len(r.get("standing_tilt_excursions_not_counted", []))
        for v, c in zip(ev, cls):
            b["events"].append(dict(v, landed_class=c, session=e["dir"]))
    for b in K["blocks"].values():
        ev = b["events"]
        b["falls"] = len(ev)
        b["stood"] = sum(v["outcome"] == "stood" for v in ev)
        b["first"] = sum(v["outcome"] == "stood" and v["attempts"] == 1 for v in ev)
        b["second"] = sum(v["outcome"] == "stood" and v["attempts"] == 2 for v in ev)
        b["n_inverted"] = sum(v["landed_class"] == "inverted" for v in ev)
    if jl:
        planned = None
        cp = D.root / "robot/scripts/campaign.py"
        if cp.exists():
            m = re.search(r"POSES\s*=\s*(\[[^\]]*\])", cp.read_text(), re.S)
            planned = [tuple(x) for x in __import__("ast").literal_eval(m[1])] if m else None
        valid, excl = [], []
        for e in jl:
            (excl if tilt_of(e["post_arm_up"]) < UPRIGHT else valid).append(e)
        run = {tuple(e["pose"]) for e in jl}
        K["joints"] = dict(valid=valid, excluded=excl, stood=sum(bool(e["stood"]) for e in valid),
                           sustained=sum(e.get("end") == "standing held 5 s" for e in valid),
                           not_run=[p for p in (planned or []) if p not in run])
    D._campaign = K
    return K


def campaign_checks(D: Data, K):
    """Assert the campaign numbers stated in docs/CAMPAIGN_RESULTS.md against the records."""
    fb, ib, jb = K["blocks"].get("falls", {}), K["blocks"].get("inverted", {}), K["joints"] or {}

    def q(ev, key, p):  # p90 uses the nearest-rank definition (numpy inverted_cdf), as CAMPAIGN_RESULTS.md does
        v = [x[key] for x in ev if x[key] is not None and x["outcome"] == "stood"]
        return round(float(np.percentile(v, p, method="inverted_cdf" if p == 90 else "linear")), 2) if v else None
    fev, iev = fb.get("events", []), ib.get("events", [])
    exp = [
        ("falls block stood/falls", (fb.get("stood"), fb.get("falls")), (49, 50)),
        ("falls block first/second attempt", (fb.get("first"), fb.get("second")), (39, 10)),
        ("falls block inverted landings", fb.get("n_inverted"), 23),
        ("falls block median time to upright (s)", q(fev, "t_to_upright_s", 50), 0.80),
        ("falls block max time to upright (s)", q(fev, "t_to_upright_s", 100), 7.3),
        ("falls block median time to latch (s)", q(fev, "t_to_standing_latch_s", 50), 2.3),
        ("falls block 90th pct (nearest rank) time to latch (s)", q(fev, "t_to_standing_latch_s", 90), 7.6),
        ("falls block max time to latch (s)", q(fev, "t_to_standing_latch_s", 100), 10.0),
        ("falls block max peak tilt (deg)", round(max((x["peak_tilt_deg"] for x in fev), default=0)), 172),
        ("inverted block stood/attempts", (ib.get("stood"), ib.get("falls")), (10, 10)),
        ("inverted block first attempt", ib.get("first"), 10),
        ("inverted block landed inverted", ib.get("n_inverted"), 2),
        ("inverted block median/max time to upright (s)", (q(iev, "t_to_upright_s", 50), q(iev, "t_to_upright_s", 100)), (0.36, 0.76)),
        ("inverted block median/max time to latch (s)", (q(iev, "t_to_standing_latch_s", 50), q(iev, "t_to_standing_latch_s", 100)), (1.49, 1.88)),
        ("joints valid starts stood", (jb.get("stood"), len(jb.get("valid", []))), (6, 6)),
        ("joints excluded / not run", (len(jb.get("excluded", [])), len(jb.get("not_run", []))), (2, 2)),
        # CAMPAIGN_RESULTS.md summary says 3/6 but its own pose table lists 2 completed holds among the 6 valid starts
        # ((+0.70,+0.80), (-0.80,+0.80)); the third "standing held 5 s" run is the excluded pose (+1.40,-1.27).
        ("joints sustained (5 s hold) among valid", jb.get("sustained"), 2),
    ]
    out = []
    for name, got, want in exp:
        def close(a, b):
            if isinstance(a, tuple):
                return all(close(x, y) for x, y in zip(a, b))
            return a is not None and abs(float(a) - float(b)) <= (0.051 if isinstance(b, float) else 0)
        ok = close(got, want)
        out.append(dict(check=name, records=got, campaign_results_md=want, ok=ok))
        if not ok:
            D.note("campaign_results_mismatch", name, f"records give {got}, docs/CAMPAIGN_RESULTS.md states {want}")
    return out


def fig8(D: Data, out, made, info):
    K = load_campaign(D)
    if not K or not K["blocks"]:
        return skip("fig8", "no records/campaign/campaign.jsonl continuous blocks")
    groups = []
    c2 = pick_continuous(D)
    if c2 is not None:
        r = json.loads((c2["_path"] / "continuous_report.json").read_text())
        groups.append((f"{c2['label']} session", [v for v in r["events"] if v["kind"] == "fall"]))
    for blk, nm in (("falls", "Falls block"), ("inverted", "Hand-placed\ninverted block")):
        if blk in K["blocks"]:
            groups.append((nm, K["blocks"][blk]["events"]))
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.4, 3.3), gridspec_kw=dict(width_ratios=[1.1, 1]))
    rng = np.random.default_rng(0)
    for i, (nm, ev) in enumerate(groups):
        st = [v for v in ev if v["outcome"] == "stood" and v["t_to_standing_latch_s"] is not None]
        vals = np.array([v["t_to_standing_latch_s"] for v in st])
        a.boxplot(vals, positions=[i], widths=0.5, showfliers=False, medianprops=dict(color=C["black"]),
                  whiskerprops=dict(color=C["grey"]), capprops=dict(color=C["grey"]), boxprops=dict(color=C["grey"]))
        for att, col, mk in ((1, C["blue"], "o"), (2, C["orange"], "s")):
            v = np.array([x["t_to_standing_latch_s"] for x in st if x["attempts"] == att])
            if len(v):
                a.scatter(i + rng.uniform(-0.18, 0.18, len(v)), v, color=col, marker=mk, s=14, zorder=3, lw=0)
        nf = sum(v["outcome"] != "stood" for v in ev)
        a.text(i, 13.5, f"{len(st)}/{len(ev)}" + (f"\n({nf} interrupted)" if nf else ""), ha="center", va="top", fontsize=7)
    a.set_yscale("log")
    a.set_ylim(1, 14)
    a.set_yticks([1, 2, 3, 5, 10], ["1", "2", "3", "5", "10"])
    a.minorticks_off()
    a.set_xticks(range(len(groups)), [g[0] for g in groups])
    a.set_ylabel("time to standing latch (s, log scale)")
    a.axhline(6.0, color=C["grey"], ls=":", lw=0.8)
    a.text(len(groups) - 0.5, 6.2, "6 s attempt window", fontsize=7, color=C["grey"], ha="right")
    a.legend(handles=[Line2D([], [], marker="o", color=C["blue"], ls="none", ms=4, label="attempt 1"),
                      Line2D([], [], marker="s", color=C["orange"], ls="none", ms=4, label="attempt 2")],
             loc="upper left", bbox_to_anchor=(0.0, 0.84), fontsize=7, title="stood on", title_fontsize=7, handletextpad=0.2)
    a.set_title("a  time to standing latch per fall", loc="left")
    fb = K["blocks"].get("falls")
    if fb:
        cls = OrderedDict()
        for v in fb["events"]:
            c = v["landed_class"] or "unclassified"
            d = cls.setdefault(c, [0, 0, 0])
            d[0 if v["outcome"] == "stood" and v["attempts"] == 1 else 1 if v["outcome"] == "stood" else 2] += 1
        order = sorted(cls, key=lambda c: -sum(cls[c]))
        y = np.arange(len(order))[::-1]
        left = np.zeros(len(order))
        for j, (lab, col, h) in enumerate((("attempt 1", C["blue"], None), ("attempt 2", C["orange"], None),
                                           ("not stood (power reset)", "white", "////"))):
            w = np.array([cls[c][j] for c in order])
            if w.sum():
                b.barh(y, w, left=left, color=col, edgecolor=C["black"] if h else "none", hatch=h, lw=0.6, height=0.6, label=lab)
            left += w
        for yi, c in zip(y, order):
            b.text(sum(cls[c]) + 0.4, yi, str(sum(cls[c])), va="center", fontsize=8)
        b.set_yticks(y, order)
        b.set_xlabel("falls")
        b.spines["left"].set_visible(False)
        b.tick_params(axis="y", length=0)
        b.legend(loc="lower right", fontsize=7)
        b.set_title(f"b  falls block landing class (n = {fb['falls']})", loc="left")
        info["fig8_classes"] = {c: dict(first=v[0], second=v[1], not_stood=v[2]) for c, v in cls.items()}
    if K["excluded_sessions"]:
        fig.text(0.0, -0.03, "Excluded: " + "; ".join(f"{d} ({why})" for d, why in K["excluded_sessions"]) + ".",
                 fontsize=7, color=C["grey"], ha="left", va="top")
    fig.tight_layout()
    info["fig8"] = {g[0].replace("\n", " "): dict(n=len(g[1]), t_latch=[v["t_to_standing_latch_s"] for v in g[1]],
                                                   attempts=[v["attempts"] for v in g[1]]) for g in groups}
    info["campaign_checks"] = campaign_checks(D, K)
    save(fig, out, "fig8_campaign", made)


SIM_RE = re.compile(r"^SUMMARY sp(?P<sp>[0-9.]+) up=(?P<up>\S+) q0=(?P<q0>[^:]+): stood=(?P<st>[yn]) t_up=(?P<tu>\S+)")


def parse_sim(path: Path):
    out = {}
    if not path.exists():
        return out
    for ln in path.read_text().splitlines():
        m = SIM_RE.match(ln)
        if m:
            tu = None if m["tu"] == "None" else round(float(m["tu"]), 2)
            out[(float(m["sp"]), m["up"], m["q0"].strip())] = (m["st"] == "y", tu)
    return out


def fig6(D: Data, out, made, info):
    logs = sorted(glob.glob(str(D.root / "records/sim_checks_*/sweep_q0.log")))
    if not logs:
        return skip("fig6", "no records/sim_checks_*/sweep_q0.log")
    sweep = parse_sim(Path(logs[-1]))
    long = parse_sim(Path(logs[-1]).with_name("sweep_fail18.log"))
    ups = list(OrderedDict.fromkeys(k[1] for k in sweep))
    qs = list(OrderedDict.fromkeys(k[2] for k in sweep))
    sps = sorted({k[0] for k in sweep}, reverse=True)
    names = {"0,-1,0": "side-on, -Y up (J)", "-0.857,-0.029,-0.521": "lower horn up (L)",
             "0.960,0.029,0.254": "lower horn down (D)"}
    fig = plt.figure(figsize=(7.4, 7.6))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 1], hspace=0.45, wspace=0.08)
    from matplotlib.colors import ListedColormap
    cmap = ListedColormap([C["red"], C["yellow"], C["green"]])
    info["fig6"] = dict(source=str(Path(logs[-1]).relative_to(D.root)), long_source="sweep_fail18.log" if long else None)
    for j, sp in enumerate(sps):
        ax = fig.add_subplot(gs[0, j])
        M = np.zeros((len(ups), len(qs)))
        for i, u in enumerate(ups):
            for k, q in enumerate(qs):
                st, tu = sweep.get((sp, u, q), (False, None))
                lst, ltu = long.get((sp, u, q), (False, None))
                M[i, k] = 2 if st else (1 if lst else 0)
                txt = f"{tu:.1f}" if st else (f"{ltu:.1f}" if lst else "x")
                ax.text(k, i, txt, ha="center", va="center", fontsize=6.5, color="white" if M[i, k] != 1 else "black")
        ax.imshow(M, cmap=cmap, vmin=0, vmax=2, aspect="auto")
        ax.set_xticks(range(len(qs)), [q.replace(" ", ",\n") for q in qs], fontsize=6.5)
        ax.set_yticks(range(len(ups)), [names.get(u, u) for u in ups] if j == 0 else [], fontsize=6.5)
        ax.set_xlabel("initial joints q0 (rad)")
        n6 = int((M == 2).sum())
        n18 = int((M >= 1).sum())
        ax.set_title(f"{'ab'[j]}  servo speed x{sp:g}: {n6}/{M.size} in 6 s, {n18}/{M.size} in 18 s", loc="left", fontsize=8.5)
        ax.spines[:].set_visible(False)
        info["fig6"][f"sp{sp:g}"] = dict(stood_6s=n6, stood_18s=n18, total=int(M.size))
    fig.legend(handles=[Patch(color=C["green"], label="stood within 6 s"), Patch(color=C["yellow"], label="stood within 18 s only"),
                        Patch(color=C["red"], label="never stood (x)")], loc="upper center", ncol=3, bbox_to_anchor=(0.5, 0.95))
    fig.text(0.5, 0.905, "cell value: sim time to first upright-and-stable (s); start orientation = world up in body frame",
             ha="center", fontsize=7, color=C["grey"])
    # sim vs real
    ax = fig.add_subplot(gs[1, :])
    xs, width, rows = np.arange(len(POSE_UP)), 0.2, []
    for i, (c, (nm, up)) in enumerate(POSE_UP.items()):
        es = [e for e in D.by_cond(c) if D.valid(e) and e["stood"] and e["_m"]]
        real = []
        for e in es:
            t, tilt, _, run = D.run_series(e)
            v = first_still_upright(t, tilt, run)
            if v is not None:
                real.append(v)
        key = ",".join(f"{x:g}" if abs(x) in (0, 1) else f"{x:.3f}".rstrip("0") for x in up)
        key = next((u for u in ups if np.allclose([float(z) for z in u.split(",")], up, atol=1e-3)), key)
        if real:
            ax.bar(i - 1.5 * width, np.mean(real), width, color=C["orange"], label="real, mean (dots: trials)" if i == 0 else None)
            ax.plot(np.full(len(real), i - 1.5 * width), real, "o", color="white", mec=C["black"], ms=3, mew=0.6)
        sim = {}
        for j, sp in enumerate(sps):
            st, tu = sweep.get((sp, key, "0 0"), (False, None))
            lst, ltu = long.get((sp, key, "0 0"), (False, None))
            v = tu if st else (ltu if lst else None)
            sim[sp] = (v, st)
            xpos = i + (j - 0.5) * width + 0.5 * width
            if v is not None:
                ax.bar(xpos, v, width, color=C["sky"] if j == 0 else C["blue"], hatch=None if st else "///",
                       edgecolor="white" if st else C["black"], lw=0.5,
                       label=(f"sim, servo speed x{sp:g}") if i == 0 else None)
                ax.text(xpos, v + 0.15, f"{v:.1f}", ha="center", fontsize=6.5)
            else:
                ax.text(xpos, 0.2, "x", ha="center", fontsize=8)
        rows.append(dict(pose=c, real_first_still_upright=[round(x, 2) for x in real], sim={f"x{k:g}": (f"{v[0]} ({'6 s run' if v[1] else '18 s rerun'})" if v[0] is not None else "never") for k, v in sim.items()}))
    ax.set_xticks(xs, [v[0] for v in POSE_UP.values()])
    ax.set_ylabel("time to first upright and still (s)")
    ax.set_title("c  sim vs real, q0 = (0, 0), two-joint limits (hatched: sim stood only in the 18 s rerun)", loc="left", fontsize=8.5)
    ax.legend(loc="upper right", ncol=1)
    info["fig6"]["sim_vs_real"] = rows
    nlog = Path(logs[-1]).with_name("neutral_sweep.log")
    if nlog.exists():
        L = [ln for ln in nlog.read_text().splitlines() if ln.startswith("NEUTRAL")]
        falls = sum(ln.split("falls=")[1].split("]")[0].strip("[ ") != "" for ln in L)
        mx = max(float(re.search(r"max_tilt_after_latch=([0-9.eE+-]+)", ln)[1]) for ln in L) if L else float("nan")
        info["fig6"]["neutral"] = dict(runs=len(L), falls=falls, max_tilt_after_latch_deg=round(mx, 2))
    save(fig, out, "fig6_sim_vs_real", made)


def fig7(D: Data, out, made, info, label="L4"):
    e = D.trials.get(label)
    if e is None or e["_m"] is None:
        return skip("fig7", f"{label} on-board log missing")
    t, tilt, fw, run = D.run_series(e)
    m = e["_m"]
    fig, ax = plt.subplots(figsize=(4.6, 2.8))
    ax.plot(t, tilt, color=C["blue"], lw=1.4, label="gravity-vector tilt, acos(a_z/|a|)")
    ax.plot(t, fw, color=C["orange"], lw=1.4, ls="-.", label="firmware filter, hypot(roll, pitch)")
    ax.axhline(UPRIGHT, color=C["red"], ls="--", lw=0.8)
    for v, col in ((m["t_upright_s"], C["blue"]), (m["fw_t_upright_s"], C["orange"])):
        if v is not None:
            ax.axvline(v, color=col, ls=":", lw=0.9)
    if m["t_upright_s"] is not None and m["fw_t_upright_s"] is not None:
        ax.annotate("", xy=(m["fw_t_upright_s"], 40), xytext=(m["t_upright_s"], 40),
                    arrowprops=dict(arrowstyle="<->", lw=0.8))
        ax.text((m["t_upright_s"] + m["fw_t_upright_s"]) / 2 + 0.1, 43, f"{m['fw_t_upright_s'] - m['t_upright_s']:.2f} s lag", ha="center", fontsize=7.5)
    ax.set_xlim(0, min(5, t[-1]))
    ax.set_ylim(0, 135)
    ax.set_xlabel("time since policy start (s)")
    ax.set_ylabel("tilt (deg)")
    ax.set_title(f"Trial {label}: on-board 50 Hz log", loc="left")
    ax.legend(loc="upper right", fontsize=7)
    info["fig7"] = dict(label=label, t_upright=m["t_upright_s"], fw_t_upright=m["fw_t_upright_s"],
                        lag_s=round(m["fw_t_upright_s"] - m["t_upright_s"], 2) if m["fw_t_upright_s"] else None)
    lag = [(x["_label"], round(x["_m"]["fw_t_upright_s"] - x["_m"]["t_upright_s"], 2)) for x in D.by_cond("L")
           if x["_m"] and x["_m"].get("t_upright_s") is not None and x["_m"].get("fw_t_upright_s") is not None and D.valid(x)]
    info["fig7"]["lag_all_valid_L"] = lag
    save(fig, out, "fig7_filter_lag", made)


# ---------------------------------------------------------------- FIGURES.md
def fmt_range(v):
    v = [x for x in v if x is not None]
    return f"{min(v):.2f}-{max(v):.2f} s (median {np.median(v):.2f})" if v else "n/a"


def write_md(D: Data, out: Path, made, info):
    L = ["# Report figures", "",
         "Generated by `analysis/make_figures.py` (run `.venv-sim/bin/python analysis/make_figures.py` from the repo root). "
         "Do not edit by hand: numbers below are computed from the records on each run.", "",
         "Conventions: tilt is the angle of the measured gravity vector from body +z, acos(a_z/|a|), "
         "from the on-board 50 Hz log (`run_*.bin`, decoded with `robot/standup_robot/client.py` LOG_DTYPE). "
         "Metrics follow `robot/standup_robot/trial_metrics.py`: upright = tilt < 15 deg, standing latch = upright and "
         "max |gyro| < 0.5 rad/s for 1 s, times from the first RUNNING frame. Metrics are recomputed from the on-board log; "
         "index values are used only where no log exists. Trials with a `discarded` key in series.jsonl are excluded from "
         "success counts and from time statistics.", ""]
    i1 = info.get("fig1")
    if i1:
        L += ["## fig1_recovery_timeseries", "Tilt vs time for every valid successful trial per start pose (thin) with the median "
              "time-to-upright trial bold, 15 deg threshold dashed, standing latch of the bold trial dotted.",
              "Sources: records/trials/series.jsonl; on-board logs of " + ", ".join(
                  f"{c}: {', '.join(e['label'] for e in D.by_cond(c) if D.valid(e) and e['stood'] and e['_m'])}" for c in i1) + "."]
        for c, v in i1.items():
            L.append(f"- {POSE_UP[c][0]}: n = {v['n']}, bold = {v['rep']}, time to upright {fmt_range(v['t_upright'])}, "
                     f"time to standing latch {fmt_range(v['t_latch'])}.")
        L.append("")
    if info.get("fig2"):
        L += ["## fig2_success_summary", "Success rate per condition (stood / valid trials).",
              "Sources: records/trials/series.jsonl, records/trials/cable_series.jsonl, early-trial summary.json notes, "
              "continuous_report.json for the continuous session (per fall)."]
        for r in info["fig2"]:
            if "probes" in r:
                L.append(f"- Excluded probe-only runs (no policy): {', '.join(r['probes']) or 'none'}.")
            else:
                d = f"; discarded: {', '.join(r['discarded'])}" if r["discarded"] else ""
                L.append(f"- {r['cond']}: {r['stood']}/{r['valid']}{d}.")
        disc = [(e["label"], e["discarded"]) for e in D.trials.values() if "discarded" in e]
        for lab, why in disc:
            L.append(f"- Discarded {lab}: \"{why}\" (series.jsonl).")
        L.append("")
    if info.get("fig3"):
        L += ["## fig3_cable_isolation", "a: peak roll rate (max body-x gyro while RUNNING) and outcome per trial; "
              "b: tilt traces of the S/U/F trials. Sources: records/trials/cable_series.jsonl, early-trial dirs (T), on-board logs."]
        for r in info["fig3"]:
            L.append(f"- {r['label']}: {'stood' if r['stood'] else 'failed'}, peak roll rate {r['peak_roll_rate']} rad/s ({r['source']}), "
                     f"t_upright {r['t_upright']} s, latch {r['t_latch']} s.")
        s = info.get("fig3_stall")
        if s:
            L.append(f"- {s['label']} (stiff cable, unsupported) stalled at a median {s['median_tilt_0p6_3p6s']} deg tilt between 0.6 and 3.6 s, "
                     f"never latched in {s['run_s']} s of RUNNING, faults '{s['faults']}'. Its gravity-vector tilt dipped below 15 deg "
                     "only transiently at about 0.36 s during the flip.")
        L.append("")
    i4 = info.get("fig4")
    if i4:
        L += ["## fig4_continuous_session", f"{i4['label']} overview: tilt over the whole session, zoom on the tip-over phase with fall and "
              "latch markers, joint commands, and per-fall distributions. Sources: "
              f"{pick_continuous(D)['dir']}/telemetry.jsonl (20 Hz RUNNING frames with supervisor state; the 64 KB on-board ring "
              "buffer only holds the last ~20 s of the session) and continuous_report.json (robot/scripts/continuous_report.py).",
              f"- Duration {i4['duration_s']} s, falls {i4['falls']}, recovered {i4['recovered']}, attempts per fall {sorted(set(i4['attempts']))}.",
              f"- Time to upright {fmt_range(i4['t_upright'])}; time to standing latch {fmt_range(i4['t_latch'])}.",
              f"- Last tip-over at {i4['last_fall_t']} s; the final stand then held {i4['final_stand_s']} s to the end of the session.",
              f"- Standing tilt excursions >= 15 deg not counted as falls (debounced): {i4['excursions']}.", ""]
    i5 = info.get("fig5")
    if i5:
        L += ["## fig5_fall_direction", "a: azimuth of the body-frame up vector at policy hand-off (atan2(up_y, up_x)), radius = hand-off "
              "tilt, colour = time to standing latch; b: recovery time vs hand-off tilt. Source: continuous_report.json (start_up_body, "
              "start_tilt_deg, t_to_upright_s, t_to_standing_latch_s).",
              f"- n = {i5['n']} falls; hand-off tilt {min(i5['start_tilt']):.1f}-{max(i5['start_tilt']):.1f} deg; "
              f"Pearson r(hand-off tilt, time to upright) = {i5['r_tilt_tupright']} (descriptive only, n = {i5['n']}).", ""]
    i6 = info.get("fig6")
    if i6:
        L += ["## fig6_sim_vs_real", f"a, b: closed-loop CPU MuJoCo sweep ({i6['source']}, 6 s episodes, two-joint limits) with the "
              f"failures rerun for 18 s ({i6['long_source']}; regenerated by sweep_fail18.sh). c: real (on-board log, first frame "
              "upright and max |gyro| < 0.5 rad/s) vs sim time to first upright-and-stable for q0 = (0, 0)."]
        for k, v in i6.items():
            if k.startswith("sp"):
                L.append(f"- servo speed x{k[2:]}: {v['stood_6s']}/{v['total']} stood within 6 s, {v['stood_18s']}/{v['total']} within 18 s.")
        for r in i6.get("sim_vs_real", []):
            L.append(f"- {r['pose']}: real {r['real_first_still_upright']} s; sim {r['sim']} s.")
        if "neutral" in i6:
            n = i6["neutral"]
            L.append(f"- Neutral-return sweep (neutral_sweep.log, not plotted): {n['runs']} runs, {n['falls']} falls after latch, "
                     f"max tilt after latch {n['max_tilt_after_latch_deg']} deg.")
        L.append("- Definitions differ slightly: sim uses the env stable mask, real uses max |gyro| < 0.5 rad/s.")
        L.append("")
    i7 = info.get("fig7")
    if i7:
        L += ["## fig7_filter_lag", f"Methods figure: gravity-vector tilt vs the firmware complementary-filter angle hypot(roll, pitch) on {i7['label']}. "
              f"Source: {D.trials[i7['label']]['dir']}/run_*.bin.",
              f"- {i7['label']}: gravity-vector upright at {i7['t_upright']} s, filter upright at {i7['fw_t_upright']} s, lag {i7['lag_s']} s.",
              f"- Same lag on all valid L trials: {i7['lag_all_valid_L']} s.", ""]
    K = load_campaign(D)
    if info.get("fig8") and K:
        fb, ib, jb = K["blocks"].get("falls"), K["blocks"].get("inverted"), K["joints"]
        L += ["## fig8_campaign", "Validation campaign (definitions as docs/CAMPAIGN_RESULTS.md). a: time to standing latch per fall "
              "(log axis) for the C2 session, the falls block and the hand-placed inverted block, coloured by the attempt that stood; "
              "b: landing orientation class per fall in the falls block (classes from records/campaign/campaign.jsonl). "
              "Sources: records/campaign/campaign.jsonl and continuous_report.json in each session dir: " +
              ", ".join(s for b in K["blocks"].values() for s in b["sessions"]) + ". Power interruptions are not drawn (panel c skipped as cluttered); "
              "the one interrupted fall appears as 'not stood' in b."]
        if fb:
            L.append(f"- Falls block: {fb['stood']}/{fb['falls']} stood ({fb['first']} attempt 1, {fb['second']} attempt 2), "
                     f"{fb['falls'] - fb['stood']} interrupted by a power reset; {fb['n_inverted']} landed inverted; "
                     f"debounced standing excursions {fb['excursions']}.")
        if ib:
            L.append(f"- Inverted block: {ib['stood']}/{ib['falls']} stood ({ib['first']} on attempt 1); only {ib['n_inverted']} landed inverted.")
        for d, why in K["excluded_sessions"]:
            L.append(f"- Excluded session {d}: {why}. Per CAMPAIGN_RESULTS.md 1 attempt stood and the second was interrupted by a brownout.")
        if jb:
            L.append(f"- Joints (fig2 only): {jb['stood']}/{len(jb['valid'])} valid starts stood, {jb['sustained']}/{len(jb['valid'])} held 5 s; "
                     f"excluded (arming stood the robot, post-arm tilt < 15 deg): {[tuple(e['pose']) for e in jb['excluded']]}; "
                     f"not run: {jb['not_run']}.")
        for c, v in (info.get("fig8_classes") or {}).items():
            L.append(f"- class {c}: attempt 1 {v['first']}, attempt 2 {v['second']}, not stood {v['not_stood']}.")
        L += ["", "### Campaign checks against docs/CAMPAIGN_RESULTS.md", "| check | records | CAMPAIGN_RESULTS.md | ok |", "|---|---|---|---|"]
        L += [f"| {c['check']} | {c['records']} | {c['campaign_results_md']} | {'yes' if c['ok'] else 'NO'} |" for c in info.get("campaign_checks", [])]
        L.append("")
    L += ["## Data checks", "Automatic cross-checks between recomputed metrics and the index files (records are not modified):"]
    L += [f"- [{c['kind']}] {c['label']}: {c['msg']}" for c in D.checks] or ["- none"]
    L += ["", f"Figures written: {', '.join(made)}.", ""]
    (out / "FIGURES.md").write_text("\n".join(L))
    (out / "data_checks.json").write_text(json.dumps(dict(checks=D.checks, info=info), indent=1, default=str))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args()
    root = a.root.resolve()
    out = (a.out or root / "docs/figures").resolve()
    out.mkdir(parents=True, exist_ok=True)
    style()
    D = Data(root)
    made, info = [], {}
    for f in (fig1, fig2, fig3, fig4, fig5, fig6, fig7, fig8):
        try:
            f(D, out, made, info)
        except Exception as e:  # noqa: BLE001  one bad input must not block the other figures
            print(f"[fail] {f.__name__}: {type(e).__name__}: {e}")
    write_md(D, out, made, info)
    print(f"{len(made)} figures, {len(D.checks)} data checks -> {out}")


if __name__ == "__main__":
    main()

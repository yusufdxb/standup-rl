#!/usr/bin/env python3
"""Per-fall report for a continuous-recovery session (trial.py --continuous).

Reads <trial dir>/telemetry.jsonl (RUNNING frames, robot clock t_ms) and splits the session at
the supervisor's STANDING transitions. For each fall (STANDING -> not standing) it reports:
  start orientation (body-frame up at the policy hand-off) and its tilt, initial joint commands,
  attempts used, time to upright (tilt < 15 deg) and to the standing latch, peak tilt,
  final stability over the following stand (max/std tilt, joints at neutral), and for every
  attempt boundary whether the next attempt was a NEW movement or an EXTENDED saturated command.
It also lists tilt excursions >= 15 deg while standing that did not end STANDING (debounced),
and flags falls whose peak tilt stayed < 25 deg as possible false detections.
Writes continuous_report.json next to the telemetry and prints a table.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

UPRIGHT = 15.0


def tilt_deg(acc):
    n = math.sqrt(sum(x * x for x in acc)) or 1.0
    return math.degrees(math.acos(max(-1.0, min(1.0, acc[2] / n))))


def unit(acc):
    n = math.sqrt(sum(x * x for x in acc)) or 1.0
    return [round(x / n, 3) for x in acc]


def attempt_kind(prev, nxt):
    """prev/nxt: frames of consecutive attempts. EXTENDED if the command stayed saturated at the same
    corner across the boundary and in the whole next attempt; otherwise NEW (commands changed)."""
    def corner(f):
        return tuple(int(math.copysign(1, a)) if abs(a) > 0.95 else 0 for a in f["act"])
    if not prev or not nxt:
        return "n/a"
    c0 = corner(prev[-1])
    same = all(corner(f) == c0 and 0 not in c0 for f in nxt)
    q_span = max(max(abs(f["q_cmd"][i] - nxt[0]["q_cmd"][i]) for f in nxt) for i in range(2))
    return "EXTENDED saturated command" if same else f"NEW movement (joint command span {q_span:.2f} rad)"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trial_dir", type=Path)
    a = ap.parse_args()
    fr = [json.loads(l) for l in (a.trial_dir / "telemetry.jsonl").read_text().splitlines() if l.strip()]
    fr = [f for f in fr if f.get("type") == "t" and f.get("state") == "RUNNING" and f.get("sr")]
    if not fr:
        raise SystemExit("no RUNNING frames")
    t0 = fr[0]["t_ms"]
    for f in fr:
        f["t"] = (f["t_ms"] - t0) / 1000.0
        f["tilt"] = tilt_deg(f["acc"])
    # segments: (standing flag, frames)
    segs, cur = [], [fr[0]]
    for f in fr[1:]:
        if bool(f["sr"]["standing"]) != bool(cur[-1]["sr"]["standing"]):
            segs.append(cur); cur = []
        cur.append(f)
    segs.append(cur)
    events, spikes = [], []
    for k, s in enumerate(segs):
        standing = bool(s[0]["sr"]["standing"])
        if standing:
            run, start = [], None
            for f in s:
                if f["tilt"] >= UPRIGHT:
                    start = start if start is not None else f["t"]; run.append(f["tilt"])
                elif start is not None:
                    spikes.append(dict(t=round(start, 2), dur_s=round(f["t"] - start, 2), max_tilt=round(max(run), 1))); start, run = None, []
            continue
        first = k == 0
        nxt = segs[k + 1] if k + 1 < len(segs) else None
        stand_after = nxt if nxt and nxt[0]["sr"]["standing"] else None
        by_att = {}
        for f in s:
            by_att.setdefault(f["sr"]["attempt"], []).append(f)
        atts = sorted(by_att)
        kinds = [attempt_kind(by_att[atts[i - 1]], by_att[atts[i]]) for i in range(1, len(atts))]
        h = s[0]
        prev_stand = segs[k - 1] if k > 0 else None
        # joint commands the policy took over from: last tick of the preceding stand (the first
        # non-standing frame already carries one policy step)
        q_start = prev_stand[-1]["q_cmd"] if prev_stand else h["q_cmd"]
        rest = max(s, key=lambda f: f["tilt"])
        up_t = next((f["t"] for f in s if f["tilt"] < UPRIGHT and f["t"] > h["t"] + 0.1), None)
        ev = dict(kind="initial" if first else "fall", t_fall=round(h["t"], 2),
                  start_up_body=unit(h["acc"]), start_tilt_deg=round(h["tilt"], 1),
                  start_q_cmd=[round(x, 2) for x in q_start], landed_up_body=unit(rest["acc"]), peak_tilt_deg=round(max(f["tilt"] for f in s), 1),
                  attempts=len(atts), timeouts=max(f["sr"]["failures"] for f in s), attempt_boundaries=kinds,
                  t_to_upright_s=round(up_t - h["t"], 2) if up_t is not None else None,
                  t_to_standing_latch_s=round(stand_after[0]["t"] - h["t"], 2) if stand_after else None,
                  outcome="stood" if stand_after else "session ended / fault")
        if not first and ev["peak_tilt_deg"] < 25:
            ev["possible_false_detection"] = True
        if stand_after:
            # stand proper: up to the last upright frame (the trailing frames are the next tip)
            last_up = max((i for i, f in enumerate(stand_after) if f["tilt"] < UPRIGHT), default=0)
            body = stand_after[:last_up + 1]
            t_s = stand_after[0]["t"]
            neu = next((f["t"] - t_s for f in body if max(abs(x) for x in f["q_cmd"]) < 0.02), None)
            win = [f for f in body if neu is not None and f["t"] - t_s <= neu + 0.5]  # return + 0.5 s settle
            tl = [f["tilt"] for f in body]
            m = sum(tl) / len(tl)
            ev["stand"] = dict(duration_s=round(stand_after[-1]["t"] - stand_after[0]["t"], 2), max_tilt_deg=round(max(tl), 1),
                               neutral_return_max_tilt_deg=round(max(f["tilt"] for f in win), 1) if win else None,
                               neutral_return_max_gyro=round(max(max(abs(g) for g in f["gyro"]) for f in win), 2) if win else None,
                               held_neutral_s_before_next_fall=round(body[-1]["t"] - t_s - neu, 2) if neu is not None else None,
                               tilt_std_deg=round(math.sqrt(sum((x - m) ** 2 for x in tl) / len(tl)), 2),
                               final_q_cmd=[round(x, 2) for x in stand_after[-1]["q_cmd"]],
                               t_to_neutral_s=next((round(f["t"] - stand_after[0]["t"], 2) for f in stand_after
                                                    if max(abs(x) for x in f["q_cmd"]) < 0.02), None))
        events.append(ev)
    rep = dict(frames=len(fr), duration_s=round(fr[-1]["t"], 1), falls=sum(e["kind"] == "fall" for e in events),
               recovered=sum(e["kind"] == "fall" and e["outcome"] == "stood" for e in events),
               standing_tilt_excursions_not_counted=spikes, events=events)
    (a.trial_dir / "continuous_report.json").write_text(json.dumps(rep, indent=1))
    print(f"session {rep['duration_s']} s, falls {rep['falls']}, recovered {rep['recovered']}")
    for e in events:
        st = e.get("stand", {})
        print(f" {e['kind']:7s} t={e['t_fall']:6.1f} up={e['start_up_body']} tilt={e['start_tilt_deg']:5.1f} q0={e['start_q_cmd']} "
              f"att={e['attempts']} up_in={e['t_to_upright_s']} latch_in={e['t_to_standing_latch_s']} peak={e['peak_tilt_deg']} "
              f"stand_max_tilt={st.get('max_tilt_deg')} neutral_in={st.get('t_to_neutral_s')} "
              f"return_tilt={st.get('neutral_return_max_tilt_deg')} held={st.get('held_neutral_s_before_next_fall')} {e['outcome']}"
              + (" POSSIBLE FALSE DETECTION" if e.get("possible_false_detection") else ""))
        for i, kd in enumerate(e["attempt_boundaries"]):
            print(f"     attempt {i + 2}: {kd}")
    if spikes:
        print(f" standing tilt excursions >= {UPRIGHT} deg not counted as falls: {spikes}")


if __name__ == "__main__":
    main()

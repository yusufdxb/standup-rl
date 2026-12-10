"""Markdown table from study_mech summaries. python -I mech_table.py <summary.json> [<summary2.json> label1 label2]"""
import json, sys
def rows(path):
    return json.load(open(path))["summary"]
d = rows(sys.argv[1])
if len(sys.argv) > 2:   # comparison table: success of two policies on matched conditions
    e = rows(sys.argv[2]); la, lb = sys.argv[3], sys.argv[4]
    print(f"| condition | {la} | {lb} |\n|---|---|---|")
    for k in d:
        if k in e:
            f = lambda s: f"{s['success']*100:.1f}% [{s['wilson95'][0]*100:.1f}, {s['wilson95'][1]*100:.1f}]"
            print(f"| {k} | {f(d[k])} | {f(e[k])} |")
    sys.exit()
print("| condition | success [Wilson 95% low] | median t_up s | episodes with over-speed: settle / policy first 1 s / later | back-driven first 1 s | peak joint speed / no-load | peak floor force N | peak joint-stop torque N m | actuator work +/- mJ |")
print("|---|---|---|---|---|---|---|---|---|")
for k, s in d.items():
    p = s["phases"]; a, b, c = p["settle"], p["policy_first1s"], p["policy_rest"]
    pk = max(b["peak_speed_ratio"], c["peak_speed_ratio"])
    ff = max(a["peak_floor_force_N"], b["peak_floor_force_N"], c["peak_floor_force_N"])
    st = max(a["peak_stop_torque_Nm"], b["peak_stop_torque_Nm"], c["peak_stop_torque_Nm"])
    wp = b["mean_pos_work_mJ"] + c["mean_pos_work_mJ"]; wn = b["mean_neg_work_mJ"] + c["mean_neg_work_mJ"]
    tu = s["median_t_up_s"]
    print(f"| {k} | {s['success']*100:.1f}% [{s['wilson95'][0]*100:.1f}] | {tu if tu is None else round(tu, 2)} | "
          f"{a['eps_overspeed']:.2f} / {b['eps_overspeed']:.2f} / {c['eps_overspeed']:.2f} | {b['eps_overspeed_backdriven']:.2f} | "
          f"{pk:.2f} | {ff:.1f} | {st:.3f} | {wp:.0f} / {wn:.0f} |")

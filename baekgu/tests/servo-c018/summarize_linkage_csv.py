"""Summarize eval_walk_load.py --csv output: one line per run (label, mass) x model x actuator group.

    python3 baekgu/tests/servo-c018/summarize_linkage_csv.py /tmp/lkD/linkD.csv

stop = stop case; move = worst of forward/backward/left/right/turn. RMS and peak are the worst
leg in the group, in % of rated (0.98 N·m) and N·m. I = group mean current estimate (4 servos).
Shoulders do not depend on the linkage, so they are printed for the first model (joint side) only.
total_kg assumes the URDF total of 2.15 kg plus --extra_mass.
"""
import csv
import sys
from collections import defaultdict

RATED = 0.98
rows = list(csv.DictReader(open(sys.argv[1])))
order_models = list(dict.fromkeys(r["model"] for r in rows))
runs = list(dict.fromkeys((r["label"], float(r["extra_mass"])) for r in rows))
by = defaultdict(list)
for r in rows:
    by[(r["label"], float(r["extra_mass"]), r["model"], r["group"])].append(r)

print("label            total_kg model                group     falls  stopRMS%  moveRMS%  peakNm  sat%max  vel@lim%max  velPeak  I_stop  I_move  worst_case")
for label, m in runs:
    for model in order_models:
        for g in ("thigh", "knee") + (("shoulder",) if model == order_models[0] else ()):
            rs = by.get((label, m, model, g))
            if not rs:
                continue
            stop = [r for r in rs if r["case"] == "stop"][0]
            mv = [r for r in rs if r["case"] != "stop"]
            w = max(mv, key=lambda r: float(r["tau_rms_max"]))
            falls = sum(int(r["falls"]) for r in rs)
            print(f"{label[:16]:16s} {2.15 + m:7.2f}  {model[:20]:20s} {g:8s} {falls:5d}  {float(stop['tau_rms_max']) / RATED * 100:7.0f}  "
                  f"{float(w['tau_rms_max']) / RATED * 100:8.0f}  {max(float(r['tau_peak']) for r in rs):6.2f}  "
                  f"{max(float(r['sat_pct']) for r in mv):7.1f}  {max(float(r['vel_at_lim_pct']) for r in mv):11.1f}  "
                  f"{max(float(r['vel_peak']) for r in rs):7.2f}  {float(stop['current_group_mean_A']):6.2f}  "
                  f"{max(float(r['current_group_mean_A']) for r in mv):6.2f}  {w['case']}")
    print()

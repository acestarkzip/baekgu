"""Read the original 120 Hz stand.csv without Isaac Sim or extra packages."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

def analyze(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) != 3600:
        raise ValueError(f"INCOMPLETE: {len(rows)}/3600 samples")
    for i, row in enumerate(rows, 1):
        if row["phase"] != "stand" or abs(float(row["time_s"]) - i/120) > 1e-6:
            raise ValueError(f"Bad phase or timestamp at sample {i}")
        if not all(math.isfinite(float(v)) for k,v in row.items() if k != "phase"):
            raise ValueError("Non-finite sample")
    rms = lambda k: math.sqrt(sum(float(r[k])**2 for r in rows)/len(rows))
    h = [float(r["height_m"]) for r in rows]
    roll, pitch = rms("roll_deg"), rms("pitch_deg")
    drift = max(h[-120:])-min(h[-120:])
    violations = 0
    limits = {"shoulder":(-.7854,.7854),"thigh":(-1.5708,.3491),"shin":(.2269,1.5708)}
    for r in rows:
        for leg in ("lf","rf","lb","rb"):
            for joint,(lo,hi) in limits.items():
                q=float(r[f"{leg}_{joint}_rad"])
                violations += int(q < lo-.02 or q > hi+.02)
    ok = (roll <= 5 and pitch <= 5 and drift <= .02 and min(h) >= .12
          and max(abs(float(r[k])) for r in rows for k in ("roll_deg","pitch_deg")) <= 45
          and violations == 0)
    return {"samples":len(rows),"duration_sim_s":float(rows[-1]["time_s"]),
            "roll_rms_deg":roll,"pitch_rms_deg":pitch,"min_height_m":min(h),
            "final_height_m":h[-1],"final_1s_range_m":drift,
            "limit_violating_samples":violations,
            "csv_sha256":hashlib.sha256(path.read_bytes()).hexdigest(),
            "stand_smoke":"PASS" if ok else "FAIL","contact":"NOT_RUN","full_g01":"NOT_RUN"}

if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv",type=Path)
    args=p.parse_args()
    try:
        result=analyze(args.csv)
        print(json.dumps(result,indent=2))
        raise SystemExit(0 if result["stand_smoke"]=="PASS" else 1)
    except (ValueError, KeyError, OSError) as e:
        print(f"NOT_VERIFIED: {e}")
        raise SystemExit(2)

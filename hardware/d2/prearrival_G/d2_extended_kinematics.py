#!/usr/bin/env python3
"""Sample D2 planar closure through thigh +0.70 rad; this is not collision checking."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parents[2] / "experiments/gait-c018/linkage/step_d"
sys.path.insert(0, str(MODEL_DIR))
from model import evaluate  # noqa: E402
from validation_helpers import poses  # noqa: E402


def main():
    x = np.array(json.loads((MODEL_DIR / "candidates.json").read_text())["D2"])
    rows = []
    for t in range(10, 71, 5):
        for k in (-0.52, -0.57, -0.62, -0.67, -0.72, -0.77, -0.82, -0.85):
            th = t / 100
            m, dt, dk, g1, g2, _ = evaluate(x, np.array([th]), np.array([k]))
            valid = bool(np.isfinite(m[0]) and np.isfinite(dt[0]) and np.isfinite(dk[0])
                         and g1[0] > 0 and g2[0] > 0)
            p = poses(x, th, k) if valid else {}
            row = dict(q_thigh_rad=f"{th:.2f}", q_knee_rad=f"{k:.2f}",
                       closure1_mm=f"{g1[0]:.6f}", closure2_mm=f"{g2[0]:.6f}",
                       valid_closure=int(valid),
                       scope="PLANAR_KINEMATICS_ONLY_NOT_3D_COLLISION")
            for point in ("T", "S", "K", "P", "A", "B", "C", "foot_URDF"):
                for i, axis in enumerate(("u", "v")):
                    row[f"{point}_{axis}_mm"] = f"{p[point][i]:.6f}" if valid else ""
            rows.append(row)
    dest = HERE / "d2_extended_kinematics_010_070.csv"
    with dest.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} planar poses; valid={sum(r['valid_closure'] for r in rows)}; "
          f"minimum closure={min(min(float(r['closure1_mm']), float(r['closure2_mm'])) for r in rows):.6f} mm")


if __name__ == "__main__":
    main()

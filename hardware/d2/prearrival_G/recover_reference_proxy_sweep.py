#!/usr/bin/env python3
"""Recover only intact proxy measurements; missing measurements remain blank.

The original calculation and placement script were not committed. This does not
recompute geometry. Source records were checked for duplicate consistency and
are stored separately so this script is reproducible without Git history.
"""
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
PAIRS = (
    "thigh_servo_vs_thigh", "thigh_vs_holder", "thigh_vs_outer_shoulder",
    "thigh_vs_carrier", "thigh_vs_original_servo_arm", "knee_servo_vs_thigh",
)
KNEES = (-0.52, -0.57, -0.62, -0.67, -0.72, -0.77, -0.82, -0.85)


def main():
    known = json.loads((HERE / "reference_proxy_surviving_values.json").read_text())
    assert set(known) == {"0.10", "0.15", "0.55", "0.60"}
    assert all(set(values) == set(PAIRS) for values in known.values())
    dest = HERE / "gait_range_reference_proxy_sweep.csv"
    fields = ["q_thigh_rad", "q_knee_rad", "pair", "clearance_mm",
              "intersection_volume_mm3", "status", "scope_note"]
    with dest.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for thigh_tick in range(10, 61, 5):
            thigh = f"{thigh_tick / 100:.2f}"
            for knee in KNEES:
                for pair in PAIRS:
                    values = known.get(thigh, {}).get(pair)
                    writer.writerow(dict(
                        q_thigh_rad=thigh, q_knee_rad=f"{knee:.2f}", pair=pair,
                        clearance_mm=values[0] if values else "",
                        intersection_volume_mm3=values[1] if values else "",
                        status="RECOVERED_REFERENCE_PROXY" if values else "NOT_CAPTURED",
                        scope_note=("Original proxy result; knee-independent values repeated "
                                    "per original report. No D2 moving-link clearance." if values
                                    else "Original computation unavailable; do not infer clearance.")))
    assert "truncated" not in dest.read_text().lower()
    with dest.open(newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 88 * len(PAIRS)
    assert len({(r['q_thigh_rad'], r['q_knee_rad']) for r in rows}) == 88
    assert sum(r['status'] == 'NOT_CAPTURED' for r in rows) == 56 * len(PAIRS)
    print(f"{dest}: 88 poses; 32 recovered, 56 NOT_CAPTURED")


if __name__ == "__main__":
    main()

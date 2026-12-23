#!/usr/bin/env python3
"""Extract all below-threshold pairs and reproducible policy #2 sweep totals."""
import csv
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def main():
    findings = {}
    for name in ('initial', 'candidate'):
        path = HERE / f'policy2_{name}_sweep.csv'
        with path.open(newline='') as f:
            rows = list(csv.DictReader(f))
        poses = {(r['q_thigh_rad'], r['q_knee_rad']) for r in rows}
        flagged = [r for r in rows if r['status'] != 'CLEAR_PROXY_ONLY']
        assert len(rows) == 13072 and len(poses) == 304
        assert 'truncated' not in path.read_text().lower()
        if name == 'candidate':
            with (HERE/'policy2_candidate_under_2mm.csv').open('w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
                writer.writeheader(); writer.writerows(flagged)
        findings[name] = {
            'source_csv_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'poses': len(poses), 'pair_rows': len(rows),
            'overlap_rows': sum(r['status'] == 'OVERLAP' for r in rows),
            'review_gap_rows': sum(r['status'] == 'REVIEW_GAP' for r in rows),
            'flagged_poses': len({(r['q_thigh_rad'], r['q_knee_rad']) for r in flagged}),
            'minimum': min(rows, key=lambda r: float(r['gap_mm']))}
    (HERE/'policy2_findings.json').write_text(json.dumps(findings, indent=2)+'\n')
    print(json.dumps(findings, indent=2))


if __name__ == '__main__':
    main()

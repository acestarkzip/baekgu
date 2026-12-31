#!/usr/bin/env python3
"""Record affected-pair before/after minima from the committed sample CSVs."""
import csv
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent
FILES={'before':HERE.parent/'prearrival_H/policy2_candidate_sweep.csv',
       'after':HERE/'relief_candidate_sweep.csv',
       'stop_boundary':HERE/'relief_stop_boundary_sweep.csv'}


def main():
    results={}
    for name,path in FILES.items():
        with path.open(newline='') as f: rows=list(csv.DictReader(f))
        assert 'truncated' not in path.read_text().lower()
        pair=[r for r in rows if {r['part_a'],r['part_b']}=={'servo_crank','thigh'}]
        poses={(r['q_thigh_rad'],r['q_knee_rad']) for r in rows}
        assert len(poses)==(74 if name=='stop_boundary' else 304)
        assert len(pair)==len(poses) and len(rows)==len(poses)*43
        results[name]={'csv_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                       'poses':len(poses),'pair_rows':len(rows),
                       'overlap_rows':sum(r['status']=='OVERLAP' for r in rows),
                       'review_gap_rows':sum(r['status']=='REVIEW_GAP' for r in rows),
                       'affected_pair_minimum':min(pair,key=lambda r:float(r['gap_mm']))}
    (HERE/'relief_comparison.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results,indent=2))


if __name__=='__main__':main()

#!/usr/bin/env python3
"""Illustrate why a fixed S-motor register cannot express the knee rectangle."""
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

HERE=Path(__file__).resolve().parent
MODEL_DIR=HERE.parents[2]/'experiments/gait-c018/linkage/step_d'
sys.path.insert(0,str(MODEL_DIR))
from model import evaluate,wrap  # noqa: E402


def main():
    source=MODEL_DIR/'candidates.json';x=np.array(json.loads(source.read_text())['D2'])
    stance=evaluate(x,np.array([.35]),np.array([-.52]))[0][0]
    def motor(th,kn):
        return float(wrap(evaluate(x,np.array([th]),np.array([kn]))[0][0]-stance))
    rows=[]
    for th in (-.05,.35,.70):
        for kn in (-1.20,-.30):
            rows.append(dict(thigh_rad=th,knee_rad=kn,motor_relative_stance_rad=round(motor(th,kn),9)))
    path=HERE/'stop_servo_coupling.csv'
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
    fixed=motor(.35,-1.20)
    examples={str(th):brentq(lambda kn:motor(th,kn)-fixed,-1.57,-.23) for th in (-.05,.35,.70)}
    result={'status':'KINEMATIC_EXAMPLE_NOT_REGISTER_SETTINGS','reference_stance_rad':[.35,-.52],
            'same_motor_relative_stance_rad':fixed,'knee_angles_for_same_motor_rad':examples,
            'note':'S motor angle is relative to stance. Encoder zero, direction, gear loading, physical stops and sensor error are unmeasured.',
            'source_sha256':{n:hashlib.sha256(p.read_bytes()).hexdigest() for n,p in
                             [('script',Path(__file__).resolve()),('model',MODEL_DIR/'model.py'),('candidate',source)]}}
    (HERE/'stop_servo_coupling.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()

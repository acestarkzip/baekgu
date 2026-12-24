#!/usr/bin/env python3
"""Check product-distance calculation against OCC 3D extrusion examples."""
import json
from pathlib import Path

import FreeCAD as App
import numpy as np

import run_proxy_sweep as sweep


def to_solid(part):
    face, (z0, z1) = part
    solid = face.extrude(App.Vector(0, 0, z1-z0))
    solid.translate(App.Vector(0, 0, z0))
    return solid


def check(a, b, label):
    gap, volume = sweep.compare(a, b)
    x, y = to_solid(a), to_solid(b)
    actual_gap = x.distToShape(y)[0]
    actual_volume = x.common(y).Volume
    assert abs(gap-actual_gap) < 1e-6, (label, gap, actual_gap)
    assert abs(volume-actual_volume) < 1e-5, (label, volume, actual_volume)


def main():
    rect = sweep.rectangle
    check((rect([0,0], 10, 10, 0), [0,5]), (rect([20,0], 10, 10, 0), [0,5]), 'separated XY')
    check((rect([0,0], 10, 10, 0), [0,5]), (rect([0,0], 10, 10, 0), [8,10]), 'separated Z')
    check((rect([0,0], 10, 10, 0), [0,5]), (rect([3,0], 10, 10, 0), [2,7]), 'overlap')
    cfg = json.loads((Path(__file__).parent/'dual_servo_stack_candidate.json').read_text())
    candidate = np.array(json.loads((sweep.MODEL_DIR/'candidates.json').read_text())['D2'])
    for th, kn in [(0.1,-0.52),(0.35,-0.52),(0.7,-0.85),(-0.05,-1.20),(0.70,-0.30)]:
        parts = {**sweep.fixed_geometry(cfg), **sweep.moving_geometry(cfg,sweep.poses(candidate,th,kn))}
        for a,b in [('thigh_servo','knee_servo'),('thigh','servo_crank'),
                    ('rocker','thigh'),('long_link','short_link'),('carrier','thigh')]:
            check(parts[a], parts[b], (th,kn,a,b))
    print('3D OCC extrusion examples match planar-product distances and volumes')


if __name__ == '__main__':
    main()

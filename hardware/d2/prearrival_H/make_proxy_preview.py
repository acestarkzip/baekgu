#!/usr/bin/env python3
"""Generate an OpenSCAD preview of the same provisional envelope input."""
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parents[2] / "experiments/gait-c018/linkage/step_d"
sys.path.insert(0, str(MODEL_DIR))
from validation_helpers import poses  # noqa: E402


def main():
    path = HERE / 'dual_servo_stack_candidate.json'
    cfg = json.loads(path.read_text()); case = cfg['case']; carrier = cfg['carrier']
    x = np.array(json.loads((MODEL_DIR/'candidates.json').read_text())['D2'])
    p = poses(x, .35, -.52)
    pocket_l = case['length_mm'] + 2 * cfg['fit']['body_pocket_clearance_mm']
    pocket_w = case['in_plane_height_mm'] + 2 * cfg['fit']['body_pocket_clearance_mm']
    wall = carrier['wall_mm']
    placements = []
    for name, axis, angle in [('T', p['T'], case['t_angle_deg']), ('S', p['S'], case['s_angle_deg'])]:
        a = math.radians(angle); offset = case['length_mm']/2-case['axis_from_near_end_mm']
        center = [axis[0]+offset*math.cos(a), axis[1]+offset*math.sin(a)]
        placements.append((name, center, angle))
    def rect(center, angle, length, width):
        return f'translate([{center[0]:.8f},{center[1]:.8f}]) rotate({angle:.8f}) square([{length:.8f},{width:.8f}],center=true);'
    def cap(a, b, width):
        return f'hull() {{ translate([{a[0]:.8f},{a[1]:.8f}]) circle(d={width}); translate([{b[0]:.8f},{b[1]:.8f}]) circle(d={width}); }}'
    def extrude(z, text):
        return f'translate([0,0,{z[0]}]) linear_extrude(height={z[1]-z[0]}) {{ {text} }}'
    outer = ' '.join(rect(center, angle, pocket_l+2*wall, pocket_w+2*wall) for _,center,angle in placements)
    inner = ' '.join(rect(center, angle, pocket_l, pocket_w) for _,center,angle in placements)
    bridge = cap(p['T'], p['S'], carrier['bridge_width_mm'])
    frame = f'difference() {{ union() {{ {outer} {bridge} }} union() {{ {inner} }} }}'
    lines = ['// GENERATED PROXY PREVIEW; NOT AN OUTPUT-READY LEG',
             '// config sha256: '+hashlib.sha256(path.read_bytes()).hexdigest(),
             '// Missing horns, shafts, retention, bearings, pins, body, cables and stops.',
             '$fn=96;', 'assert($preview, "Preview-only proxy: manufacturing export blocked");',
             'color("lightgray",0.8) '+extrude([carrier['z_min_mm'],carrier['z_max_mm']],frame)]
    for _, center, angle in placements:
        lines.append('color("blue",0.25) '+extrude([case['z_min_mm'],case['z_max_mm']],rect(center,angle,case['length_mm'],case['in_plane_height_mm'])))
    segments = {'thigh':('T','K'), 'shin':('K','foot_URDF'), 'servo_crank':('S','C'),
                'knee_crank':('K','P'), 'long_link':('A','P'), 'short_link':('B','C')}
    colors = {'thigh':'silver','shin':'green','servo_crank':'orange','knee_crank':'red',
              'long_link':'purple','short_link':'yellow'}
    for name, (a, b) in segments.items():
        lines.append(f'color("{colors[name]}") '+extrude(cfg['z_intervals_mm'][name],cap(p[a],p[b],cfg['capsule_widths_mm'][name])))
    rocker = f'union() {{ {cap(p["T"],p["A"],cfg["capsule_widths_mm"]["rocker"])} {cap(p["T"],p["B"],cfg["capsule_widths_mm"]["rocker"])} }}'
    lines.append('color("cyan") '+extrude(cfg['z_intervals_mm']['rocker'],rocker))
    output = HERE/'dual_servo_proxy_preview.scad';output.write_text('\n'.join(lines)+'\n')
    print(f'{output}: stance q_thigh=0.35, q_knee=-0.52; preview only')


if __name__ == '__main__':
    main()

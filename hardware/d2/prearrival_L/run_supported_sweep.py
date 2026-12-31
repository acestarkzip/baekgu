#!/usr/bin/env python3
"""Re-run D2 clearance with the candidate far-side shaft/bearing bridge.

This remains an extruded-envelope proxy. The intentional coaxial contacts and
the missing shoulder mounting ears are recorded in the input/summary; no output
from this script is a complete CAD interference proof.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np
import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent
D2 = HERE.parent
I = D2 / 'prearrival_I'
H = D2 / 'prearrival_H'
MODEL = HERE.parents[2] / 'experiments/gait-c018/linkage/step_d'
sys.path.insert(0, str(I)); sys.path.insert(0, str(H)); sys.path.insert(0, str(MODEL))
import run_relief_sweep as relief  # noqa: E402
import run_proxy_sweep as old  # noqa: E402
from model import evaluate  # noqa: E402
from validation_helpers import poses  # noqa: E402


def supported_geometry(cfg, support):
    """Fixed service parts as planar faces with explicit axial intervals."""
    fixed = old.fixed_geometry(cfg)
    T, S = np.array([0.0, 0.0]), np.array([-20.0, -20.0])
    bearing = support['far_bearing']
    bridge_cfg = support['support_bridge']
    outer_d = bearing['outside_diameter_mm'] + 2 * bridge_cfg['bearing_boss_wall_mm']
    bridge = old.capsule(T, S, outer_d)
    hole_r = (bearing['outside_diameter_mm'] + bearing['carrier_bore_diametral_clearance_mm']) / 2
    for axis in (T, S):
        bridge = bridge.cut(old.circle(axis, hole_r))
    bridge = bridge.removeSplitter()
    if not bridge.isValid() or bridge.Area <= 0:
        raise ValueError('invalid bearing bridge proxy')
    z_bridge = tuple(bridge_cfg['z_interval_mm'])
    fixed['support_bridge'] = (bridge, z_bridge)
    inner_r = (bearing['bore_mm'] - support['bearing_inner_radial_clearance_mm']) / 2
    for name, axis in (('support_bearing_T', T), ('support_bearing_S', S)):
        outer = old.circle(axis, bearing['outside_diameter_mm'] / 2)
        inner = old.circle(axis, inner_r)
        ring = outer.cut(inner).removeSplitter()
        if not ring.isValid() or ring.Area <= 0:
            raise ValueError(f'invalid annular bearing proxy: {name}')
        fixed[name] = (ring, tuple(bearing['z_interval_mm']))
    shaft_r = support['extension_shaft_diameter_mm'] / 2
    shaft_z = tuple(support['extension_shaft_z_interval_mm'])
    fixed['support_shaft_T'] = (old.circle(T, shaft_r), shaft_z)
    fixed['support_shaft_S'] = (old.circle(S, shaft_r), shaft_z)
    return fixed


def tapered_capsule(p, q, width_p, width_q):
    """Convex tapered link segment with rounded end caps."""
    p, q = np.asarray(p, dtype=float), np.asarray(q, dtype=float)
    delta = q - p; length = float(np.linalg.norm(delta)); u = delta / length
    n = np.array([-u[1], u[0]])
    points = [p + n * width_p / 2, q + n * width_q / 2,
              q - n * width_q / 2, p - n * width_p / 2]
    vecs = [App.Vector(float(x), float(y), 0) for x, y in points]
    poly = Part.Face(Part.makePolygon(vecs + [vecs[0]]))
    face = poly.fuse([old.circle(p, width_p / 2), old.circle(q, width_q / 2)]).removeSplitter()
    if not face.isValid() or face.Area <= 0:
        raise ValueError('invalid tapered crank segment')
    return face


def crank_profile(pose, cfg, support):
    """Use a short local 16 mm root pad and retain a 12 mm distal outline."""
    profile = support['candidate_crank_profile']
    S = np.asarray(pose['S'], dtype=float); C = np.asarray(pose['C'], dtype=float)
    length = float(np.linalg.norm(C - S)); direction = (C - S) / length
    stations = [list(pair) for pair in profile['stations_mm_width_mm']]
    if abs(stations[-1][0] - length) > 0.05 or any(stations[i][0] >= stations[i+1][0]
                                                   for i in range(len(stations)-1)):
        raise ValueError('crank profile stations do not match the current D2 crank length')
    stations[-1][0] = length
    segments = []
    for (d0, w0), (d1, w1) in zip(stations, stations[1:]):
        a, b = S + direction * d0, S + direction * d1
        segments.append(tapered_capsule(a, b, w0, w1))
    shape = segments[0].fuse(segments[1:]).removeSplitter()
    boss_r = (cfg['thigh_relief']['servo_horn_outer_diameter_mm'] / 2 +
              cfg['fit']['horn_fit_clearance_mm'])
    shape = shape.fuse(old.circle(S, boss_r)).removeSplitter()
    if not shape.isValid() or shape.Area <= 0:
        raise ValueError('invalid tapered S-C crank profile')
    return shape


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stop-boundary', action='store_true')
    parser.add_argument('--quick', action='store_true')
    args = parser.parse_args()
    if args.quick and args.stop_boundary:
        parser.error('choose one mode')
    support_path = HERE / 'support_candidate_inputs.json'
    support = json.loads(support_path.read_text())
    placement_path = I / 'relief_candidate_input.json'
    cfg = json.loads(placement_path.read_text())
    cfg['carrier']['z_max_mm'] = support['support_architecture']['existing_carrier_z_max_adjustment_mm']
    cfg['z_intervals_mm'] = support['candidate_z_intervals_mm']
    if not math.isclose(cfg['z_intervals_mm']['servo_crank'][1] - cfg['z_intervals_mm']['servo_crank'][0],
                        support['candidate_crank_thickness_mm']):
        raise ValueError('crank axial interval disagrees with candidate thickness')
    x = np.array(json.loads((MODEL / 'candidates.json').read_text())['D2'])
    _, thigh_local = relief.prepare_thigh(cfg)
    fixed = supported_geometry(cfg, support['support_architecture'])
    exclusions = {frozenset(p) for p in cfg['excluded_pairs']}
    exclusions.update({
        frozenset(('support_shaft_T', 'thigh')),
        frozenset(('support_shaft_T', 'rocker_left')),
        frozenset(('support_shaft_T', 'rocker_right')),
        frozenset(('support_shaft_S', 'servo_crank')),
        frozenset(('support_shaft_T', 'support_bearing_T')),
        frozenset(('support_shaft_S', 'support_bearing_S')),
        frozenset(('support_shaft_T', 'support_bridge')),
        frozenset(('support_shaft_S', 'support_bridge')),
        frozenset(('support_shaft_T', 'thigh_servo')),
        frozenset(('support_shaft_S', 'knee_servo')),
        frozenset(('support_bearing_T', 'support_bridge')),
        frozenset(('support_bearing_S', 'support_bridge')),
    })
    if args.quick:
        pose_pairs = [(-5, -120), (70, -30), (-7, -122), (-7, -28),
                      (72, -122), (72, -28), (35, -52)]
        prefix = 'supported_quick'
    elif args.stop_boundary:
        t_stop = cfg['provisional_stop_targets_centirad']['thigh']
        k_stop = cfg['provisional_stop_targets_centirad']['knee']
        pose_pairs = (list(itertools.product(t_stop, [k_stop[0], *cfg['knee_centirad'], k_stop[1]])) +
                      list(itertools.product(cfg['thigh_centirad'], k_stop)))
        prefix = 'supported_stop_boundary'
    else:
        pose_pairs = list(itertools.product(cfg['thigh_centirad'], cfg['knee_centirad']))
        prefix = 'supported_candidate'
    rows = []
    for ti, ki in pose_pairs:
        th, kn = ti / 100, ki / 100
        _, _, _, m1, m2, _ = evaluate(x, np.array([th]), np.array([kn]))
        if min(m1[0], m2[0]) <= 0:
            raise ValueError(f'D2 loop closure failed at {th}, {kn}')
        p = poses(x, th, kn)
        moving = relief.moving(cfg, p, th, thigh_local)
        moving['servo_crank'] = (crank_profile(p, cfg, support), cfg['z_intervals_mm']['servo_crank'])
        geom = {**fixed, **moving}
        for a, b in itertools.combinations(sorted(geom), 2):
            if frozenset((a, b)) in exclusions:
                continue
            gap, volume = old.compare(geom[a], geom[b])
            status = ('OVERLAP' if volume > 1e-6 or gap < 1e-7 else
                      'REVIEW_GAP' if gap < cfg['investigate_clearance_below_mm'] else
                      'CLEAR_PROXY_ONLY')
            rows.append({'q_thigh_rad': f'{th:.2f}', 'q_knee_rad': f'{kn:.2f}',
                         'part_a': a, 'part_b': b, 'gap_mm': f'{gap:.6f}',
                         'overlap_volume_mm3': f'{volume:.6f}', 'status': status})
    out = HERE / f'{prefix}_sweep.csv'
    with out.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader(); writer.writerows(rows)
    sources = {
        'support_input': support_path,
        'placement_input': placement_path,
        'sweep_script': Path(__file__).resolve(),
        'scad': D2 / 'prearrival_G/parametric_d2_single_leg.scad',
        'base_geometry': H / 'run_proxy_sweep.py',
        'relief_geometry': I / 'run_relief_sweep.py',
        'd2_model': MODEL / 'model.py',
        'pose_helper': MODEL / 'validation_helpers.py',
        'd2_candidate': MODEL / 'candidates.json'
    }
    summary = {
        'status': 'PROXY_ONLY_NOT_PRODUCTION', 'pose_count': len(pose_pairs),
        'pair_rows': len(rows),
        'overlap_rows': sum(r['status'] == 'OVERLAP' for r in rows),
        'review_gap_rows': sum(r['status'] == 'REVIEW_GAP' for r in rows),
        'minimum_gap_mm': min(float(r['gap_mm']) for r in rows),
        'minimum_row': min(rows, key=lambda r: float(r['gap_mm'])),
        'support_bridge_area_mm2': fixed['support_bridge'][0].Area,
        'support_bridge_volume_mm3': fixed['support_bridge'][0].Area *
            (fixed['support_bridge'][1][1] - fixed['support_bridge'][1][0]),
        'carrier_z_max_mm': cfg['carrier']['z_max_mm'],
        'candidate_crank_profile': support['candidate_crank_profile'],
        'candidate_z_intervals_mm': cfg['z_intervals_mm'],
        'support_architecture': support['support_architecture'],
        'excluded_intended_interfaces': sorted([sorted(p) for p in exclusions]),
        'omitted': cfg['omitted'] + support['omitted_or_unverified'],
        'freecad_version': App.Version(), 'numpy_version': np.__version__,
        'input_sha256': {name: hashlib.sha256(path.read_bytes()).hexdigest()
                         for name, path in sources.items()}
    }
    (HERE / f'{prefix}_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()

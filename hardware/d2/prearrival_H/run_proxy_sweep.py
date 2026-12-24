#!/usr/bin/env python3
"""Reproducible 3D *extruded envelope* candidate, not a production assembly.

Requires FreeCAD Python modules, numpy and scipy. XY geometry is an OCC planar
face and each solid is its Cartesian product with the configured Z interval.
The exact product distance combines OCC planar distance and Z separation;
intersection volume is planar common area times Z overlap. Joint shafts,
bearings and original robot geometry are not represented.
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

try:
    import FreeCAD as App
    import Part
except ImportError as exc:
    raise SystemExit("FreeCAD Python modules required: set PYTHONPATH=/usr/lib/freecad/lib") from exc

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parents[2] / "experiments/gait-c018/linkage/step_d"
sys.path.insert(0, str(MODEL_DIR))
from model import S, evaluate  # noqa: E402
from validation_helpers import poses  # noqa: E402


def rectangle(center, length, width, angle):
    a = math.radians(angle)
    u, v = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    c = np.asarray(center, dtype=float)
    points = [c + s * length / 2 * u + t * width / 2 * v for s, t in
              [(-1, -1), (1, -1), (1, 1), (-1, 1)]]
    pts = [App.Vector(float(p[0]), float(p[1]), 0) for p in points]
    return Part.Face(Part.makePolygon(pts + [pts[0]]))


def circle(center, radius):
    p = App.Vector(float(center[0]), float(center[1]), 0)
    return Part.Face(Part.Wire([Part.makeCircle(radius, p)]))


def capsule(p, q, width):
    p, q = np.asarray(p, dtype=float), np.asarray(q, dtype=float)
    d = q - p
    rect = rectangle((p + q) / 2, float(np.linalg.norm(d)), width,
                     math.degrees(math.atan2(d[1], d[0])))
    return rect.fuse([circle(p, width / 2), circle(q, width / 2)]).removeSplitter()


def fixed_geometry(cfg):
    case = cfg['case']; carrier = cfg['carrier']; fit = cfg['fit']['body_pocket_clearance_mm']
    t, s = np.array([0., 0.]), S
    inner, outer = [], []
    length = case['length_mm'] + 2 * fit
    width = case['in_plane_height_mm'] + 2 * fit
    for axis, angle in ((t, case['t_angle_deg']), (s, case['s_angle_deg'])):
        u = np.array([math.cos(math.radians(angle)), math.sin(math.radians(angle))])
        center = axis + (case['length_mm'] / 2 - case['axis_from_near_end_mm']) * u
        inner.append(rectangle(center, length, width, angle))
        outer.append(rectangle(center, length + 2 * carrier['wall_mm'],
                               width + 2 * carrier['wall_mm'], angle))
    # A short central web joins the inner-facing collar walls. The subtraction
    # of both pockets is intentional; this does not establish axial retention.
    bridge = capsule(t, s, carrier['bridge_width_mm'])
    frame = outer[0].fuse([outer[1], bridge]).cut(inner[0].fuse(inner[1])).removeSplitter()
    # Adjacent coplanar faces can remain split in OCC. Check the corresponding
    # extruded boolean instead of relying on the number of planar faces.
    assert frame.Faces and frame.isValid(), "invalid carrier footprint"
    height = carrier['z_max_mm'] - carrier['z_min_mm']
    extrude = lambda shape: shape.extrude(App.Vector(0, 0, height))
    solid = extrude(outer[0]).fuse([extrude(outer[1]), extrude(bridge)]).cut(
        extrude(inner[0]).fuse(extrude(inner[1]))).removeSplitter()
    assert solid.isValid() and len(solid.Solids) == 1, "carrier envelope is disconnected"
    assert abs(solid.Volume - frame.Area * height) < 1e-4, "planar and 3D carrier disagree"
    zcase = (case['z_min_mm'], case['z_max_mm'])
    return {'carrier': (frame, (carrier['z_min_mm'], carrier['z_max_mm'])),
            'thigh_servo': (inner[0], zcase), 'knee_servo': (inner[1], zcase)}


def moving_geometry(cfg, p):
    widths = cfg['capsule_widths_mm']; z = cfg['z_intervals_mm']
    segments = {'thigh': ('T', 'K'), 'shin': ('K', 'foot_URDF'),
                'servo_crank': ('S', 'C'), 'knee_crank': ('K', 'P'),
                'long_link': ('A', 'P'), 'short_link': ('B', 'C')}
    result = {n: (capsule(p[a], p[b], widths[n]), z[n]) for n, (a, b) in segments.items()}
    rocker = capsule(p['T'], p['A'], widths['rocker']).fuse(
        capsule(p['T'], p['B'], widths['rocker'])).removeSplitter()
    result['rocker'] = (rocker, z['rocker'])
    return result


def compare(a, b):
    face_a, za = a; face_b, zb = b
    xy = face_a.distToShape(face_b)[0]
    dz = max(za[0] - zb[1], zb[0] - za[1], 0.)
    gap = math.hypot(xy, dz)
    overlap_z = max(0., min(za[1], zb[1]) - max(za[0], zb[0]))
    vol = face_a.common(face_b).Area * overlap_z if overlap_z > 0 and xy < 1e-7 else 0.
    return gap, vol


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=HERE/'dual_servo_stack_candidate.json')
    parser.add_argument('--prefix', default='dual_servo_proxy')
    args = parser.parse_args()
    if Path(args.prefix).name != args.prefix:
        parser.error('prefix must be a file name without a directory')
    cfg_path = args.config.resolve()
    cfg = json.loads(cfg_path.read_text())
    # This simplified collar is a constant cross-section. A nonzero signed body
    # fit must also adjust the axial pocket, which this prototype cannot model.
    if cfg['fit']['body_pocket_clearance_mm'] != 0:
        raise ValueError('Nonzero 3D pocket fit is unsupported by this proxy')
    if not math.isclose(cfg['case']['z_max_mm'] - cfg['case']['z_min_mm'],
                        cfg['case']['axial_width_mm'], abs_tol=1e-9):
        raise ValueError('Case axial extent and width do not agree')
    if any(z[1] <= z[0] for z in cfg['z_intervals_mm'].values()):
        raise ValueError('Invalid moving solid axial interval')
    x = np.array(json.loads((MODEL_DIR / 'candidates.json').read_text())['D2'])
    fixed = fixed_geometry(cfg)
    exclusions = {frozenset(p) for p in cfg['excluded_pairs']}
    rows = []
    for ti in cfg['thigh_centirad']:
        for ki in cfg['knee_centirad']:
            th, kn = ti / 100, ki / 100
            _, _, _, m1, m2, _ = evaluate(x, np.array([th]), np.array([kn]))
            if min(m1[0], m2[0]) <= 0:
                raise ValueError(f"invalid D2 loop closure at {th}, {kn}")
            all_parts = {**fixed, **moving_geometry(cfg, poses(x, th, kn))}
            for a, b in itertools.combinations(sorted(all_parts), 2):
                if frozenset((a, b)) in exclusions:
                    continue
                distance, volume = compare(all_parts[a], all_parts[b])
                rows.append({'q_thigh_rad': f'{th:.2f}', 'q_knee_rad': f'{kn:.2f}',
                             'part_a': a, 'part_b': b, 'gap_mm': f'{distance:.6f}',
                             'overlap_volume_mm3': f'{volume:.6f}',
                             'status': ('OVERLAP' if volume > 1e-6 else
                                        'REVIEW_GAP' if distance < cfg['investigate_clearance_below_mm'] else 'CLEAR_PROXY_ONLY')})
    out = HERE / f'{args.prefix}_sweep.csv'
    with out.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
        w.writeheader(); w.writerows(rows)
    sources = {'placement': cfg_path, 'sweep_script': Path(__file__).resolve(),
               'd2_model': MODEL_DIR/'model.py', 'pose_helper': MODEL_DIR/'validation_helpers.py',
               'd2_candidate': MODEL_DIR/'candidates.json'}
    summary = {'status': 'PROXY_ONLY_NOT_PRODUCTION', 'poses': len(cfg['thigh_centirad'])*len(cfg['knee_centirad']),
               'pair_rows': len(rows), 'overlap_rows': sum(r['status']=='OVERLAP' for r in rows),
               'review_gap_rows': sum(r['status']=='REVIEW_GAP' for r in rows),
               'minimum_gap_mm': min(float(r['gap_mm']) for r in rows),
               'input_sha256': {name: hashlib.sha256(path.read_bytes()).hexdigest() for name,path in sources.items()},
               'freecad_version': App.Version(), 'numpy_version': np.__version__,
               'excluded_pairs': cfg['excluded_pairs'], 'omitted': cfg['omitted']}
    (HERE/f'{args.prefix}_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()

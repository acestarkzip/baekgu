#!/usr/bin/env python3
"""D2 clearance study with horn envelopes and a fixed thigh relief.

The 2D CSG is extruded through the recorded axial intervals. The thigh relief
is one fixed profile, not a per-pose alteration. This remains a proxy study:
it is not a complete mechanical assembly or a strength verification.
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
H = HERE.parent/'prearrival_H'
sys.path.insert(0, str(H))
import run_proxy_sweep as old  # noqa: E402
from model import S, evaluate  # noqa: E402
from validation_helpers import poses  # noqa: E402


def point(radius, angle):
    return App.Vector(radius*math.cos(angle), radius*math.sin(angle), 0)


def swept_horn_keepout(cfg):
    """Exact swept disk around S in the zero-angle thigh frame."""
    r = cfg['thigh_relief']
    rr = (r['servo_horn_outer_diameter_mm']/2 + r['horn_fit_clearance_per_side_mm']
          + r['required_gap_mm'] + r['extra_gap_mm'])
    qmin,qmax = r['relief_sweep_joint_range_rad']
    radius = float(np.linalg.norm(S))
    if not 0 < rr < radius or qmin >= qmax or qmax-qmin >= math.pi:
        raise ValueError('Invalid relief sweep parameters')
    # At thigh angle q, fixed point S has local angle angle(S)-q.
    lo,hi = math.atan2(S[1],S[0])-qmax, math.atan2(S[1],S[0])-qmin
    mid = (lo+hi)/2
    outer,inner = radius+rr,radius-rr
    wire = Part.Wire([
        Part.Arc(point(outer,lo),point(outer,mid),point(outer,hi)).toShape(),
        Part.makeLine(point(outer,hi),point(inner,hi)),
        Part.Arc(point(inner,hi),point(inner,mid),point(inner,lo)).toShape(),
        Part.makeLine(point(inner,lo),point(outer,lo))])
    sector = Part.Face(wire)
    keepout = sector.fuse([old.circle([radius*math.cos(lo),radius*math.sin(lo)],rr),
                           old.circle([radius*math.cos(hi),radius*math.sin(hi)],rr)]).removeSplitter()
    assert keepout.isValid() and keepout.Area>0
    return keepout


def prepare_thigh(cfg):
    r=cfg['thigh_relief']; w=cfg['capsule_widths_mm']['thigh']
    boss=r['servo_horn_outer_diameter_mm']/2+r['horn_fit_clearance_per_side_mm']
    base=old.capsule([0,0],[0,-r['thigh_length_mm']],w).fuse(old.circle([0,0],boss)).removeSplitter()
    relieved=base.cut(swept_horn_keepout(cfg)).removeSplitter()
    # Confirm this *proxy footprint* has a connected physical extrusion.
    z=cfg['z_intervals_mm']['thigh']; v=App.Vector(0,0,z[1]-z[0])
    # Coplanar OCC faces may remain split despite a connected union. Fuse the
    # resulting extrusions before deciding whether the part is connected.
    solids=[face.extrude(v) for face in relieved.Faces]
    solid=solids[0].fuse(solids[1:]).removeSplitter() if len(solids)>1 else solids[0]
    if not (solid.isValid() and len(solid.Solids)==1 and 0<relieved.Area<=base.Area):
        raise ValueError('Relief splits thigh proxy or creates invalid shape')
    return base,relieved


def moving(cfg, p, q, thigh_local):
    # Ask the legacy 2D builder for each planar shape, then place the rocker,
    # B-C link, A-P link and K-P crank in symmetric side planes. The central
    # thigh, shin and 10 mm S-C crank stay between the two linkage layers.
    helper_cfg=dict(cfg)
    helper_cfg['z_intervals_mm']=dict(cfg['z_intervals_mm'])
    paired=('rocker','long_link','short_link','knee_crank')
    for name in paired:
        helper_cfg['z_intervals_mm'][name]=cfg['z_intervals_mm'][name+'_left']
    parts=old.moving_geometry(helper_cfg,p)
    for name in paired:
        shape=parts.pop(name)[0]
        parts[name+'_left']=(shape,cfg['z_intervals_mm'][name+'_left'])
        parts[name+'_right']=(shape.copy(),cfg['z_intervals_mm'][name+'_right'])
    thigh=thigh_local.copy();thigh.rotate(App.Vector(0,0,0),App.Vector(0,0,1),math.degrees(q))
    parts['thigh']=(thigh,cfg['z_intervals_mm']['thigh'])
    r=cfg['thigh_relief']; boss=r['servo_horn_outer_diameter_mm']/2+r['horn_fit_clearance_per_side_mm']
    crank=parts['servo_crank'][0].fuse(old.circle(p['S'],boss)).removeSplitter()
    parts['servo_crank']=(crank,cfg['z_intervals_mm']['servo_crank'])
    return parts


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--quick',action='store_true')
    parser.add_argument('--stop-boundary',action='store_true');args=parser.parse_args()
    if args.quick and args.stop_boundary:parser.error('choose one mode')
    path=HERE/'relief_candidate_input.json';cfg=json.loads(path.read_text())
    if cfg['fit']['body_pocket_clearance_mm'] != 0:
        raise ValueError('H proxy currently supports body pocket clearance 0 only')
    if not math.isclose(cfg['fit']['horn_fit_clearance_mm'],cfg['thigh_relief']['horn_fit_clearance_per_side_mm']):
        raise ValueError('Horn fit controls differ')
    for part, thickness in cfg.get('part_thickness_mm', {}).items():
        z0, z1 = cfg['z_intervals_mm'][part]
        if not math.isclose(z1-z0, thickness, abs_tol=1e-9):
            raise ValueError(f'{part} z interval does not match recorded thickness')
    import re
    scad=(HERE.parent/'prearrival_G/parametric_d2_single_leg.scad').read_text()
    for part, variable in [('thigh','THIGH_PLATE_T_MM'),('servo_crank','SERVO_CRANK_T_MM')]:
        found=re.search(r'\b'+variable+r'\s*=\s*([0-9]+(?:\.[0-9]+)?)\s*;',scad)
        if not found or not math.isclose(float(found.group(1)),cfg['part_thickness_mm'][part],abs_tol=1e-9):
            raise ValueError(f'{part} SCAD thickness disagrees with sweep input')
    x=np.array(json.loads((old.MODEL_DIR/'candidates.json').read_text())['D2'])
    base,thigh=prepare_thigh(cfg);fixed=old.fixed_geometry(cfg)
    exclusions={frozenset(p) for p in cfg['excluded_pairs']};rows=[]
    poses_centi=list(itertools.product(cfg['thigh_centirad'],cfg['knee_centirad']))
    if args.stop_boundary:
        t_stop=cfg['provisional_stop_targets_centirad']['thigh']
        k_stop=cfg['provisional_stop_targets_centirad']['knee']
        poses_centi=(list(itertools.product(t_stop, [k_stop[0],*cfg['knee_centirad'],k_stop[1]]))+
                     list(itertools.product(cfg['thigh_centirad'],k_stop)))
    for ti,ki in poses_centi:
        th,kn=ti/100,ki/100
        _,_,_,g1,g2,_=evaluate(x,np.array([th]),np.array([kn]))
        if min(g1[0],g2[0]) <= 0:raise ValueError('D2 loop closure failed')
        geom={**fixed,**moving(cfg,poses(x,th,kn),th,thigh)}
        pairs=[('servo_crank','thigh')] if args.quick else itertools.combinations(sorted(geom),2)
        for a,b in pairs:
            if frozenset((a,b)) in exclusions:continue
            gap,volume=old.compare(geom[a],geom[b])
            rows.append(dict(q_thigh_rad=f'{th:.2f}',q_knee_rad=f'{kn:.2f}',part_a=a,part_b=b,
                             gap_mm=f'{gap:.6f}',overlap_volume_mm3=f'{volume:.6f}',
                             status='OVERLAP' if volume>1e-6 else ('REVIEW_GAP' if gap<cfg['investigate_clearance_below_mm'] else 'CLEAR_PROXY_ONLY')))
    if args.quick:
        print('quick affected pair:',len(rows),'poses; minimum',min(float(r['gap_mm']) for r in rows),
              'flagged',sum(r['status']!='CLEAR_PROXY_ONLY' for r in rows),
              'base/relieved area mm2',round(base.Area,3),round(thigh.Area,3));return
    prefix='relief_stop_boundary' if args.stop_boundary else 'relief_candidate'
    with (HERE/f'{prefix}_sweep.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
    files={'input':path,'sweep':Path(__file__).resolve(),'scad':HERE.parent/'prearrival_G/parametric_d2_single_leg.scad',
           'base_geometry':H/'run_proxy_sweep.py',
           'd2_model':old.MODEL_DIR/'model.py','pose_helper':old.MODEL_DIR/'validation_helpers.py',
           'd2_candidate':old.MODEL_DIR/'candidates.json'}
    report={'status':'PROXY_ONLY_NOT_PRODUCTION','poses':len(poses_centi),
            'pair_rows':len(rows),'overlap_rows':sum(r['status']=='OVERLAP' for r in rows),
            'review_gap_rows':sum(r['status']=='REVIEW_GAP' for r in rows),
            'minimum_gap_mm':min(float(r['gap_mm']) for r in rows),
            'minimum_row':min(rows,key=lambda r:float(r['gap_mm'])),
            'thigh_base_area_mm2':base.Area,'thigh_relief_area_mm2':thigh.Area,
            'input_sha256':{n:hashlib.sha256(p.read_bytes()).hexdigest() for n,p in files.items()},
            'freecad_version':App.Version(),'numpy_version':np.__version__,
            'excluded_pairs':cfg['excluded_pairs'],'omitted':cfg['omitted']}
    report['paired_BC_candidate']=cfg['paired_short_link_design']
    report['paired_KP_candidate']=cfg['paired_knee_crank_design']
    report['axial_z_intervals_mm']=cfg['z_intervals_mm']
    (HERE/f'{prefix}_summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()

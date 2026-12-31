#!/usr/bin/env python3
"""Reproducible in-plane, solid-beam examples; NOT a structural release.

These simplified loads are not a complete FEA or a measurement of an FDM part.
The assumed material reference is not a measured yield or interlayer strength.
"""
import csv
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import FreeCAD as App
import Part
import numpy as np

HERE=Path(__file__).resolve().parent
I=HERE.parent/'prearrival_I';H=HERE.parent/'prearrival_H'
sys.path.insert(0,str(I))
import run_relief_sweep as geom  # noqa: E402
from validation_helpers import poses  # noqa: E402


def scalar(text, name):
    match=re.search(r'\b'+re.escape(name)+r'\s*=\s*([0-9]+(?:\.[0-9]+)?)\s*;',text)
    if not match:raise ValueError('Missing SCAD scalar: '+name)
    return float(match.group(1))


def save_csv(path,rows):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator='\n')
        writer.writeheader();writer.writerows(rows)


def main():
    source=HERE/'strength_inputs.json';inp=json.loads(source.read_text())
    place=I/'relief_candidate_input.json';cfg=json.loads(place.read_text())
    scad=HERE.parent/'prearrival_G/parametric_d2_single_leg.scad';text=scad.read_text()
    for name,value in [('plate_t',inp['plate_thickness_mm']),('plate_w',inp['thigh_original_width_mm']),
                       ('thigh_ctr_mm',inp['thigh_length_mm']),('SERVO_CRANK_NECK_W_MM',inp['crank_neck_width_mm']),
                       ('horn_outer_d',inp['horn_diameter_mm']),('HORN_FIT_CLEARANCE_MM',inp['horn_fit_per_side_mm'])]:
        if not math.isclose(scalar(text,name),value,abs_tol=1e-9):raise ValueError('SCAD mismatch '+name)
    assert cfg['capsule_widths_mm']['servo_crank']==inp['crank_neck_width_mm']
    assert cfg['thigh_relief']['thigh_length_mm']==inp['thigh_length_mm']
    assert math.isclose(scalar(text,'horn_flange_t')+scalar(text,'horn_seat_axial_gap'),inp['horn_recess_depth_mm'])
    assert 'h=horn_flange_t+horn_seat_axial_gap+0.02' in text
    x=np.array(json.loads((geom.old.MODEL_DIR/'candidates.json').read_text())['D2'])
    tau=inp['servo_stall_torque_Nm']*1000.0  # N·mm
    strength=inp['reference_strength_MPa'];factor=inp['requested_safety_factor']
    t=inp['plate_thickness_mm'];w=inp['crank_neck_width_mm'];cut=inp['crank_section_distance_from_S_mm']
    radius=inp['horn_diameter_mm']/2+inp['horn_fit_per_side_mm']
    assert cut>radius, 'Illustrative gross section must be beyond horn recess'
    crank=[]
    for ti in cfg['thigh_centirad']:
        for ki in cfg['knee_centirad']:
            th,kn=ti/100,ki/100;p=poses(x,th,kn)
            S,C,B=[np.asarray(p[name],dtype=float) for name in ('S','C','B')]
            v=C-S;length=np.linalg.norm(v);u=v/length;d=(B-C)/np.linalg.norm(B-C)
            arm=abs(v[0]*d[1]-v[1]*d[0])
            if arm<1e-9 or cut>=length:raise ValueError('Invalid assumed linkage or beam')
            force=tau/arm;axial=force*abs(np.dot(u,d));transverse=force*abs(u[0]*d[1]-u[1]*d[0])
            moment=transverse*(length-cut)
            bending=6*moment/(t*w*w);axial_stress=axial/(t*w)
            normal=bending+axial_stress
            crank.append(dict(thigh_rad=f'{th:.2f}',knee_rad=f'{kn:.2f}',moment_arm_mm=f'{arm:.6f}',
                link_force_N=f'{force:.6f}',axial_force_N=f'{axial:.6f}',transverse_force_N=f'{transverse:.6f}',
                section_bending_moment_Nmm=f'{moment:.6f}',bending_MPa=f'{bending:.6f}',
                axial_MPa=f'{axial_stress:.6f}',nominal_combined_normal_MPa=f'{normal:.6f}',
                ideal_reference_ratio=f'{strength/normal:.6f}'))
    _,thigh=geom.prepare_thigh(cfg);length=inp['thigh_length_mm'];force=tau/length
    start=round(inp['thigh_section_start_mm']*10);end=round(inp['thigh_section_end_mm']*10)
    assert inp['thigh_section_step_mm']==.1 and start/10>radius and end/10<length
    thigh_rows=[]
    for j in range(start,end+1):
        s=j/10;line=Part.makeLine(App.Vector(-30,-s,0),App.Vector(30,-s,0));edges=thigh.common(line).Edges
        if len(edges)!=1:raise ValueError(f'Unsupported thigh section at {s} mm')
        width=edges[0].Length
        if width<=0:raise ValueError('Invalid net gross-section width')
        moment=force*(length-s);stress=6*moment/(t*width*width)
        uncut=6*moment/(t*inp['thigh_original_width_mm']**2)
        thigh_rows.append(dict(distance_from_T_mm=f'{s:.1f}',gross_section_width_mm=f'{width:.6f}',
            transverse_force_N=f'{force:.6f}',bending_moment_Nmm=f'{moment:.6f}',
            nominal_solid_bending_MPa=f'{stress:.6f}',uncut_18mm_bending_MPa=f'{uncut:.6f}',
            ideal_reference_ratio=f'{strength/stress:.6f}'))
    save_csv(HERE/'crank_stall_inplane_samples.csv',crank)
    save_csv(HERE/'thigh_stall_inplane_sections.csv',thigh_rows)
    sources={'input':source,'script':Path(__file__).resolve(),'scad':scad,'placement':place,
             'relief_geometry':I/'run_relief_sweep.py','base_geometry':H/'run_proxy_sweep.py',
             'd2_model':geom.old.MODEL_DIR/'model.py','pose_helper':geom.old.MODEL_DIR/'validation_helpers.py',
             'd2_candidate':geom.old.MODEL_DIR/'candidates.json'}
    report={'status':'EXAMPLE_ONLY_NOT_PRINT_STRENGTH_OR_FEA',
            'reference_strength_MPa':strength,'required_safety_factor':factor,
            'screening_stress_limit_MPa':strength/factor,
            'thigh_distal_force_N':force,'crank_poses':len(crank),'thigh_sections':len(thigh_rows),
            'crank_worst_sample':max(crank,key=lambda r:float(r['nominal_combined_normal_MPa'])),
            'thigh_worst_section':max(thigh_rows,key=lambda r:float(r['nominal_solid_bending_MPa'])),
            'horn_recess_remaining_base_mm':t-inp['horn_recess_depth_mm']-inp['horn_recess_csg_extra_height_mm']/2,
            'source_sha256':{k:hashlib.sha256(p.read_bytes()).hexdigest() for k,p in sources.items()},
            'numpy_version':np.__version__,'freecad_version':App.Version()}
    (HERE/'strength_example_summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()

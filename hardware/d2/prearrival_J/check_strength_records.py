#!/usr/bin/env python3
"""Check published sample coverage, force balance, formulae and input hashes."""
import csv
import hashlib
import json
import math
from pathlib import Path

HERE=Path(__file__).resolve().parent


def main():
    inp=json.loads((HERE/'strength_inputs.json').read_text())
    result=json.loads((HERE/'strength_example_summary.json').read_text())
    with (HERE/'crank_stall_inplane_samples.csv').open(newline='') as f:crank=list(csv.DictReader(f))
    with (HERE/'thigh_stall_inplane_sections.csv').open(newline='') as f:thigh=list(csv.DictReader(f))
    expected={(t,k) for t in range(-5,71,5) for k in range(-120,-29,5)}
    assert {(round(float(r['thigh_rad'])*100),round(float(r['knee_rad'])*100)) for r in crank}==expected
    assert len(crank)==304 and len(thigh)==1098
    for path in (HERE/'crank_stall_inplane_samples.csv',HERE/'thigh_stall_inplane_sections.csv'):
        assert 'truncated' not in path.read_text().lower()
    tau=inp['servo_stall_torque_Nm']*1000;t=inp['plate_thickness_mm'];w=inp['crank_neck_width_mm']
    length=33.9865;cut=inp['crank_section_distance_from_S_mm']
    for r in crank:
        F=float(r['link_force_N']);N=float(r['axial_force_N']);V=float(r['transverse_force_N'])
        assert math.isclose(F*float(r['moment_arm_mm']),tau,rel_tol=1e-6)
        assert math.isclose(math.hypot(N,V),F,rel_tol=1e-6)
        assert math.isclose(V*length,tau,rel_tol=1e-6)
        expected_stress=N/(t*w)+6*V*(length-cut)/(t*w*w)
        assert math.isclose(float(r['nominal_combined_normal_MPa']),expected_stress,rel_tol=1e-6)
    L=inp['thigh_length_mm'];F=tau/L
    for r in thigh:
        s=float(r['distance_from_T_mm']);w=float(r['gross_section_width_mm'])
        assert math.isclose(float(r['nominal_solid_bending_MPa']),6*F*(L-s)/(t*w*w),rel_tol=1e-6)
    assert max(float(r['nominal_combined_normal_MPa']) for r in crank)>inp['reference_strength_MPa']/inp['requested_safety_factor']
    assert max(float(r['nominal_solid_bending_MPa']) for r in thigh)>inp['reference_strength_MPa']/inp['requested_safety_factor']
    assert result['crank_worst_sample']==max(crank,key=lambda r:float(r['nominal_combined_normal_MPa']))
    assert result['thigh_worst_section']==max(thigh,key=lambda r:float(r['nominal_solid_bending_MPa']))
    m=HERE.parents[2]/'experiments/gait-c018/linkage/step_d';i=HERE.parent/'prearrival_I';h=HERE.parent/'prearrival_H'
    src={'input':HERE/'strength_inputs.json','script':HERE/'estimate_in_plane_strength.py',
         'scad':HERE.parent/'prearrival_G/parametric_d2_single_leg.scad','placement':i/'relief_candidate_input.json',
         'relief_geometry':i/'run_relief_sweep.py','base_geometry':h/'run_proxy_sweep.py',
         'd2_model':m/'model.py','pose_helper':m/'validation_helpers.py','d2_candidate':m/'candidates.json'}
    for k,p in src.items():assert result['source_sha256'][k]==hashlib.sha256(p.read_bytes()).hexdigest(),k
    print('304 poses and 1098 sections valid; force balance and stress equations agree; source hashes match')


if __name__=='__main__':main()

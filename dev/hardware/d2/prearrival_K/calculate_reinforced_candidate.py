#!/usr/bin/env python3
"""Reproduce 3D eccentricity screening and estimated mass for the 8 mm parts.

This is a beam-level screen with explicit axial-center offsets, not FEA or
validated FDM strength. See README.md and the JSON input for assumptions.
"""
import csv
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import FreeCAD as App

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
G = ROOT/'dev/hardware/d2/prearrival_G'
H = ROOT/'dev/hardware/d2/prearrival_H'
I = ROOT/'dev/hardware/d2/prearrival_I'
J = ROOT/'dev/hardware/d2/prearrival_J'
MODEL = ROOT/'dev/tests/gait-c018/linkage/step_d'
sys.path.insert(0, str(H)); sys.path.insert(0, str(MODEL)); sys.path.insert(0, str(I))
from validation_helpers import poses  # noqa: E402
import run_relief_sweep as relief  # noqa: E402


def write_csv(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader(); writer.writerows(rows)


def torsion_modulus(width, thickness):
    """Rectangular Saint-Venant torsion section-modulus approximation (mm^3)."""
    a, b = max(width, thickness), min(width, thickness)
    r = b/a
    return a*b*b*(1/3 - 0.21*r*(1-r**4/12))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    inp_path = HERE/'reinforced_candidate_inputs.json'
    inp = json.loads(inp_path.read_text())
    placement_path = I/'relief_candidate_input.json'
    cfg = json.loads(placement_path.read_text())
    scad_path = G/'parametric_d2_single_leg.scad'
    scad = scad_path.read_text()
    if not math.isclose(cfg['part_thickness_mm']['thigh'], inp['updated_parts']['thigh']['thickness_mm']):
        raise ValueError('thigh thickness input mismatch')
    if not math.isclose(cfg['part_thickness_mm']['servo_crank'], inp['updated_parts']['servo_crank']['thickness_mm']):
        raise ValueError('crank thickness input mismatch')
    for variable, expected in [('THIGH_PLATE_T_MM', inp['updated_parts']['thigh']['thickness_mm']),
                               ('SERVO_CRANK_T_MM', inp['updated_parts']['servo_crank']['thickness_mm'])]:
        found = re.search(r'\b'+variable+r'\s*=\s*([0-9]+(?:\.[0-9]+)?)\s*;', scad)
        if not found or not math.isclose(float(found.group(1)), expected):
            raise ValueError(f'SCAD does not match {variable}')

    z = cfg['z_intervals_mm']
    zc = (sum(z['servo_crank'])/2, sum(z['short_link'])/2)
    zk = (sum(z['thigh'])/2, sum(z['knee_crank'])/2)
    e_c, e_k = abs(zc[0]-zc[1]), abs(zk[0]-zk[1])
    if not math.isclose(e_c, inp['axial_planes_from_relief_candidate_input']['crank_to_short_link_eccentricity_mm']):
        raise ValueError('crank axial eccentricity input mismatch')
    if not math.isclose(e_k, inp['axial_planes_from_relief_candidate_input']['thigh_to_knee_crank_eccentricity_mm']):
        raise ValueError('thigh axial eccentricity input mismatch')

    # C018 stall load and 304-pose D2 closure.
    model = np.array(json.loads((MODEL/'candidates.json').read_text())['D2'])
    tau = inp['load']['one_servo_stall_torque_Nm']*1000
    t = inp['updated_parts']['servo_crank']['thickness_mm']
    w = inp['updated_parts']['servo_crank']['neck_width_mm']
    s_cut = inp['updated_parts']['servo_crank']['section_distance_from_S_mm']
    crank_rows = []
    for ti in cfg['thigh_centirad']:
        for ki in cfg['knee_centirad']:
            th, kn = ti/100, ki/100
            p = poses(model, th, kn)
            S, C, B = [np.asarray(p[n], dtype=float) for n in ('S', 'C', 'B')]
            v = C-S; length = float(np.linalg.norm(v)); u = v/length
            link_dir = (B-C)/np.linalg.norm(B-C)
            arm = abs(v[0]*link_dir[1]-v[1]*link_dir[0])
            if arm <= 1e-9 or s_cut >= length:
                raise ValueError('invalid crank pose/section')
            force = tau/arm
            f_axial = force*abs(float(np.dot(u, link_dir)))
            f_transverse = force*abs(float(u[0]*link_dir[1]-u[1]*link_dir[0]))
            m_plane = f_transverse*(length-s_cut)
            sigma_plane = 6*m_plane/(t*w*w) + f_axial/(t*w)
            m_oop = e_c*f_axial
            sigma_oop = 6*m_oop/(w*t*t)
            torsion = e_c*f_transverse
            tau_t = torsion/torsion_modulus(w, t)
            sigma_corner = sigma_plane+sigma_oop
            vm = math.sqrt(sigma_corner**2+3*tau_t**2)
            vm_aligned = sigma_plane
            crank_rows.append({
                'thigh_rad': f'{th:.2f}', 'knee_rad': f'{kn:.2f}',
                'force_N': f'{force:.6f}', 'axial_component_N': f'{f_axial:.6f}',
                'transverse_component_N': f'{f_transverse:.6f}',
                'current_eccentricity_mm': f'{e_c:.6f}',
                'in_plane_nominal_normal_MPa': f'{sigma_plane:.6f}',
                'eccentric_out_of_plane_bending_MPa': f'{sigma_oop:.6f}',
                'eccentric_torsion_Nmm': f'{torsion:.6f}',
                'nominal_max_torsion_shear_MPa': f'{tau_t:.6f}',
                'combined_corner_von_mises_screen_MPa': f'{vm:.6f}',
                'if_force_path_aligned_e0_screen_MPa': f'{vm_aligned:.6f}',
                'meets_10MPa_with_current_e': str(vm <= 10).upper(),
                'meets_10MPa_if_aligned_e0': str(vm_aligned <= 10).upper()
            })

    # Thigh section widths from the committed relief geometry samples.
    old_thigh = list(csv.DictReader((J/'thigh_stall_inplane_sections.csv').open()))
    thigh_length = 130.0
    f_k = tau/thigh_length  # distal load from 2.94 Nm / 130 mm
    t_thigh = inp['updated_parts']['thigh']['thickness_mm']
    thigh_rows = []
    for row in old_thigh:
        s = float(row['distance_from_T_mm']); width = float(row['gross_section_width_mm'])
        moment = f_k*(thigh_length-s)
        sigma_plane = 6*moment/(t_thigh*width*width)
        torque_oop = e_k*f_k
        tau_t = torque_oop/torsion_modulus(width, t_thigh)
        vm = math.sqrt(sigma_plane*sigma_plane+3*tau_t*tau_t)
        thigh_rows.append({
            'distance_from_T_mm': f'{s:.1f}', 'gross_section_width_mm': f'{width:.6f}',
            'distal_load_N': f'{f_k:.6f}', 'current_eccentricity_mm': f'{e_k:.6f}',
            'in_plane_bending_MPa_at_candidate_thickness': f'{sigma_plane:.6f}',
            'eccentric_torsion_Nmm': f'{torque_oop:.6f}',
            'nominal_max_torsion_shear_MPa': f'{tau_t:.6f}',
            'combined_von_mises_screen_MPa': f'{vm:.6f}',
            'aligned_e0_bending_MPa': f'{sigma_plane:.6f}',
            'meets_10MPa_with_current_e': str(vm <= 10).upper()
        })
    write_csv(HERE/'crank_eccentricity_3d_sweep.csv', crank_rows)
    write_csv(HERE/'thigh_eccentricity_3d_sections.csv', thigh_rows)

    worst_c = max(crank_rows, key=lambda r: float(r['combined_corner_von_mises_screen_MPa']))
    worst_c_aligned = max(crank_rows, key=lambda r: float(r['if_force_path_aligned_e0_screen_MPa']))
    worst_t = max(thigh_rows, key=lambda r: float(r['combined_von_mises_screen_MPa']))
    worst_t_aligned = max(thigh_rows, key=lambda r: float(r['aligned_e0_bending_MPa']))
    crank_worst = max(crank_rows, key=lambda r: float(r['combined_corner_von_mises_screen_MPa']))
    crank_worst_pose = poses(model, float(crank_worst['thigh_rad']), float(crank_worst['knee_rad']))
    pp = [np.asarray(crank_worst_pose[n], dtype=float) for n in ('S','C','B')]
    cv=pp[1]-pp[0];cl=float(np.linalg.norm(cv));cu=cv/cl;cd=(pp[2]-pp[1])/np.linalg.norm(pp[2]-pp[1])
    cforce=tau/abs(cv[0]*cd[1]-cv[1]*cd[0])
    cfa=cforce*abs(float(np.dot(cu,cd)))
    cft=cforce*abs(float(cu[0]*cd[1]-cu[1]*cd[0]))
    cm_plane=cft*(cl-s_cut)
    def crank_vm_at(thickness, eccentricity):
        sp=6*cm_plane/(thickness*w*w)+cfa/(thickness*w)
        so=6*eccentricity*cfa/(w*thickness*thickness)
        st=eccentricity*cft/torsion_modulus(w,thickness)
        return math.sqrt((sp+so)**2+3*st**2)
    def root_crank(eccentricity):
        lo,hi=1.0,60.0
        for _ in range(100):
            mid=(lo+hi)/2
            if crank_vm_at(mid,eccentricity)>inp['material']['screening_limit_MPa']: lo=mid
            else: hi=mid
        return hi
    def max_thigh_vm_at(thickness, eccentricity):
        vals=[]
        for r in old_thigh:
            sec=float(r['gross_section_width_mm']); s=float(r['distance_from_T_mm'])
            plane=6*f_k*(thigh_length-s)/(thickness*sec*sec)
            shear=eccentricity*f_k/torsion_modulus(sec,thickness)
            vals.append(math.sqrt(plane*plane+3*shear*shear))
        return max(vals)
    def root_thigh(eccentricity):
        lo,hi=1.0,60.0
        for _ in range(100):
            mid=(lo+hi)/2
            if max_thigh_vm_at(mid,eccentricity)>inp['material']['screening_limit_MPa']: lo=mid
            else: hi=mid
        return hi
    table = [
        {'joint_or_case': 'S-C crank to B-C short link', 'current_midplane_offset_mm': f'{e_c:.3f}',
         'current_force_case': f"{worst_c['thigh_rad']} / {worst_c['knee_rad']} rad; {worst_c['force_N']} N",
         'current_nominal_result_MPa': worst_c['combined_corner_von_mises_screen_MPa'],
         'symmetric_clevis_pin_resultant_offset_mm': '0 ideal at pin only',
         'parent_member_offset_after_local_clevis_mm': f'{e_c:.3f} unless the full load plane is aligned',
         'fully_aligned_candidate_result_MPa': worst_c_aligned['if_force_path_aligned_e0_screen_MPa'],
         'clevis_status': 'concept only; pin/bearing/gap/ear dimensions NOT_CAPTURED'},
        {'joint_or_case': 'thigh to K-point knee-crank connection', 'current_midplane_offset_mm': f'{e_k:.3f}',
         'current_force_case': f"{f_k:.6f} N distal transverse load (2.94 N m / 130 mm)",
         'current_nominal_result_MPa': worst_t['combined_von_mises_screen_MPa'],
         'symmetric_clevis_pin_resultant_offset_mm': '0 ideal at pin only',
         'parent_member_offset_after_local_clevis_mm': f'{e_k:.3f} unless the full load plane is aligned',
         'fully_aligned_candidate_result_MPa': worst_t_aligned['aligned_e0_bending_MPa'],
         'clevis_status': 'concept only; pin/bearing/gap/ear dimensions NOT_CAPTURED'}
    ]
    write_csv(HERE/'eccentricity_design_table.csv', table)

    # Update only the two affected rows in the pre-existing estimate; keep
    # unchanged parts and hardware ownership labels intact.
    mass_path = G/'LF_D2_part_mass_estimate.csv'
    mass_rows = list(csv.DictReader(mass_path.open()))
    by_name = {r['component']: r for r in mass_rows}
    density = inp['material']['density_g_cm3']
    crank_row = by_name['LF_knee_servo_crank_SC']
    crank_v = float(inp['updated_parts']['servo_crank']['mass_source_volume_at_5mm_mm3'])*8/5
    crank_m = crank_v*density/1000
    crank_row.update({
        'geometry_basis': '33.98650mm center distance; width 12mm; thickness 8.0mm; 100% infill, 6 perimeters',
        'volume_mm3': f'{crank_v:.1f}', 'material': 'PLA+ white (assumed)', 'density_g_cm3': f'{density:.2f}',
        'infill_low_pct': '100', 'infill_high_pct': '100', 'effective_mass_fraction_15_20': '1.000',
        'estimated_mass_min_g': f'{crank_m:.2f}', 'estimated_mass_max_g': f'{crank_m:.2f}',
        'status': 'ESTIMATE_NOT_SLICED',
        'note': '8 mm thickness candidate, 100% infill/6 perimeters; scaled from existing proxy volume, excludes clevis, pivot hardware and any unmodeled local material. Verify from slicer and scale.'
    })
    short_row = by_name['LF_short_link_BC']
    short_v = float(inp['updated_parts']['short_link']['mass_source_volume_mm3'])
    short_m = short_v*density/1000
    short_row.update({
        'geometry_basis': '36.34238mm center distance; width 12mm; thickness 5.0mm; 100% infill, 6 perimeters',
        'volume_mm3': f'{short_v:.1f}', 'material': 'PLA+ white (assumed)', 'density_g_cm3': f'{density:.2f}',
        'infill_low_pct': '100', 'infill_high_pct': '100', 'effective_mass_fraction_15_20': '1.000',
        'estimated_mass_min_g': f'{short_m:.2f}', 'estimated_mass_max_g': f'{short_m:.2f}',
        'status': 'ESTIMATE_NOT_SLICED',
        'note': '100% infill/6 perimeters as small-link candidate; scaled from existing proxy volume, excludes pivot hardware and any unmodeled clevis geometry. Verify from slicer and scale.'
    })
    thigh_row = by_name['LF_thigh_plate']
    old_v = float(inp['updated_parts']['thigh']['mass_source_volume_at_5mm_mm3'])
    base, relieved = relief.prepare_thigh(cfg)
    removed_relief_area = base.Area-relieved.Area
    t0 = 5.0; t1 = inp['updated_parts']['thigh']['thickness_mm']; skin0 = 2*4*0.2/t0; skin1 = 2*4*0.2/t1
    old_flo, old_fhi = (0.506, 0.535)
    inflo, infhi = 0.15, 0.20
    wall0 = ((old_flo-(skin0+(1-skin0)*inflo))/(1-(skin0+(1-skin0)*inflo)) +
             (old_fhi-(skin0+(1-skin0)*infhi))/(1-(skin0+(1-skin0)*infhi)))/2
    infill = inp['updated_parts']['thigh']['infill_percent']/100
    effective = wall0+(1-wall0)*(skin1+(1-skin1)*infill)
    gross_new_v = (old_v/t0-removed_relief_area)*t1
    thigh_m = gross_new_v*density/1000*effective
    thigh_row.update({
        'geometry_basis': f"130.000mm center distance; width 18mm with swept S-boss relief; thickness {t1:.1f}mm",
        'volume_mm3': f'{gross_new_v:.1f}', 'material': 'PLA+ white (assumed)', 'density_g_cm3': f'{density:.2f}',
        'infill_low_pct': '40', 'infill_high_pct': '40+', 'effective_mass_fraction_15_20': f'{effective:.4f}',
        'estimated_mass_min_g': f'{thigh_m:.2f}', 'estimated_mass_max_g': 'TBD_ABOVE_40_PERCENT',
        'status': 'ESTIMATE_AT_40_PERCENT_ONLY_NOT_SLICED',
        'note': f"{t1:.1f} mm plate at 40% minimum infill, 3 perimeters, four top/bottom layers; includes relief-area deduction {removed_relief_area:.3f} mm2. Estimated mass at exactly 40% only; higher infill adds mass. Existing hole/pocket volume is inherited as a proxy. Excludes clevis/pivots and needs slicer/scale check."
    })
    mass_out = HERE/'updated_mass_estimate.csv'
    with mass_out.open('w', newline='') as f:
        wri = csv.DictWriter(f, fieldnames=mass_rows[0].keys(), lineterminator='\n')
        wri.writeheader(); wri.writerows(mass_rows)
    plate_names = {'LF_thigh_plate','LF_shin_plate_to_pad_back','LF_knee_servo_crank_SC','LF_knee_crank_KP','LF_long_link_AP','LF_short_link_BC'}
    revised_plate_rows = [r for r in mass_rows if r['component'] in plate_names]
    revised_lo = sum(float(r['estimated_mass_min_g']) for r in revised_plate_rows)
    revised_hi = sum(float(r['estimated_mass_max_g']) if re.fullmatch(r'[0-9]+(?:\.[0-9]+)?',r['estimated_mass_max_g'])
                      else float(r['estimated_mass_min_g']) for r in revised_plate_rows)
    sources = [inp_path, placement_path, scad_path, mass_path,
               J/'thigh_stall_inplane_sections.csv', J/'crank_stall_inplane_samples.csv',
               I/'run_relief_sweep.py', H/'run_proxy_sweep.py', MODEL/'model.py',
               MODEL/'validation_helpers.py', MODEL/'candidates.json', Path(__file__).resolve()]
    summary = {
        'status': 'SCREENING_ONLY_NOT_RELEASED', 'freecad_version': App.Version(),
        'numpy_version': np.__version__, 'pose_count': len(crank_rows), 'thigh_sections': len(thigh_rows),
        'screening_limit_MPa': inp['material']['screening_limit_MPa'],
        'current_offsets_mm': {'crank_to_short_link': e_c, 'thigh_to_knee_crank': e_k},
        'current_crank_worst_sample': worst_c,
        'aligned_crank_worst_sample': worst_c_aligned,
        'current_thigh_worst_section': worst_t,
        'aligned_thigh_worst_section': worst_t_aligned,
        'estimated_uniform_thickness_to_reach_10MPa_screen_mm': {
            'crank_if_fully_aligned_e0': root_crank(0.0),
            'crank_at_current_offset': root_crank(e_c),
            'thigh_if_fully_aligned_e0': root_thigh(0.0),
            'thigh_at_current_offset': root_thigh(e_k)
        },
        'current_10MPa_screen_outcome': {
            'servo_crank': 'FAIL',
            'thigh': 'PASS_IN_HOMOGENEOUS_BEAM_SCREEN_ONLY'
        },
        'mass': {
            'crank_volume_mm3': crank_v, 'crank_at_100pct_infill_g': crank_m,
            'short_link_volume_mm3': short_v, 'short_link_at_100pct_infill_g': short_m,
            'thigh_volume_proxy_mm3': gross_new_v, 'thigh_effective_fraction_at_40pct': effective,
            'thigh_at_40pct_g': thigh_m,
            'six_plate_total_at_40pct_thigh_g_range': [revised_lo, revised_hi],
            'clevis_and_pivot_mass_included': False
        },
        'warning': 'Input 20 MPa is unmeasured PLA+ reference. The model assumes homogeneous solid beam for stress. The 100%/40% slicer settings do not make this a validated orthotropic print analysis.',
        'source_sha256': {str(p.relative_to(ROOT)): sha(p) for p in sources}
    }
    (HERE/'reinforced_candidate_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()

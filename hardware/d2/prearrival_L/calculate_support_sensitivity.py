#!/usr/bin/env python3
"""Reproduce support-shaft, pin-gap, blind-register and mass screening."""
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
D2 = HERE.parent
K = D2 / 'prearrival_K'
I = D2 / 'prearrival_I'
G = D2 / 'prearrival_G'
MODEL = HERE.parents[2] / 'experiments/gait-c018/linkage/step_d'
sys.path.insert(0, str(MODEL))
from validation_helpers import poses  # noqa: E402


def torsion_modulus(width, thickness):
    a, b = max(width, thickness), min(width, thickness)
    r = b / a
    return a * b * b * (1 / 3 - 0.21 * r * (1 - r ** 4 / 12))


def crank_screen(width, thickness, eccentricity, values):
    fa, ft, length, section_s, tau_nm = values
    plane_m = ft * (length - section_s)
    sigma_plane = 6 * plane_m / (thickness * width ** 2) + fa / (thickness * width)
    sigma_oop = 6 * eccentricity * fa / (width * thickness ** 2)
    torsion_nm = eccentricity * ft
    tau_t = torsion_nm / torsion_modulus(width, thickness)
    vm = math.sqrt((sigma_plane + sigma_oop) ** 2 + 3 * tau_t ** 2)
    return sigma_plane, sigma_oop, torsion_nm, tau_t, vm


def write_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader(); writer.writerows(rows)


def main():
    inputs_path = HERE / 'support_candidate_inputs.json'
    inp = json.loads(inputs_path.read_text())
    candidate = json.loads((K / 'reinforced_candidate_summary.json').read_text())
    design = json.loads((K / 'reinforced_candidate_inputs.json').read_text())
    model = json.loads((MODEL / 'candidates.json').read_text())['D2']
    q = candidate['current_crank_worst_sample']
    p = poses(np.array(model), float(q['thigh_rad']), float(q['knee_rad']))
    S, C, B = [np.asarray(p[n], dtype=float) for n in ('S', 'C', 'B')]
    crank_vec = C - S; crank_length = float(np.linalg.norm(crank_vec)); u = crank_vec / crank_length
    link_vec = B - C; link_length = float(np.linalg.norm(link_vec)); link_dir = link_vec / link_length
    arm = abs(float(crank_vec[0] * link_dir[1] - crank_vec[1] * link_dir[0]))
    force = design['load']['one_servo_stall_torque_Nm'] * 1000 / arm
    f_axial = force * abs(float(np.dot(u, link_dir)))
    f_transverse = force * abs(float(u[0] * link_dir[1] - u[1] * link_dir[0]))
    base_values = (f_axial, f_transverse, crank_length,
                   design['updated_parts']['servo_crank']['section_distance_from_S_mm'],
                   design['load']['one_servo_stall_torque_Nm'])
    link = inp['pin_clearance_sensitivity']
    area = link['nominal_short_link_thickness_mm'] * link['nominal_short_link_width_mm']
    F = force
    offset = float(inp['paired_link_plane_offset_mm'])
    candidate_w = float(inp['candidate_crank_neck_width_mm'])
    candidate_t = float(inp['candidate_crank_thickness_mm'])
    clearance_rows = []
    stress_rows = []
    for extra_d in link['extra_diametral_hole_clearance_mm']:
        radial_gap = extra_d / 2
        for E in link['effective_print_modulus_scenarios_MPa']:
            k = E * area / link_length
            if k * radial_gap >= F:
                tight, loose = 1.0, 0.0
                case = 'ONE_SIDE_ONLY_IN_AXIAL_SPRING_SCREEN'
            else:
                tight = min(1.0, 0.5 + k * radial_gap / (2 * F))
                loose = 1 - tight
                case = 'BOTH_ENGAGED_LINEAR_SPRING_SCREEN'
            e = offset * (tight - loose)
            sigma, oop, torsion, tau, vm = crank_screen(12.0, 10.0, e, base_values)
            candidate_vm = crank_screen(candidate_w, candidate_t, e, base_values)[-1]
            clearance_rows.append({
                'extra_diametral_clearance_mm': f'{extra_d:.3f}',
                'effective_radial_gap_difference_mm': f'{radial_gap:.3f}',
                'E_assumed_MPa': f'{E:.1f}', 'BC_link_length_mm': f'{link_length:.6f}',
                'per_link_axial_stiffness_N_per_mm': f'{k:.3f}',
                'tight_link_share_percent': f'{100*tight:.3f}',
                'loose_link_share_percent': f'{100*loose:.3f}', 'model_case': case,
                'resultant_eccentricity_mm': f'{e:.6f}',
                'input_status': link['modulus_status']
            })
            stress_rows.append({
                'extra_diametral_clearance_mm': f'{extra_d:.3f}',
                'E_assumed_MPa': f'{E:.1f}', 'tight_link_share_percent': f'{100*tight:.3f}',
                'loose_link_share_percent': f'{100*loose:.3f}', 'eccentricity_mm': f'{e:.6f}',
                'current_12x10_von_mises_screen_MPa': f'{vm:.6f}',
                'current_12x10_meets_10MPa': str(vm <= 10).upper(),
                f'candidate_{candidate_w:g}x{candidate_t:g}_von_mises_screen_MPa': f'{candidate_vm:.6f}',
                f'candidate_{candidate_w:g}x{candidate_t:g}_meets_10MPa': str(candidate_vm <= 10).upper()
            })
    threshold_rows = []
    for extra_d in link['extra_diametral_hole_clearance_mm']:
        radial_gap = extra_d / 2
        threshold_k = 0.2 * F / radial_gap
        threshold_rows.append({
            'extra_diametral_clearance_mm': f'{extra_d:.3f}',
            'radial_gap_difference_mm': f'{radial_gap:.3f}',
            'maximum_effective_pair_stiffness_for_60_40_N_per_mm': f'{threshold_k:.3f}',
            'criterion': 'k*delta/F <= 0.2; equal springs, one clearance gap, both engaged'
        })
    write_csv(HERE / 'pin_clearance_load_split.csv', clearance_rows)
    write_csv(HERE / 'pin_clearance_crank_stress.csv', stress_rows)
    write_csv(HERE / 'pin_clearance_60_40_threshold.csv', threshold_rows)
    scenario_shares = [(0.50, 0.50, 'ideal_symmetric'), (0.60, 0.40, '60_40_limit'),
                       (0.68103, 0.31897, '0.1mm_diametral_extra_at_500MPa'),
                       (0.86206, 0.13794, '0.2mm_diametral_extra_at_500MPa'),
                       (1.0, 0.0, 'one_side_only')]
    share_rows = []
    for tight, loose, label in scenario_shares:
        e = offset * abs(tight - loose)
        for part, width, thickness in (('current', 12.0, 10.0),
                                       ('candidate', candidate_w, candidate_t)):
            vals = crank_screen(width, thickness, e, base_values)
            share_rows.append({
                'scenario': label, 'tight_link_share_percent': f'{100*tight:.3f}',
                'loose_link_share_percent': f'{100*loose:.3f}',
                'resultant_eccentricity_mm': f'{e:.6f}', 'crank_design': part,
                'width_mm': f'{width:.3f}', 'thickness_mm': f'{thickness:.3f}',
                'nominal_von_mises_screen_MPa': f'{vals[-1]:.6f}',
                'meets_10MPa': str(vals[-1] <= 10).upper()
            })
    write_csv(HERE / 'pin_clearance_share_scenarios.csv', share_rows)

    support = inp['support_architecture']; ax = inp['loads']
    L = support['far_bearing']['center_z_mm']
    x = ax['load_plane_z_mm'] - ax['near_support_z_mm']
    shaft_d = support['extension_shaft_diameter_mm']
    support_rows = []
    for axis, load in (('S_crank', ax['S_crank_force_at_worst_pose_N']),
                       ('T_thigh', ax['T_thigh_force_screen_N'])):
        cantilever = load * x / 1000
        near_reaction = load * (L - x) / L
        far_reaction = load * x / L
        supported_moment = near_reaction * x / 1000
        sigma = 32 * supported_moment * 1000 / (math.pi * shaft_d ** 3)
        support_rows.append({
            'axis': axis, 'transverse_force_N': f'{load:.6f}',
            'load_plane_z_mm': f'{ax["load_plane_z_mm"]:.3f}',
            'near_support_z_mm': f'{ax["near_support_z_mm"]:.3f}',
            'far_support_z_mm': f'{L:.3f}',
            'near_support_radial_reaction_N': f'{near_reaction:.6f}',
            'far_bearing_radial_reaction_N': f'{far_reaction:.6f}',
            'unsupported_case_face_moment_Nm': f'{cantilever:.6f}',
            'two_support_peak_shaft_moment_Nm': f'{supported_moment:.6f}',
            'moment_reduction_percent': f'{100*(1-supported_moment/cantilever):.3f}',
            '8mm_shaft_nominal_bending_stress_MPa': f'{sigma:.6f}',
            'status': 'BEAM_SCREEN_ONLY; servo radial-load rating, joint, shaft material and support stiffness not verified'
        })
    write_csv(HERE / 'shaft_bending_screen.csv', support_rows)

    horn = inp['blind_register']; d0 = 9.0; depth = horn['blind_depth_mm']
    channel_area = candidate['horn_coupon_channel']['calculated_extra_removed_area_mm2_per_horned_part']
    blind_rows = []
    for g in horn['per_side_hole_clearance_cases_mm']:
        web = 1.0 - 2 * g
        d = d0 + 2 * g
        reg_area = math.pi * d * d / 4
        for part, thickness in (('S-C_crank', float(inp['candidate_crank_thickness_mm'])),
                                ('thigh', 9.0)):
            floor = thickness - depth
            recovered_register = reg_area * floor
            recovered_channels = channel_area * thickness
            blind_rows.append({
                'part': part, 'per_side_fit_clearance_mm': f'{g:.3f}',
                'blind_register_depth_mm': f'{depth:.3f}',
                'thin_web_at_pocket_wall_mm': f'{web:.3f}',
                'remaining_floor_thickness_mm': f'{floor:.3f}',
                'floor_layers_at_0p2mm_nominal': f'{floor/0.2:.2f}',
                'register_floor_volume_restored_mm3': f'{recovered_register:.3f}',
                'channel_volume_restored_vs_through_channels_mm3': f'{recovered_channels:.3f}',
                'total_added_material_vs_through_plus_channels_mm3': f'{recovered_register+recovered_channels:.3f}',
                'strength_conclusion': 'GEOMETRIC_BACKING_ONLY; thin web remains in the shallow pocket zone; coupon/FEA required'
            })
    write_csv(HERE / 'blind_register_geometry_screen.csv', blind_rows)

    # Approximate mass only for the extra candidate support parts.
    bearing = support['far_bearing']; bridge = support['support_bridge']
    shaft_length = support['extension_shaft_z_interval_mm'][1] - support['extension_shaft_z_interval_mm'][0]
    shaft_volume_each = math.pi * shaft_d ** 2 / 4 * shaft_length
    steel_density = 7.85
    shafts_mass = 2 * shaft_volume_each / 1000 * steel_density
    bearing_mass = bearing['quantity'] * bearing['mass_each_g']
    span = math.hypot(20.0, 20.0)
    boss_r = (bearing['outside_diameter_mm'] + 2 * bridge['bearing_boss_wall_mm']) / 2
    pocket_r = (bearing['outside_diameter_mm'] + bearing['carrier_bore_diametral_clearance_mm']) / 2
    bridge_area = math.pi * boss_r ** 2 + 2 * boss_r * span - 2 * math.pi * pocket_r ** 2
    bridge_mass = bridge_area * bridge['thickness_mm'] / 1000 * 1.24
    added_mass = shafts_mass + bearing_mass + bridge_mass
    mass_rows = [
        {'component': 'support_extension_shaft_8mm', 'qty': 2,
         'geometry_basis': f'Ø{shaft_d:g} x {shaft_length:g} mm solid shaft',
         'material': 'steel assumption; grade TBD', 'mass_each_or_total_g': f'{shafts_mass:.3f}',
         'status': 'ESTIMATE_NOT_MEASURED'},
        {'component': 'far_side_bearing_628_8_2Z', 'qty': bearing['quantity'],
         'geometry_basis': '8x16x5 mm candidate bearing; official SKF nominal mass 3.8 g each',
         'material': 'bearing steel', 'mass_each_or_total_g': f'{bearing_mass:.3f}',
         'status': 'CATALOG_NOMINAL'},
        {'component': 'support_bridge_plate', 'qty': 1,
         'geometry_basis': '5 mm capsule plate with two Ø16.2 bearing pockets; area from supported sweep proxy',
         'material': 'PLA+ assumption, 100% solid, density 1.24 g/cm3',
         'mass_each_or_total_g': f'{bridge_mass:.3f}',
         'status': f'GEOMETRY_PROXY; {bridge_area:.3f} mm2 x {bridge["thickness_mm"]:.1f} mm; shoulder mounting ears excluded'},
        {'component': 'known_support_added_subtotal', 'qty': 1,
         'geometry_basis': 'two shafts + two bearings + support bridge only; excludes couplers, retaining hardware and mounting ears',
         'material': 'mixed', 'mass_each_or_total_g': f'{added_mass:.3f}',
         'status': 'PRELIMINARY_ESTIMATE'}
    ]
    write_csv(HERE / 'support_added_mass_estimate.csv', mass_rows)
    source_files = [inputs_path, K/'reinforced_candidate_inputs.json', K/'reinforced_candidate_summary.json',
                    I/'relief_candidate_input.json', MODEL/'candidates.json', MODEL/'validation_helpers.py',
                    G/'parametric_d2_single_leg.scad']
    summary = {
        'status': 'SCREENING_ONLY_NOT_RELEASED',
        'worst_pose': {'thigh_rad': float(q['thigh_rad']), 'knee_rad': float(q['knee_rad'])},
        'worst_S_force_N': force, 'B_C_length_mm': link_length,
        'clearance_sharing_model': link['joint_stiffness_model'],
        'current_crank_nominal_stress_50_50_MPa': crank_screen(12, 10, 0, base_values)[-1],
        'candidate_crank_nominal_stress_50_50_MPa': crank_screen(candidate_w, candidate_t, 0, base_values)[-1],
        'candidate_crank_stress_one_side_load_MPa': crank_screen(candidate_w, candidate_t, offset, base_values)[-1],
        'support_bridge_proxy_area_mm2': bridge_area,
        'support_bridge_proxy_volume_mm3': bridge_area * bridge['thickness_mm'],
        'known_support_added_subtotal_g': added_mass,
        'support_sha256': {str(f.relative_to(D2.parent.parent.parent)): hashlib.sha256(f.read_bytes()).hexdigest()
                           for f in source_files},
        'shaft_support_rows': support_rows,
        '60_40_stiffness_threshold_rows': threshold_rows,
        'blind_register_rows': blind_rows,
        'assumptions': [
            'clearance mismatch is converted from diameter to radial contact gap by dividing by two',
            'load sharing uses equal linear axial springs with a one-sided engagement gap; it is not measured pin contact',
            'modulus values are scenario inputs, not PLA+ test data',
            'support shaft beam model is simply supported at the servo case datum and the far-side bearing center',
            'servo internal bearing is assumed to react the near-side force at z=0; the true internal load path is unknown',
            'crank stress is a homogeneous beam screen and excludes stress concentration, pin bearing and FDM anisotropy',
            'blind-register floor material is not a strength result'
        ]
    }
    (HERE / 'support_sensitivity_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()

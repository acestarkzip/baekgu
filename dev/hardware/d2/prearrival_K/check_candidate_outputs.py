#!/usr/bin/env python3
"""Check row counts and key invariants for the reinforced D2 proxy outputs."""
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
I = HERE.parent/'prearrival_I'


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def main():
    summary = json.loads((HERE/'reinforced_candidate_summary.json').read_text())
    crank = rows(HERE/'crank_eccentricity_3d_sweep.csv')
    thigh = rows(HERE/'thigh_eccentricity_3d_sections.csv')
    joints = rows(HERE/'eccentricity_design_table.csv')
    mass = rows(HERE/'updated_mass_estimate.csv')
    working = rows(I/'relief_candidate_sweep.csv')
    stops = rows(I/'relief_stop_boundary_sweep.csv')
    assert len(crank) == summary['pose_count'] == 304
    assert len(thigh) == summary['thigh_sections'] == 1098
    assert len(joints) == 2 and len(mass) >= 6
    mass_by_name = {r['component']: r for r in mass}
    assert mass_by_name['LF_knee_servo_crank_SC']['infill_low_pct'] == '100'
    assert mass_by_name['LF_short_link_BC']['infill_low_pct'] == '100'
    assert mass_by_name['LF_thigh_plate']['infill_low_pct'] == '40'
    assert len(working) == 13072 and len(stops) == 3182
    assert all(float(r['gap_mm']) >= 2.0-1e-9 for r in working+stops)
    assert all(float(r['overlap_volume_mm3']) <= 1e-9 for r in working+stops)
    assert summary['current_offsets_mm'] == {'crank_to_short_link': 16.5, 'thigh_to_knee_crank': 23.0}
    assert summary['current_crank_worst_sample']['meets_10MPa_with_current_e'] == 'FALSE'
    assert summary['current_thigh_worst_section']['meets_10MPa_with_current_e'] == 'TRUE'
    checked = [HERE/'crank_eccentricity_3d_sweep.csv', HERE/'thigh_eccentricity_3d_sections.csv',
               HERE/'eccentricity_design_table.csv', HERE/'updated_mass_estimate.csv',
               I/'relief_candidate_sweep.csv', I/'relief_stop_boundary_sweep.csv']
    assert all('truncated' not in p.read_text(encoding='utf-8').lower() for p in checked)
    print(json.dumps({
        'status': 'PROXY_OUTPUTS_INTERNALLY_CONSISTENT',
        'crank_poses': len(crank), 'thigh_sections': len(thigh),
        'working_range_pair_rows': len(working), 'working_range_overlaps': 0,
        'working_range_pairs_below_2mm': 0,
        'stop_boundary_pair_rows': len(stops), 'stop_boundary_overlaps': 0,
        'stop_boundary_pairs_below_2mm': 0,
        'mass_rows': len(mass),
        'csv_contains_truncated': False,
        'strength_status': 'CRANK_FAILS; THIGH_PASSES_ONLY_IN_HOMOGENEOUS_BEAM_SCREEN'
    }, indent=2))


if __name__ == '__main__':
    main()

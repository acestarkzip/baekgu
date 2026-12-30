"""Check benchmark output without any ROS graph or simulator."""
import csv
import io
import math
import subprocess
import sys


binary = sys.argv[1]


def read_run():
    result = subprocess.run([binary, '3001', '2'], check=True, text=True, capture_output=True)
    return list(csv.DictReader(io.StringIO(result.stdout)))


first, second = read_run(), read_run()
assert len(first) == 10 and len(second) == 10
expected = ['no_avoid_guard', 'cbf_guard', 'cbf_no_guard', 'cbf_guard_margin05', 'brake_aware_guard']
assert [x['mode'] for x in first] == expected * 2
assert [x['seed'] for x in first] == ['3001'] * 5 + ['3002'] * 5
for a, b in zip(first, second):
    assert a.keys() == b.keys()
    # Runtime is intentionally measured, not deterministic.
    assert {k: v for k, v in a.items() if k != 'compute_us_per_tick'} == {
        k: v for k, v in b.items() if k != 'compute_us_per_tick'}
    for key in ('elapsed_s', 'min_center_distance_m', 'max_guard_delta_mps', 'compute_us_per_tick'):
        assert math.isfinite(float(a[key])) and float(a[key]) >= 0
    assert a['success'] == str(int(a['arrived'] == '1' and a['disk_overlap'] == '0'))
    if a['mode'] == 'no_avoid_guard':
        assert int(a['constraint_samples']) == 0
    else:
        assert int(a['constraint_samples']) > 0
    if a['mode'] == 'brake_aware_guard':
        assert a['success'] == '1' and float(a['max_guard_delta_mps']) < 1e-9
    if a['mode'] == 'cbf_no_guard':
        assert float(a['max_guard_delta_mps']) == 0.0
assert subprocess.run([binary, '3001x', '1'], capture_output=True).returncode != 0
assert subprocess.run([binary, '3001', '0'], capture_output=True).returncode != 0
print('CROSSING_EVAL_SMOKE_OK')

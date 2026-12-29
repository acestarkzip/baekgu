"""Read-only summary correctness checks with synthetic evaluation results."""
import json
import csv
from pathlib import Path
import tempfile
import unittest
from summarize_night import report, summarize_result, summarize_walking


def result():
    rows = []
    for controller in ('rule', 'rule tuned', 'rule Isaac', 'MAPPO'):
        for scenario in ('follow', 'messages lost'):
            for seed in (701, 702):
                rows.append(dict(controller=controller, case=f'{controller}, {scenario}', seed=seed,
                                 episodes=256, ok=200, falls=40, collisions=2))
    return {'args': {'seed': 7, 'eval_seeds': [701, 702]}, 'rows': rows, 'episodes': [None] * 4096}


class SummaryTest(unittest.TestCase):
    def test_aggregates_two_rows_only_within_each_scenario(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'result.json'
            path.write_text(json.dumps(result()))
            args, groups = summarize_result(path)
            self.assertEqual(args['seed'], 7)
            self.assertEqual(groups['MAPPO', 'follow'], [512, 400, 80, 4, {701, 702}])
            self.assertEqual(groups['MAPPO', 'messages lost'], [512, 400, 80, 4, {701, 702}])

    def test_partial_results_are_not_reported_as_completed(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / 'status.tsv').write_text('stage\tstatus\ttime_KST\n'
                'eval_incomplete\tSTART\tt\neval_bad\tDONE\tt\ntrain_foo\tERROR_124\tt\n')
            (root / 'eval_bad').mkdir()
            (root / 'eval_bad/result.json').write_text('{}')
            message = report(root)
            self.assertIn('eval_incomplete: START', message)
            self.assertIn('train_foo: ERROR_124', message)
            self.assertIn('eval_bad: 확인 필요', message)
            self.assertNotIn('성공 400/512', message)

    def test_invalid_counts_are_not_accepted(self):
        with tempfile.TemporaryDirectory() as d:
            data = result()
            data['rows'][0]['ok'] = 257
            path = Path(d) / 'result.json'
            path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                summarize_result(path)

    def test_duplicate_seeds_are_not_double_counted(self):
        with tempfile.TemporaryDirectory() as d:
            data = result()
            data['rows'][1]['seed'] = data['rows'][0]['seed']
            path = Path(d) / 'result.json'
            path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                summarize_result(path)

    def test_walking_falls_are_counted_once_per_case(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'walk.csv'
            with path.open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=['model', 'case', 'group', 'falls', 'rms_over_rated_max'])
                writer.writeheader()
                for model in ('joint', 'linkage_D2'):
                    for case in ('stop', 'forward', 'backward', 'left', 'right', 'turn'):
                        for group in ('shoulder', 'thigh', 'knee'):
                            writer.writerow(dict(model=model, case=case, group=group, falls=1, rms_over_rated_max='1.2'))
            models = summarize_walking(path)
            self.assertEqual(models['linkage_D2']['falls'], 6)
            self.assertEqual(models['linkage_D2']['max_rms'], 1.2)


if __name__ == '__main__':
    unittest.main()

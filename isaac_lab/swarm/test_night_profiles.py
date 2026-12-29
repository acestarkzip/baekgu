"""Offline orchestration tests with fake processes; no Isaac, GPU or hardware."""
import json
import os
import fcntl
from pathlib import Path
import subprocess
import tempfile
import unittest

SCRIPT = Path(__file__).with_name('night_profiles.sh').resolve()
COMMIT = 'fc1df2e09a30f7b94baf7bd0c0e7c4a695d3b092'


class ProfilesTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        root = Path(self.temp.name)
        self.home = root / 'home'
        self.home.mkdir()
        bins = root / 'bin'
        bins.mkdir()
        self.env = {k: v for k, v in os.environ.items() if not k.startswith('BAEKGU_')}
        self.env.update(HOME=str(self.home), PATH=f"{bins}:{os.environ['PATH']}", FAKE_TRACE=str(root / 'trace.jsonl'))
        (self.home / 'baekgu-swarm-eval-fc1df2e').mkdir()
        for path in ('policy_mjlab4/policy.json', 'policy_mjlab4/policy.npz',
                     'baekgu-repo/simulation/usd/yertle.usd'):
            item = self.home / path
            item.parent.mkdir(parents=True, exist_ok=True)
            item.write_text('fake')
        self.exe(bins / 'git', f'#!/bin/sh\nif [ "$1" = rev-parse ]; then echo {COMMIT}; fi\n')
        self.exe(bins / 'pgrep', '#!/bin/sh\n[ "${FAKE_LEGACY_BUSY:-0}" = 1 ] && exit 0\nexit 1\n')
        self.exe(bins / 'nvidia-smi', '#!/bin/sh\ncase "$*" in *query-compute-apps*) [ -z "${FAKE_GPU_PID:-}" ] || echo "$FAKE_GPU_PID";; *memory.free*) echo 10000;; *) echo fake_gpu;; esac\nexit 0\n')
        self.exe(bins / 'readlink', '#!/bin/sh\ncase "$2" in /proc/958804/exe) echo "${FAKE_RUST_PATH:-/usr/share/rustdesk/rustdesk}";; *) /usr/bin/readlink "$@";; esac\n')
        self.exe(bins / 'sha256sum', '#!/bin/sh\nif [ "$1" = -c ]; then cat >/dev/null; fi\necho fakehash\n')
        self.exe(bins / 'df', '#!/bin/sh\necho "Filesystem 1024-blocks Used Available Capacity Mounted"\necho "/dev/test 30000000 1 29000000 1% /"\n')
        self.exe(bins / 'date', '''#!/bin/sh
case "$*" in
  +%s) echo 1798574400;;
  +%F) echo 2026-12-29;;
  *tomorrow*) echo 1798617600;;
  *09:00:00*) echo 1798531200;;
  *) echo '2026-12-29 22:00:00 KST';;
esac
''')
        self.exe(self.home / 'nvidia_dli/IsaacLab/isaaclab.sh', '''#!/usr/bin/python3
import csv, json, os, pathlib, sys
args=sys.argv[1:]
if '-c' in args:
 print('CUDA_OK: fake'); sys.exit(0)
def arg(flag): return args[args.index(flag)+1]
with open(os.environ['FAKE_TRACE'], 'a') as f: f.write(json.dumps(args)+'\\n')
if '--csv' in args:
 with pathlib.Path(arg('--csv')).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=['case']); w.writeheader()
  for case in ('stop','forward','backward','left','right','turn'):
   for _ in range(6): w.writerow({'case':case})
 sys.exit(0)
out=pathlib.Path(arg('--out')); mode=args[2]
if os.getenv('FAKE_FAIL')=='1' and mode=='eval': print('fake error'); sys.exit(42)
out.mkdir(parents=True)
if mode=='train':
 alg=arg('--algorithm'); off=[arg('--off')] if '--off' in args else []
 ck=out/'run/checkpoints'; ck.mkdir(parents=True); (ck/'agent_6400.pt').write_text('fake')
 (out/'result.json').write_text(json.dumps({'args':{'algorithm':alg,'seed':int(arg('--seed')),'off':off}}))
 print('trained FAKE'); print('SWARM_TRAIN_DONE',out)
elif mode=='falls':
 (out/'result.json').write_text('{}'); print('causes, seed 703, fake'); print('causes, seed 704, fake'); print('SWARM_FALLS_DONE',out)
else:
 alg=arg('--algorithm'); rows=[{'controller': x} for x in ('rule','rule tuned','rule Isaac',alg) for i in range(4)]
 (out/'result.json').write_text(json.dumps({'rows':rows,'episodes':[None]*4096})); print('SWARM_EVAL_DONE',out)
''')

    @staticmethod
    def exe(path, text):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def tearDown(self):
        self.temp.cleanup()

    def run_profile(self, profile, **overrides):
        return subprocess.run(['bash', str(SCRIPT), profile], env=dict(self.env, **overrides),
                              text=True, capture_output=True, timeout=60)

    def calls(self):
        path = Path(self.env['FAKE_TRACE'])
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def test_catalog_and_invalid_configuration_do_not_start_work(self):
        help_result = self.run_profile('list')
        self.assertEqual(help_result.returncode, 0)
        self.assertIn('집결·분산·구역 임무는 아직 구현되지', help_result.stdout)
        for profile, opts in [('bad', {}), ('tracking', {'BAEKGU_NIGHT_SEEDS': '2 2'}),
                              ('tracking', {'BAEKGU_NIGHT_EVAL_SEEDS': '701 701'}),
                              ('tracking', {'BAEKGU_NIGHT_POLICY_JSON_SHA': 'not-a-hash'})]:
            with self.subTest(profile=profile, opts=opts):
                self.assertNotEqual(self.run_profile(profile, **opts).returncode, 0)
        self.assertEqual(self.calls(), [])

    def test_tracking_and_duplicate_guard(self):
        first = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4', BAEKGU_NIGHT_EVAL_SEEDS='801 802')
        self.assertEqual(first.returncode, 0, first.stdout + first.stderr)
        self.assertIn('ALL_NIGHT_RUNS_DONE:', first.stdout)
        calls = self.calls()
        self.assertEqual(sum(a[2] == 'train' for a in calls), 2)
        self.assertEqual(sum(a[2] == 'eval' for a in calls), 4)
        self.assertTrue(all(a[a.index('--eval_seeds')+1:a.index('--eval_seeds')+3] == ['801', '802']
                            for a in calls if a[2] == 'eval'))
        second = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4')
        self.assertNotEqual(second.returncode, 0)
        self.assertIn('같은 학습 완료 기록', second.stdout)
        repeat = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4', BAEKGU_NIGHT_ALLOW_REPEAT='1')
        self.assertEqual(repeat.returncode, 0, repeat.stdout + repeat.stderr)

    def test_ablation_evaluates_each_condition_with_default_disturbances(self):
        result = self.run_profile('ablation', BAEKGU_NIGHT_SEEDS='6')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        calls = self.calls()
        train = [a for a in calls if a[2] == 'train']
        evaluate = [a for a in calls if a[2] == 'eval']
        self.assertEqual((len(train), len(evaluate)), (6, 12))
        self.assertEqual(sum('--off' not in a for a in train), 2)
        for condition in ('zero', 'delay'):
            self.assertEqual(sum('--off' in a and a[a.index('--off')+1] == condition for a in train), 2)
        self.assertTrue(all('--off' not in a for a in evaluate))

    def test_diagnostics_and_missing_gait_data(self):
        result = self.run_profile('diagnostics')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('WALK_SKIPPED:', result.stdout)
        calls = self.calls()
        self.assertEqual(len(calls), 8)
        self.assertTrue(all(a[2] == 'falls' for a in calls))

    def test_other_compute_and_wrong_rustdesk_path_block(self):
        for env in ({'FAKE_LEGACY_BUSY': '1'},
                    {'FAKE_GPU_PID': '958804'},
                    {'FAKE_GPU_PID': '958804', 'BAEKGU_ALLOW_RUSTDESK_PID': '958804', 'FAKE_RUST_PATH': '/tmp/other'}):
            with self.subTest(env=env):
                result = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4', **env)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn('NIGHT_ROOT:', result.stdout)
        allowed = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4', FAKE_GPU_PID='958804',
                                   BAEKGU_ALLOW_RUSTDESK_PID='958804')
        self.assertEqual(allowed.returncode, 0, allowed.stdout + allowed.stderr)
        self.assertIn('GPU_ALLOWLISTED:', allowed.stdout)

    def test_failed_evaluation_stops_without_completion(self):
        result = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4', FAKE_FAIL='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('NIGHT_STOPPED:', result.stdout)
        self.assertNotIn('ALL_NIGHT_RUNS_DONE:', result.stdout)

    def test_exclusive_lock_blocks_another_profile(self):
        lock = self.home / 'BAEKGU/logs/.baekgu_night_profiles.lock'
        lock.parent.mkdir(parents=True)
        with lock.open('a') as stream:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            result = self.run_profile('tracking', BAEKGU_NIGHT_SEEDS='4')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('다른 야간 프로필', result.stdout)
        self.assertEqual(self.calls(), [])

    def test_full_schedule_includes_prior_models_and_optional_walking(self):
        for path in ('BAEKGU/logs/swarm_20261229_135100/MAPPO_0/run/checkpoints/agent_6400.pt',
                     'BAEKGU/logs/swarm_20261229_145949/MAPPO_1/run/checkpoints/agent_6400.pt',
                     'BAEKGU/logs/swarm_ippo_tEnhzudU/IPPO_0/IPPO_0/run/checkpoints/agent_6400.pt',
                     'BAEKGU/logs/swarm_ippo_tEnhzudU/IPPO_1/IPPO_1/run/checkpoints/agent_6400.pt',
                     'BAEKGU/eval_c20b9e8/experiments/servo-c018/eval_walk_load.py',
                     'baekgu-repo/isaac_lab/linkage_D2.csv', 'baekgu-repo/isaac_lab/flat_env_cfg.py',
                     'baekgu-repo/isaac_lab/yertle_cfg.py', 'baekgu-repo/isaac_lab/gait_prior.py',
                     'baekgu-repo/isaac_lab/servo_model.py', 'baekgu-repo/simulation/yertle.urdf'):
            item = self.home / path
            item.parent.mkdir(parents=True, exist_ok=True)
            item.write_text('fake')
        result = self.run_profile('full')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        calls = self.calls()
        self.assertEqual(sum(a[2] == 'train' for a in calls if len(a) > 2), 12)
        self.assertEqual(sum(a[2] == 'eval' for a in calls if len(a) > 2), 32)
        self.assertEqual(sum(a[2] == 'falls' for a in calls if len(a) > 2), 8)
        self.assertEqual(sum('--csv' in a for a in calls), 3)
        self.assertIn('ALL_NIGHT_RUNS_DONE:', result.stdout)


if __name__ == '__main__':
    unittest.main()

"""Add --resume <checkpoint> to isaac_lab/train.py (2026-12-23, fine-tune curriculum).

Loads the policy, value function, optimizer and noise state from a checkpoint before learning, so a
walking teacher (e.g. retrain #2) can be fine-tuned under a new servo setting instead of training from
scratch. Idempotent. Run from the repo root (~/baekgu-repo):
    python3 /tmp/g/apply_resume.py
"""
import sys
from pathlib import Path

p = Path.cwd() / "isaac_lab/train.py"
if not p.exists():
    sys.exit("run from the repo root (isaac_lab/train.py not found)")
s = p.read_text()
if "--resume" in s:
    print("train.py already has --resume")
    sys.exit(0)
a1 = 'parser.add_argument("--seed", type=int, default=0)\n'
a2 = '    print(f"TRAIN_START'
if a1 not in s or a2 not in s:
    sys.exit("train.py layout not recognised; patch by hand")
s = s.replace(a1, a1 + 'parser.add_argument("--resume", type=str, default=None, help="checkpoint to continue from")\n', 1)
s = s.replace(a2, '    if args_cli.resume:\n        runner.load(args_cli.resume)\n'
                  '        print(f"TRAIN_RESUME {args_cli.resume}", flush=True)\n' + a2, 1)
p.write_text(s)
print("patched train.py: --resume")

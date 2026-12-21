# Research reproducibility / 연구 재현성

Status: recorded experiments, not a release or hardware certification. See [evidence](EXPERIMENTS.md) and [gates](VERIFICATION.md).

## Before touching the existing Ubuntu checkout

A previous training run can depend on uncommitted patches. Do not reset, clean, stash, or pull over a dirty checkout until the results/configuration have been backed up. First stop active training normally and inspect:

```bash
cd ~/baekgu-repo
git status --short
git rev-parse HEAD
find isaac_lab/runs -name 'model_*.pt' -printf '%h\n' | sort -u
```

Use the new [backup utility](../baekgu/tools/backup_run.py) on each meaningful, **completed** run (Python 3.11+). If the working checkout is dirty or on another branch, obtain the script without replacing it:

```bash
git fetch origin main
git show origin/main:baekgu/tools/backup_run.py > ~/baekgu-backup-run.py
```

Then set RUN to the exact directory printed by the earlier find command; do not guess the run or archive an active writer.

```bash
read -r -p 'Completed run directory: ' RUN
python3 ~/baekgu-backup-run.py --repo "$HOME/baekgu-repo" --run "$RUN" --out "$HOME/baekgu-backups"
cd ~/baekgu-backups
sha256sum -c -- *.sha256
```

Copy archive and checksum to a second private device, verify the checksum there (macOS: `shasum -a 256 -c FILE.sha256`), and check the archive listing before retiring the original. The tool preserves the selected run, the **current** Git SHA/status/diff, available model/config files and generated USD. It cannot reconstruct missing historical provenance. Symlinks remain symlinks; verify referenced assets separately. No network upload, deletion, or automatic public release. Review private content and distribution rights before publishing anything.

## Isolated reproduction (Linux only)

Use a separate worktree after backing up prior experiments; the original checkout stays untouched. The following replays the reported C018 trot/solver experiment on an isolated checkout of main, not the original Yertle baseline. Never commit the locally generated upstream modifications. The worktree path must not already exist.

```bash
cd ~/baekgu-repo
git fetch origin main
git worktree add --detach "$HOME/baekgu-c018-repro" origin/main
cd "$HOME/baekgu-c018-repro"
git rev-parse HEAD
T=baekgu/tests
bash "$T/servo-c018/apply_c018_sim.sh"
python3 "$T/gait-c018/apply_knee_back.py"
for s in apply_gait_fix2 apply_gait_fix3 apply_gait_fix4 apply_gait_fix5 apply_gait_trot apply_gait_trot2 apply_gait_trot3 apply_gait_trot4 apply_gait_trot5 apply_sim_fix; do
  python3 "$T/gait-c018/$s.py" || { echo "Patch failed; stop here."; break; }
done
git diff --stat
```

Stop if any patch fails. Static patch application and Python syntax were checked in an isolated test environment; Isaac Lab runtime must be verified on Ubuntu. Regenerate USD **after all geometry patches**, using the established Isaac Lab environment:

```bash
export LAB="$HOME/nvidia_dli/IsaacLab"
"$LAB/isaaclab.sh" -p "$LAB/scripts/tools/convert_urdf.py" simulation/yertle.urdf simulation/usd/yertle.usd --merge-joints --headless
"$LAB/isaaclab.sh" -p "$T/gait-c018/stand_test.py" --headless
```

Only after checking the standing result and logs, select the appropriate existing checkpoint for this exact observation/action configuration or train a small smoke run. The 48-to-50 dimensional observation change breaks compatibility with older checkpoints. The optional `apply_sim_fix2.py` is an **unvalidated** torque-cost experiment, not part of the reported improved baseline. Avoid repeated long training until the physical model, limits and evaluation protocol are correct. Do not deploy these policies on hardware.

## Evidence checklist

| Item | State / next action |
|---|---|
| Environment versions and source | [Machine inventory](DEVELOPMENT_MACHINES.md); record exact source SHA/config per run |
| C018 model and solver | Local patch sequence above; final immutable variant still pending |
| Current checkpoints and logs | Local, not independently verified; back up before changes |
| Independent seeds | Three-seed gate evaluation pending |
| Metrics | Full x/y/yaw tracking, exact fall/reset accounting, current/torque estimates and uncertainty, per-case repeatability pending |
| ROS 2/joystick baseline | [Frozen simulation-only STEP04](https://github.com/acestarkzip/baekgu/blob/9db5d7393f449c590e140cd6a54632a82adcc653/baekgu/simulation/STEP04_JOY.md); integrate selectively, do not repeat existing work |
| Hardware fit, calibration, temperature, electrical tests | NOT_RUN/BLOCKED until appropriate evidence and supervision |
| Documentation and release | No physical validation or G11 PASS claimed |

See the [record template](EXPERIMENTS.md#how-to-record-the-next-experiment). Research proposals that are not cleared for publication and private records belong outside the public repository.

# Ubuntu quick start / 우분투 입문 안내

Do not reinstall CUDA, drivers or Isaac Lab blindly. Inspect the existing environment first.

```bash
mkdir -p ~/projects
cd ~/projects
git clone https://github.com/acestarkzip/baekgu.git
cd baekgu
git remote add upstream https://github.com/Jerome-Graves/yertle.git
git log -3 --oneline
git status --short
nvidia-smi
lsb_release -ds
ls -l ~/nvidia_dli/IsaacLab/isaaclab.sh
```

If the local folder already exists, use it only after checking git remote -v and git status. Do not overwrite local changes. Verify model paths: `ls simulation/yertle.urdf simulation/meshes`.

## Generate USD (simulation only)

The upstream README mentions Isaac Sim 5.1 and Isaac Lab 2.3.2.post1. Verify compatibility with your installed release and inspect the converter's help before running. From the BAEKGU root:

```bash
BAEKGU_DIR="$PWD"
LAB="$HOME/nvidia_dli/IsaacLab"
"$LAB/isaaclab.sh" -p "$LAB/scripts/tools/convert_urdf.py" --help
mkdir -p "$BAEKGU_DIR/simulation/usd"
"$LAB/isaaclab.sh" -p "$LAB/scripts/tools/convert_urdf.py" \
  "$BAEKGU_DIR/simulation/yertle.urdf" \
  "$BAEKGU_DIR/simulation/usd/yertle.usd" --merge-joints --headless
test -s simulation/usd/yertle.usd && echo "USD file created"
```

If flags or launcher differ, stop and check the installed version. File existence is not proof of correct physics. Open the USD in Isaac Sim, check joint names and axes, mesh scale, contact and stability. Only after passing a single-robot standing test, inspect `isaac_lab/train.py --help` via the same launcher and use a small environment count for a smoke test. Do not use a GPU-heavy full training command before compatibility is confirmed. Existing policies/checkpoints are not tracked. See ../isaac_lab/README.md for the inherited pipeline.

No real motor power or firmware flashing is required for this phase. Never commit Wi-Fi credentials or local generated artifacts. Keep the original Yertle fork read-only for research.

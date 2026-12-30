# Ubuntu quick start

[한국어](UBUNTU.md) · **English**


Do not reinstall CUDA, drivers or Isaac Lab blindly. Inspect the existing environment first.

The recorded paths are `~/baekgu-repo` on Ubuntu and `~/baekgu` on the MacBook. Run the commands below on Ubuntu only. Look at the existing checkout first and clone only if the path does not exist. If the folder exists without `.git`, do not clone; inspect it.

```bash
if [ -d ~/baekgu-repo/.git ]; then
  cd ~/baekgu-repo
elif [ -e ~/baekgu-repo ]; then
  echo "~/baekgu-repo exists but is not a Git checkout; inspect it before proceeding."
  exit 1
else
  git clone https://github.com/acestarkzip/baekgu.git ~/baekgu-repo
  cd ~/baekgu-repo
fi

git remote -v
git branch --show-current
git log -3 --oneline
git status --short
nvidia-smi
lsb_release -ds
ls -l ~/nvidia_dli/IsaacLab/isaaclab.sh
ls simulation/yertle.urdf simulation/meshes
```

If the remote for the Yertle upstream is missing, add it only when needed: `git remote add upstream https://github.com/Jerome-Graves/yertle.git`. Do not overwrite local changes with pull/reset/checkout before checking that the working tree is clean.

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

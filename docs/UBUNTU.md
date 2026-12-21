# Ubuntu quick start / 우분투 입문 안내

Do not reinstall CUDA, drivers or Isaac Lab blindly. Inspect the existing environment first.

현재 기록된 경로는 Ubuntu의 `~/baekgu-repo`, MacBook의 `~/projects/baekgu`이다. 아래 명령은 Ubuntu에서만 실행한다. 먼저 Ubuntu 경로의 기존 체크아웃을 확인하고, 경로가 없을 때만 그 위치에 복제한다. 저장소 폴더가 있지만 `.git`이 없으면 복제를 진행하지 말고 폴더 내용을 확인한다.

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

기존 원격 저장소에 Yertle upstream이 없다면 상태를 확인한 뒤 필요할 때만 추가한다: `git remote add upstream https://github.com/Jerome-Graves/yertle.git`. 작업 트리가 깨끗한지 확인하기 전에는 pull/reset/checkout으로 로컬 변경을 덮지 않는다.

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

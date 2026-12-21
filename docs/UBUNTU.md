# Ubuntu quick start / 우분투 입문 안내

Do not reinstall CUDA, drivers or Isaac Lab blindly. Inspect the existing environment first.

이전 기록의 현재 Ubuntu 체크아웃은 `~/baekgu-repo`이다. `~/projects/baekgu`는 새로 복제할 때 쓸 수 있는 예시 위치이며, MacBook 경로가 아니다. 먼저 이미 있는 저장소를 찾고, 둘 다 없을 때만 새로 복제한다. 기존 작업 트리를 덮어쓰거나 두 번째 복제본을 만들지 않는다.

```bash
if [ -d ~/baekgu-repo/.git ]; then
  cd ~/baekgu-repo
elif [ -d ~/projects/baekgu/.git ]; then
  cd ~/projects/baekgu
else
  mkdir -p ~/projects
  git clone https://github.com/acestarkzip/baekgu.git ~/projects/baekgu
  cd ~/projects/baekgu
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

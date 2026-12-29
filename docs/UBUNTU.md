# 우분투 시작 안내

**한국어** · [English](UBUNTU.en.md)

CUDA, 드라이버, Isaac Lab을 무턱대고 다시 설치하지 않는다. 지금 있는 환경부터 확인한다.

현재 기록된 경로는 Ubuntu의 `~/baekgu-repo`, MacBook의 `~/baekgu`이다. 아래 명령은 Ubuntu에서만 실행한다. 먼저 Ubuntu 경로의 기존 체크아웃을 확인하고, 경로가 없을 때만 그 위치에 복제한다. 저장소 폴더가 있지만 `.git`이 없으면 복제를 진행하지 말고 폴더 내용을 확인한다.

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

## USD 만들기 (시뮬레이션 전용)

원본 README는 Isaac Sim 5.1과 Isaac Lab 2.3.2.post1을 말한다. 설치된 버전과 맞는지 확인하고, 실행 전에 변환기의 도움말을 읽는다. 백구 저장소의 맨 위 폴더에서 실행한다.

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

옵션이나 실행 파일이 다르면 멈추고 설치된 버전을 확인한다. 파일이 생겼다고 물리가 맞는 것은 아니다. USD를 Isaac Sim에서 열어 관절 이름과 축, 메시 크기, 접촉, 안정성을 본다. 로봇 1대가 서는 시험을 통과한 뒤에만 같은 실행 파일로 `isaac_lab/train.py --help`를 읽고, 환경 수를 작게 해서 짧게 시험한다. 호환성을 확인하기 전에는 GPU를 많이 쓰는 전체 학습을 돌리지 않는다. 기존 정책과 체크포인트는 Git에 없다. 물려받은 학습 과정은 [Isaac Lab 안내](../isaac_lab/README.md)를 본다.

이 단계에는 실제 모터 전원이나 펌웨어 굽기가 필요 없다. Wi-Fi 비밀번호와 로컬에서 만든 파일을 커밋하지 않는다. 원본 Yertle fork는 연구용으로 읽기만 한다.

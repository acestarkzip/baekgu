# 개발 장비 명세 / Development machine inventory

이 문서는 MacBook과 대여 Ubuntu 노트북의 사양 스냅샷을 관리한다. AWS 클라우드 개발 환경은 별도 문서인 [클라우드 환경 명세](CLOUD_ENVIRONMENT.md)에서 관리한다. 장비 설정과 소프트웨어 버전은 바뀔 수 있으므로 수집 날짜를 함께 확인하고, 확인되지 않은 항목은 추정하지 않는다.

| 환경 | 별도 기록 |
|---|---|
| 개인 MacBook | 이 문서의 [MacBook](#macbook-개인-장비) 항목 |
| 대여 Ubuntu 노트북 | 이 문서의 [Ubuntu 노트북](#ubuntu-nvidia-노트북-대여-장비) 항목 |
| AWS 클라우드 | [클라우드 환경 명세](CLOUD_ENVIRONMENT.md) |

## MacBook (개인 장비)

2026-12-27 KST에 사용자가 MacBook 터미널에서 직접 수집한 결과를 반영했다. 2026-12-21 기록보다 GPU 코어, SSD, 배터리, 커널, 빌드 도구 및 가상환경 설치 패키지를 상세히 확인했다. 아래 수치는 해당 날짜의 스냅샷이며, 새로운 장비에서 동일한 성능이나 호환성을 보장하지 않는다.

### 하드웨어 및 운영체제 / Hardware and OS

| 항목 | 기록된 값 | 확인 상태 |
|---|---|---|
| 기기 | MacBook Pro, 모델 식별자 Mac14,9 (2023년 구매) | `system_profiler`, 기존 구매 기록 |
| 칩 / CPU | Apple M2 Pro, 10코어 (성능 코어 6개 + 효율 코어 4개) | `system_profiler`, `sysctl` 물리/논리 CPU 각 10 |
| GPU | Apple M2 Pro 내장 GPU, 16코어 | `system_profiler SPDisplaysDataType` |
| Metal | Metal 4 지원으로 표시 | `system_profiler SPDisplaysDataType` |
| 디스플레이 | 내장 Liquid Retina XDR | `system_profiler SPDisplaysDataType` |
| 메모리 | 통합 메모리 32 GB (32 GiB, 34,359,738,368 bytes) | `system_profiler`, `sysctl hw.memsize` |
| 운영체제 / 아키텍처 | macOS 26.7.3, 빌드 25G342 / arm64 | `sw_vers`, `uname -m` |
| 커널 | Darwin 25.6.0 | `uname -r` |
| 내부 SSD | APPLE SSD AP0512Z, 500.28 GB (500,277,792,768 bytes), TRIM 지원 | `system_profiler SPNVMeDataType` |
| 저장 공간 | Data 볼륨 460 GiB, 사용 177 GiB, 가용 261 GiB (41%) | `df -h "$HOME"`; 볼륨 스냅샷, 물리 SSD 용량과 구분 |
| 배터리 상태 | 205 사이클, 상태 Normal, 최대 용량 94% | `system_profiler SPPowerDataType`; 2026-12-27 스냅샷 |

### 개발 도구 / Development tools

| 항목 | 기록된 값 | 확인 상태 |
|---|---|---|
| 셸 | zsh (`/bin/zsh`) | `$SHELL` |
| PATH 기본 Python / pip | Python 3.9.6 / pip 21.2.4; 가상환경 비활성 상태 | Apple Command Line Tools Python |
| BAEKGU 가상환경 | `.venv/bin/python`, Python 3.11.18 (arm64), pip 26.3.1 | 저장소에서 직접 확인 |
| Homebrew | 7.0.21; `python@3.11` 3.11.18 | `brew --version`, `brew list --versions` |
| Git | 2.50.1 (Apple Git-155) | `git --version` |
| GitHub CLI | gh 2.107.0 | `gh --version` |
| VS Code | 1.151.0 (arm64) | `code --version` |
| C/C++ 컴파일러 | Apple clang 21.0.0 (clang-2100.1.1.101), target arm64-apple-darwin25.6.0 | `clang --version` |
| Xcode Command Line Tools | `/Library/Developer/CommandLineTools` | `xcode-select -p` |
| Make | GNU Make 3.81 | `make --version` |
| CMake, uv, conda, Docker | 당시 PATH에서 명령 확인되지 않음 | `command -v`; 다른 설치 경로까지 확인한 것은 아님 |
| Node.js / npm | 22.23.5 / 10.9.9 | 버전 명령 |
| ROS 2 | `ros2`를 PATH에서 찾지 못함; `ROS_DISTRO` 미설정 | 명령 조회 |
| FreeCAD | 26.3.0 (Homebrew cask 26.3) | 앱 메타데이터, Homebrew |
| Android Studio / Flutter | 2026.2.2.11,rabbit2-patch3 / 3.50.1 | Homebrew cask 스냅샷; 실행 및 호환성 미검증 |

Homebrew에서 확인된 개발 및 라이브러리 관련 formula 버전 (선별 기록; 전역 환경 전체를 재설치하는 명령이나 프로젝트 의존성 목록이 아님):

- `python@3.11 3.11.18`, `node@22 22.23.5_2`, `gh 2.107.0`
- `brotli 1.2.1`, `c-ares 1.34.9`, `ca-certificates 2026-12-03`, `icu4c@78 78.3_1`, `libnghttp2 1.71.0`, `libnghttp3 1.19.0`, `libuv 1.53.0`, `lz4 1.11.1`, `mpdecimal 4.0.1`, `openssl@3 3.5.10`, `readline 8.3.6`, `simdjson 5.3.0`, `sqlite 3.54.1`, `uvwasi 0.0.23`, `xz 5.8.5`, `zstd 1.6.0`

### BAEKGU 가상환경 패키지 / Python package snapshot

프로젝트 작업에서는 저장소의 `.venv/bin/python`을 사용한다. 가상환경을 활성화하지 않은 터미널에서 `python3 --version`을 실행하면 PATH의 Python 3.9.6이 표시될 수 있다.

2026-12-27 `.venv/bin/python -m pip list --format=freeze` 결과는 아래 4개뿐이다.

```text
packaging==26.4
pip==26.3.1
setuptools==84.2.1
wheel==0.48.0
```

별도 패키지 조회에서 다음 20개는 이 가상환경에 **NOT_INSTALLED**였다: `mujoco`, `mjlab`, `pybullet`, `numpy`, `scipy`, `torch`, `torchvision`, `gymnasium`, `stable-baselines3`, `rsl-rl-lib`, `onnx`, `onnxruntime`, `opencv-python`, `pyserial`, `warp-lang`, `usd-core`, `lerobot`, `matplotlib`, `tensorboard`, `pytest`.

PyTorch는 이 환경에 설치되지 않아 MPS/CUDA 검사는 **NOT_RUN**이다. Metal 4 표시는 PyTorch MPS 실행 검증이 아니다. 다른 Python/Conda 환경은 검사하지 않았으므로 Mac 전체에 해당 라이브러리가 없다고 단정하지 않는다. 이 스냅샷은 현재 설치 상태이지, 시뮬레이션 실행이 검증된 의존성 lockfile이 아니다. 작업별 설치는 [MuJoCo 안내](../mujoco_sim/README.md), [Isaac Lab 안내](../isaac_lab/README.md), [STS 버스 안내](../robot/sts_bus/README.md)를 따른다. 기존 환경을 확인 없이 변경하지 않는다.

측정 당시 로컬 체크아웃은 `main`, HEAD `96f1299` (2026-12-23, 사용자 제공 출력)이며 미커밋 변경 항목 1개가 있었다. 현재 원격 main과 동일하다는 뜻은 아니다. 로컬 변경을 보존하고 동기화 전 상태를 확인한다.

## 저장소 경로 기록

| 장비 | 현재 기록된 백구 저장소 경로 | 참고 |
|---|---|---|
| MacBook | `~/baekgu` | 사용자가 2026-12-27 재확인 |
| Ubuntu 노트북 | `~/baekgu-repo` | 2026-12-21 현재 터미널에서 확인 |

현재 기준 경로는 MacBook의 `~/baekgu`와 Ubuntu 노트북의 `~/baekgu-repo`로 구분한다. 이전 문서에 기록된 MacBook의 `~/projects/baekgu`는 현재 터미널에서 확인되지 않은 과거 경로다. 두 컴퓨터에서 같은 저장소를 사용하되 로컬 경로와 운영체제별 환경은 각각 유지한다.

**주요 역할:** Git 및 문서 관리, 코드 편집, CPU 기반 점검, FreeCAD/CAD 검토, BOM 조사, 웹 관제 UI, 로그 분석, Ubuntu 원격 접속. Isaac Sim/Lab GPU 학습 장비로 사용하지 않는다.

## Ubuntu NVIDIA 노트북 (대여 장비)

2026-12-28 KST에 Ubuntu 노트북에서 다시 수집한 명령 결과로 갱신했다. CPU 필터는 현지화된 출력과 맞지 않아 현재 출력에서 CPU 줄을 확보하지 못했다. CPU 모델·코어 구성은 2026-12-21 직접 수집값을 유지하며, 다음 기록 갱신 때 `LC_ALL=C lscpu`로 확인한다.

| 항목 | 기록된 값 | 확인 상태 |
|---|---|---|
| 노트북 | ASUS ROG Strix G16 G614FR_G614FR, Version 1.0 | `dmidecode` |
| 운영체제 | Ubuntu 24.04.5 LTS | `/etc/os-release` |
| 커널 | 7.0.0-44-generic | `uname -r` |
| CPU | AMD Ryzen 9 9955HX3D 16-Core Processor | `lscpu` |
| CPU 구성 | 16코어 / 32스레드, 1소켓 | `lscpu` |
| 최대 CPU 주파수 | 약 5,460.5 MHz | `lscpu` 보고값 |
| CPU 캐시 | L1d 768 KiB, L1i 512 KiB, L2 16 MiB, L3 128 MiB | `lscpu` |
| 메모리 | DDR5 64 GB (32 GB × 2), 5600 MT/s; 현재 Linux에서 60 GiB 표시 | `dmidecode` (2026-12-21); `free -h` (2026-12-28: 사용 13 GiB, 가용 46 GiB, swap 8 GiB) |
| GPU | NVIDIA GeForce RTX 5070 Ti Laptop GPU | `nvidia-smi` |
| GPU 메모리 | 12,227 MiB | `nvidia-smi` (2026-12-28 재확인) |
| NVIDIA 드라이버 | 580.196.07 | `nvidia-smi` (2026-12-28 재확인) |
| 드라이버가 표시한 CUDA 버전 | 13.0 | `nvidia-smi`; 드라이버의 CUDA 호환 표시 (2026-12-28 재확인) |
| CUDA Toolkit 컴파일러 | `nvcc`가 PATH에서 발견되지 않음 | 명령 조회 결과 |
| Isaac Lab Python에서 PyTorch CUDA | 사용 가능, `torch.version.cuda=12.8` | Isaac Lab Python에서 직접 확인 (2026-12-28 재확인) |
| Compute Capability | 12.0 | Isaac Lab Python `torch.cuda.get_device_capability(0)` (2026-12-28) |
| 내부 NVMe SSD | Micron MTFDKBA1T0QGN-1BN1AABGA, 953.9 GiB (제품 표기 1 TB) | `lsblk` |
| 루트 파티션 | ext4, 409 GiB; 336 GiB 사용, 53 GiB 가용 (87%) | 2026-12-28 `df -hT /`; 여유 공간이 적으므로 학습 산출물과 디스크 사용량을 확인한다. |
| Isaac Sim | 5.1.0 | 설치 환경 기록; Isaac Lab launcher 경로에서 실행 중 |
| Isaac Sim 내장 Python | 3.11.13 | Isaac Lab launcher에서 확인 |
| Isaac Sim 내장 PyTorch | 2.7.0+cu128 | Isaac Lab launcher에서 확인 |
| Isaac Lab Python 패키지 | 전체 `pip freeze` 스냅샷 | [Ubuntu 패키지 기록](ubuntu/isaaclab-2.3.2-pip-freeze.txt) (2026-12-28; 로컬 editable source 경로는 공개 문서에서 제거) |
| Isaac Lab | v2.3.2, commit `37ddf626871758333d6ed89cf64ad702aef127d0` | Git에서 확인 (2026-12-28); 로컬 working tree에 미추적 항목이 있어 commit만으로 전체 로컬 상태를 재현할 수 없음 |
| rsl-rl-lib (PPO) | 3.1.2 | 2026-12-28 Isaac Lab launcher `pip show` |
| ROS 2 | Jazzy | `/opt/ros`에서 확인 (2026-12-28) |

2026-12-28에 확인한 백구 저장소 checkout은 HEAD `c4947b779754318d36befbf7c96ac4032f5778fe`였고 작업 트리에 수정·미추적 파일이 있었다. 이 인벤토리 갱신은 해당 파일을 변경하거나 업로드하지 않는다. 정확한 실험 상태는 공개 commit만으로 복원되지 않으므로 로컬 작업물을 보존한다.

**주요 역할:** Isaac Sim/Lab, USD 변환, GPU 기반 PyTorch/RL, ROS 2/DDS, rosbag, 가상 군집 및 승인된 하드웨어 벤치 연동. 기존 드라이버/CUDA를 확인 없이 재설치하지 않는다. `nvcc`가 PATH에 없더라도 Isaac Lab Python의 PyTorch CUDA가 사용 가능하다는 점을 별도로 기록한다.

## 실행 중 GPU 사용량 참고

2026-12-21 10:58 KST의 `nvidia-smi` 출력은 Isaac Sim/Kit 프로세스가 실행되는 중이었다. 당시 GPU 온도 70°C, 사용 전력 90 W / 140 W, GPU 사용률 71%, 메모리 사용량 8,056 / 12,227 MiB였다. 이 값은 실행 중인 워크로드의 순간 스냅샷이며 유휴 상태 성능이나 지속 가능한 열 성능을 뜻하지 않는다.

## 기록된 성능 시험 참고

2026-12-17에 보고된 Isaac Lab Go2 flat RL 벤치마크에서 512 환경 실행이 **37,158 steps/s**로 기록되었다. 이는 해당 설정의 시뮬레이션 처리량 기록이며, 백구 정책의 학습 품질·실제 보행·Sim2Real 성능을 뜻하지 않는다. 서로 다른 조건의 결과를 직접 비교하지 않는다.

## 재현 가능한 현재 상태 갱신

각 컴퓨터에서 아래 정보를 직접 수집해 변경 이력을 갱신한다. 명령 실행 결과를 함께 보관할 때는 날짜, Isaac Lab commit 및 GPU 부하 조건을 적는다.

Mac:
```bash
cd ~/baekgu
sw_vers
uname -m
uname -r
LC_ALL=C system_profiler SPHardwareDataType | grep -E 'Model Name:|Model Identifier:|Chip:|Total Number of Cores:|Memory:'
LC_ALL=C system_profiler SPDisplaysDataType | grep -E 'Chipset Model:|Total Number of Cores:|Metal Support:|Display Type:'
sysctl hw.physicalcpu hw.logicalcpu hw.memsize
LC_ALL=C system_profiler SPNVMeDataType | grep -E 'Capacity:|Model:|TRIM Support:'
df -h "$HOME"
LC_ALL=C system_profiler SPPowerDataType | grep -E 'Cycle Count:|Condition:|Maximum Capacity:'
python3 --version
.venv/bin/python --version
.venv/bin/python -m pip list --format=freeze --disable-pip-version-check
git --version
gh --version
brew --version | head -n 1
brew list --versions python@3.11
code --version
clang --version | head -n 1
xcode-select -p
make --version | head -n 1
command -v cmake || echo "cmake not found in PATH"
node --version
npm --version
command -v ros2 || echo "ros2 not found in PATH"
git branch --show-current
git rev-parse HEAD
git status --porcelain | wc -l
```

전체 Homebrew 패키지가 필요하면 로컬에서 `brew list --versions`와 `brew list --cask --versions`로 확인한다. 공개 전 프로젝트에 필요한 항목만 선별하고 사용자명, 호스트명, 절대 홈 경로, 주문용 제품 번호, 원격 접속 정보, 장치 식별 정보 및 원본 로그는 제외한다.

Ubuntu:
```bash
cat /etc/os-release
uname -r
lscpu
free -h
nvidia-smi
lsblk -d -o NAME,MODEL,SIZE,ROTA,TRAN
df -hT /
ls -1 /opt/ros
```

Isaac Lab 설치 Python/PyTorch 확인:
```bash
~/nvidia_dli/IsaacLab/isaaclab.sh -p -c 'import sys, torch; print("Python:", sys.version.split()[0]); print("PyTorch:", torch.__version__); print("Torch CUDA:", torch.version.cuda); print("CUDA available:", torch.cuda.is_available())'
```

Isaac Lab Git 버전 확인:
```bash
git -C ~/nvidia_dli/IsaacLab describe --tags --always
git -C ~/nvidia_dli/IsaacLab rev-parse --short HEAD
```

학습 라이브러리 버전 확인:
```bash
~/nvidia_dli/IsaacLab/isaaclab.sh -p -m pip show rsl-rl-lib torch | grep -E "^(Name|Version)"
```

대여 장비이므로 의미 있는 학습 결과(`isaac_lab/runs/`, Git 제외)는 반납 전에 백업한다. 방법: [REPRODUCIBILITY.md](REPRODUCIBILITY.md).

이 기록은 계정 암호, 장치 일련번호, 호스트명, OS 계정명, 개인 절대 경로, 원격 접속 설정 및 인증 정보를 포함하지 않는다. Ubuntu 장비는 대여 장비이며, 반납 후에는 프로젝트 개발 호스트로 간주하지 않는다.

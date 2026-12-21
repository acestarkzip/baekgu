# 개발 장비 명세 / Development machine inventory

이 문서는 BAEKGU 개발에 사용한 MacBook과 대여 Ubuntu 노트북의 기록된 사양 스냅샷이다. 장비 설정과 소프트웨어 버전은 바뀔 수 있으므로 현재 값과 다를 수 있다. 값이 확인되지 않은 항목은 추정하지 않는다.

## MacBook (개인 장비)

| 항목 | 기록된 값 | 확인 상태 |
|---|---|---|
| 기기 | 2023년 구매한 Apple Silicon MacBook | 사용자 제공 |
| 칩 | Apple M2 계열 실리콘 | 사용자 정정. 세부 SKU는 미기록 |
| 메모리 | 통합 메모리 | 용량 미기록 |
| 운영체제 | macOS | 정확한 버전 미기록 |
| Python | 3.11.18 | 기록된 개발 환경 스냅샷 |
| VS Code | 1.148.0 | 기록된 개발 환경 스냅샷 |
| GitHub CLI | gh 2.107.0 | 기록된 개발 환경 스냅샷 |
| FreeCAD | 26.3 | 기록된 개발 환경 스냅샷 |
| 저장장치 / 디스플레이 | 미기록 | 현재 장비에서 확인 필요 |

## 저장소 경로 기록

| 장비 | 현재 기록된 백구 저장소 경로 | 참고 |
|---|---|---|
| MacBook | `~/projects/baekgu` | 사용자가 2026-12-21 확인 |
| Ubuntu 노트북 | `~/baekgu-repo` | 2026-12-21 현재 터미널에서 확인 |

현재 기준 경로는 MacBook의 `~/projects/baekgu`와 Ubuntu 노트북의 `~/baekgu-repo`로 구분한다. 과거 문서의 `~/baekgu`는 이전 경로 기록이므로 현재 기준 경로로 사용하지 않는다. 두 컴퓨터에서 같은 저장소를 사용하되 로컬 경로와 운영체제별 환경은 각각 유지한다.

**주요 역할:** Git 및 문서 관리, 코드 편집, CPU 기반 점검, FreeCAD/CAD 검토, BOM 조사, 웹 관제 UI, 로그 분석, Ubuntu 원격 접속. Isaac Sim/Lab GPU 학습 장비로 사용하지 않는다.

## Ubuntu NVIDIA 노트북 (대여 장비)

2026-12-21에 Ubuntu에서 직접 실행한 명령 결과를 반영했다.

| 항목 | 기록된 값 | 확인 상태 |
|---|---|---|
| 노트북 | ASUS ROG Strix G16 G614FR_G614FR, Version 1.0 | `dmidecode` |
| 운영체제 | Ubuntu 24.04.5 LTS | `/etc/os-release` |
| 커널 | 7.0.0-44-generic | `uname -r` |
| CPU | AMD Ryzen 9 9955HX3D 16-Core Processor | `lscpu` |
| CPU 구성 | 16코어 / 32스레드, 1소켓 | `lscpu` |
| 최대 CPU 주파수 | 약 5,460.5 MHz | `lscpu` 보고값 |
| CPU 캐시 | L1d 768 KiB, L1i 512 KiB, L2 16 MiB, L3 128 MiB | `lscpu` |
| 메모리 | DDR5 64 GB (32 GB × 2), 5600 MT/s | `dmidecode`; Linux에서 60 GiB 표시 |
| GPU | NVIDIA GeForce RTX 5070 Ti Laptop GPU | `nvidia-smi` |
| GPU 메모리 | 12,227 MiB | `nvidia-smi` |
| NVIDIA 드라이버 | 580.196.07 | `nvidia-smi` |
| 드라이버가 표시한 CUDA 버전 | 13.0 | `nvidia-smi`; 드라이버의 CUDA 호환 표시 |
| CUDA Toolkit 컴파일러 | `nvcc`가 PATH에서 발견되지 않음 | 명령 조회 결과 |
| Isaac Lab Python에서 PyTorch CUDA | 사용 가능, `torch.version.cuda=12.8` | Isaac Lab Python에서 직접 확인 |
| Compute Capability | 12.0 | 이전 환경 기록; 이번 출력에서 재확인하지 않음 |
| 내부 NVMe SSD | Micron MTFDKBA1T0QGN-1BN1AABGA, 953.9 GiB (제품 표기 1 TB) | `lsblk` |
| 루트 파티션 | ext4, 409 GiB; 271 GiB 사용, 118 GiB 가용 (70%) | 2026-12-21 `df -hT /` |
| Isaac Sim | 5.1.0 | 설치 환경 기록; Isaac Lab launcher 경로에서 실행 중 |
| Isaac Sim 내장 Python | 3.11.13 | Isaac Lab launcher에서 확인 |
| Isaac Sim 내장 PyTorch | 2.7.0+cu128 | Isaac Lab launcher에서 확인 |
| Isaac Lab | v2.3.2, commit `37ddf6268` | Git에서 확인 |
| rsl-rl-lib (PPO) | 3.1.2 | 2026-12-21 Isaac Lab launcher `pip show` |
| ROS 2 | Jazzy | `/opt/ros`에서 확인 |

**주요 역할:** Isaac Sim/Lab, USD 변환, GPU 기반 PyTorch/RL, ROS 2/DDS, rosbag, 가상 군집 및 승인된 하드웨어 벤치 연동. 기존 드라이버/CUDA를 확인 없이 재설치하지 않는다. `nvcc`가 PATH에 없더라도 Isaac Lab Python의 PyTorch CUDA가 사용 가능하다는 점을 별도로 기록한다.

## 실행 중 GPU 사용량 참고

2026-12-21 10:58 KST의 `nvidia-smi` 출력은 Isaac Sim/Kit 프로세스가 실행되는 중이었다. 당시 GPU 온도 70°C, 사용 전력 90 W / 140 W, GPU 사용률 71%, 메모리 사용량 8,056 / 12,227 MiB였다. 이 값은 실행 중인 워크로드의 순간 스냅샷이며 유휴 상태 성능이나 지속 가능한 열 성능을 뜻하지 않는다.

## 기록된 성능 시험 참고

2026-12-17에 보고된 Isaac Lab Go2 flat RL 벤치마크에서 512 환경 실행이 **37,158 steps/s**로 기록되었다. 이는 해당 설정의 시뮬레이션 처리량 기록이며, 백구 정책의 학습 품질·실제 보행·Sim2Real 성능을 뜻하지 않는다. 서로 다른 조건의 결과를 직접 비교하지 않는다.

## 재현 가능한 현재 상태 갱신

각 컴퓨터에서 아래 정보를 직접 수집해 변경 이력을 갱신한다. 명령 실행 결과를 함께 보관할 때는 날짜, Isaac Lab commit 및 GPU 부하 조건을 적는다.

Mac:
```bash
sw_vers
system_profiler SPHardwareDataType
python3 --version
code --version
gh --version
```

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

이 기록은 계정 암호나 장치 일련번호를 포함하지 않는다. Ubuntu 장비는 대여 장비이며, 반납 후에는 프로젝트 개발 호스트로 간주하지 않는다.

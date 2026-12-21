# 개발 장비 명세 / Development machine inventory

이 문서는 BAEKGU 개발에 사용한 MacBook과 대여 Ubuntu 노트북의 **기록된 사양 스냅샷**이다. 장비 설정과 소프트웨어 버전은 바뀔 수 있으므로 현재 값과 다를 수 있다. 값이 확인되지 않은 항목은 추정하지 않는다.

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

**주요 역할:** Git 및 문서 관리, 코드 편집, CPU 기반 점검, FreeCAD/CAD 검토, BOM 조사, 웹 관제 UI, 로그 분석, Ubuntu 원격 접속. Isaac Sim/Lab GPU 학습 장비로 사용하지 않는다.

## Ubuntu NVIDIA 노트북 (대여 장비)

| 항목 | 기록된 값 | 확인 상태 |
|---|---|---|
| 운영체제 | Ubuntu 24.04.5 LTS | 2026-12 환경 기록 |
| CPU | AMD Ryzen 9 9955HX3D, 16코어 / 32스레드 | 2026-12 환경 기록 |
| 메모리 | 60 GiB | 당시 시스템에서 보고된 값 |
| GPU | NVIDIA GeForce RTX 5070 Ti Laptop GPU | 2026-12 환경 기록 |
| GPU 메모리 | 12,227 MiB | 당시 `nvidia-smi` 보고값 |
| NVIDIA 드라이버 | 580.196.07 | 2026-12 환경 기록 |
| CUDA | 13.0 | 당시 드라이버/도구에서 보고된 값 |
| Compute Capability | 12.0 | 당시 보고값 |
| 루트 디스크 | 약 409 GiB | 기록 시점별 사용량이 달라 현재 여유 공간은 재확인 필요 |
| Isaac Sim | 5.1.0 | 설치 환경 기록 |
| Isaac Sim 내장 Python | 3.11.13 | 설치 환경 기록 |
| Isaac Sim 내장 PyTorch | 2.7.0+cu128 | 설치 환경 기록 |
| Isaac Lab | v2.3.2, commit `37ddf6268` | 설치 환경 기록 |

**주요 역할:** Isaac Sim/Lab, USD 변환, GPU 기반 PyTorch/RL, ROS 2/DDS, rosbag, 가상 군집 및 승인된 하드웨어 벤치 연동. 기존 드라이버/CUDA를 확인 없이 재설치하지 않는다.

## 기록된 성능 시험 참고

2026-12-17에 보고된 Isaac Lab Go2 flat RL 벤치마크에서 512 환경 실행이 **37,158 steps/s**로 기록되었다. 이는 해당 설정의 시뮬레이션 처리량 기록이며, 백구 정책의 학습 품질·실제 보행·Sim2Real 성능을 뜻하지 않는다. 서로 다른 조건의 결과를 직접 비교하지 않는다.

## 재현 가능한 현재 상태 갱신

각 컴퓨터에서 아래 정보를 직접 수집해 변경 이력을 갱신한다. 명령 실행 결과를 함께 보관할 때는 경로, 날짜, Isaac Lab commit 및 GPU 부하 조건을 적는다.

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
lsb_release -ds
lscpu
free -h
nvidia-smi
df -h /
```

Isaac Lab 및 시뮬레이터 버전은 해당 환경의 실제 경로에서 확인한다. 예를 들어 설치 경로가 `~/nvidia_dli/IsaacLab`이면:

```bash
git -C ~/nvidia_dli/IsaacLab describe --tags --always
```

이 기록은 개인 장비 식별 정보나 계정 비밀 정보를 포함하지 않는다. Ubuntu 장비는 대여 장비이며, 반납 후에는 프로젝트 개발 호스트로 간주하지 않는다.

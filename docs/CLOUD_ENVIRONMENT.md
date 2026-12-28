# AWS 클라우드 개발 환경 / AWS cloud development environment

**수집일:** 2026-12-28 (KST)  
**범위:** 터미널에서 확인한 원격 AWS 개발 환경 스냅샷. MacBook 및 대여 Ubuntu 노트북과 별도로 관리한다. 장비 목록은 [개발 장비 명세](DEVELOPMENT_MACHINES.md)를 참조한다.

이 값은 원격 환경 안에서 보이는 자원이다. EC2 인스턴스 메타데이터와 Docker 컨테이너 내부에서 확인했다. 비밀번호, AWS 계정 ID, AMI ID, 가용 영역, 호스트명과 IP는 공개 문서에 기록하지 않는다.

## AWS 인스턴스

| 항목 | 확인값 |
|---|---|
| 인스턴스 유형 | `g6e.4xlarge` |
| 리전 | `ap-northeast-1` (Tokyo) |
| 실행 환경 | Docker 컨테이너 안에서 확인 |

인스턴스 유형과 리전은 비슷한 자원 구성을 선택하는 데 필요한 정보다. 특정 AMI ID와 가용 영역은 공개 재현 문서에 필요하지 않아 기록하지 않는다. 동일 인스턴스의 추후 가용성은 AWS 계정 및 리전 상황에 따라 달라질 수 있다.

## 할당 자원

| 항목 | 확인값 | 참고 |
|---|---|---|
| CPU | AMD EPYC 7R13, CPU 0–15 노출 | `lscpu`에 1 socket, 8 cores/socket, 2 threads/core 표시. 컨테이너/가상화 환경에서 보이는 토폴로지 |
| 메모리 | 총 124 GiB 표시 | `free -h`; 당시 사용 약 2.7–3.1 GiB, 가용 약 119–120 GiB, swap 없음 |
| GPU | NVIDIA L40S | `nvidia-smi` |
| VRAM | 46,068 MiB | `nvidia-smi`; 약 45 GiB |
| NVIDIA 드라이버 | 580.159.03 | `nvidia-smi` |
| 드라이버의 CUDA 호환 표시 | 13.0 | `nvidia-smi`; PyTorch에 설치된 CUDA 런타임 버전과는 별도 |

GPU 사용률/메모리는 실행 순간에 따라 달라진다. 기록 당시에는 약 5% 사용률, VRAM 약 0.9–1.1 GiB가 표시됐다. 이는 벤치마크 결과가 아니다. AWS 환경의 Isaac Lab 학습 처리량(steps/s)은 아직 측정하지 않았다.

## OS, 디스크 및 시스템 도구

| 항목 | 확인값 |
|---|---|
| 컨테이너 OS | Ubuntu 22.04.4 LTS |
| 커널 | `6.17.0-1013-aws` (출력에는 Ubuntu 24.04.1 기반 AWS 커널 빌드 문자열 표시) |
| 시스템 Python | Python 3.10.12 |
| Git | 2.34.1 |
| CMake | 3.22.1 |
| GCC / G++ | 11.4.0 |
| 시스템 ROS 2 | `/opt/ros` 없음 |
| Isaac Sim ROS 2 Bridge | Isaac Sim 확장 폴더에 존재. 시스템 ROS 2 설치나 실제 연결 검증을 뜻하지 않음 |

컨테이너에서 `lsblk`는 `nvme0n1` 300 GB와 `nvme1n1` 558.8 GB를 보여 줬다. `df -hT`는 549 GB overlay와 별도 bind mount를 표시했다. 따라서 이 출력만으로 AWS EBS 볼륨의 개수, 정확한 구성, gp3/io2 등 볼륨 유형, IOPS 또는 처리량을 확정하지 않는다. HDD/SSD라고 단정하지 않고 컨테이너에서 보인 NVMe 장치 용량만 기록한다.

## Isaac Sim, Isaac Lab 및 Python

| 항목 | 확인값 |
|---|---|
| Isaac Sim | `4.5.0-rc.36` (릴리스 후보). VERSION 출력: `4.5.0-rc.36+release.19112.f59b3005.gl` |
| Isaac Sim Python의 PyTorch | `2.5.1+cu118` |
| PyTorch CUDA 런타임 | `11.8`; `torch.cuda.is_available() == True` |
| Isaac Lab describe | `v2.1.0-46-gdca126ac9d` |
| Isaac Lab 전체 Git commit | `dca126ac9d280e44adf7e9e5bdf7adcc6a3ed765` |
| Isaac Lab 작업 트리 | 수집 당시 `git status --short` 출력 없음 (clean) |

Isaac Sim의 전체 Python 패키지 스냅샷은 [pip freeze 기록](cloud/isaacsim-4.5.0-rc36-pip-freeze.txt)에 보관한다. 이 파일은 당시 설치 상태를 기록한 자료다. Isaac Sim Kit 및 NVIDIA 바이너리/확장까지 단독으로 설치해 주는 lockfile은 아니므로, 같은 Isaac Sim 배포본을 먼저 준비하고 호환성을 확인한다. 전체 freeze를 새 환경에 무검토로 일괄 설치하지 않는다.

## 재현에 사용할 때

1. AWS에서 `ap-northeast-1`의 `g6e.4xlarge`를 선택한다.
2. Docker 컨테이너가 이 환경에서 사용됐다. 원래 컨테이너 이미지 이름/태그는 컨테이너 안에서 확인되지 않아 아직 기록되지 않았다.
3. Isaac Sim 릴리스 후보 `4.5.0-rc.36`과 Isaac Lab commit `dca126ac9d280e44adf7e9e5bdf7adcc6a3ed765`를 기준으로 설치 상태를 맞춘다.
4. Python 패키지 목록을 참고하되, Isaac Sim 4.5의 번들 Python과 CUDA 11.8 조합을 유지하고 실제 실행으로 확인한다.
5. 원래 EBS 볼륨 유형/IOPS, Docker 이미지, 네트워크 설정은 확인되지 않았다. 이 항목까지 맞춰야 할 때는 AWS 인스턴스/볼륨 설정 또는 환경 제공 서비스의 기록을 확인한다.

이 문서는 **구성 사양 스냅샷**이다. 클라우드 환경에서 Isaac Sim/Lab 학습 성능이나 백구 정책 결과가 재현됐다는 뜻은 아니다.

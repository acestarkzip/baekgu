# 개발 환경 및 병렬 작업 / MacBook · Ubuntu · robot

## 역할

| 장치 | 담당 | 금지/주의 |
|---|---|---|
| MacBook | Git, 문서, Python/C++ 편집·단위시험, FreeCAD 원형 확인, BOM, 관제 웹 UI, 로그 분석, Ubuntu SSH | Isaac GPU 학습을 여기서 강제 설치하지 않음; 기존 venv 보호; 헤드 재생성 금지 |
| Ubuntu NVIDIA PC | Isaac Sim/Lab, USD 변환, GPU RL/PyTorch, LeRobot 별도 환경, ROS 2/DDS, rosbag, 가상 군집, 실물 벤치 연동 | driver/CUDA 무조건 재설치 금지; 실물 enable 기본 OFF |
| Robot 1 | STS3215-C018 12개를 USB 버스 보드 2개로 직접 제어 ([sts_bus](../dev/hardware/sts_bus/README.md)), IMU, 제한·watchdog·물리 정지. 상속 ESP32/PCA9685 펌웨어는 PWM 서보용이라 쓰지 않음 | 실제 사양/전원 승인 전 통전 금지; 추론 호스트/온보드 컴퓨터는 지연·안전 검증 후 선택 |
| Robot 2 | 독립 ID, 동일 인터페이스, 개별 교정/안전 | 1호기 및 예산 승인 이후 구매 |

## 첫 세션 (읽기 전용)

기록된 현재 체크아웃은 MacBook `~/baekgu`, Ubuntu `~/baekgu-repo`이다. 아래 명령은 각 컴퓨터에서 따로 실행한다. 공통 파일을 비교할 때 commit SHA를 확인하며, OS·드라이버·Isaac Lab 환경을 억지로 같게 만들지 않는다.

MacBook:
```bash
cd ~/baekgu
git remote -v
git branch --show-current
git status --short
git rev-parse HEAD
python3 --version
.venv/bin/python --version
sw_vers
xcode-select -p
```

Ubuntu:
```bash
cd ~/baekgu-repo
git remote -v
git branch --show-current
git status --short
git rev-parse HEAD
lsb_release -ds
nvidia-smi
python3 --version
ls /opt/ros
ls -l ~/nvidia_dli/IsaacLab/isaaclab.sh
```
기존 설치 확인 후 ROS distro/RMW, Isaac Lab commit, PyTorch 및 rsl_rl 버전 기록. 설치하지 않은 항목은 NOT_RUN. 둘 다 main이며 작업 트리가 깨끗하고 origin이 BAEKGU인지 확인한 경우에만 `git pull --ff-only origin main`. 아니면 local 변경을 보호하고 중단. 로컬에서 만든 머리 파일은 원본과 구분하여 사용자 휴지통 이동; repo 전체 삭제 금지.

## 현재 작업 큐 (2026-12-23)

1. 서보: 전원을 껐다 켠 직후 `baekgu_bus.py prepare --read-only`로 41·85를 기록 ([이유](../dev/hardware/sts_bus/README.md#시작-점검-prepare-2026-12-23)), 통신 끊김 정지 확인, 부하(C3)·발열(C4) 시험 ([servo-arrival](../dev/tests/servo-arrival/README.md)).
2. 시뮬레이션: 정책 #6 재평가 ([조건과 명령](../dev/tests/gait-c018/README.md#6-재평가-조건-준비-2026-12-23-밤-isaac-not_run)), 네박자 걸음([crawl_gait.py](../dev/hardware/deploy/crawl_gait.py))을 Isaac Lab에서 재생. 정책 #6의 학생·선생 run 폴더 백업.
3. CAD: 시험편 맞춤 확인 → 다리 1개 하중 부품 확정 (PR 31).
4. 전장: IMU, 제어 컴퓨터, 배터리·퓨즈·비상 정지 선정. 50 Hz 서보 읽기/쓰기 루프는 승인 후 작성.

## 전체 순서 (2026-12-17 계획, 관문 기준)

1. G00 두 장치 환경/commit 일치 확인. 원본 모델 파일 inventory, Python CPU smoke 명령 help 및 의존성 확인.
2. Ubuntu에서 [UBUNTU](UBUNTU.md) 절차로 URDF→USD, 관절/mesh/physics G01. Mac에서는 동시에 KR BOM 및 CAD 치수, 전기 사양, ROS topic 계약 작성.
3. ROS mock/실제 시뮬레이션 adapter 구현과 G02; 작은 RL smoke G03 병행. GPU resource 경합 피하려면 GUI/훈련 동시 실행을 피하고 같은 조건으로 벤치마크.
4. 부품 후보 증거 → G04a 개별 샘플 승인 → 무전원 fit 검증 및 승인된 벤치 검증 → G04b 전체 조달 승인 → 단일 서보/다리 → 조립 G05; 교육/안전 검토. 두 번째 로봇 및 불필요한 센서는 보류.
5. 실측 결과로 Real2Sim 보정, 정책 평가/증류/export, G06. 가상 IL/군집은 G03/G02 이후 병행.
6. G07/G08/G09/G10 및 G11. 실제 증거 없는 목표 달성 문구 금지.

## Git/데이터 규율

- main은 안정 기준선. 기능별 branch, 작은 PR, 리뷰 및 테스트 후 병합. 실물 시험은 사람 승인 별도.
- dev/{description,simulation,ros2,control,learning,hardware,firmware,sim2real,swarm,tests} 영역에 백구 시험 기록·도구·설계 자료를 둔다. 상속 파일(isaac_lab/, simulation/ 등)은 필요하면 직접 개선하고 이유를 기록한다. Ace의 Yertle fork 저장소는 수정하지 않는다.
- 동일 경로/환경을 강제하지 않는다. Mac은 CPU-only unit test, Ubuntu는 GPU integration. firmware build, hardware dry-run, powered test를 별개로 기록.
- 데이터와 checkpoint는 Git에 대량 커밋하지 않고 local/승인된 artifact store에 저장, manifest에는 sha256, 환경, seed, config, license, run ID 및 상대 경로. 생성 USD도 기존 ignore 유지.
- 각 작업 기록은 [VERIFICATION](VERIFICATION.md)에 연결. 원본 결과, 환경 smoke, BAEKGU simulation, hardware를 구분. 승인 전 실물 명령 실행 금지.

## 실물로 옮기는 순서 / From simulation to the robot

2026-12-24에 처음으로 sim-to-sim을 했다: Isaac Lab에서 학습한 정책 #6을 MuJoCo에서 시험. 같은 서보 가정에서 전진 속도는 0.22와 0.23 m/s, 넘어짐은 384번 중 12번과 96번 중 7번. 수치와 재현 방법은 `dev/mujoco/README.md` ([PR 129](https://github.com/acestarkzip/baekgu/pull/129)).

- **두 시뮬레이터로 알 수 있는 것**: 정책이 한 물리 엔진의 특성에만 맞춰졌는지.
- **알 수 없는 것**: 두 곳에 똑같이 넣은 틀린 값. 결과가 서로 비슷하면 오히려 맞아 보인다. 서보 강성과 관성의 짝이 실제와 다른 것은 두 시뮬레이터를 비교해서가 아니라 **실제 C018 무부하 기록과 비교해서** 찾았다.

순서: (1) 실제 서보 측정, 다음은 무게를 달아 강성과 감쇠 확인 (NOT_RUN) → (2) 측정값과 그 주변 범위로 Isaac Lab에서 학습 → (3) MuJoCo에서 다시 시험, 넘어지면 실물로 가지 않음 → (4) 실물은 다리 하나, 매단 로봇, 바닥 순서로, 매번 승인 후. 실물 보행 전까지는 sim2real "준비"라고 쓴다.

*English: policy #6 was trained in Isaac Lab and tested in MuJoCo (sim-to-sim, 2026-12-24) with similar results. Two simulators show whether a policy depends on one physics engine; they cannot show a wrong value that both share. The wrong stiffness and inertia pair was found with real servo logs. Order: measure the servo, train, test in the second simulator, then hardware in small approved steps.*

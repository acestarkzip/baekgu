<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/media/baekgu-logo-dark.svg">
    <img src="docs/media/baekgu-logo-light.svg" alt="BAEKGU" width="224">
  </picture>
</p>

<h1 align="center">백구 · 사족보행 로봇</h1>

<p align="center">
  각 로봇이 이웃의 움직임을 보고 길을 양보하도록 C++로 분산 군집제어를 구현합니다.
</p>

<p align="center">
  <a href="README.en.md">English</a> ·
  <a href="#분산-군집제어">군집제어</a> ·
  <a href="#백구-1호기">백구 1호기</a> ·
  <a href="#빠른-길찾기">시연</a> ·
  <a href="#폴더-안내">코드</a>
</p>

<p align="center">
  <a href="experiments/yertle-c018-weight/README.md"><img src="experiments/yertle-c018-weight/model.webp" width="50%" alt="MuJoCo에서 등 위에 시험용 질량을 올린 백구 1호기"></a>
  <a href="experiments/servo-arrival/README.md"><img src="experiments/servo-arrival/media/2026-12-22_11_two_boards_12_servos.jpg" width="46.4%" alt="두 버스 보드에 연결한 실물 서보 12개"></a><br>
  <sub>백구 1호기 무게 시험 모델(MuJoCo) · 조립 전 실물 서보 12개</sub>
</p>

- **[마주 오는 2대의 통과 성공 2/50 → 50/50](experiments/swarm-control/equal_margin_20270101.md)** · 평면 시뮬레이션에서 안전 여유를 2 cm로 똑같이 맞춰 기존 제어기와 비교했습니다. 무작위 배치에서는 나아지지 않았습니다.
- **[명령 중단 시험 180/180](robot/ros2/README.md)** · ROS 2와 MuJoCo에서 입력이 끊긴 뒤 0.52초 안에 속도 명령이 0이 됐습니다.
- **[독립 환경 50,000개, 낙상 0건](experiments/unit1-isaac-0101/README.md)** · Isaac Lab에서 환경마다 1호기 한 대(총 2.9 kg)가 14초 동안 평균 24 cm를 천천히 전진했습니다.

## 분산 군집제어

**마주 오는 로봇들이 서로 막히지 않으려면 어떻게 비켜야 할까요?** 각 로봇의 [ROS 2 노드](robot/swarm_ros2/src/swarm_node.cpp)가 자신의 목표와 이웃의 위치·속도를 바탕으로 속도를 정합니다.

기존 제어기(CBF)는 안전 여유를 두면 거리를 지키지만 어느 쪽으로 비킬지 정하는 규칙이 없어, 마주 오면 제한 시간 안에 지나가지 못할 때가 많았습니다. 새 제어기는 **자신과 이웃이 감속할 때의 경로**를 계산하고 오른쪽으로 비킵니다.

<p align="center">
  <a href="experiments/swarm-control/equal_margin_20270101.md"><img src="docs/media/crossing-results.svg" width="800" alt="같은 안전 여유에서 50회 중 성공 횟수. 정면 2대는 기존 CBF 2회와 새 제어기 50회, 원형 6대 9회와 49회, 사거리 4대 30회와 49회, 3대 교차는 두 배치 모두 50회로 같음, 무작위 5대 45회로 같음, 무작위 10대 39회와 36회"></a>
</p>

두 제어기의 안전 여유를 2 cm로 맞추고 배치마다 같은 출발 조건으로 50회씩 시험했습니다. 원판으로 표현한 로봇이 중심 간 거리 **0.60 m 이상**을 유지하며 **제한 시간(3대 교차 30초, 나머지 60초) 안에 모두 도착**하면 성공으로 셌습니다. 거리 위반은 두 제어기 모두 없었습니다. 3대 교차는 성공 횟수가 같고 평균 시간이 27.0초에서 19.7초로 줄었습니다. **무작위 배치에서는 나아지지 않았습니다.**

**남은 과제** · 통신 지연·패킷 유실·위치 오차와 느린 이동이 겹친 4대 사거리에서는 50회 중 4회만 성공했습니다. 통과 순서를 정하는 방법, 공개 회피 알고리즘(ORCA)과의 비교, 걷는 가상 로봇 3대의 교차가 남았습니다.

[C++ 코드](robot/swarm_ros2/src/brake_aware.cpp) · [이전 실패 분석](experiments/swarm-control/cbf_guard_crossing_20261230.md) · [실험 CSV](experiments/swarm-control/equal_margin_20270101.csv) · [재현 명령](experiments/swarm-control/equal_margin_20270101.md#재현)

## 백구 1호기

**현재 제작을 준비하는 12관절 사족보행 로봇입니다.** 오픈소스 Yertle의 다리 비율을 유지하면서 STS3215-C018 스마트서보에 맞춰 장착부를 바꿨습니다. 관절 영점과 무릎 링크 변환, 걸음과 보호 설정을 [1호기 전용 Python 코드](robot/deploy/unit1.py)로 분리했습니다.

| 검증 단계 | 확인한 결과 |
|---|---|
| [실물 서보](experiments/servo-arrival/README.md) | 12개 모두 통신과 무부하 ±10° 왕복을 확인했습니다. 부하·발열과 통신 중단 시 정지는 미검증입니다. |
| [MuJoCo](experiments/unit1-runtime-0101/README.md) | 1호기 코드로 총중량 2.6 kg에서 60회 모두 이동·회전 후 앉아 멈췄습니다. 2.9 kg으로 늘리자 60회 중 5회는 앉기 전에 보호 정지가 작동했습니다. |
| [Isaac Lab](experiments/unit1-isaac-0101/README.md) | 2.9 kg으로 설정한 5만 개 환경에서 평균 24 cm 전진했습니다. 명령 속도대로라면 약 46 cm입니다. 최대 추정 서보 부하(RMS)는 기준의 98.85%였습니다. 시드를 바꾸자 8,192개 중 한 환경에서 100%를 넘었습니다. |

이 결과를 바탕으로 **총중량 2.6 kg**을 제작 목표로 잡았습니다. 다음 단계는 [부품 4종의 맞춤 확인](hardware/yertle_c018/README.md#먼저-할-일)입니다. 조립 후 보행과 실물 허용 하중은 아직 검증하지 않았습니다.

[조립도](hardware/yertle_c018/README.md) · [출력 설정](hardware/yertle_c018/prints.csv) · [URDF](simulation/yertle_c018/baekgu_yertle_c018.urdf) · [서보 통신](robot/sts_bus/README.md) · [설계 비교](docs/DESIGN_COMPARISON.md)

> **구버전 구분** · [D2](hardware/d2/README.md)는 이전 실험 재현용입니다. 1호기와 부품·영점 파일을 섞지 마세요. [기존 모델](simulation/baekgu.urdf)의 보행 정책 #6도 관절 영점과 각도 부호가 달라 그대로 적용할 수 없습니다.

## 빠른 길찾기

[실험 목록](docs/EXPERIMENTS.md) · [검증대장](docs/VERIFICATION.md) · [재현 순서](docs/REPRODUCIBILITY.md) · [로드맵](docs/QUAD-SWARM.md) · [변경 기록](CHANGELOG.ko.md)

<details>
<summary><strong>이전 모델 시연</strong> · 휴대폰 조종과 보행 정책</summary>

아래 영상은 모두 이전 모델의 시뮬레이션입니다.

<p align="center">
  <img src="robot/deploy/phone/media/sim_teleop_2026-12-22.gif" width="560" alt="휴대폰 조이스틱으로 Isaac Lab 속 이전 모델을 조종하는 모습"><br>
  <a href="robot/deploy/README.md">휴대폰 조종 기록</a>
</p>

<p align="center">
  <img src="docs/media/baekgu-mujoco-policy6.webp" width="560" alt="Isaac Lab에서 학습한 정책 6번을 MuJoCo에서 실행한 모습"><br>
  <a href="mujoco_sim/README.md">시뮬레이터 간 보행 비교</a>
</p>

[백구 기준 모델](docs/media/baekgu-white.webp) · [흑구·황구·백구 색상 비교](docs/media/baekgu-trio.webp) · [트롯 보행 기록](experiments/gait-c018/README.md)

</details>

<details>
<summary><strong>추가 실험</strong> · 보행, 대형 유지, 자율주행, D2</summary>

- [Isaac Lab에서 걷는 3대의 대형 유지](isaac_lab/swarm/README.md) · [2대 추종·통신 시험](experiments/swarm-control/README.md) · [SLAM·Nav2](experiments/ros2-nav/README.md)
- [저속 걸음](experiments/low-speed-gait/README.md) · [서보 비교](experiments/servo-c018/README.md) · [D2 여섯 동작 평가](experiments/d2-preprint/README.md) · [D2 병렬 규모 시험](experiments/d2-capacity/README.md)
- 개발일지 · [서보 선정](https://www.sssrobotics.com/archive/baekgu-c018-servo-gait-physics/) · [휴대폰 조종](https://www.sssrobotics.com/archive/baekgu-real-robot-policy-phone-teleop/) · [서보 도착](https://www.sssrobotics.com/archive/baekgu-servo-arrival-rotor-inertia/) · [MuJoCo로 옮기기](https://www.sssrobotics.com/archive/baekgu-rotor-inertia-policy-mujoco-sim2sim/)

</details>

<details>
<summary><strong>개발 환경과 다음 단계</strong> · 재현과 실물 검증</summary>

- [Ubuntu 시작](docs/UBUNTU.md) · [AWS 환경](docs/CLOUD_ENVIRONMENT.md) · [개발 장비](docs/DEVELOPMENT_MACHINES.md) · [작업 흐름](docs/WORKFLOW.md)
- 2027년 1월 25일까지 C++ ROS 2 군집제어와 통신 장애 시험을 우선합니다. 실물 보행은 보류 중입니다.
- 실물은 서보 4개의 소음 원인 확인, 장착·강도 검증, IMU·제어 컴퓨터·전원·비상 정지 장치 선정이 남았습니다. 부하·발열·통신 중단 시험은 별도 승인 후 진행합니다.

</details>

## 폴더 안내

| 폴더 | 주요 내용 |
|---|---|
| [robot/](robot/) | [C++ ROS 2 군집제어](robot/swarm_ros2/README.md) · [명령 안전 노드](robot/ros2/README.md) · [보행·휴대폰 조종](robot/deploy/README.md) |
| [hardware/](hardware/README.md) · [simulation/](simulation/README.md) | 기구 설계, 출력 부품, 로봇 모델 |
| [isaac_lab/](isaac_lab/README.md) · [mujoco_sim/](mujoco_sim/README.md) | GPU 병렬 평가, PyTorch 보행 학습, 물리 엔진 간 비교 |
| [experiments/](experiments/README.md) · [docs/](docs/) | 시험 기록, [요구사항](docs/REQUIREMENTS.md), 재현 문서 |
| [yertle/](yertle/README.md) | 원본 CAD, 펌웨어, 학습 코드와 논문 |

## 출처

백구는 [Yertle](https://github.com/Jerome-Graves/yertle)을 바탕으로 독립 개발하는 프로젝트입니다. 원본 © 2022 Jerome Alexander Graves · [MIT 라이선스](LICENSE) · [출처와 권리](NOTICE.md) · [원본과의 차이](docs/YERTLE_VS_BAEKGU.md)

**활용** · 같은 교차로에서 제어 방식에 따른 거리와 도착 시간을 비교하고, 통신이 끊겼을 때 속도 명령이 변하는 과정을 재현할 수 있습니다.

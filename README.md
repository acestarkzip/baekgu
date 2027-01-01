<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/media/baekgu-logo-dark.svg">
    <img src="docs/media/baekgu-logo-light.svg" alt="BAEKGU 로고: 걷는 진돗개와 BAEKGU 글자" width="720">
  </picture>
</p>

<h1 align="center">백구 · 사족보행과 C++ 분산 군집제어</h1>

<p align="center">
  <img src="https://img.shields.io/badge/python-3670A0?style=for-the-badge&logo=python&logoColor=ffdd54" alt="Python">
  <img src="https://img.shields.io/badge/PyTorch-%23EE4C2C.svg?style=for-the-badge&logo=pytorch&logoColor=white" alt="PyTorch">
  <img src="https://img.shields.io/badge/NVIDIA%20Isaac%20Lab-%2376B900.svg?style=for-the-badge&logo=nvidia&logoColor=white" alt="NVIDIA Isaac Lab">
  <img src="https://img.shields.io/badge/MuJoCo-%23444c56.svg?style=for-the-badge" alt="MuJoCo">
  <img src="https://img.shields.io/badge/ros%202-%230A0FF9.svg?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 2">
</p>

<p align="center">
  <b>휴대폰으로 가상 로봇을 조종하고, 여러 대가 이웃의 움직임을 보고 스스로 길을 양보하도록 제어합니다.</b>
</p>

<p align="center">
  <b>한국어</b> ·
  <a href="README.en.md">English</a> ·
  <a href="#백구-1호기">백구 1호기</a> ·
  <a href="#빠른-길찾기">빠른 길찾기</a> ·
  <a href="#폴더-안내">폴더 안내</a> ·
  <a href="docs/DESIGN_COMPARISON.md">설계 비교</a> ·
  <a href="docs/YERTLE_VS_BAEKGU.md">Yertle과의 차이</a> ·
  <a href="docs/VERIFICATION.md">검증대장</a>
</p>

## 백구 1호기

**백구 1호기**는 지금 제작을 준비하는 첫 번째 사족보행 로봇입니다. Yertle의 다리 비율을 유지하고 STS3215-C018 서보에 맞게 장착부를 설계했습니다.

| 구분 | 설계와 모델 | 어디에 쓰나요? |
|---|---|---|
| **백구 1호기 · 현재 설계** | [설계·조립도](hardware/yertle_c018/README.md) · [출력 설정](hardware/yertle_c018/prints.csv) · [전용 URDF](simulation/yertle_c018/baekgu_yertle_c018.urdf) | [Isaac Lab 저속 전진](experiments/unit1-isaac-0101/README.md) · [MuJoCo 무게 시험](experiments/yertle-c018-weight/README.md) |
| 구버전 D2 | [이전 다리 설계](hardware/d2/README.md) | [6동작 평가](experiments/d2-preprint/README.md)와 이전 시험편 기록을 비교할 때만 사용 |
| 원본·기존 시뮬레이션 | [Yertle 원본](yertle/design/README.md) · [기존 백구 URDF](simulation/baekgu.urdf) | 원본 참고 및 이전 정책·군집 실험 재현 |

설계, 출력, 새 시험, 로봇용 코드의 기본은 백구 1호기입니다. 세 설계의 장단점은 [설계 비교](docs/DESIGN_COMPARISON.md)에 정리했습니다.

**첫 출력은 [맞춤 확인용 부품 4종](hardware/yertle_c018/README.md#먼저-할-일)부터 시작합니다.** D2 부품을 섞지 마세요. [백구 1호기 모델](simulation/yertle_c018/README.md)은 기존 모델과 관절 영점과 각도 부호가 달라 정책 #6을 그대로 적용할 수 없습니다.

## 대표 실험

**가상 로봇 3대의 교차 성공이 0/40회에서 40/40회로 늘었습니다.** 같은 초기 조건에서 세 대가 중심 간 거리 0.6 m 이상을 유지하며 30초 안에 모두 도착하면 성공으로 셌습니다.

기존 제어기(CBF)는 안전 노드가 가속도를 제한하면 계획한 대로 멈추지 못했습니다. 각 로봇이 이웃과 자신의 제동 경로를 계산하고 오른쪽으로 비키도록 바꿨습니다. [C++ 구현](robot/swarm_ros2/src/brake_aware.cpp) · [실패 원인](experiments/swarm-control/cbf_guard_crossing_20261230.md) · [재현 명령](experiments/swarm-control/brake_aware_crossing_20261230.md#재현)

| 실험 환경 | 확인한 결과 | 검증 범위 |
|---|---|---|
| [구버전 D2 제작 전 평가](experiments/d2-preprint/README.md) | 단일 GPU **50,000대** 기준 6동작 완료(시드 17·19) · [43,000대 3개 시드 검증](experiments/d2-capacity/README.md) | 독립 환경 시뮬레이션이며 서보 과부하 개선 필요 |
| [교차로 · 평면 원판 모델](experiments/swarm-control/brake_aware_crossing_20261230.md) | 3대 교차에서 최소 중심 거리 **0.6698 m** | 지연·유실·위치 잡음과 느린 이동을 함께 적용한 4대 사거리에서는 **4/50회**만 성공했습니다. |
| [대형 유지 · Isaac Lab](isaac_lab/swarm/README.md) | 걷는 3대를 30초씩 평가해 MAPPO **853/1,024회**, 기존 규칙 **649/1,024회** 성공 | 학습 시드는 하나이며 규칙은 해당 환경에서 조정하기 전입니다. |
| [통신 중단 · ROS 2와 MuJoCo](robot/ros2/README.md) | **180/180회** 마지막 명령 후 **0.52초 이내**에 속도 명령이 0이 됐습니다. | 서로 다른 가상 환경에서 명령 출력을 측정했습니다. 실물 정지 시간은 미측정입니다. |

> **백구 1호기 제작 준비 중** · [서보 12개](experiments/servo-arrival/README.md)의 통신과 무부하 동작을 확인했습니다. 조립 후 보행과 걷는 로봇 3대의 C++ 교차 제어는 아직 검증하지 않았습니다. 아래 영상과 로봇 이미지는 시뮬레이션입니다.

<p align="center">
  <img src="robot/deploy/phone/media/sim_teleop_2026-12-22.gif" alt="휴대폰으로 시뮬레이션 속 백구 조종" width="640"><br>
  <em>휴대폰 조종 시뮬레이션 (Isaac Lab, 2026-12-22, 이전 정책) · <a href="robot/deploy/README.md">기록</a></em>
</p>

**[백구 1호기 Isaac Lab 시험](experiments/unit1-isaac-0101/README.md)** · 총중량 2.9 kg에서 14초간 저속 전진한 50,000개 환경 모두 넘어지지 않았습니다. 다른 시드로 시험한 8,192개 환경 중 1개에서 추정 서보 부하가 기준을 넘었습니다. 실물 허용 중량과 연속 운전 시간은 아직 확인하지 않았습니다.

**백구 1호기 구성**

- 다리 4개, 다리마다 관절 3개
- 각도·온도·부하·전압을 알려 주는 스마트서보 STS3215-C018 12개 (12 V, 보유)
- 휴대폰 웹 조종은 기존 시뮬레이션에서 확인했습니다.
- [백구 1호기 URDF](simulation/yertle_c018/README.md) 계산 무게 2.536 kg(전선 제외). 시험별 총중량은 별도로 설정합니다.
- 백구 1호기 전용 로봇 코드 ([시뮬레이션 기록](experiments/unit1-runtime-0101/README.md))
- 아직 고르지 않음: IMU, 제어 컴퓨터, 배터리, 비상 정지

오픈소스 [Yertle](https://github.com/Jerome-Graves/yertle)을 바탕으로 합니다. 물려받은 파일은 백구에 맞게 고치며, 원저작자 표시와 MIT 라이선스는 유지합니다.

---

## 빠른 길찾기

| 분야 | 바로가기 |
|---|---|
| 현재 진행과 검증 | [실험 기록](docs/EXPERIMENTS.md) · [테스트 목록](experiments/README.md) · [검증대장](docs/VERIFICATION.md) · [요구사항](docs/REQUIREMENTS.md) · [변경 기록](CHANGELOG.ko.md) |
| 실물 백구와 하드웨어 | [하드웨어 안내](hardware/README.md) · [백구 1호기 설계](hardware/yertle_c018/README.md) · [배포·휴대폰 조종](robot/deploy/README.md) · [C++ ROS 2 안전 노드](robot/ros2/README.md) · [STS 버스](robot/sts_bus/README.md) |
| 사족보행·보행 학습 | [보행 학습·평가](experiments/gait-c018/README.md) · [Isaac Lab](isaac_lab/README.md) · [MuJoCo 교차 검증](mujoco_sim/README.md) |
| 가상 군집제어 | [C++ ROS 2 분산 제어](robot/swarm_ros2/README.md) · [Isaac Lab 3대 MAPPO](isaac_lab/swarm/README.md) · [2대 추종·통신 실험](experiments/swarm-control/README.md) · [연구 계획](docs/QUAD-SWARM.md) · [진행 중 코드 PR #157](https://github.com/acestarkzip/baekgu/pull/157) |
| ROS 2·SLAM·Nav2 | [가상 자율주행 시험](experiments/ros2-nav/README.md) · [MuJoCo ROS 2 안내](mujoco_sim/README.md) |
| MuJoCo 시뮬레이션 | [모델과 실행 안내](mujoco_sim/README.md) · [저속 걸음 실험](experiments/low-speed-gait/README.md) |
| Isaac Lab 시뮬레이션·학습 | [Isaac Lab 안내](isaac_lab/README.md) · [C018 보행 기록](experiments/gait-c018/README.md) |
| Yertle 원본 자료 | [원본 안내](yertle/README.md) · [CAD](yertle/design/README.md) · [펌웨어·UI](yertle/software/README.md) · [PyBullet 학습](yertle/learning/README.md) · [ROS 2](yertle/ros2/README.md) |
| 로봇 모델 | [URDF와 시뮬레이션 모델](simulation/README.md) |
| 개발일지 (사진·영상, 사이트) | [1: 서보 선정](https://www.sssrobotics.com/archive/baekgu-c018-servo-gait-physics/) · [2: 휴대폰 조종](https://www.sssrobotics.com/archive/baekgu-real-robot-policy-phone-teleop/) · [3: 서보 도착](https://www.sssrobotics.com/archive/baekgu-servo-arrival-rotor-inertia/) · [4: MuJoCo로 옮기기](https://www.sssrobotics.com/archive/baekgu-rotor-inertia-policy-mujoco-sim2sim/) |
| 개발 환경과 다음 단계 | [재현 순서](docs/REPRODUCIBILITY.md) · [개발 장비](docs/DEVELOPMENT_MACHINES.md) · [AWS 클라우드 환경](docs/CLOUD_ENVIRONMENT.md) · [작업 흐름](docs/WORKFLOW.md) · [Ubuntu 시작](docs/UBUNTU.md) · [장기 로드맵](docs/QUAD-SWARM.md) |

## 1차 개발 목표

2027년 1월 25일까지 C++ ROS 2 분산 군집제어를 최우선으로 개발합니다. 단순 모델에서 시작해 교차로·통신 장애를 평가하고, 이후 Isaac Sim의 사족보행 3대에 연결합니다. 실물 보행은 보류하며, 서보 부하·발열·통신 끊김 정지 시험은 승인 후 진행합니다.

## 원본 Yertle과 무엇이 다른가

백구는 **자기 몸을 느끼는 로봇개**를 목표로 합니다. 원본의 PWM 서보는 명령을 받기만 하지만, 백구의 STS3215-C018 스마트서보는 실제 각도, 온도, 부하, 전압을 알려 줍니다. 이 값으로 몸 상태를 휴대폰에 보여 주고, 뜨거워지면 천천히 걷거나 앉아서 쉽니다 (지금은 시뮬레이션과 오프라인 시험까지). 약해진 점과 아직 증명되지 않은 점까지 [비교 문서](docs/YERTLE_VS_BAEKGU.md)에 정리했습니다.

## 로드맵

체크 표시는 괄호 안의 범위에서 수행한 항목입니다. 합격 여부는 [검증대장](docs/VERIFICATION.md)에서 따로 관리합니다.

- [x] 보행 정책 학습 (시뮬레이션)
- [x] 실물용 학생 정책 증류와 내보내기 일치 검사 (시뮬레이션)
- [x] 휴대폰으로 백구 조종 (시뮬레이션)
- [x] 서보 12개 ID 설정, 통신 확인, 무부하 소동작 (실물 서보, 조립 전)
- [ ] 서보 실측값을 반영한 재학습 (시뮬레이션)
- [ ] 서보 부하·발열 시험과 장착 검증 (실물)
- [ ] 다리 1개 조립 후 전체 조립 (실물)
- [ ] 지지대 기립 후 저속 보행·회전·정지 (실물)

**현재 병목:** 통신이 불안정한 사거리에서 로봇들이 서로 막히는 문제와 걷는 3대에 교차 제어기를 연결하는 작업이 남았습니다. 실물 쪽에서는 IMU, 제어 컴퓨터, 배터리·퓨즈·비상 정지를 아직 고르지 않았고, 1호기의 실물 맞춤과 강도를 확인하지 않았으며, 서보 부하·발열 시험을 하지 않았습니다. 이전 모델의 보행 기록도 보존합니다. 정책 없이 걷는 [0.1 m/s 네박자 걸음](experiments/low-speed-gait/README.md)은 실측 서보 응답을 넣은 단순 시뮬레이션에서 넘어지지 않고, [정책 #6](experiments/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준)은 Isaac Lab에서 걷지만 실물과 다른 조건이 남아 있습니다. 둘 다 실물 보행은 NOT_RUN입니다.

**1차 목표의 범위 밖:** 고속 달리기, 점프, 음성/VLA, 실물 군집 운용. 이후 계획은 [장기 로드맵](docs/QUAD-SWARM.md)에 있습니다.

## 현재 상태

2026-12-30 기준입니다. 군집제어는 [실험별 결과와 한계](experiments/swarm-control/README.md)에서 확인할 수 있습니다.

| 영역 | 현재 상태 | 확인 가능한 근거 | 해석 및 한계 |
|---|---|---|---|
| Yertle 기반 소프트웨어 | 기존 코드·CAD·URDF·펌웨어를 보존 | [원본 안내](yertle/README.md), [출처/권리](NOTICE.md) | 원본 Yertle에서 상속한 자료입니다. |
| 이전 모델의 STS3215-C018 보행 | 시뮬레이션에서 네 다리 트롯 보행 확인 (2.3 kg 조건) | [보행 기록: 현재 결과 표](experiments/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준) | 추정 토크가 서보 정격을 넘는 문제가 남아 있습니다. 수치는 링크한 표 한 곳에만 둡니다. 실물 시험은 미실시입니다. |
| 서보 비교·부하 평가 | 시뮬레이션 및 형상 검토 기록 있음 | [C018 평가](experiments/servo-c018/README.md) | 토크·전류는 일부 액추에이터 모델에서 추정한 값입니다. 연속 발열, 실측 부하 및 최종 장착 적합성은 확인되지 않았습니다. |
| 서보 12개와 2버스 도구 | 실물 서보 12개의 통신, 무부하 소동작·특성 측정 기록 있음 (조립 전) | [서보 도착·측정 기록](experiments/servo-arrival/README.md), [STS 버스 도구](robot/sts_bus/README.md) | 통신 끊김 정지, 부하·발열 시험은 NOT_RUN입니다. 서보 4개의 둔탁한 소리는 원인 미확인입니다. |
| 구버전 D2 다리 설계 | 첫 시험편 출력 주문, 다리 1개 CAD는 초안 | [시험편](hardware/d2/print_I/README.md), [PR 31](https://github.com/acestarkzip/baekgu/pull/31) | 맞춤·강도·전체 간섭은 확인되지 않았습니다. 하중을 받는 부품은 아직 출력할 수 없습니다. |
| 실물 백구, Sim2Real, 군집 운용 | 미검증 또는 차단 상태 | [검증대장](docs/VERIFICATION.md) | 조립과 실물 시험 이후 진행합니다. |

## 로봇 모델

![BAEKGU — 흰색 외장 기준 모델](docs/media/baekgu-white.webp)

*백구 기준 모델 (Isaac Sim 5.1)*

| 로봇 | 기본 색상 | 개발 상태 |
|---|---|---|
| 백구 (BAEKGU) | 흰색 | 백구 1호기 개발 중 |
| 황구 (HWANGGU) | 노란색 | 향후 확장 |
| 흑구 (HEUKGU) | 검은색 | 향후 확장 |

![Isaac Sim 5.1 모델 색상 비교 — 왼쪽부터 흑구, 황구, 백구](docs/media/baekgu-trio.webp)

*왼쪽부터 흑구·황구·백구 색상 비교 (Isaac Sim 5.1)*

## 시뮬레이션 기록

2026-12-21 물리 설정 수정 후 C018 트롯 보행 (Isaac Lab, 중간 결과)입니다. 토크 정격 초과 문제가 남아 있습니다. 수치와 남은 조건은 [보행 기록](experiments/gait-c018/README.md)에 있습니다.

![C018 트롯 보행, 물리 수정 후 Isaac Lab 화면: 시뮬레이션 중간 결과](experiments/gait-c018/media/8_simfix_walk.jpg)

원본 Yertle 모델의 시뮬레이션 자료로 [Isaac Lab 시뮬레이션 GIF](isaac_lab/media/yertle_isaac_walk.gif)와 [PyBullet 데모 영상](yertle/media/yertle_demo.mp4)이 있습니다. 학습 곡선은 [Isaac Lab 보상 곡선](isaac_lab/media/isaac_reward_curve.png)과 [PyBullet 보상 곡선](yertle/learning/media/reward_curve.png)에서 확인할 수 있습니다.

### 다른 시뮬레이터에서 다시 시험 (sim-to-sim)

![Isaac Lab에서 학습한 정책 #6이 MuJoCo에서 걷는 모습](docs/media/baekgu-mujoco-policy6.webp)

*Isaac Lab에서 학습한 정책 #6을 MuJoCo로 옮겨 걷게 한 모습 (2026-12-24, 시뮬레이션) · [기록과 따라 하기](mujoco_sim/README.md)*

## 폴더 안내

| 폴더 | 들어 있는 것 |
|---|---|
| [robot/](robot/) | 실제 로봇에서 쓸 코드: [서보 버스 도구](robot/sts_bus/README.md), [걸음·안전 감시·휴대폰 조종](robot/deploy/README.md), [C++ ROS 2 안전 노드](robot/ros2/README.md) |
| [hardware/](hardware/README.md) | [백구 1호기](hardware/yertle_c018/README.md), 구매 내역, [구버전 D2](hardware/d2/README.md) |
| [simulation/](simulation/README.md) | [백구 1호기 전용 URDF](simulation/yertle_c018/README.md)와 기존 시뮬레이션 모델 |
| [isaac_lab/](isaac_lab/README.md) | Isaac Sim / Isaac Lab: GPU 보행 학습 |
| [mujoco_sim/](mujoco_sim/README.md) | MuJoCo: 백구 모델, 정책 옮겨 보기, 창과 휴대폰으로 조종하는 시뮬레이션 |
| [experiments/](experiments/README.md) | 시험 기록: 서보 평가와 도착 점검, 보행 학습, 저속 걸음 |
| [docs/](docs/) | 문서 ([위 길찾기 표](#빠른-길찾기)에서 하나씩 연결) |
| [yertle/](yertle/README.md) | 원본 Yertle 참고 자료 · [설계·BOM](yertle/design/README.md), [PWM 펌웨어와 UI](yertle/software/README.md), [PyBullet 학습](yertle/learning/README.md), [ROS 2](yertle/ros2/README.md), 논문 |

## 출처

원본 Yertle: Jerome Alexander Graves, Copyright (c) 2022, MIT 라이선스. [LICENSE](LICENSE), [원본 README 안내](yertle/README.md), [출처와 권리](NOTICE.md)를 참고하세요. 백구는 독립적으로 만드는 파생 프로젝트이며 Yertle 공식 제품이 아닙니다.

**활용** · 여러 이동 로봇의 교차 제어 방식을 비교하고, 통신이 끊겼을 때 속도 명령이 어떻게 변하는지 재현할 수 있습니다.

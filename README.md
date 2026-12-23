# BAEKGU (백구) — SSS Robotics

> **현재 단계:** 시뮬레이션에서 보행 확인, 실물 1호기 제작 준비 중. 이 페이지의 로봇 이미지와 영상은 모두 시뮬레이션입니다.
>
> **Current stage:** walking in simulation; preparing to build the first physical robot. All robot images and videos on this page are simulation.

![휴대폰으로 시뮬레이션 속 백구 조종 / phone teleoperation of simulated BAEKGU](dev/hardware/deploy/phone/media/sim_teleop_2026-12-22.gif)

*휴대폰 조종 시뮬레이션 (Isaac Lab, 2026-12-22, 이전 정책) / Phone teleoperation in simulation (earlier policy) · [기록 / Record](dev/hardware/deploy/README.md)*

A quadruped robotics research project by SSS Robotics, based on the open-source [Yertle](https://github.com/Jerome-Graves/yertle) platform. Inherited Yertle files are improved here for BAEKGU as needed (attribution and MIT license kept); BAEKGU test records, tools and design data live under `dev/`.

[한국어](#한국어) · [English](#english) · [Research evidence](docs/EXPERIMENTS.md) · [Long-term roadmap](docs/QUAD-SWARM.md) · [Verification gates](docs/VERIFICATION.md) · [Ubuntu setup](docs/UBUNTU.md)

## 한국어

### 1차 개발 목표

백구 1호기를 실물로 제작하여 휴대폰 앱으로 안전하게 조작하고, 기립·전진·후진·좌우 회전·정지를 검증하는 것이 현재 최우선 목표입니다.

### 로드맵

체크 표시는 괄호 안의 범위에서 수행한 항목입니다. 합격 여부는 [검증대장](docs/VERIFICATION.md)에서 따로 관리합니다.

- [x] 보행 정책 학습 (시뮬레이션)
- [x] 실물용 학생 정책 증류와 내보내기 일치 검사 (시뮬레이션)
- [x] 휴대폰으로 백구 조종 (시뮬레이션)
- [x] 서보 12개 ID 설정, 통신 확인, 무부하 소동작 (실물 서보, 조립 전)
- [ ] 서보 실측값을 반영한 재학습 (시뮬레이션)
- [ ] 서보 부하·발열 시험과 장착 검증 (실물)
- [ ] 다리 1개 조립 후 전체 조립 (실물)
- [ ] 지지대 기립 후 저속 보행·회전·정지 (실물)

**현재 병목:** 시뮬레이션에서 추정한 서보 부하가 이동 시 정격을 넘습니다 ([현재 결과 표](dev/tests/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준)). 또 실측한 서보 가속도(약 19.5 rad/s²)를 넣으면 정책이 걷지 못합니다. 느린 걸음 재학습 #5도 실패했고, 걷는 정책 #2에서 가속 제한을 조이며 이어 학습해도 느려지기만 했습니다. 다음 후보는 서보 설정을 더 빠르게 하는 것과 [0.1 m/s급 저속 걸음](dev/tests/low-speed-gait/README.md)입니다 ([진단](dev/tests/gait-c018/README.md#진단-실측-서보-가속에서-왜-못-걷나-2026-12-23-오후)). 연속 보행 가능 시간은 실물 발열 시험으로 확인해야 합니다.

**1차 목표의 범위 밖:** 고속 달리기, 점프, 음성/VLA, 실물 군집 운용. 이후 계획은 [장기 로드맵](docs/QUAD-SWARM.md)에 있습니다.

### 현재 상태

2026-12-23 기준, 저장소에 기록된 근거를 요약합니다.

| 영역 | 현재 상태 | 확인 가능한 근거 | 해석 및 한계 |
|---|---|---|---|
| Yertle 기반 소프트웨어 | 기존 코드·CAD·URDF·펌웨어를 보존 | [원본 안내](README.yertle.md), [출처/권리](NOTICE.md) | 원본 Yertle에서 상속한 자료입니다. |
| STS3215-C018 보행 | 시뮬레이션에서 네 다리 트롯 보행 확인 (2.3 kg 조건) | [보행 기록: 현재 결과 표](dev/tests/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준) | 추정 토크가 서보 정격을 넘는 문제가 남아 있습니다. 수치는 링크한 표 한 곳에만 둡니다. 실물 시험은 미실시입니다. |
| 서보 비교·부하 평가 | 시뮬레이션 및 형상 검토 기록 있음 | [C018 평가](dev/tests/servo-c018/README.md) | 토크·전류는 일부 액추에이터 모델에서 추정한 값입니다. 연속 발열, 실측 부하 및 최종 장착 적합성은 확인되지 않았습니다. |
| 서보 12개와 2버스 도구 | 실물 서보 12개의 통신, 무부하 소동작·특성 측정 기록 있음 (조립 전) | [서보 도착·측정 기록](dev/tests/servo-arrival/README.md), [STS 버스 도구](dev/hardware/sts_bus/README.md) | 통신 끊김 정지, 부하·발열 시험은 NOT_RUN입니다. 서보 4개의 둔탁한 소리는 원인 미확인입니다. |
| 다리 실물 설계 | 첫 시험편 출력 주문 (12-24\~25 도착 예정), 다리 1개 CAD는 초안 | [시험편](dev/hardware/d2/print_I/README.md), [PR 31](https://github.com/acestarkzip/baekgu/pull/31) | 맞춤·강도·전체 간섭은 확인되지 않았습니다. 하중을 받는 부품은 아직 출력할 수 없습니다. |
| 실물 백구, Sim2Real, 군집 운용 | 미검증 또는 차단 상태 | [검증대장](docs/VERIFICATION.md) | 조립과 실물 시험 이후 진행합니다. |

## 로봇 모델 / Robot family

![BAEKGU — 흰색 외장 기준 모델 / white-shell reference model in Isaac Sim 5.1](media/baekgu-white.webp)

*백구 기준 모델 / BAEKGU reference model (Isaac Sim 5.1)*

| 로봇 / Robot | 기본 색상 / Color | 개발 상태 / Status |
|---|---|---|
| 백구 (BAEKGU) | 흰색 / White | 1호기 개발 중 / First prototype in development |
| 황구 (HWANGGU) | 노란색 / Yellow | 향후 확장 / Planned |
| 흑구 (HEUKGU) | 검은색 / Black | 향후 확장 / Planned |

![Isaac Sim 5.1 모델 색상 비교 — 왼쪽부터 흑구, 황구, 백구](media/baekgu-trio.webp)

*왼쪽부터 흑구·황구·백구 색상 비교 / Color preview, left to right: HEUKGU, HWANGGU, BAEKGU (Isaac Sim 5.1)*

## 시뮬레이션 기록

2026-12-21 물리 설정 수정 후 C018 트롯 보행 (Isaac Lab, 중간 결과)입니다. 토크 정격 초과 문제가 남아 있습니다. 수치와 남은 조건은 [보행 기록](dev/tests/gait-c018/README.md)에 있습니다.

![C018 트롯 보행, 물리 수정 후 Isaac Lab 화면: 시뮬레이션 중간 결과](dev/tests/gait-c018/media/8_simfix_walk.jpg)

원본 Yertle 모델의 시뮬레이션 자료로 [Isaac Lab 시뮬레이션 GIF](isaac_lab/media/yertle_isaac_walk.gif)와 [PyBullet 데모 영상](media/yertle_demo.mp4)이 있습니다. 학습 곡선은 [Isaac Lab 보상 곡선](isaac_lab/media/isaac_reward_curve.png)과 [PyBullet 보상 곡선](learning/media/reward_curve.png)에서 확인할 수 있습니다.

## 빠른 길찾기

- [실험 결과와 기록 규칙](docs/EXPERIMENTS.md)
- [원본 설계·BOM](design/README.md) · [URDF](simulation/yertle.urdf) · [펌웨어](software/README.md)
- [PyBullet RL](learning/README.md) · [Isaac Lab](isaac_lab/README.md) · [ROS 2](ros2/README.md)
- [백구 전용 개발 영역](dev/README.md) · [QUAD-SWARM 로드맵](docs/QUAD-SWARM.md)
- [요구사항](docs/REQUIREMENTS.md) · [검증대장](docs/VERIFICATION.md)
- [개발 장비](docs/DEVELOPMENT_MACHINES.md) · [MacBook/Ubuntu 작업 흐름](docs/WORKFLOW.md) · [Ubuntu 시작](docs/UBUNTU.md)

## English

BAEKGU is a quadruped robotics research project by SSS Robotics based on Yertle.

### First milestone

Build one physical BAEKGU robot and verify safe phone-based teleoperation, standing, walking, turning and stopping. The white shell is the reference appearance; yellow HWANGGU and black HEUKGU are planned extensions.

### Roadmap

Checked items were carried out within the scope in parentheses. Pass/fail is tracked separately in the [verification ledger](docs/VERIFICATION.md).

- [x] Train a walking policy (simulation)
- [x] Distill a deployable student policy and check export parity (simulation)
- [x] Drive BAEKGU from a phone (simulation)
- [x] Set IDs, check communication and run small no-load moves on all 12 servos (physical servos, before assembly)
- [ ] Retrain with measured servo values (simulation)
- [ ] Servo load, thermal and fit tests (physical)
- [ ] Assemble one leg, then the full robot (physical)
- [ ] Supported standing, then low-speed walking, turning and stopping (physical)

**Current bottleneck:** estimated servo load exceeds the rated value while moving in simulation ([current-results table](dev/tests/gait-c018/README.md)). With the measured servo acceleration (about 19.5 rad/s²) the trained policies do not walk; the slower-gait retrain #5 failed too, and fine-tuning walking policy #2 under a tightening limit only made it slow. Next candidates are faster servo settings and a [0.1 m/s crawl](dev/tests/low-speed-gait/README.md) ([diagnosis, Korean](dev/tests/gait-c018/README.md#진단-실측-서보-가속에서-왜-못-걷나-2026-12-23-오후)). Continuous walking time must be established by physical thermal tests.

**Out of scope for the first milestone:** high-speed running, jumping, voice/VLA and physical swarm operation. Later plans are in the [long-term roadmap](docs/QUAD-SWARM.md).

### Status

**Status as of 2026-12-23:** C018 gait, actuator and deploy-path evaluations are documented in simulation. A stance-offset bug (legs nearly straight in every policy since the robustness training) was found and fixed on 2026-12-22; the retrained policy now stands and walks in the designed stance in simulation (see the [current-results table](dev/tests/gait-c018/README.md)). After fixing the PhysX solver settings, the simulated robot trots with all four legs extended at the 2.3 kg test mass, but estimated joint torque still exceeds the servo's rated torque; see the [current-results table](dev/tests/gait-c018/README.md). Results recorded before that fix are kept as history only. All 12 physical servos have been checked for communication and no-load motion before assembly ([servo record](dev/tests/servo-arrival/README.md)); communication-loss stop, load and thermal tests are NOT_RUN. Physical BAEKGU operation, sim-to-real transfer, and multi-robot operation are not validated. See the [experiment index](docs/EXPERIMENTS.md) and [verification ledger](docs/VERIFICATION.md).

## Attribution

Original Yertle: Jerome Alexander Graves, Copyright (c) 2022, MIT License. See [LICENSE](LICENSE), [original README](README.yertle.md), and [NOTICE](NOTICE.md). BAEKGU is an independent derivative and is not an official Yertle product.

# BAEKGU (백구) — SSS Robotics

A quadruped robotics research project by SSS Robotics, based on the open-source [Yertle](https://github.com/Jerome-Graves/yertle) platform. The repository preserves the inherited baseline and separates BAEKGU-specific experiments under `baekgu/`.

[한국어](#한국어) · [English](#english) · [Research evidence](docs/EXPERIMENTS.md) · [Reproduction](docs/REPRODUCIBILITY.md) · [Roadmap](docs/QUAD-SWARM.md) · [Verification gates](docs/VERIFICATION.md) · [Ubuntu setup](docs/UBUNTU.md)

## 한국어

**백구는 실물 검증 전 단계의 로봇 연구 프로젝트입니다.** 아래 구분은 2026-12-21 기준 저장소에 기록된 근거를 요약합니다. Yertle 원형 결과와 백구 전용 실험, 시뮬레이션과 실물 검증을 서로 섞어 표기하지 않습니다.

| 영역 | 현재 상태 | 확인 가능한 근거 | 해석 및 한계 |
|---|---|---|---|
| Yertle 기반 소프트웨어 | 기존 코드·CAD·URDF·펌웨어를 보존 | [원본 안내](README.yertle.md), [출처/권리](NOTICE.md) | 상속된 자료가 존재한다는 뜻이며 백구의 실물 성능을 뜻하지 않습니다. |
| STS3215-C018 보행 | 트롯·PhysX 수정 후 시뮬레이션 실험 기록 있음 | [보행 실험](baekgu/tests/gait-c018/README.md) | 약 2.3 kg 모델: 전진 0.30 m/s 명령 추종, 보고된 낙상 0, 대각선 접촉 82.7%, 추정 포화 12.3%. 최대 관절 RMS는 정격의 227%로 실물 검증 전입니다. 이전 수치는 솔버 설정 차이로 잠정 근거입니다. |
| 서보 비교·부하 평가 | 시뮬레이션 및 형상 검토 기록 있음 | [C018 평가](baekgu/tests/servo-c018/README.md) | 토크·전류는 일부 액추에이터 모델에서 추정한 값입니다. 연속 발열, 실측 부하 및 최종 장착 적합성은 확인되지 않았습니다. |
| 2버스 안전 도구 | 코드와 가짜 SDK 기반 확인 기록 있음 | [STS 버스 도구](baekgu/hardware/sts_bus/README.md) | 실제 서보 연결·통신·정지 동작은 NOT_RUN입니다. |
| 3대 ROS 2·조이스틱 | 별도 보존 브랜치에 시뮬레이션 전용 기록 | [STEP04 기준선](https://github.com/acestarkzip/baekgu/blob/9db5d7393f449c590e140cd6a54632a82adcc653/baekgu/simulation/STEP04_JOY.md) | 합성 입력이며 실물·실제 조이스틱·군집 협력 검증은 아닙니다. main 통합 대기. |
| 실물 백구, Sim2Real, 군집 운용 | 미검증 또는 차단 상태 | [검증대장](docs/VERIFICATION.md) | 실제 로봇 PASS를 주장하지 않습니다. |

## 시뮬레이션 기록

아래는 C018 보행 실험의 중간 단계 화면입니다. **실물 로봇 영상이 아니며, 현재 최고 결과를 나타내는 영상도 아닙니다.** 최신 수치와 남은 실패 조건은 [실험 기록](baekgu/tests/gait-c018/README.md)에 적었습니다.

![C018 보행 실험 3c의 Isaac Lab 화면: 시뮬레이션 중간 결과](baekgu/tests/servo-c018/media/3c_c018_upright_walk.jpg)

저장소에는 별도로 Yertle 기준의 [Isaac Lab 시뮬레이션 GIF](isaac_lab/media/yertle_isaac_walk.gif)와 [PyBullet 데모 영상](media/yertle_demo.mp4)이 있습니다. 기존 기준 모델의 학습 시각화는 [Isaac Lab 보상 곡선](isaac_lab/media/isaac_reward_curve.png)과 [PyBullet 보상 곡선](learning/media/reward_curve.png)에서 확인할 수 있습니다. 이 영상과 그래프는 기준 모델의 시뮬레이션 자료이며 백구 실물 검증 증거가 아닙니다.

## 빠른 길찾기

- [실험 결과와 기록 규칙](docs/EXPERIMENTS.md) · [재현·개인 백업](docs/REPRODUCIBILITY.md)
- [원본 설계·BOM](design/README.md) · [URDF](simulation/yertle.urdf) · [펌웨어](software/README.md)
- [PyBullet RL](learning/README.md) · [Isaac Lab](isaac_lab/README.md) · [ROS 2](ros2/README.md)
- [백구 전용 개발 영역](baekgu/README.md) · [QUAD-SWARM 로드맵](docs/QUAD-SWARM.md)
- [요구사항](docs/REQUIREMENTS.md) · [검증대장](docs/VERIFICATION.md)
- [개발 장비](docs/DEVELOPMENT_MACHINES.md) · [MacBook/Ubuntu 작업 흐름](docs/WORKFLOW.md) · [Ubuntu 시작](docs/UBUNTU.md)

## English

BAEKGU is a quadruped robotics research project by SSS Robotics based on Yertle. This repository separates inherited Yertle material from BAEKGU-specific experiments and labels simulation evidence separately from physical-robot validation.

**Status as of 2026-12-21:** C018 gait and actuator evaluations are documented in simulation. The post-solver-fix experiment records 0.30 m/s forward tracking, zero reported falls, 82.7% diagonal contact and 12.3% estimated saturation in the stated ~2.3 kg simulation. The worst joint torque RMS remains 227% of rated; these are not physical measurements. Physical BAEKGU operation, sim-to-real transfer, and multi-robot operation are not validated. See the [experiment index](docs/EXPERIMENTS.md) and [verification ledger](docs/VERIFICATION.md).

## Attribution

Original Yertle: Jerome Alexander Graves, Copyright (c) 2022, MIT License. See [LICENSE](LICENSE), [original README](README.yertle.md), and [NOTICE](NOTICE.md). BAEKGU is an independent derivative and is not an official Yertle product.

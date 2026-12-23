# BAEKGU (백구) — SSS Robotics

![BAEKGU — 흰색 외장 기준 모델 / white-shell reference model in Isaac Sim 5.1](media/baekgu-white.webp)

*Isaac Sim 5.1 시뮬레이션 이미지 / Simulation preview, not a physical robot.*

A quadruped robotics research project by SSS Robotics, based on the open-source [Yertle](https://github.com/Jerome-Graves/yertle) platform. Inherited Yertle files are improved here for BAEKGU as needed (attribution and MIT license kept); BAEKGU test records, tools and design data live under `dev/`.

[한국어](#한국어) · [English](#english) · [Research evidence](docs/EXPERIMENTS.md) · [Roadmap](docs/QUAD-SWARM.md) · [Verification gates](docs/VERIFICATION.md) · [Ubuntu setup](docs/UBUNTU.md)

## 한국어

**백구는 실물 검증 전 단계의 로봇 연구 프로젝트입니다.** 아래 구분은 2026-12-21 기준 저장소에 기록된 근거를 요약합니다. Yertle 원형 결과와 백구 전용 실험, 시뮬레이션과 실물 검증을 서로 섞어 표기하지 않습니다.

| 영역 | 현재 상태 | 확인 가능한 근거 | 해석 및 한계 |
|---|---|---|---|
| Yertle 기반 소프트웨어 | 기존 코드·CAD·URDF·펌웨어를 보존 | [원본 안내](README.yertle.md), [출처/권리](NOTICE.md) | 상속된 자료가 존재한다는 뜻이며 백구의 실물 성능을 뜻하지 않습니다. |
| STS3215-C018 보행 | 시뮬레이션에서 네 다리 트롯 보행 확인 (2.3 kg 조건) | [보행 기록: 현재 결과 표](dev/tests/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준) | 추정 토크가 서보 정격을 넘는 문제가 남아 있습니다. 수치는 링크한 표 한 곳에만 둡니다. 실물 시험은 미실시입니다. |
| 서보 비교·부하 평가 | 시뮬레이션 및 형상 검토 기록 있음 | [C018 평가](dev/tests/servo-c018/README.md) | 토크·전류는 일부 액추에이터 모델에서 추정한 값입니다. 연속 발열, 실측 부하 및 최종 장착 적합성은 확인되지 않았습니다. |
| 2버스 안전 도구 | 코드와 가짜 SDK 기반 확인 기록 있음 | [STS 버스 도구](dev/hardware/sts_bus/README.md) | 실제 서보 연결·통신·정지 동작은 NOT_RUN입니다. |
| 실물 백구, Sim2Real, 군집 운용 | 미검증 또는 차단 상태 | [검증대장](docs/VERIFICATION.md) | 실제 로봇 PASS를 주장하지 않습니다. |

## 1차 개발 목표

백구 1호기를 실물로 제작하여 휴대폰 앱으로 안전하게 조작하고, 기립·전진·후진·좌우 회전·정지를 검증하는 것이 현재 최우선 목표입니다. 강화학습과 시뮬레이션 결과는 실물 검증과 구분하여 기록합니다.

## 로봇 모델 / Robot family

| 로봇 / Robot | 기본 색상 / Color | 개발 상태 / Status |
|---|---|---|
| 백구 (BAEKGU) | 흰색 / White | 1호기 개발 중 / First prototype in development |
| 황구 (HWANGGU) | 노란색 / Yellow | 향후 확장 / Planned |
| 흑구 (HEUKGU) | 검은색 / Black | 향후 확장 / Planned |

![Isaac Sim 5.1 모델 색상 비교 — 왼쪽부터 흑구, 황구, 백구](media/baekgu-trio.webp)

*시뮬레이션 모델의 색상 비교이며 실물 3대 제작 또는 군집 제어 검증을 의미하지 않습니다. / Color preview only; physical fleet and swarm operation are not validated.*

## 시뮬레이션 기록

아래는 2026-12-21 물리 설정 수정 후 C018 트롯 보행의 Isaac Lab 화면입니다. **실물 로봇 영상이 아니며**, 토크 정격 초과 문제가 남은 시뮬레이션 중간 결과입니다. 수치와 남은 조건은 [보행 기록](dev/tests/gait-c018/README.md)에 있습니다.

![C018 트롯 보행, 물리 수정 후 Isaac Lab 화면: 시뮬레이션 중간 결과](dev/tests/gait-c018/media/8_simfix_walk.jpg)

저장소에는 별도로 Yertle 기준의 [Isaac Lab 시뮬레이션 GIF](isaac_lab/media/yertle_isaac_walk.gif)와 [PyBullet 데모 영상](media/yertle_demo.mp4)이 있습니다. 기존 기준 모델의 학습 시각화는 [Isaac Lab 보상 곡선](isaac_lab/media/isaac_reward_curve.png)과 [PyBullet 보상 곡선](learning/media/reward_curve.png)에서 확인할 수 있습니다. 이 영상과 그래프는 기준 모델의 시뮬레이션 자료이며 백구 실물 검증 증거가 아닙니다.

## 빠른 길찾기

- [실험 결과와 기록 규칙](docs/EXPERIMENTS.md)
- [원본 설계·BOM](design/README.md) · [URDF](simulation/yertle.urdf) · [펌웨어](software/README.md)
- [PyBullet RL](learning/README.md) · [Isaac Lab](isaac_lab/README.md) · [ROS 2](ros2/README.md)
- [백구 전용 개발 영역](dev/README.md) · [QUAD-SWARM 로드맵](docs/QUAD-SWARM.md)
- [요구사항](docs/REQUIREMENTS.md) · [검증대장](docs/VERIFICATION.md)
- [개발 장비](docs/DEVELOPMENT_MACHINES.md) · [MacBook/Ubuntu 작업 흐름](docs/WORKFLOW.md) · [Ubuntu 시작](docs/UBUNTU.md)

## English

BAEKGU is a quadruped robotics research project by SSS Robotics based on Yertle. This repository separates inherited Yertle material from BAEKGU-specific experiments and labels simulation evidence separately from physical-robot validation.

**First milestone:** Build one physical BAEKGU robot and verify safe phone-based teleoperation, standing, walking, turning and stopping. The white shell is the reference appearance; yellow HWANGGU and black HEUKGU are planned extensions.

**Status as of 2026-12-23:** C018 gait, actuator and deploy-path evaluations are documented in simulation. A stance-offset bug (legs nearly straight in every policy since the robustness training) was found and fixed on 2026-12-22; the retrained policy now stands and walks in the designed stance in simulation (see the [current-results table](dev/tests/gait-c018/README.md)). After fixing the PhysX solver settings, the simulated robot trots with all four legs extended at the 2.3 kg test mass, but estimated joint torque still exceeds the servo's rated torque; see the [current-results table](dev/tests/gait-c018/README.md). Results recorded before that fix are kept as history only. Physical BAEKGU operation, sim-to-real transfer, and multi-robot operation are not validated. See the [experiment index](docs/EXPERIMENTS.md) and [verification ledger](docs/VERIFICATION.md).

## Attribution

Original Yertle: Jerome Alexander Graves, Copyright (c) 2022, MIT License. See [LICENSE](LICENSE), [original README](README.yertle.md), and [NOTICE](NOTICE.md). BAEKGU is an independent derivative and is not an official Yertle product.

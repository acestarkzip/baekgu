# BAEKGU (백구) — SSS Robotics

Korean open-source quadruped robotics research project based on [Yertle](https://github.com/Jerome-Graves/yertle).

[한국어](#한국어) · [English](#english) · [Upstream README](README.yertle.md) · [Roadmap](docs/QUAD-SWARM.md) · [Ubuntu setup](docs/UBUNTU.md)

## 한국어

BAEKGU는 S급 로봇 연구소의 한국형 사족보행 로봇 연구개발 프로젝트입니다. Yertle의 하드웨어와 소프트웨어를 기반으로 국내 조달, 물리 시뮬레이션, 강화학습, 모방학습, Sim2Real 및 ROS 2 다중 로봇 관제를 연구합니다.

**현재 상태: v0.1 초기 개발.** 원본 복제 및 문서 구조 구성 단계이며, 백구의 실물 제작, 학습, 보행 및 군집 실증은 아직 검증되지 않았습니다.

- [원본 설계·BOM](design/README.md), [URDF](simulation/yertle.urdf), [펌웨어](software/README.md)
- [기존 CPU RL](learning/README.md), [Isaac Lab](isaac_lab/README.md), [ROS 2](ros2/README.md)
- [백구 개발 영역](baekgu/README.md), [QUAD-SWARM 로드맵](docs/QUAD-SWARM.md), [검증 기준](docs/VERIFICATION.md)
- [개발 장비 사양](docs/DEVELOPMENT_MACHINES.md), [MacBook · Ubuntu 작업 흐름](docs/WORKFLOW.md)
- [우분투 시작 안내](docs/UBUNTU.md), [출처 및 권리](NOTICE.md)

## English

BAEKGU is a Korean quadruped research project by SSS Robotics, derived from Yertle. Its goals are domestic hardware adaptation, physics simulation, reinforcement and imitation learning, sim-to-real transfer, and ROS 2 multi-robot command and control.

**Status: v0.1 initialization.** Upstream assets are retained; BAEKGU hardware, training, locomotion and multi-robot operation have not yet been independently validated.

The original source directories remain intact. New BAEKGU work is organized under `baekgu/` and `docs/` until integration is tested. Generated USD and policy checkpoints must be created locally; they are not present in the inherited tracked tree.

## Attribution / 저작권

Original Yertle: Jerome Alexander Graves, Copyright (c) 2022, MIT License. See [LICENSE](LICENSE), [original README](README.yertle.md) and [NOTICE](NOTICE.md). This is an independent derivative, not an official Yertle product. Third-party assets and hardware design rights require separate review. BAEKGU is a project name; trademark clearance has not been performed.

## Development plan / 개발 계획

- [병렬 개발 마스터플랜 / Parallel roadmap](docs/QUAD-SWARM.md)
- [기술 요구사항 / Technical requirements](docs/REQUIREMENTS.md)
- [정량 검증대장 / Acceptance gates](docs/VERIFICATION.md)
- [MacBook · Ubuntu workflow](docs/WORKFLOW.md)
- [개발 장비 상세 사양 / Development machine specifications](docs/DEVELOPMENT_MACHINES.md)

Original Yertle form first. Custom head retired and deferred until the first physical robot and basic Sim2Real are validated. Simulation/ROS 2/RL and hardware procurement research proceed in parallel; no independent runtime PASS is claimed by this documentation update.

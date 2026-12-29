# 사족보행 군집제어 실험 / Quadruped swarm-control experiments

> **2026-12-29 · 시뮬레이션 기초 시험:** 같은 MuJoCo 세계에서 백구·황구 2대의 직선 추종과 위치 메시지 중단을 한 차례 시험했습니다. 실제 로봇·실제 센서·네트워크 장애 검증은 아닙니다.
>
> **2026-12-29 · Simulation smoke:** two virtual quadrupeds followed in one MuJoCo world; a leader-position topic was intentionally stopped. This is not a hardware or network-failure validation.

## 무엇을 연구하나요? / What is the goal?

백구 프로젝트는 실물 사족보행 1대의 기초 보행을 우선하고, 가상 백구·황구·흑구를 이용한 **다중 로봇 제어와 협동**을 연구합니다. 이 페이지는 현재 진행된 실험의 입구입니다.

BAEKGU prioritizes one physical walking robot while exploring multi-robot coordination in simulation. This page indexes existing evidence and distinguishes it from planned work.

## 확인한 실험 / Evidence

| 실험 / Experiment | 관찰 결과 / Observed result | 근거 및 한계 / Evidence and limits |
|---|---|---|
| Isaac Lab 3대 대형 유지, 다중 로봇 학습 / Three-robot formation with MAPPO | 걷는 3대, 30초씩 1,024회: MAPPO 853, 규칙 649 성공 (학습 시드 1개) | [기록과 코드](../../isaac_lab/swarm/README.md). 규칙은 Isaac Lab에서 조정 전, G08(90 %) 미달, 위치는 시뮬레이터 정답 + 잡음. |
| ROS 2 명령 분리 / Command isolation | 별도 MuJoCo 세계에서 백구에만 명령: 백구 0.5091 m, 황구 0 m | [시험 기록](https://github.com/acestarkzip/baekgu/issues/156#issuecomment-8172869982). 서로 다른 세계이므로 충돌·대형 검증 아님. |
| 공유 세계 추종 / Shared-world following | 한 MuJoCo 세계에서 위치 메시지 중단을 모사: 정지 상태로 전환, 로봇 간 접촉 0. 18초·1회 smoke | [결과 및 코드 PR](https://github.com/acestarkzip/baekgu/pull/157). 시뮬레이터 정답 위치를 사용한 직선 시험이며 센서 기반 추정 아님. |
| 가상 자율주행 / Simulated navigation | ROS 2·SLAM·Nav2로 목표 위치 이동 시험 | [SLAM/Nav2 기록](../ros2-nav/README.md). 단일 가상 로봇·네박자 걸음, 실물 미검증. |

**현재 코드 상태:** Isaac Lab 군집 코드는 main의 [isaac_lab/swarm](../../isaac_lab/swarm/README.md)에 있습니다. 공유 세계 ROS 2 추종 코드는 [Draft PR #157](https://github.com/acestarkzip/baekgu/pull/157)에 있으며 **main에 아직 병합되지 않았습니다**. 기존 버전의 Ubuntu 통합 smoke는 통과했고, 시계 중단 감시를 추가한 최신 버전의 Ubuntu 통합 시험은 아직 확인되지 않았습니다. 자세한 실험별 조건과 업데이트는 [Issue #156](https://github.com/acestarkzip/baekgu/issues/156)을 확인하세요.

**Code status:** the Isaac Lab formation code is on main in [isaac_lab/swarm](../../isaac_lab/swarm/README.md); shared-world ROS 2 following is in [draft PR #157](https://github.com/acestarkzip/baekgu/pull/157), not yet merged into main. An earlier version passed an Ubuntu integration smoke; the updated clock-watchdog version still needs an Ubuntu integration run.

## 다음 검증 / Next checks

- 백구 위치 메시지 중단 및 시뮬레이션 시계 중단을 각각 평가하고 정지 명령·실제 가상 이동을 기록합니다.
- 오도메트리·SLAM 또는 상대 센서 기반 위치 추정과 공통 시간·좌표계를 검증합니다.
- 여러 초기 거리와 반복 조건에서 대형 오차·로봇 형상 간 거리·접촉·통신 두절 대응을 평가합니다.
- Isaac Sim의 가상 센서·ROS 2와 연결하고, 조건을 명시해 MuJoCo 결과와 비교합니다.
- 실제 부품·서보·센서·전원·안전은 별도 실물 검증이 필요합니다.

정식 목표와 관문 상태는 [검증대장 G08](../../docs/VERIFICATION.md)을 따릅니다. 실험 성공 1회를 전체 군집 운용이나 실물 안전 통과로 해석하지 않습니다.

**활용:** 사족보행 로봇의 다중 제어·ROS 2·가상 협동 실험과 그 한계를 찾아볼 수 있습니다. / Use this page to find the multi-robot control evidence and its limitations.

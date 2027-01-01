# BAEKGU / Project QUAD-SWARM — 병렬 개발 마스터플랜

2026-12-17 계획 개정. 제품 릴리스가 아니라 문서 개정이다. 현재 v0.1 초기 개발이며 아래 Phase 번호는 목표/의존관계이지 완료율 또는 릴리스 태그가 아니다.

## 목표와 범위

SSS Robotics의 Yertle 기반 Hybrid Learning Physical AI Platform: 단일 사족보행 로봇의 재현 가능한 안전 제어, RL/IL, Sim2Real, ROS 2 기반 2대 이상 협력 및 관제. 기존 Yertle 원형 CAD/STL/URDF/펌웨어/코드와 MIT 및 attribution을 보존한다. 백구 전용 머리 초안은 폐기 상태 유지; 실물 1대 조립 및 안전한 기본 보행과 Sim2Real 검증 이후 별도 변경 승인 없이는 재개하지 않는다. 고가 센서, 점프, VLA/음성, 두 번째 전체 부품 구매는 핵심 관문 이전 보류.

## 2026-12-30 추가 계획 · GPU 반납 전 확보할 결과

2027년 4월 초까지 [공통 연구 기준](../AGENTS.md)에 따라 GPU 시간과 개발 일정을 나누어 관리한다. 아래 월별 일정과 충돌하면 1월 25일까지 C++ ROS 2 분산 군집제어 개발을 우선한다.

- **실험 전** — 기존 결과로 답할 수 없는 질문과 비교 조건을 정한다. 예를 들어 같은 보행 정책과 시드에서 추가 하중에 따라 군집 추종 성공률과 낙상률이 어떻게 달라지는지 확인한다.
- **실험 중** — [Isaac Lab 운영 기록](../isaac_lab/swarm/RISK.md)에 따라 성공과 실패를 함께 집계한다. 단순 운동학, 물리 시뮬레이션, 실물의 근거를 구분한다.
- **반납 전** — 커밋, 환경 버전, 설정, 시드, 입력 해시와 결과표를 연결한다. 대표 성공·실패 사례와 필요한 모델을 반납 후에도 접근 가능한 개인 저장소에 보존하고 맥북에서 결과표를 다시 생성해 확인한다. 공개 자료에는 승인된 내용만 담는다.

## 우선순위 및 의존관계

P0 = 안전/재현성/단일 로봇 필수, P1 = 학습 및 군집 연구, P2 = 확장. 우선순위와 실제 완료 상태는 별개이다.

| Phase | 우선 | 작업 | 선행 조건 / 종료 관문 |
|---|---|---|---|
| 0 | P0 | Git 기준선, 환경 버전, 원형 파일/라이선스 | G00 |
| 1 | P0 | URDF→USD, 12관절, 정적 자세와 충돌 | G00 → G01 |
| 2 | P0 | ROS 2/DDS 인터페이스, 시뮬레이터 어댑터, 로그와 안전 중재 | G00부터 설계; G01 → G02 |
| 3 | P0 | PyBullet/Isaac Lab 소규모 RL, PPO 기준선, 독립 평가 | G01 → G03; G02와 병행 |
| 4 | P0 | KR BOM/전원/서보/IMU, 샘플, 단일 실물 조립·교정 및 기초 제어 | G00부터 조사; G04a 샘플 승인 → G04b 전체 조달 승인 → G05 벤치/조립 |
| 5 | P0 | Real2Sim 보정, 관측 감사, 정책 증류, 안전한 Sim2Real | G02/G03/G05 → G06 |
| 6 | P1 | 전문가 정책/조이스틱 데이터, BC, LeRobot 어댑터, RL/IL 비교 | 데이터 스키마는 Phase 2부터; 가상 실험 G03 이후; 실물 시연 G05/G06 안전 범위 → G07 |
| 7 | P1 | 가상 2대 namespace/TF, 위치 추정, leader/follower, 충돌 회피; 실물 2대 | 가상 G02 이후 → G08; 실물 G06/G08 및 별도 예산/2호기 G04/G05 → G09 |
| 8 | P1 | 조이스틱/모바일 통합 관제 및 텔레메트리 | 기본 deadman/중재는 Phase 2 필수; 통합 UI G08 → G10; 실물 다중 운용 G09 필요 |
| 9 | P0/P1 | 재현성 및 포트폴리오 | 단계별 기록 즉시; G11 증거 패키지, 미완료는 명시 |
| 10 | P2 HOLD | 새로운 독자 외형/헤드/비전 등 | G06 후 별도 설계 승인, 재검증 G12; 군집 목표를 지연시키지 않음 |

임계 경로: G00 → G01/G02/G03 및 G04/G05 병렬 → G06 → 실물 확장. 가상 군집과 가상 IL은 실물 부품 도착을 기다리지 않는다. 대규모 RL은 작은 smoke와 정책 평가 통과 후, 최종 학습은 실측으로 모델 보정한 뒤 수행한다. 실물 1대 MVP는 G06; 2대 통합은 확장 목표이며 실패 시 1대 실물+2대 가상 결과를 구분하여 제출한다. 예산 50–100만원은 목표 범위일 뿐 2대 가능 여부 미확인.

## 목표 아키텍처 (미구현 부분 포함)

Operator joystick/mobile → command arbiter (deadman, freshness, limits) → per-robot cmd_vel → locomotion policy 또는 기본 제어기 → named joint target adapter → simulation OR ESP32 transport. Telemetry: measured/estimated state 구분 → odom/TF, IMU, joint state, diagnostics → rosbag2/experiment records → offline dataset/IL. 학습기는 물리 액추에이터에 직접 명령하지 않는다. 단일 권한자, 독립 하드웨어 정지, 통신 손실 대응이 우선. ROS 2 계약 상세는 [REQUIREMENTS](REQUIREMENTS.md).

## 아직 코드가 없는 영역

예전에는 `dev/` 아래에 README만 있는 폴더로 두었다 (2026-12-24 정리). 구현을 시작할 때 폴더를 만든다.

| 영역 | 계획 | 지금 있는 것 |
|---|---|---|
| 로봇 모델 변형 | 백구 전용 URDF/USD와 검증 | [simulation](../simulation/README.md), 생성한 USD는 Git에 없음 |
| 온보드 펌웨어 | 교정, 관절 제한, 시간 초과, 통신 시험. 승인 전에는 굽지 않음 | [원본 펌웨어](../yertle/software/README.md) (PWM 서보용) |
| ROS 2 어댑터 | 토픽, launch, namespace, TF, odom, 안전 감시 | [C++ 명령 안전 노드와 2대 namespace·TF 시험](../robot/ros2/README.md) (시뮬레이션), [원본 패키지](../yertle/ros2/README.md) |
| 모방학습 | 시연 데이터와 BC | [MuJoCo 실험](../mujoco_sim/imitation/README.md) · 네박자 걸음 시연 학습 완료, 폐루프 성능 기준 미달 |
| 군집 | leader/follower, 2대 시뮬레이션, 간격 유지, 충돌 회피, 통신 두절 시험, 여러 대 조종 중재 | [C++ ROS 2 분산 교차 제어](../robot/swarm_ros2/README.md) (평면 단순 모델). [Isaac Lab 군집 환경과 MAPPO](../isaac_lab/swarm/README.md) (3대, G08 미달). [MuJoCo·ROS 2 기초 실험](../experiments/swarm-control/README.md)은 [Draft PR #157](https://github.com/acestarkzip/baekgu/pull/157) 진행 중. 실물 검증 없음 |

## 일정 (목표이며 확정 약속 아님, KST)

2026-12-23 현황: 서보 12개는 계획(2027-01 샘플 구매)보다 먼저 2026-12-21에 샘플 단계 없이 일괄 구매했고, 무부하 점검까지 마쳤다. 다리 설계는 시험편 출력 단계다. 관문 상태는 [검증대장](VERIFICATION.md)이 기준이며 아래 목표 날짜는 바꾸지 않았다.

- 2026-12: 원형 검증, 환경 조사, BOM/전원 조사; 시험 학습 우선.
- 2027-01: 1/5 OpenUSD Associate 시험 이후 USD/ROS 2/소규모 RL 집중; 승인된 샘플만 구매.
- 2027-02: 단일 실물 부품 검증 및 조립, 기초 제어, 가상 군집/IL 실험.
- 2027-03: Real2Sim/Sim2Real, 데이터셋/IL, 가상 2대, 조건 충족 시 실물 2대.
- 2027-04 초: 부트캠프/취업용 재현 가능한 시연과 정직한 결과 보고. 일정 지연 시 안전 관문 생략 금지.

## 실행 문서

- [단계별 기술 요구사항](REQUIREMENTS.md)
- [정량 검증 기준과 상태](VERIFICATION.md)
- [맥북·우분투·로봇 역할 및 작업 순서](WORKFLOW.md)
- [Ubuntu 초기 실행](UBUNTU.md)
- [기존 원형 출처](../NOTICE.md)

공식 참고 (버전 고정은 G00에서 설치 환경 확인 후): [NVIDIA Isaac Lab Sim2Real](https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-lab/2026-10.0/transfer-policies-from-simulation-to-reality/06-conclusion/index.html), [Isaac Sim policy deployment](https://docs.isaacsim.omniverse.nvidia.com/latest/isaac_lab_tutorials/tutorial_policy_deployment.html), [ROS 2 Jazzy ros2_control](https://control.ros.org/jazzy/doc/ros2_control/doc/index.html), [rosbag2](https://github.com/ros2/rosbag2), [LeRobot custom robot API](https://huggingface.co/docs/lerobot/main/api/robots), [LeRobot imitation learning](https://huggingface.co/docs/lerobot/il_robots). 참고 문서는 BAEKGU 검증 결과가 아니다.

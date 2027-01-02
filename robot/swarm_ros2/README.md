# 분산 군집 제어: C++ / ROS 2 Jazzy

이 패키지는 **단순 운동학 모델에서 시험한 시뮬레이션 전용 구현**이다. 안전 여유를 2 cm로 똑같이 맞추면 기존 CBF보다 정면 2대는 2/50 → 50/50, 원형 6대는 9/50 → 49/50회 성공하고, 무작위 배치에서는 나아지지 않는다 ([기록](../../experiments/swarm-control/equal_margin_20270101.md)). 각 로봇은 자신의 상태, 이웃의 상태와 목표를 이용해 독립적으로 속도를 계산한다. 중앙 서버가 각 로봇의 속도를 계산하지 않는다. 시뮬레이터는 세 로봇의 상태를 생성하기 위해 별도 프로세스로 실행된다. 실제 사족보행 로봇 및 Isaac Sim 연결은 NOT_RUN이다.

Ubuntu 24.04 / Jazzy CI의 단일 가상 시험에서, 오도메트리 발행 중단 확인 후 세 로봇의 정지 요청까지 0.307초, 세 최종 속도 명령 0까지 0.319초가 걸렸다. 별도 명령 중단 프로브는 0.570초였다. [시험 로그](https://github.com/acestarkzip/baekgu/actions/runs/52646535572). 측정은 각각 한 번이며 실물 정지 시간이나 최악 시간 보장이 아니다.

## 구성과 설계

- `controller.cpp`: ROS에 의존하지 않는 2차원 제어 라이브러리. 목표 방향 속도를 기준으로 이웃별 거리 제약과 속도 제한을 동시에 만족하는 속도를 계산한다.
- `brake_aware.cpp`: **기본 회피 방식.** 안전 노드의 가속도 한계를 알고, 두 로봇이 지금 멈출 때의 경로 사이에서 자기 쪽만 쓴다. 오른쪽으로 비켜 간다. 이전 CBF는 `avoidance:=cbf` 파라미터로 고른다. 자기 몸이 명령보다 느리면 실제 속도의 비율을 재서 앞을 내다본다. 여유 거리는 `distance_margin`(기본 0.02 m)이다. [시험 기록](../../experiments/swarm-control/brake_aware_crossing_20261230.md)
- `swarm_node.cpp`: 로봇당 하나의 `rclcpp` 노드. 자신의 오도메트리와 모든 지정 이웃의 오도메트리를 구독하고 자신의 속도만 발행한다. 목표 좌표는 각 노드의 파라미터로 지정한다.
- `simple_sim.cpp`: 물리·발 접촉·장애물을 구현하지 않은 평면 단순 모델. 백구·황구·흑구를 나란히 이동시킨다.
- 각 로봇의 경로는 `swarm_controller → cmd_vel_in (TwistStamped) → command_guard_node → cmd_vel (Twist) → simple_sim`이다. 명령 시각은 군집 제어기에서 붙이며, 재발행해 오래된 명령을 새 명령으로 바꾸는 브리지는 없다. 안전 노드는 [기존 C++ 패키지](../ros2/README.md)를 재사용한다.
- 단순 모델은 안전 노드를 시험할 수 있도록 가상 yaw에서 만든 평면 자세를 50 Hz로 발행한다. 이것은 **가짜 IMU**이며 노이즈·기울어짐·실제 센서 상태를 재현하지 않는다.
- 단순 모델의 `/baekgu_swarm_sim/<이름>/test/odom_enabled`는 통합 시험에서 해당 모델의 가상 오도메트리 발행만 끊는 서비스다. 실제 센서나 하드웨어를 제어하지 않는다.
- 비교용으로 남긴 첫 방식은 CBF(제어 장벽 함수)다. 이웃과의 최소 거리 제약을 속도 계산에 직접 표현할 수 있고 ROS와 무관하게 단위 시험할 수 있기 때문이다. 이웃의 위치 차이 `p`, 이웃 속도 `v_j`, 최소 거리 `d`에 대해 `2p·(v_i-v_j) + α(|p|²-d²) ≥ 0`인 속도를 찾는다. 작은 2차원 문제이므로 외부 최적화 라이브러리 없이 후보를 검사한다.
- 속도 제한은 기존 `isaac_lab/swarm/swarm_core.py`의 LOW/HIGH와 동일하다: 몸체 좌표계에서 전후 `[-0.2, 0.3] m/s`, 좌우 `[-0.15, 0.15] m/s`, 회전 `[-0.8, 0.8] rad/s`.
- 자신의 정보 또는 지정 이웃 중 하나라도 없거나, 출처 시각 또는 수신 경과 시간이 0.3초 이상이거나, 비유한 수치이면 0 속도를 발행한다. 중복·역순·너무 오래된 메시지와 0.05초를 넘는 미래 시각의 메시지는 무시하고, 직전 정상 상태를 그 상태의 0.3초 기한까지만 쓴다. 이상한 메시지만 계속 오면 멈춘다. ROS 시간이 역행하면 노드를 재시작할 때까지 정지 상태를 유지한다. 제약을 동시에 만족할 수 없을 때도 0 속도를 낸다.
- 위치는 공통 `map` 좌표계, 오도메트리 속도는 각 `<이름>/base_link` 좌표계로 받고 내부에서 변환한다. 이웃 목록은 정적으로 설정된다. 이웃이 사라지면 자동으로 목록에서 제외하지 않는다.

아래는 `avoidance:=cbf`일 때의 한계다. CBF는 이 단순 모델의 순간적인 속도 명령을 기준으로 한다. 뒤에 있는 안전 노드의 가속도 제한이 CBF가 구한 속도를 바꾸므로 **최종 속도가 CBF 제약을 만족한다고 보장되지 않는다.** 통신 지연, 주기와 계산 오차, 제동 거리, 실제 보행과 센서 오차도 안전 보장에 반영되지 않았다. 정지 명령만으로 접근하는 다른 로봇과 충돌을 막을 수 있다는 뜻도 아니다. 실물에 적용하거나 안전 검증으로 해석해서는 안 된다.

유효한 자기·이웃 정보를 한 번 받은 뒤 해당 정보가 없거나 0.3초 이상 오래되면 군집 제어기가 0 속도를 내고 안전 노드의 `guard/cut`을 요청한다. 기존 안전 노드는 이를 받으면 최종 명령 0인 `STOP cut`을 유지하며 정보가 돌아와도 자동 재출발하지 않는다. 원인을 해결하고 명시적으로 각 안전 노드를 리셋해야 한다. 정보가 여전히 오래된 상태에서 먼저 리셋하면 다시 정지를 요청한다. 첫 유효 정보가 오기 전에는 움직이지 않고 대기한다. 이 0.3초는 **고장 감지 기준**이고 타이머·서비스·스케줄링 지연이 더해지므로 물리 정지 또는 엄격한 실시간 기한 보장은 아니다. 서비스가 없거나 응답하지 않는 상황의 즉각 정지는 보장되지 않으며, 군집 제어기는 0 명령을 계속 낸다. 별도로 군집 노드의 명령 자체가 끊기면 기존 안전 노드는 명령 노후화를 감지해 `STAND link_lost`로 전환해 감속한다.

## 단순 모델 실행과 시험

Ubuntu 24.04와 ROS 2 Jazzy가 설치된 **별도 작업 트리**에서 실행한다. 실제 로봇에는 연결하지 않는다. 실험마다 사용하지 않는 ROS 도메인을 선택한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=230
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon build --base-paths robot/swarm_ros2 robot/ros2/baekgu_safety --packages-up-to baekgu_swarm_ros2
source install/setup.bash
ros2 launch baekgu_swarm_ros2 three_robots.launch.py
```

다른 터미널에서 같은 ROS 환경과 도메인을 설정한 다음 `ros2 topic echo /baekgu_swarm_sim/baekgu/odom`, `/baekgu_swarm_sim/baekgu/swarm_status`, `/baekgu_swarm_sim/baekgu/guard/state --qos-durability transient_local`로 상태를 볼 수 있다. 군집 속도 요청은 `/baekgu_swarm_sim/<이름>/cmd_vel_in`, 필터를 통과한 최종 속도는 `/baekgu_swarm_sim/<이름>/cmd_vel`이다. 시뮬레이션 전용 이름공간이지만 ROS 도메인을 공유한다면 다른 노드도 해당 토픽을 볼 수 있으므로 실행 전 환경을 확인한다.

```bash
colcon test --base-paths robot/swarm_ros2 robot/ros2/baekgu_safety --packages-select baekgu_swarm_ros2
colcon test-result --verbose
```

단위 시험은 속도 한계, CBF 제약 및 계산 불가능한 경우, 잘못된 값과 시각 및 0.3초 타임아웃을 검사한다. launch 통합 시험은 안전 노드를 통과한 3대 이동과 이 중 한 대의 오도메트리 중단 시 세 대의 0 요청·`STOP cut`·최종 속도 0을 측정한다. 고장이 지속되는 동안의 이른 리셋, 복구 후 자동 재출발 금지 및 명시적 리셋도 확인한다. 별도 프로브로 이웃 NaN, 명령 중단·오래된 명령·NaN 및 가짜 IMU 오류를 확인한다. 마지막 속도 토픽의 발행자가 안전 노드 하나인지도 검사한다. GitHub Actions의 Jazzy 시험 결과는 PR에서 확인한다.

## 검증 상태

- 3대 교차 (새 기본 방식): 단순 모델 40/40, ROS 2 통합 시험 통과(RoboStack Jazzy와 [GitHub Actions](https://github.com/acestarkzip/baekgu/actions/runs/52664203227)). 사용자 우분투는 NOT_RUN. `ros2 launch baekgu_swarm_ros2 crossing.launch.py`로 실행한다.
- 단순 원판 교차: 3대의 CBF 명령이 안전 노드를 지난 뒤 제약에서 벗어날 수 있고, 0.05 m 거리 여유 후보도 일부 시간 초과가 발생했다. 재현 방법·시드별 결과와 한계는 [교차 시험 기록](../../experiments/swarm-control/cbf_guard_crossing_20261230.md)에 있다.
- 안전 노드 연결 전 단순 모델 3대: GitHub Actions에서 gtest 8개와 launch 통합 시험 1개 통과 ([이전 실행](https://github.com/acestarkzip/baekgu/actions/runs/52621715405), 커밋 `88e6747`).
- 안전 노드 연결 후 단순 모델 3대: GitHub Actions의 Ubuntu 24.04 / ROS 2 Jazzy에서 gtest 8개와 통합 시험 1개 통과 ([실행 기록](https://github.com/acestarkzip/baekgu/actions/runs/52646535572), 커밋 `df72595`). 사용자 우분투 장비는 NOT_RUN.
- 2~10대의 정면·교차로·원형·무작위 배치: 단순 모델에서 실행함. 10대 무작위는 36/50회 성공 ([같은 여유 비교](../../experiments/swarm-control/equal_margin_20270101.md)).
- 지연·유실·느린 이동·위치 잡음: 3~5대, 단순 모델에서 실행함. 모두 겹친 4대 사거리는 1,000/1,000회 성공하지만 다른 배치에서 거리 침범이 5,600회 중 6회 있었다 ([ORCA 비교](../../experiments/swarm-control/orca_comparison_20270102.md)).
- 좁은 길, 10대에서의 지연·유실, ROS 2 노드로 연결한 4대 이상: **NOT_RUN**.
- Isaac Lab에서 걷는 3대 연결: [코드와 대역 시험](../../isaac_lab/swarm/README.md#7-걷는-3대의-교차-준비)만 있고 Isaac Lab 실행은 **NOT_RUN**.
- 실물 로봇 및 안전성: **NOT_RUN**. 실물 서보 시험은 사용자 승인 후에만 진행한다.

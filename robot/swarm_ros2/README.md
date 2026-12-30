# 분산 군집 제어: C++ / ROS 2 Jazzy

이 패키지는 **단순 운동학 모델을 위한 시뮬레이션 전용 초기 구현**이다. 각 로봇은 자신의 상태, 이웃의 상태와 목표를 이용해 독립적으로 속도를 계산한다. 중앙 서버가 각 로봇의 속도를 계산하지 않는다. 시뮬레이터는 세 로봇의 상태를 생성하기 위해 별도 프로세스로 실행된다. 실제 사족보행 로봇 및 Isaac Sim 연결은 NOT_RUN이다.

## 구성과 설계

- `controller.cpp`: ROS에 의존하지 않는 2차원 제어 라이브러리. 목표 방향 속도를 기준으로 이웃별 거리 제약과 속도 제한을 동시에 만족하는 속도를 계산한다.
- `swarm_node.cpp`: 로봇당 하나의 `rclcpp` 노드. 자신의 오도메트리와 모든 지정 이웃의 오도메트리를 구독하고 자신의 속도만 발행한다. 목표 좌표는 각 노드의 파라미터로 지정한다.
- `simple_sim.cpp`: 물리·발 접촉·장애물을 구현하지 않은 평면 단순 모델. 백구·황구·흑구를 나란히 이동시킨다.
- CBF(제어 장벽 함수)를 선택했다. 이웃과의 최소 거리 제약을 속도 계산에 직접 표현할 수 있고 ROS와 무관하게 단위 시험할 수 있기 때문이다. 이웃의 위치 차이 `p`, 이웃 속도 `v_j`, 최소 거리 `d`에 대해 `2p·(v_i-v_j) + α(|p|²-d²) ≥ 0`인 속도를 찾는다. 작은 2차원 문제이므로 외부 최적화 라이브러리 없이 후보를 검사한다.
- 속도 제한은 기존 `isaac_lab/swarm/swarm_core.py`의 LOW/HIGH와 동일하다: 몸체 좌표계에서 전후 `[-0.2, 0.3] m/s`, 좌우 `[-0.15, 0.15] m/s`, 회전 `[-0.8, 0.8] rad/s`.
- 자신의 정보 또는 지정 이웃 중 하나라도 없거나, 출처 시각 또는 수신 경과 시간이 0.3초 이상이거나, 미래 시각·중복/역순·비유한 수치이면 0 속도를 발행한다. ROS 시간이 역행하면 노드를 재시작할 때까지 정지 상태를 유지한다. 제약을 동시에 만족할 수 없을 때도 0 속도를 낸다.
- 위치는 공통 `map` 좌표계, 오도메트리 속도는 각 `<이름>/base_link` 좌표계로 받고 내부에서 변환한다. 이웃 목록은 정적으로 설정된다. 이웃이 사라지면 자동으로 목록에서 제외하지 않는다.

CBF는 이 단순 모델의 순간적인 속도 명령을 기준으로 한다. 통신 지연, 주기와 계산 오차, 가속도·제동 거리, 실제 보행과 센서 오차는 안전 보장에 반영되지 않았다. 정지 명령만으로 접근하는 다른 로봇과 충돌을 막을 수 있다는 뜻도 아니다. 실물에 적용하거나 안전 검증으로 해석해서는 안 된다.

## 단순 모델 실행과 시험

Ubuntu 24.04와 ROS 2 Jazzy가 설치된 **별도 작업 트리**에서 실행한다. 실제 로봇에는 연결하지 않는다. 실험마다 사용하지 않는 ROS 도메인을 선택한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=230
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon build --base-paths robot/swarm_ros2 --packages-select baekgu_swarm_ros2
source install/setup.bash
ros2 launch baekgu_swarm_ros2 three_robots.launch.py
```

다른 터미널에서 같은 ROS 환경과 도메인을 설정한 다음 `ros2 topic echo /baekgu_swarm_sim/baekgu/odom` 또는 `ros2 topic echo /baekgu_swarm_sim/baekgu/swarm_status`로 상태를 볼 수 있다. 속도 토픽은 `/baekgu_swarm_sim/<이름>/cmd_vel`이다. 시뮬레이션 전용 이름공간이지만 ROS 도메인을 공유한다면 다른 노드도 해당 토픽을 볼 수 있으므로 실행 전 환경을 확인한다.

```bash
colcon test --base-paths robot/swarm_ros2 --packages-select baekgu_swarm_ros2
colcon test-result --verbose
```

단위 시험은 속도 한계, CBF 제약 및 계산 불가능한 경우, 잘못된 값과 시각 및 0.3초 타임아웃을 검사한다. launch 통합 시험은 3대의 이동, 이웃 메시지 중단과 NaN에 따른 정지를 확인한다. GitHub Actions에서 Jazzy 빌드와 시험을 실행하도록 구성했다. 시험 통과 여부는 PR의 실행 결과를 확인한다.

## 검증 상태

- 단순 모델 3대 launch 및 ROS 2 통합: GitHub Actions의 Ubuntu 24.04 / ROS 2 Jazzy 환경에서 빌드, gtest 8개와 launch 통합 시험 1개 통과 ([실행 기록](https://github.com/acestarkzip/baekgu/actions/runs/52621715405), 커밋 `88e6747`). 사용자의 우분투 장비에서는 **NOT_RUN**.
- 교차로·좁은 길, 10대, 지연·유실 성능 비교: **NOT_RUN**.
- Isaac Sim 물리 시뮬레이션에서 걷는 로봇 연결: **NOT_RUN**.
- 실물 로봇 및 안전성: **NOT_RUN**. 실물 서보 시험은 사용자 승인 후에만 진행한다.

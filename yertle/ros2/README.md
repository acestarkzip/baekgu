# ROS 2 연결

**한국어** · [English](README.en.md)

> **범위:** 아래 시연은 물려받은 Yertle 시뮬레이션과 ROS 2 소프트웨어를 시험한 것이다. 실물 백구가 동작한다는 뜻이 아니다. 백구의 근거는 [실험 기록](../../docs/EXPERIMENTS.md)에 있다.

학습한 보행 정책을 Yertle에서 실행하는 ROS 2 노드이다.

```
ros2/
    yertle_rl/                 ament_python 패키지
        yertle_rl/policy_node.py   노드 (learning/deploy.py를 감싼 얇은 코드)
        package.xml, setup.py      패키지 정보
```

## 노드가 하는 일

`policy_node`는 속도 명령과 IMU(원하면 관절 값도)를 받아 정해진 주기로 정책을 실행하고, 관절 목표 12개를 내보낸다.

| 방향 | 토픽 | 형식 |
|-----------|-------|------|
| 받음 | `/cmd_vel` | `geometry_msgs/Twist` |
| 받음 | `/imu/data` | `sensor_msgs/Imu` |
| 받음 | `/joint_states` (선택) | `sensor_msgs/JointState` |
| 보냄 | `/joint_commands` | `std_msgs/Float64MultiArray` (목표 12개, rad) |

관측 만들기, 정책 계산, 관절 제한은 [`learning/deploy.py`](../learning/deploy.py)에 있고, 시뮬레이션 자체 점검(`python -m learning.deploy --check`)으로 확인한다. 노드는 그 코드를 감싸기만 한다.

## 상태

**ROS 2 Humble**에서 빌드하고 실행했다. `colcon`으로 빌드되고, `/cmd_vel`과 `/imu`를 보내면 정책이 `/joint_commands`(관절 목표 12개)를 낸다. WSL 없이 Windows에서 RoboStack(conda로 설치하는 ROS 2)으로 확인했으며, 여기서 가장 빨리 돌려 보는 방법이다.

**폐루프 시연.** `demo_ros2_loop.py`는 전체 제어 고리를 ROS 2 토픽으로 돌린다. PyBullet 시뮬레이션 노드가 `/joint_states`와 `/imu/data`를 보내고 `/joint_commands`를 적용하며, `policy_node`가 `/cmd_vel` 명령에 따라 정책을 실행한다. PyBullet에서 학습한 정책으로 로봇이 걷는다 (0.25 m/s 명령에서 8초에 약 0.5 m).

```bash
conda run -n ros2 python ros2/demo_ros2_loop.py --policy learning/runs/ppo_walk2/policy.zip
```

**Isaac Sim 연결 (양방향 확인).** `isaac_lab/ros2_bridge.py`는 Isaac의 `isaacsim.ros2.bridge` OmniGraph 확장으로 GPU 시뮬레이션을 ROS 2 토픽에 연결한다. `/joint_states`와 `/clock`을 보내고 `/joint_command`(sensor_msgs/JointState)를 받는다. 서로 다른 ROS 2 설치 두 곳 사이에서 끝까지 확인했다. RoboStack 쪽은 `/joint_states`로 관절 12개를 모두 받고, RoboStack에서 `/joint_command`를 보내면 Isaac의 관절이 움직인다 (허벅지 -1.2 rad 명령을 그대로 따라감). Windows에서 주의할 점 두 가지는 실행 파일이 처리한다. 시작 전에 `ROS_DISTRO=humble`과 Isaac에 들어 있는 `isaacsim.ros2.bridge\humble\lib`이 `PATH`에 있어야 하고, 시뮬레이션 고리는 앱 갱신과 함께(`sim.step(render=True)`) 돌아야 한다. 그러지 않으면 OmniGraph가 토픽을 보내지 않는다.

## 빌드와 실행: 리눅스 (Ubuntu, ROS 2 Humble/Jazzy)

```bash
# from a sourced ROS 2 workspace
mkdir -p ~/yertle_ws/src && cd ~/yertle_ws/src
ln -s /path/to/yertle/ros2/yertle_rl .
cd ~/yertle_ws
colcon build --packages-select yertle_rl
source install/setup.bash

# the node imports the repo's `learning` package; put the repo root on PYTHONPATH
PYTHONPATH=/path/to/yertle ros2 run yertle_rl policy_node \
    --ros-args -p policy_path:=/path/to/policy.zip
```

위 명령에서 `learning` 패키지를 찾을 수 있도록 저장소 맨 위 폴더를 `PYTHONPATH`에 넣는다.

## 빌드와 실행: Windows (WSL 없이 RoboStack)

```bat
:: install Miniforge, then create a ROS 2 env
conda create -y -n ros2 -c conda-forge -c robostack-staging ros-humble-ros-base colcon-common-extensions
conda run -n ros2 pip install pybullet gymnasium

:: build (keep outputs outside the repo)
cd yertle\ros2
conda run -n ros2 colcon build --base-paths . --build-base %USERPROFILE%\ros_ws\build --install-base %USERPROFILE%\ros_ws\install
```

빌드 전에 `package.xml`과 `setup.py`의 관리자 이메일을 바꾼다 (지금은 임시값). `policy_path` 없이도 실행되며, 그때는 서기 자세를 내보내 연결만 확인할 때 쓸 수 있다.

## 로봇에 연결하기

`/joint_commands`(관절 목표 각도, rad)는 다음 중 하나로 쓴다.

* Gazebo/RViz 시뮬레이션의 `ros2_control` 위치 제어기
* `learning.deploy.servo_command_string`으로 목표를 ESP32 펌웨어에 UDP로 넘기는 작은 중계 프로그램

IMU와 관절 값 연결은 [PyBullet 학습 안내](../learning/README.md)의 sim-to-real 설명과 같다. 몸통 이동 속도는 실물에서 잴 수 없는 값이라 하드웨어에서는 0으로 채운다.

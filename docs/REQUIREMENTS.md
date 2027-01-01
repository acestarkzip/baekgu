# BAEKGU 기술 요구사항 / Technical requirements

상태: 설계 목표, 구현 승인 아님. 상속 디렉터리 simulation/, isaac_lab/, yertle/(design, software, learning, ros2, paper, media)는 백구에 맞게 개선할 수 있다 (변경 이유 기록, 회귀검증, 원 저작자 표기와 라이선스 유지). Ace의 Yertle fork 저장소는 수정하지 않는다. 시험 기록은 experiments/, 실물용 도구는 robot/, 설계 자료는 hardware/에 둔다. 모든 요구사항은 [VERIFICATION](VERIFICATION.md)과 연결.

## 현재 구현 및 위험

처음 표(2026-12-17)는 소스 존재 여부만 적었다. 아래 "2026-12-23 상태"는 실제로 한 일과 근거다. 시뮬레이션 결과는 실물 PASS가 아니다.

| 구성 | 원본에서 확인한 파일 | 2026-12-17 상태 | 2026-12-23 상태 (근거) |
|---|---|---|---|
| CAD/STL/URDF | yertle/design/CAD, yertle/design/STL, simulation/yertle.urdf + meshes | 원형 존재; 물리 검증 미실시 | 무릎 뒤 방향 URDF(백구/황구/흑구 색) 사용. 원형 부품은 C018에 안 맞아 다리 재설계 중(GPT, PR 31 초안). 첫 출력은 혼·몸체 맞춤 시험편 ([print_I](../hardware/d2/print_I/README.md)). 실물 조립 NOT_RUN |
| CPU RL | yertle/learning/yertle_env.py, train.py, smoke_test.py, deploy.py | 상속 코드; 로컬 실행 미검증 | PyBullet 정적 서기 시험만 사용 ([servo-c018](../experiments/servo-c018/README.md)). 학습은 GPU 쪽으로 진행, CPU RL 경로는 사용 안 함 |
| GPU RL | isaac_lab/train.py, play.py, yertle_cfg.py, flat/rough_env_cfg.py | 상속 코드; USD/체크포인트 생성 필요 | USD 생성, 솔버 반복 16/2로 물리 수정, C018 서보 모델 반영 학습 다수. 시뮬레이션에서 보행 (넘어짐·추종·서보 부하 기록: [gait-c018](../experiments/gait-c018/README.md)) |
| 정책 증류 | isaac_lab/distill.py, distill_env_cfg.py | 상속 코드; base_lin_vel 제거 필요 | 관측 그룹 버그 수정(PR 37) 후 몸통 속도 없는 47입력 학생 사용. 실물 후보는 회전자 관성을 넣은 재학습 #6 학생 (시뮬레이션, [현재 결과 표](../experiments/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준)) |
| ROS 2 | yertle/ros2/yertle_rl, demo_ros2_loop.py, isaac_lab/ros2_bridge.py | 상속 코드; 인터페이스 불일치 | 상속 코드는 변경 없음. 1호기 기본 보행 경로에서는 사용하지 않음 (후속 과제). 2027-01-01 갱신: [C++ 명령 안전 노드](../robot/ros2/README.md)와 [C++ 군집 패키지](../robot/swarm_ros2/README.md)를 새로 만듦 (시뮬레이션) |
| 펌웨어 | yertle/software/ESP32/firmware, PCA9685, IMU, UDP/serial | 상속 코드; 실물 안전/빌드 미검증 | 상속 펌웨어는 PWM(PCA9685)용이라 STS 버스 서보에 그대로 못 씀. 현재 서보는 PC에서 [sts_bus](../robot/sts_bus/README.md) 도구로 직접 제어(ID 설정·통신·무부하 소동작). ESP32 펌웨어 NOT_RUN |
| Sim2Real | yertle/learning/deploy.py | 상속 코드; 상태 추정/zero-fill, 실측 검증 필요 | 새 경로 [deploy](../robot/deploy/): 정책 내보내기, numpy 실행기, 관절↔서보 변환, 안전 감시기, 휴대폰 페이지. 시뮬레이터와 일치 검사 PARITY_OK. 실물 구동 NOT_RUN |
| KR BOM, LeRobot, BC, swarm, 관제 | [장기 로드맵](QUAD-SWARM.md#아직-코드가-없는-영역) | 신규 개발; 미구현 | KR BOM 구매 완료 ([hardware README](../hardware/README.md), 누계 675,600원). 2027-01-01 갱신: swarm은 [C++ ROS 2 분산 제어](../robot/swarm_ros2/README.md)(평면 단순 모델)와 [걷는 3대의 대형 유지](../isaac_lab/swarm/README.md)(Isaac Lab, G08 미달)를 구현. BC는 [MuJoCo 실험](../mujoco_sim/imitation/README.md)에서 폐루프 기준 미달. LeRobot과 관제는 미구현. 실물 군집 NOT_RUN |

원본 문서의 실험 결과는 upstream 결과이며 BAEKGU PASS가 아니다. Go2 연습 학습 역시 Yertle 정책 검증으로 대체할 수 없다.

## R00–R03: 환경·모델·ROS·RL (P0)

- R00: Python/venv, C++ toolchain, git, Ubuntu/ROS distro/RMW, NVIDIA driver/CUDA, Isaac Sim/Lab/PyTorch/rsl_rl, firmware libraries 버전 기록. 기존 드라이버 재설치 금지; 호환 버전 확인 후 pin. 비밀키, 데이터/모델 바이너리 무단 업로드 금지.
- R01: 원형 URDF의 관절 이름·순서·축·한계·좌표계/단위, 질량/관성/CoG, mesh 경로·크기, collision 및 ground contact를 검사한다. 원본 self-collision 설정과 implicit actuator는 가정이며 실제 값이 아니다. USD 생성은 로컬, 원본 파일 수정 금지.
- R02: ROS 2 Python(rclpy)에서 실험, C++(rclcpp 및 ESP32 C++)에서 제한·지연 민감 기능을 점진 구현. DDS discovery/RMW/QoS, timestamps, TF, namespace, watchdog, rosbag2, launch/config, unit/integration tests. ros2_control mock은 선택적 오프라인 검증 도구이며 실제 피드백 증거가 아니다.
- R03: PyBullet smoke → Isaac Lab 1~16 env smoke → 독립 seed 평가 → 필요 시 128/256/512 env benchmark. 성능은 steps/s뿐 아니라 tracking error, fall, limit, 전력/온도 및 VRAM 기록. PPO observation/action/reward, normalization, dt/decimation, seed, checkpoints 및 평가 스크립트 고정. 학습 성공률을 시뮬레이터 타임아웃률로 대체하지 않는다.

### 제안 ROS 2 계약 (미구현)

| 상대 topic (각 /baekgu_01, /baekgu_02) | 메시지 | 의미 |
|---|---|---|
| cmd_vel | geometry_msgs/Twist | m/s, rad/s; 수신 시각으로 freshness, arbiter만 최종 발행 |
| joint_targets | sensor_msgs/JointState | 명령, 12개 이름과 position rad; state와 절대 혼용 금지 |
| joint_states | sensor_msgs/JointState | 검증된 측정값 또는 명시된 추정값, velocity rad/s |
| joint_states_estimated | sensor_msgs/JointState | 측정 불가능 시 명령 기반 추정 전용 |
| imu/data | sensor_msgs/Imu | 실제/가상 구분, SI, orientation/각속도/가속도 유효성 및 covariance |
| odom | nav_msgs/Odometry | 위치/속도 추정 + covariance; 원본 PWM만으로 실제 위치 보장 금지 |
| diagnostics | diagnostic_msgs/DiagnosticArray | timestamp, provenance, health, stale/invalid flag |
| emergency_stop | std_msgs/Bool | 보조 소프트웨어 정지 요청; 물리 정지 회로 대체 아님 |

TF: robot-specific odom → base_link → links, 예 baekgu_01/odom, baekgu_01/base_link. TF frame_id는 namespace로 자동 격리되지 않음. 공용 map은 좌표 변환이 검증된 경우만. /clock은 시뮬레이션만 공통, 실물은 wall/monotonic freshness 별도. QoS: 센서 best-effort/작은 queue를 초기 후보로, 명령 reliable/volatile depth 1 후보; 실제 latency/drop 시험 후 확정. /tf_static transient_local 보존, rosbag QoS 일치 검증. 명령 재생은 실물에서 기본 금지.
원본 /joint_commands (Float64MultiArray) → 명시적 이름 매핑 → /joint_targets → Isaac /joint_command (JointState) 또는 ESP32 serial/UDP. 순서·라디안/도 변환·부호·오프셋·한계·NaN 검증 후만 전달. 실제 joint feedback 없으면 measured로 게시하지 않는다. odom/TF와 데이터셋에도 provenance 유지.

## R04–R06: hardware 및 Sim2Real (P0)

- R04: 국내 재고/가격/공급사와 모델·치수·혼 spline·베어링·재질·장착 및 전기 사양의 증거 확보; 원본 SPT servo 12개, PCA9685, ESP32, IMU, 2S LiPo는 참고 BOM이지 구매 승인 아님. 서보 전압·동시 peak current, 배선·커넥터·퓨즈/보호·regulator 정격·배터리/충전기 호환성 검토. G04a 개별 샘플 승인 이후 무전원 fit 검증; 전원 안전 검토 전 통전 금지. G04b 전체 조달 승인 전 전체 출력/대량 구매 금지. 입문자는 전원/납땜 감독 및 제조사 안전 지침 준수.
- R05: 무전원 치수 검사 → 전류 제한 벤치에서 단일 서보 → 단일 다리 → 12관절 무부하 → 지지대 상태 자세 → 감독 하 기본 기구학/저속 제어. 로봇 고유 offsets, hard/soft limit, 방향, current/temperature, 센서 보정 기록. 독립 정지 및 안전 지지대, 정지 후 낙하 대응, 명령 freshness와 재활성화 수동 승인. 안전 부품 정격 확인 전 통전 금지.
- R06: 실측 질량/CoG, torque-speed 또는 step response, deadband, backlash, saturation, delay, IMU noise/bias, 마찰·전압 변화로 모델 보정. 원본 student는 base linear velocity만 제거하므로 실제 관절 position/velocity를 명령값/0으로 대체하는 deploy.py 경로와 학습 관측의 불일치를 해결한다. 관측 항목별 측정/추정/불가 정의, unavailable 값을 숨기지 않음. feedback servo/외부 측정 도구 필요성 비용 대비 검토 후 결정. 추정 기반 student 재학습 또는 feedback 추가 후 domain randomization. export (TorchScript/ONNX 후보), 입력/출력·normalization·dt 동등성, bench → 지원된 자세 → 저속 직진/회전 → 확대. 실패 시 기본 제어기로 복귀; 실물 온라인 RL 탐색 금지.

## R07: Hybrid Learning / 데이터 (P1)

초기에는 12관절 직접 모방 또는 상위 cmd_vel 수준의 시연 정책을 구분하여 실험한다. Joystick 명령만 기록한 데이터가 관절 전문가 시연이 되는 것은 아니다. 기존 teacher-student 증류와 별도 BC/IL 결과를 구분한다. LeRobot Robot adapter 및 dataset schema는 신규; 별도 Python 환경과 버전 고정. rosbag2 → 변환 → LeRobotDataset, synchronized state/action/time, optional camera; hardware provenance (sim/real, robot ID, measured/estimated, units, calibration, task, episode, policy hash, timestamps, rates, safety intervention). train/val/test는 episode·seed·세션 기준 분리, 프레임 무작위 누출 금지. 시뮬레이션 expert, joystick 상위 명령, 실물 expert를 혼합할 때 source 표기 및 평가 분리. 데이터 라이선스/공개 동의 및 비밀정보 제거. BC 기준선 → RL-only/IL-only/IL+RL 비교; 동일 평가 조건과 실패율 기록. 모방학습은 먼저 가상으로 검증하며 실물에서 무검증 행동 재생 금지.

## R08–R10: swarm 및 관제 (P1)

가상 2대에서 독립 namespace/TF, unique robot ID/UDP endpoint, shared clock, DDS discovery, leader/follower, 상대 위치/상태 추정, 속도 제한, collision separation, leader loss/follower loss를 검증. 이는 중앙집중형 협력 제어의 최소 구현이며 분산 swarm intelligence는 별도 확장. 실제 2대는 G06/G08, 2호기 개별 G04/G05, 예산 승인 이후만. 외부 위치 추정(예: 검증된 fiducial/camera) 또는 적합한 센서가 필요할 수 있으므로 IMU만으로 절대 위치 추정 가정 금지. 대형 오차/지연/최소거리 및 독립 안전정지 실측. 통합 UI는 telemetry, robot selector, deadman, command arbiter, safety state, rosbag 기록. 원격 연결 시 인증/접근제어, 공용 인터넷에 직접 actuator 명령 포트 노출 금지. 음성/VLA/헤드는 보류.

## R11–R12: 증거와 확장

각 단계 코드/실험 로그/영상/환경/seed/설계/비용/실패 사례를 연결한다. 협동로봇 직무의 transferable skills는 ROS 2, C++, 제어/안전, 학습 및 시스템 통합이며 manipulator-specific planning/force control은 별도 학습 과제이다. 헤드는 G06 통과 및 사용자 승인 후 새 디자인만; mount/clearance/무게/CoG/전원/URDF/USD 및 정책 검증을 다시 수행한다.

# 가상 두 로봇 다리 오도메트리 추종 / Simulated two-robot leg odometry

**결과: Ubuntu ROS 2·MuJoCo 통합 NOT_RUN. 실물·SLAM·G08 NOT_RUN.** 기존 oracle 추종을 보존하고, 추정 위치를 입력으로 하는 실험 경로를 추가했다. 정량 오차와 전후 비교는 통합 실행 후 기록한다.

## 무엇이 달라졌나

- 기존 공유 세계에서 `--pose-source oracle`은 정답 위치를 사용한다.
- `--pose-source leg_odom`은 기존 `nav_sim.LegOdometry` 두 인스턴스에 가상 관절 위치(양자화·합성 영점 오차)와 가상 몸체 각속도(잡음·편향)를 넣는다. 자세의 roll/pitch는 **시뮬레이터 자세 + 잡음**이며 실제 IMU 자세 융합이 아니다. 발 접촉은 가장 낮은 발을 이용한 가정이다.
- 각 상대 odom의 초기 위치와 방향은 **알려진 가상 시작 위치** `(0.6, 0, 0)` / `(-0.6, 0, 0)`로 공통 프레임에 정렬한다. 이는 외부 위치 인식·SLAM·로봇 간 실제 프레임 정합이 아니다. 시뮬레이터 정답 위치는 시작 조건 검사, 시각화 TF와 평가에만 쓰며 follower는 추정 위치 토픽을 구독한다.
- `/baekgu_swarm_sim_test/<robot>/estimated_pose`는 실제 `/odom`, `/imu`, `/joint_states` 토픽을 연결한 것이 아니라 한 프로세스에서 생성한 가상 센서 근사의 결과다. 제어기는 여전히 직선 x만 사용한다. 토픽 중단과 `/clock` 중단은 인위적인 실험이다.
- `trajectory.csv`에는 정답과 추정 x가 저장되고, `result.json`의 `odometry`에는 위치 RMSE·최대 위치 오차·x 간격 오차 RMSE가 있다. **자동 추정 정확도 기준은 적용하지 않는다.** `smoke_pass`는 기존 시나리오 기능 점검이지 위치 추정 정확도나 실물 안전 통과가 아니다. 정지 후 drift는 종료 시점 순변위다.

## 실행 원칙

부모 실험 `SWARM_ROS_SMOKE.md`의 공유 XML 및 격리 조건을 따른다. 모든 가중치·기존 worktree·원시 로그는 보존하고 결과는 저장소 밖의 새 경로에 쓴다. `--fault pose --pose-source leg_odom`과 `--fault clock --pose-source leg_odom`을 별도 실행한다. 원래 `--pose-source oracle` 기본값은 대조군이며 과거 결과는 최신 코드 통합 성공으로 간주하지 않는다.

동일 seed라도 물리 궤적 일치는 보장되지 않는다. 단일 Python process의 ROS 토픽 차단이며 실제 네트워크 장애, 지연된 센서, 장애물·재시작, 물리 정지거리 또는 하드웨어 보호장치 검증이 아니다. 발 접촉·자세·서보 특성·초기 정렬과 양쪽 뒤다리 설계는 가정이며 실제 데이터가 필요하다.

활용: 사족보행 두 대의 추정 위치 오차가 직선 추종과 메시지 중단 시험에 어떤 영향을 주는지 조사하는 첫 단계.

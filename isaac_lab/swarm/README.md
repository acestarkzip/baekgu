# Isaac Lab 군집 / Multi-robot formation

**Isaac Lab(PhysX) 실행: NOT_RUN.** 아래 수치는 다리와 접촉이 없는 점 로봇(CPU)의 결과이며 보행이나 G08 결과가 아니다. 실물 NOT_RUN.

- 3대 대형 유지, 30초씩 300회: 규칙 제어기 286/300, MAPPO 300/300 성공 (학습 시드 2개 모두). 성공은 충돌 없음 + 간격 RMSE 0.20 m 이하
- 2대: 규칙과 MAPPO 모두 300/300. 2대만으로는 학습이 필요하다는 근거가 없다
- 메시지를 모두 끊으면 마지막 메시지 0.3초 뒤 정지 명령: 300/300

*Two to four robots keep a formation. A frozen walking policy moves the legs; MAPPO or IPPO only chooses each robot's
velocity command. The numbers above come from point robots on a CPU. Isaac Lab itself has not been run yet.*

## 1. 무엇을 만들었나

백구가 움직이는 기준점을 따라가고, 다음 로봇이 앞 로봇의 0.8 m 뒤(몸 중심 기준)를 지킨다.

| 층 | 주기 | 하는 일 |
|---|---|---|
| 군집 정책 (학습) 또는 규칙 | 10 Hz | 로봇마다 전후·좌우·회전 속도 명령 |
| 통신 정지 (고정 규칙) | 10 Hz | 이웃 메시지가 0.3초 없으면 명령을 0으로. 두 제어기에 똑같이 적용 |
| 걷기 정책 (고정) | 50 Hz | 내보낸 정책 폴더. 후보는 mjlab 4차 |
| 서보 모델 | 200 Hz | 지연 40~60 ms, 가속 40 rad/s², D2 링크 토크 제한. `eval_walk_load.py`와 같은 코드 |

| 파일 | 내용 |
|---|---|
| `swarm_core.py` | 과제: 기준 경로, 메시지 끊김, 관측, 보상, 채점, 규칙 제어기 |
| `swarm_env.py` | Isaac Lab 환경 (`DirectMARLEnv`) |
| `run_isaac.py` | 점검, 학습, 비교 |
| `kinematic.py`, `run_kinematic.py` | 같은 과제의 점 로봇판 (CPU) |
| `learn.py` | skrl 설정과 평가 |

MAPPO의 평가망은 모든 로봇의 관측을 보고, 실행할 때 각 로봇은 자기 관측 17개만 쓴다.

## 2. 우분투에서 실행

Isaac Lab 2.3.2, skrl 1.4.3. 학습용 복사본(`~/baekgu-repo`)은 고치지 않고 새 폴더에서 돌린다. 다른 GPU 작업이 없을 때 실행한다.

```bash
cd ~/baekgu-repo && git fetch origin claude/isaac-swarm-env-20261229
git worktree add --detach ~/baekgu-isaac-swarm FETCH_HEAD && cd ~/baekgu-isaac-swarm
export LAB=~/nvidia_dli/IsaacLab OMNI_KIT_ACCEPT_EULA=YES
S="$LAB/isaaclab.sh -p isaac_lab/swarm/run_isaac.py --headless --policy $HOME/policy_mjlab4 --usd $HOME/baekgu-repo/simulation/usd/yertle.usd"
$S check --num_envs 16 2>&1 | tee ~/BAEKGU/logs/swarm_check.log
```

`check`가 끝나고 넘어짐이 드물 때만 짧은 학습으로 넘어간다.

```bash
$S train --num_envs 64 --steps 320 --out ~/BAEKGU/rl_runs/swarm_smoke     # 저장과 GPU 메모리 확인용. 성능은 보지 않는다
```

본 학습은 `--num_envs 512 --steps 6400`에서 시작해 `nvidia-smi`의 메모리를 보고 정한다. 체크포인트와 로그는 공개하지 않는다.

## 3. 점 로봇 결과 (CPU, 2026-12-29)

명령에 0.3초 늦게, 이슈 #155에서 잰 만큼 모자라게 따라가는 점 로봇. 학습 256개 세계 × 640초, 평가 시드 101~103 × 100개 세계 × 30초. 메시지 10 %와 0.5~1.5초 끊김, 위치 잡음 ±2 cm 포함.

| 로봇 | 제어기 (학습 시드) | 성공 | 충돌 | 간격 RMSE 중앙값 | 간격 RMSE 최대 | 자리 오차 중앙값 |
|---|---|---:|---:|---:|---:|---:|
| 2 | 규칙 | 300/300 | 0 | 0.029~0.031 m | 0.088 m | 0.116~0.122 m |
| 2 | MAPPO (0) | 300/300 | 0 | 0.012~0.015 m | 0.089 m | 0.024~0.028 m |
| 2 | MAPPO (1) | 300/300 | 0 | 0.016~0.019 m | 0.089 m | 0.031~0.032 m |
| 3 | 규칙 | 286/300 | 0 | 0.061~0.067 m | 0.474 m | 0.230~0.262 m |
| 3 | MAPPO (0) | 300/300 | 0 | 0.026~0.027 m | 0.117 m | 0.046~0.053 m |
| 3 | MAPPO (1) | 300/300 | 0 | 0.024~0.025 m | 0.112 m | 0.048~0.055 m |
| 3 | IPPO (0) | 298/300 | 0 | 0.034~0.036 m | 0.315 m | 0.094~0.123 m |
| 3 | IPPO (1) | 300/300 | 0 | 0.028~0.030 m | 0.138 m | 0.091~0.108 m |

15초에 모든 메시지를 끊은 시험은 모든 제어기에서 300/300: 정지 명령까지 0.3초, 그 뒤 움직인 거리 최대 0.083 m.

규칙 제어기는 조정하지 않은 단순 비례 제어라 약한 비교 대상이다. 학습의 우위를 주장하려면 조정한 규칙과 다시 비교해야 한다.

```bash
pip install torch skrl==1.4.3 gymnasium
python3 isaac_lab/swarm/run_kinematic.py --robots 3 --steps 6400 --out /tmp/swarm3
```

## 4. 확인한 것과 하지 않은 것

- 통과: `test_swarm_core.py` (과제 9개), `test_swarm_env.py` (관절 순서, 주기, 관절 범위, 질량, 재시작). 두 번째는 Isaac Lab을 흉내 낸 모듈로 우리 코드의 연결만 본다.
- NOT_RUN: Isaac Lab 실행, GPU 메모리, 걷는 로봇의 학습과 평가, ROS 2, MuJoCo 교차 확인, 실물.
- 위치는 시뮬레이터 정답에 잡음을 더한 값이다. SLAM이나 센서가 아니다.
- 충돌은 몸과 다리를 감싼 0.40 × 0.26 m 상자가 겹치면 센다. 실물 안전거리가 아니다.
- 걷기 정책의 넘어짐과 서보 과부하(#155, #156)는 그대로다. 넘어짐은 충돌과 따로 센다.
- G08은 NOT_RUN이다.

**쓸 곳:** 여러 대의 사족보행 로봇이 통신이 끊겨도 간격을 지키며 이동하는 순찰·운반 제어의 비교 실험.

# Isaac Lab 군집 / Multi-robot formation

**Isaac Lab(PhysX)에서 첫 점검만 했다. 학습은 NOT_RUN, 실물 NOT_RUN, G08 아님.**

- 걷는 로봇 2대, 규칙 제어기, 30초씩 16회 1시드 (Isaac Lab, 2026-12-29): 성공 13/16, 넘어짐 2, 충돌 0, 간격 RMSE 중앙값 0.098 m

다리와 접촉이 없는 점 로봇(CPU):

- 3대 대형 유지, 30초씩 300회: 규칙 제어기 286/300, MAPPO 300/300 성공 (학습 시드 2개 모두). 성공은 충돌 없음 + 간격 RMSE 0.20 m 이하
- 2대: 규칙과 MAPPO 모두 300/300. 2대만으로는 학습이 필요하다는 근거가 없다
- 메시지를 모두 끊으면 마지막 메시지 0.3초 뒤 정지 명령: 300/300

*Two to four robots keep a formation. A frozen walking policy moves the legs; MAPPO or IPPO only chooses each robot's
velocity command. In Isaac Lab only a first check with the hand-written rule has run (13/16); no training yet.*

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
| `run_ubuntu.sh` | 서기 비교, 3대, 짧은 학습을 차례로 실행 |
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

이어서 서기 방식 비교, 3대, 짧은 학습(저장과 GPU 메모리 확인용)을 한 번에 돌린다. 결과는 `~/BAEKGU/logs/swarm_<시각>`에 남는다.

```bash
bash isaac_lab/swarm/run_ubuntu.sh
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

## 4. Isaac Lab 첫 점검 (2026-12-29, 커밋 `61c2186`, 2대 × 16개 세계, 시드 1개)

mjlab 4차, 다리 v0.3 범위, 실측과 맞는 서보, 2.3 kg. 우분투 RTX 5070 Ti Laptop.

| 명령 (5초) | 잰 속도 (백구 / 황구) | 넘어짐이나 상자 겹침이 있던 세계 |
|---|---|---:|
| 정지 | 회전 -0.02 / +0.06 rad/s | 2/16 |
| 전진 0.15 m/s | 0.10 / 0.12 | 3/16 |
| 전진 0.30 m/s | 0.22 / 0.18 | 3/16 |
| 후진 0.20 m/s | 0.14 / 0.14 | 0/16 |
| 옆 0.15 m/s | 0.12 / 0.09 | 1/16 |
| 회전 0.80 rad/s | 0.49 / 0.53 | 0/16 |

규칙 제어기 추종: 13/16 (넘어짐 2, 간격 초과 1). 15초에 메시지를 끊은 시험: 넘어짐 1, 충돌 1.

1. **문제:** 메시지가 끊겨 명령이 0이 된 뒤 최대 1.129 m 움직였다고 나왔다.
2. **원인:** 채점 오류를 확인했다. 정지 전에 넘어진 세계는 정지 위치 대신 원점에서 잰 거리가 들어갔다. 1.129 m가 그 값인지는 세계별 기록이 없어 미확인이다. 정지 명령에도 넘어지고 도는 것은 걷기 정책이 명령 0에서 가만히 서지 않기 때문으로 추정한다 (#6에서는 [확인됨](../../mujoco_sim/README.md#2-1-서-있을-때-제자리걸음-ace가-창에서-발견-2026-12-24)).
3. **개선:** 정지 전에 끝난 세계는 이동 거리에서 뺀다. 정지 뒤 0.15 m 넘게 움직이면 실패로 센다. 명령이 0이면 고정된 서기 자세로 옮긴다 (`--stand hold`, 끄기 `--stand policy`). 넘어진 로봇, 시각, 서보를 기록한다.
4. **전후:** 서기 방식 비교는 NOT_RUN.

## 5. 확인한 것과 하지 않은 것

- 통과: `test_swarm_core.py` (과제 10개), `test_swarm_env.py` (관절 순서, 주기, 관절 범위, 질량, 재시작). 두 번째는 Isaac Lab을 흉내 낸 모듈로 우리 코드의 연결만 본다.
- NOT_RUN: 걷는 로봇의 학습, 3대, GPU 메모리, ROS 2, MuJoCo 교차 확인, 실물.
- 위치는 시뮬레이터 정답에 잡음을 더한 값이다. SLAM이나 센서가 아니다.
- 충돌은 몸과 다리를 감싼 0.40 × 0.26 m 상자가 겹치면 센다. 실물 안전거리가 아니다.
- 걷기 정책의 넘어짐과 서보 과부하(#155, #156)는 그대로다. 넘어짐은 충돌과 따로 센다.
- G08은 NOT_RUN이다.

**쓸 곳:** 여러 대의 사족보행 로봇이 통신이 끊겨도 간격을 지키며 이동하는 순찰·운반 제어의 비교 실험.

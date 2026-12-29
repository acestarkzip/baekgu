# Yertle의 걸음 학습 (PyBullet)

**한국어** · [English](README.en.md)

> **범위:** 물려받은 Yertle PyBullet 학습 과정이다. 아래 상태는 시뮬레이션과 소프트웨어 토픽 시연이며, 실물 백구나 백구의 sim-to-real 통과가 아니다. 백구의 근거는 [실험 기록](../../docs/EXPERIMENTS.md)에 있다.

손으로 맞춘 사인파 걸음을 **시뮬레이션에서 학습한 정책**으로 바꾸고, 실제 로봇으로 옮기는(**sim-to-real**) 것을 목표로 한 강화학습 과정이다.

환경은 기존 `simulation/yertle.urdf`를 그대로 쓰므로, 학습한 제어기는 저장소의 다른 부분과 같은 12자유도 로봇을 움직인다.

```
learning/
    yertle_env.py         Gymnasium 환경 (PyBullet)
    train.py              PPO 학습 (stable-baselines3)
    enjoy.py              학습한 정책 실행·보기
    deploy.py             Sim-to-real 연결부 (../ros2도 참고)
    record_video.py       학습한 정책을 mp4/gif로 저장
    plot_progress.py      학습 로그로 보상 곡선 PNG 만들기
    smoke_test.py         빠른 환경 점검, 강화학습 의존성 필요 없음
    requirements-rl.txt   강화학습 의존성 (gymnasium, sb3, torch, ...)
```

## 설치

```
learning/
    yertle_env.py         Gymnasium environment (PyBullet backend)
    train.py              PPO training (stable-baselines3)
    enjoy.py              Roll out / render a trained policy
    deploy.py             Sim-to-real bridge (see also ../ros2)
    record_video.py       Save an mp4/gif of a trained policy
    plot_progress.py      Reward curve PNG from a training log
    smoke_test.py         Fast env check, no RL deps required
    requirements-rl.txt   RL dependencies (gymnasium, sb3, torch, ...)
```

`smoke_test.py`에는 `pybullet`, `gymnasium`, `numpy`만 필요하다 (기본 `requirements.txt`에 있음). Torch를 받기 전에 환경부터 확인할 수 있다.

## 빠른 시작

```bash
# 1. 환경 점검 (무작위 행동, 몇 초)
python -m learning.smoke_test

# 2. 짧은 학습 시험
python -m learning.train --timesteps 20000 --n-envs 2

# 3. 본 학습 (하드웨어에 따라 몇 분에서 몇 시간)
python -m learning.train --timesteps 3000000 --n-envs 8

# 4. 결과 보기
python -m learning.enjoy --policy learning/runs/ppo_yertle/policy.zip

# 5. 시연 자료 만들기
python -m learning.record_video --policy learning/runs/ppo_yertle/policy.zip --seconds 8
python -m learning.plot_progress --log learning/runs/train_ppo_yertle.log
```

TensorBoard: `tensorboard --logdir learning/runs`.

## 환경 설계

**행동** (12개): 고정된 서기 자세에서 얼마나 움직일지를 나타내는 관절 각도 차이. 위치 제어기가 따라간다. 실제 로봇도 WiFi/직렬 통신으로 관절 각도를 받으므로 시뮬레이션과 실물의 차이가 작다.

**관측** (48개): 몸통 이동 속도, 몸통 회전 속도, 몸통에서 본 중력 방향(IMU처럼 "어디가 아래인지"를 알려 줌), 속도 명령, 관절 위치·속도·직전 행동.

**보상**: 똑바로 선 채 높이를 유지하며 명령한 몸통 속도(전진, 옆, 회전)를 따라가면 점수를 준다. 에너지, 행동의 급한 변화, 기울기, 넘어짐에는 벌점을 준다.

**물리 값 고치기.** 원래 URDF는 보여 주기용이라 관성 값이 물리적으로 맞지 않았고, 그대로 시뮬레이션하면 발산했다. 환경은 불러올 때 각 링크의 관성을 무게로 추정한 안정된 값으로 바꾸고 발 마찰을 정한다. 보여 주기용 모델을 학습할 수 있는 동역학 모델로 바꾸는 것도 이 작업의 일부다.

**무작위 조건** (에피소드마다): 몸통 무게, 발 마찰, 관측 잡음, 무작위 밀기. 실제 하드웨어로 옮겼을 때 버티게 하는 주된 방법이다.

## 실물로 옮기는 계획

정책은 작은 MLP라 배포가 가볍다.

1. 학습한 가중치를 내보낸다 (서기 자세 기준의 차이를 내보내므로 서보 각도로 바로 바꿀 수 있음).
2. Raspberry Pi나 노트북에서 IMU와 명령한 관절 상태로 관측을 만들고 제어 주기마다 정책을 계산한다.
3. 관절 목표를 기존 UDP 경로로 ESP32에 보낸다 (`software/ESP32/firmware`의 `f`/`a` 명령 문자열).

실물에서 잴 수 없는 몸통 이동 속도는 GPU 과정의 교사-학생 증류([isaac_lab/distill.py](../../isaac_lab/distill.py))로 해결한다. 학생 정책은 이 값 없이도 교사와 같은 성능을 내므로 로봇에 달린 센서만으로 배포할 수 있다.

## 상태

원작자 기록: 처음부터 끝까지 완성하고 확인했다. 전체 학습(3M step)으로 약 0.2 m/s의 전진 명령을 따라 걷는 정책을 얻었고, 같은 정책이 실시간 ROS 2 토픽으로도 로봇을 움직인다(폐루프 시연 `ros2/demo_ros2_loop.py`). 더 빠르고 매끄러운 걸음은 몇 분 만에 학습되고 거친 지형과 증류가 있는 [Isaac Lab](../../isaac_lab/README.md)의 GPU 과정을 본다.

# Isaac Lab 안내 (GPU 강화학습)

**한국어** · [English](README.en.md)

> **현재 1호기** · [전용 모델 변환](../simulation/yertle_c018/README.md)과 [평가 코드](../experiments/unit1-isaac-0101/README.md)를 사용하세요. 아래 학습 예제는 원본 Yertle용입니다.

> **범위:** 물려받은 Yertle 시뮬레이션 과정을 설명한다. 여기 나오는 시뮬레이션과 ROS 2 결과는 실물 백구 검증이 아니다. 백구의 현재 결과는 [실험 기록](../docs/EXPERIMENTS.md)에 있다. 여러 대가 함께 걷는 학습은 [Isaac Lab 군집](swarm/README.md)에 있다.

**NVIDIA Isaac Lab** (Isaac Sim 5.1 + PhysX) 위에서 GPU로 걸음을 학습하는 과정이다. RTX GPU 하나에서 로봇 수천 대를 동시에 돌려, 속도 명령을 따라 걷는 정책을 학습한다. CPU에서 도는 [PyBullet 학습](../yertle/learning/README.md)을 보완한다.

```
isaac_lab/
    yertle_cfg.py           로봇 설정 (변환한 USD 불러오기, 다리 액추에이터)
    flat_env_cfg.py         평지에서 속도 명령 따라가기 (Isaac Lab 보행 환경을 상속)
    rough_env_cfg.py        거친 지형 과제 (자동 생성 지형 + 높이 스캐너)
    rsl_rl_ppo_cfg.py       PPO 설정 (평지, 거친 지형)
    distill_env_cfg.py      증류 환경 (실물에서 못 재는 값을 뺀 학생 관측)
    rsl_rl_distill_cfg.py   교사-학생 증류 설정
    train.py                GPU 학습 (--task flat|rough)
    play.py                 학습한 정책 재생·녹화 (--task flat|rough)
    distill.py              교사 정책을 실물용 학생 정책으로 증류
    ros2_bridge.py          Isaac 시뮬레이션을 ROS 2 토픽으로 연결 (양방향)
```

환경은 Isaac Lab의 `LocomotionVelocityRoughEnvCfg`(ANYmal과 Unitree Go2의 걸음을 학습시키는 과제)를 상속하고 로봇을 Yertle로 바꾼다. 몸체 이름은 Yertle에 맞춘다 (`base_link`, 발 = `*_shin`).

## 준비

Isaac Sim에는 Python 3.10/3.11과 NVIDIA RTX GPU가 필요하다. Python 3.11 전용 가상환경(아래의 `<isaac_venv>`)을 만들고 Isaac Lab의 pip 설치 안내대로 설치한다.

```bash
pip install -U torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
pip install "isaaclab[isaacsim,all]==2.3.2.post1" --extra-index-url https://pypi.nvidia.com
```

## 1. 로봇 모델 변환 (URDF -> USD)

```bash
python IsaacLab/scripts/tools/convert_urdf.py \
    simulation/yertle.urdf simulation/usd/yertle.usd --merge-joints --headless
```

만든 USD는 그 컴퓨터에만 있고 저장소에는 넣지 않는다. 설치된 Isaac Lab 버전 확인, USD 만들기, 결과 확인은 [우분투 시작 안내](../docs/UBUNTU.md)를 따른다. 파일이 생겼다고 물리가 맞는 것은 아니다.

## 2. 학습 (GPU)

저장소 맨 위 폴더에서 Isaac Sim의 Python으로, EULA에 동의한 상태에서 실행한다. `-m`이 아니라 파일로 직접 실행한다. Windows에서는 Kit 앱이 뜨기 전에 무거운 라이브러리를 불러와야 DLL 충돌로 죽지 않는데, 스크립트가 이 순서를 맞춘다.

```bat
set OMNI_KIT_ACCEPT_EULA=YES
<isaac_venv>\Scripts\python.exe isaac_lab\train.py --task flat --headless --num_envs 4096 --max_iterations 1500
<isaac_venv>\Scripts\python.exe isaac_lab\train.py --task rough --headless --num_envs 4096 --max_iterations 1000
```

로그와 체크포인트: `isaac_lab/runs/<experiment>/<timestamp>/`. `tensorboard --logdir isaac_lab/runs`로 본다.

## 3. 재생과 녹화

```bat
<isaac_venv>\Scripts\python.exe isaac_lab\play.py --task flat --checkpoint <path> --num_envs 16 --video
```

## 4. 실물용 정책으로 증류

평지 정책은 몸통의 이동 속도를 입력으로 쓰는데 실제 로봇은 이 값을 잴 수 없다. 증류는 실물에서 쓸 수 있는 입력만으로(몸통 속도와 높이 스캔 없음) 교사를 따라 하는 학생을 학습시킨다.

```bat
<isaac_venv>\Scripts\python.exe isaac_lab\distill.py --headless --teacher isaac_lab\runs\yertle_flat\<run>\model_1499.pt
```

이 로봇에서의 결과: 학생의 평균 보상 40.4, 교사 40.5, 모방 손실 약 1e-3.

## 5. ROS 2 연결

`ros2_bridge.py`는 `/joint_states`와 `/clock`을 내보내고 `/joint_command`를 받아, GPU 시뮬레이션을 ROS 2에 연결한다. 양방향을 확인했다. 시연과 Windows 설정은 [ROS 2 안내](../yertle/ros2/README.md)에 있다.

## 참고

- `yertle_cfg.py`의 서기 자세와 액추에이터 이득은 PyBullet 환경에서 가져온 시작값이다. 로봇이 주저앉은 채 나타나면 조정한다.
- URDF에는 펌웨어에서 가져온 관절 한계가 있고 액추에이터가 힘과 속도를 제한하므로, 학습한 동작은 하드웨어가 낼 수 있는 범위 안에 있다. DC 모터를 직접 흉내 내는 액추에이터 모델도 시험했지만 이 이득에서는 감쇠가 부족해 쓰지 않았다 (`yertle_cfg.py`의 주석과 기술 보고서 참고).
- URDF나 액추에이터를 바꾼 뒤에는 행동 0으로 서기 자세를 명령하고 몸통 높이가 그대로인지 빠르게 확인한다.

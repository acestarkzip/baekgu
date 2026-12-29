![Yertle 로고](https://user-images.githubusercontent.com/12387040/177182736-baa268a0-e6b8-4a5e-a758-1f791cb3d4f0.png)

# 원본 Yertle: 보행 연구용 3D 프린팅 사족보행 로봇

**한국어** · [English (원본 README)](README.en.md)

> 백구의 바탕이 된 오픈소스 로봇 [Yertle](https://github.com/Jerome-Graves/yertle)(Jerome Alexander Graves, MIT 라이선스)의 README를 한글로 옮긴 안내이다. 글 속의 "나"는 원작자이고, 성능과 실험 결과도 원본의 것이며 백구의 검증 결과가 아니다. 출처와 권리는 [NOTICE](../NOTICE.md)에 있다.

**손으로 맞춘 걸음에서 강화학습 걸음까지: CPU (PyBullet)와 GPU (Isaac Lab)에서 학습하고, sim-to-real 연결부와 ROS 2로 배포한다.**

로봇 구성:

* 다리 4개, 다리마다 자유도 3개. 취미용 서보로 움직이고 다리를 펴면 약 20cm
* 5000mah 배터리, 약 30분 동작 (선택)
* 9축 가속도·자이로 센서 (선택)
* 전류·전압 센서 (선택)
* 하드웨어, 센서와 통신하는 마이크로컨트롤러 (ESP32s)
* 영상, 위치, ROS, 고급 제어를 계산하는 보드 컴퓨터 (RPi4) (선택)
* 무게 1.8 kg

[Kangal](https://grabcad.com/library/diy-quadruped-robot-1), [SpotMicro](https://spotmicroai.readthedocs.io/en/latest/), [Open Quadruped](https://github.com/adham-elarabawy/open-quadruped)에서 영감을 받았다. 각 설계의 좋은 점을 모으고 SpotMicro 부품과 호환되게 하는 것이 목표였다. 원작자가 적은 제작비는 약 £250이다.

## 움직이는 모습

<img width="400" alt="걷는 Yertle" src="https://user-images.githubusercontent.com/12387040/159661633-2cda4357-3ed2-483c-bc63-b13c3e34d269.gif">

<img width="800" alt="움직이는 Yertle" src="https://media3.giphy.com/media/KFjNRAheWcB1mYteqC/giphy.gif?cid=790b76110cd3a428966bd2091bdf12e668c3ea9aa077822a&rid=giphy.gif&ct=g">

![움직이는 Yertle](https://user-images.githubusercontent.com/12387040/181996342-a18e718f-6d4d-4c5a-8da0-526d0404262c.gif)

## 설계

3D 프린팅 부품, 조립 방법, 부품 목록은 [설계 안내](design/README.md)에 있다.

Yertle은 Kangal의 다리와 SpotMicro의 몸통을 합친 설계이다. 그래서 Kangal 계열의 제어 소프트웨어와 전자 부품을 조금 고쳐 쓸 수 있고, SpotMicro 외장을 고친 부품도 맞는다. 원하면 다리를 Kangal 것으로 바꿀 수도 있다.

나는 사족보행 로봇을 몇 대 만들어 봤고 다리 구조는 여러 가지가 있다. Kangal 다리는 움직이는 범위가 좁다는 한계가 있지만 아주 가볍고 바꾸기 쉽다. 다리를 들 때 무거운 것을 끌어올리지 않으니 하중이 없을 때 서보가 조금 더 빠르고, 부서지거나 거친 환경에 두는 것도 덜 걱정된다.

![Yertle 다리](https://user-images.githubusercontent.com/12387040/177250145-c5ee9356-0b25-4144-842c-df5e74f91844.png)

## 전자 부품

전자 부품과 배선 설명은 [설계 안내의 전자 부품](design/README.md#전자-부품)에 있다.

배선 설명은 더 다듬는 중이다. RPi에 필요한 부품을 모두 올린 전용 HAT을 직접 납땜해 만들었다. 처음에는 RPi만 쓰려고 했지만, 다시 켜는 과정이 복잡하고 저장 장치가 잘 손상되어 믿기 어려웠다. ESP32에는 WiFi가 있어 복잡한 켜기·끄기 절차 없이 멀리서 디버깅할 수 있다.

Kangal과 SpotMicro 몸통의 배선을 안다면 같은 배선을 써도 된다.

## 소프트웨어

[소프트웨어 안내](software/README.md)에 있다.

컴퓨터와 로봇이 직렬 포트나 WiFi UDP로 짝을 이뤄 동작한다. 로봇 펌웨어는 센서와 서보를 모두 다루고 역기구학을 계산하며 안전 한계를 지킨다. 컴퓨터 쪽은 Python 3로 되어 있고, 센서 값을 받아 동작(GUI의 손으로 맞춘 걸음 또는 강화학습 정책)을 만들어 실시간으로 돌려보낸다.

펌웨어는 Arduino IDE에서 C++로 작성해 다른 마이크로컨트롤러에 맞게 고칠 수 있다. Python 조종 프로그램은 GUI가 있고 WiFi, 화면, Python3가 있으면 어디서든 돌 수 있다. 안드로이드도 포함되지만 시험하지는 않았다.

학습한 정책을 노드로 실행하는 ROS 2 패키지도 있다. 폐루프 시연과 Isaac Sim 연결이 들어 있다: [ROS 2 안내](ros2/README.md).

## 시뮬레이션

[시뮬레이션 안내](../simulation/README.md)에 있다. Python 프로그램에 시뮬레이션이 들어 있어 로봇 없이 조종을 시험할 수 있다.

<img width="400" alt="pyBullet 시뮬레이션" src="https://media4.giphy.com/media/n3Z5qsrYJxJJMqyYtR/giphy.gif?cid=790b76111312ba6e427509258eeacdafe06fd2e38f7f575e&rid=giphy.gif&ct=g">

Carter James가 Unity로 만든 다른 시뮬레이션 예도 있다.

[![Unity 시뮬레이션 영상](https://img.youtube.com/vi/7LgCC4D3Wlk/0.jpg)](https://www.youtube.com/watch?v=7LgCC4D3Wlk)

## 학습한 걸음 (강화학습)

[PyBullet 학습 안내](learning/README.md)에 있다. 손으로 맞춘 사인파 걸음과 별도로, 시뮬레이션에서 걷기 정책을 학습해 실제 로봇으로 옮기기 위한 환경이다. 같은 URDF를 Gymnasium 환경(PyBullet)에 넣고 PPO로 학습하며, 무게, 마찰, 센서 잡음, 밀기를 무작위로 바꿔 시뮬레이션과 실물의 차이를 줄인다. 정책은 기존 UDP 명령 경로로 관절 목표를 내보내므로 펌웨어를 바꿀 필요가 없다.

```bash
pip install -r requirements.txt -r learning/requirements-rl.txt
python -m learning.smoke_test          # check the environment
python -m learning.train --timesteps 3000000 --n-envs 8
```

## NVIDIA Isaac Lab의 GPU 학습

[Isaac Lab 안내](../isaac_lab/README.md)에 있다. 같은 로봇을 다리 로봇 강화학습에 널리 쓰이는 **NVIDIA Isaac Lab** (Isaac Sim 5.1 + PhysX)에서도 학습한다. 관절 한계와 액추에이터 제한이 든 URDF를 USD로 바꿔 Isaac Lab의 속도 추종 과제에 넣고, RTX GPU 하나에서 **환경 4096개**를 동시에 돌리며 `rsl_rl` PPO로 학습한다. 약 10분이면 걷기 정책이 수렴한다 (초당 시뮬레이션 약 80,000 step). **거친 지형 과제**(자동 생성 지형과 높이 스캐너)와 **교사-학생 증류**도 있다. 증류는 실물에서 잴 수 없는 몸통 속도 입력을 성능 손실 없이 없애, 로봇에 달린 센서만으로 도는 정책을 만든다.

<p align="center">
<img src="../isaac_lab/media/yertle_isaac_walk.gif" width="600" alt="Isaac Lab에서 걷는 Yertle" />
<br>
<img src="../isaac_lab/media/isaac_reward_curve.png" width="600" alt="Isaac Lab 학습 보상 곡선" />
</p>

```bash
# in the Isaac Sim python env, from the repo root
python isaac_lab/train.py --task flat --headless --num_envs 4096 --max_iterations 1500
python isaac_lab/train.py --task rough --headless --num_envs 4096 --max_iterations 1000
python isaac_lab/play.py --task flat --checkpoint <model.pt> --num_envs 16 --video
python isaac_lab/distill.py --headless --teacher <model.pt>
```

## 원본 저장소의 폴더

```
design/        3D 프린팅 부품, 조립 안내, 부품 목록
simulation/    URDF 모델 (물리적으로 맞는 관성, 펌웨어 관절 한계)과 메시
software/
    ESP32/     로봇 펌웨어 (C++, Arduino / FreeRTOS)
    yertle_ui/  Python 조종 GUI: 역기구학, PID 균형, 걸음, PyBullet 시뮬레이션
learning/      CPU 보행 강화학습 (Gymnasium + PyBullet + PPO)과 sim-to-real 연결부
isaac_lab/     GPU 보행 강화학습 (Isaac Lab + rsl_rl): 평지, 거친 지형,
               증류, Isaac ROS 2 연결
ros2/          학습한 정책의 ROS 2 패키지와 폐루프 시연
paper/         기술 보고서 (LaTeX, PDF 포함)
media/         시연 영상과 GIF
requirements.txt, pyproject.toml   Python 의존성
```

백구 저장소에서는 `simulation/`과 `isaac_lab/`이 맨 위 폴더에 있고 나머지는 이 `yertle/` 폴더 안에 있다.

## 시작하기 (조종 프로그램)

Python 3.9 이상이 필요하다.

```bash
git clone https://github.com/Jerome-Graves/yertle.git
cd yertle
pip install -r requirements.txt
python software/yertle_ui/yertle_ui.py
```

Debian/Ubuntu에서는 tkinter를 따로 설치한다: `sudo apt install python3-tk`.

실제 로봇이 없어도 된다. GUI를 켜고 **Start Simulation**을 누르면 PyBullet 디지털 트윈이 열리고 방향키로 움직일 수 있다.

**펌웨어 빌드:** ESP32 보드 패키지와 `FaBoPWM_PCA9685`, `MPU9250` 라이브러리를 설치한 Arduino IDE에서 `software/ESP32/firmware/firmware.ino`를 연다. WiFi 정보는 `wifi_config.h`에 넣고 (`wifi_config.example.h`를 복사), IP 주소는 `yertle_lib.cpp` 위쪽에서 정한다.

## 기술 보고서

시스템, 두 가지 강화학습 과정, 평지와 거친 지형 결과, 증류, 배포와 ROS 2, 만들며 배운 점을 6쪽으로 정리했다: [paper/yertle_report.pdf](paper/yertle_report.pdf) (영어).

## 함께 보기

이 로봇의 바탕이 되는 기구학, 오도메트리, 피드백 제어, 상태 추정, 경로 계획은 무료 [BugBot 대학 강의](https://www.bugbotlab.com/learn/university/)에서 Python과 가상 로봇으로 처음부터 배울 수 있다 (영어).

## 원작자가 남긴 할 일

*  증류한 정책을 실제 로봇에 올려 시뮬레이션과 실물 사이의 고리를 닫기
*  벤치 측정값으로 안정적인 액추에이터 모델 찾기

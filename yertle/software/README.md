![Yertle 로고](https://user-images.githubusercontent.com/12387040/177182736-baa268a0-e6b8-4a5e-a758-1f791cb3d4f0.png)

# 원본 Yertle 소프트웨어: 펌웨어와 조종 UI

**한국어** · [English](README.en.md)

> 원본 Yertle의 PWM 서보용 소프트웨어이다. 백구 1호기의 버스 서보(STS3215-C018)에는 그대로 쓸 수 없으며, 백구는 [STS 버스 도구](../../robot/sts_bus/README.md)를 쓴다.

<img width="400" alt="Yertle 로봇" src="https://user-images.githubusercontent.com/12387040/177196016-99242a4f-4778-4c39-b6a1-576d3acc98ad.png">

목차: [WiFi](#wifi) · [펌웨어](#펌웨어) · [조종 프로그램](#조종-프로그램) · [ROS 2](#ros-2)

로봇을 조종하는 방법은 두 가지다. 다른 기기에서 Python GUI를 실행해 WiFi로 연결하거나(권장), 원격 데스크톱으로 RPi에서 직접 실행한다.

# WiFi

코드 여러 곳에 IP 주소가 적혀 있다. Python 파일과 .ino 파일의 주소를 자기 환경에 맞게 바꿔야 한다. 더 쉽게 만드는 작업을 하고 있다.

로봇은 켜지면 WiFi에 연결하려고 한다. 기본 로그인 정보는 없다. **ESP32/firmware/wifi_config.example.h**를 같은 폴더의 **wifi_config.h**로 복사하고 네트워크 이름과 비밀번호를 넣는다. Git이 이 파일을 무시하므로 비밀번호가 공개되지 않는다. 이 파일이 없으면 펌웨어가 빌드되지 않는다.

# 펌웨어

**Arduino IDE**에서 **C++**로 작성했다. **FreeRtos**로 작업을 ESP32의 두 코어에 나눈다. 하나는 WiFi와 직렬 통신을, 다른 하나는 I2C 통신과 역기구학 계산을 맡는다. [firmware.ino](ESP32/firmware/firmware.ino)

# 조종 프로그램

**Python3**와 **tkinter**로 만든 로봇 조종 GUI이다. **WiFi**나 **직렬 통신**으로 로봇에 연결한다. 로봇이 센서 값을 보내면 프로그램이 발 위치를 계산해 실시간으로 돌려보낸다.

![조종 프로그램 화면](https://user-images.githubusercontent.com/12387040/178509729-ef203f87-d7fb-4c72-958f-4f88137b29f7.png)

## IMU 설정

IMU는 처음에 한 번 보정해야 한다. 설정은 **.ini** 파일에 저장되고 로봇을 다시 켜면 그대로 쓴다.

## 서보 영점 맞추기

로봇을 완전히 조립하기 전에 이 GUI로 서보 영점을 맞출 수 있다.
* 서보 조종 탭에서 눈으로 보며 서보를 가운데로 맞춘다.
* Get PWM 버튼을 눌러 지금 PWM 값을 읽고, **.ino** 파일의 **servo offsets**에 넣는다.

# ROS 2

ROS 2 패키지(`ros2/yertle_rl`)가 학습한 보행 정책을 노드로 실행한다. `/cmd_vel`과 `/imu/data`를 받아 관절 목표 12개를 내보낸다. 실시간 토픽으로 걷는 폐루프 시연과 양방향 Isaac Sim 연결도 있다. [ROS 2 안내](../ros2/README.md)를 본다.

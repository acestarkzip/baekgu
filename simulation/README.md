![Yertle 로고](https://user-images.githubusercontent.com/12387040/177182736-baa268a0-e6b8-4a5e-a758-1f791cb3d4f0.png)

# 로봇 모델 (URDF)

**한국어** · [English](README.en.md)

## 현재 백구 1호기

[baekgu_yertle_c018.urdf](yertle_c018/baekgu_yertle_c018.urdf) · [관절 영점과 USD 변환](yertle_c018/README.md) · [Isaac Lab 실행 예시](../experiments/unit1-isaac-0101/README.md)

기존 `baekgu.urdf`와 관절 이름은 같지만 각도 부호와 영점이 다르다. 기존 정책 #6과 시작 자세를 그대로 적용하지 않는다.

## 원본 Yertle과 기존 색상별 모델

<img width="400" alt="Yertle 로봇 모델" src="https://user-images.githubusercontent.com/12387040/177196016-99242a4f-4778-4c39-b6a1-576d3acc98ad.png">

로봇 모델은 URDF 파일 [yertle.urdf](yertle.urdf)이다. 바로 시뮬레이션에 쓸 수 있다. 관성 값이 물리적으로 맞고, 다리 관절 12개는 펌웨어에서 가져온 한계가 있는 회전 관절이며, 액추에이터에는 힘과 속도 한계가 있다. 그래서 같은 모델이 PyBullet과 PhysX 기반 시뮬레이터에서 모두 동작한다.

백구(흰색), 황구(노란색), 흑구(검은색)는 외장 색만 다른 [baekgu.urdf](baekgu.urdf), [hwanggu.urdf](hwanggu.urdf), [heukgu.urdf](heukgu.urdf)를 쓴다. 색을 정하고 확인하는 방법은 [색상 기록 (영어)](COLORS.md)에 있다.

아래 예시는 원본 Yertle용이다. NVIDIA Isaac Sim / Isaac Lab에서 쓰려면 Isaac Lab의 변환기로 USD를 만든다. 만들어진 `usd/` 폴더는 언제든 다시 만들 수 있어 커밋하지 않는다.

```
python IsaacLab/scripts/tools/convert_urdf.py simulation/yertle.urdf simulation/usd/yertle.usd --merge-joints --headless
```

Python 조종 프로그램에 pyBullet 시뮬레이션이 들어 있고, 강화학습 과정([PyBullet 학습](../yertle/learning/README.md), [Isaac Lab](../isaac_lab/README.md))도 이 모델로 학습 환경을 만든다.

<img width="400" alt="pyBullet 시뮬레이션에서 움직이는 로봇" src="https://media4.giphy.com/media/n3Z5qsrYJxJJMqyYtR/giphy.gif?cid=790b76111312ba6e427509258eeacdafe06fd2e38f7f575e&rid=giphy.gif&ct=g">

실제 로봇의 디지털 트윈을 만든다. 화면의 UI로 조종하고, 키보드 방향키로 로봇을 움직인다.

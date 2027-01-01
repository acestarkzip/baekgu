# 현재 백구 1호기 URDF (Yertle 원본 비율 + C018)

총무게 **2.536 kg**인 시뮬레이션 모델이다. 3D 설계에서 계산한 값이며 저울로 재지 않았다. 느슨한 전선(약 0.06~0.1 kg 추정)은 들어 있지 않다.

- [baekgu_yertle_c018.urdf](baekgu_yertle_c018.urdf), [meshes/](meshes/) (단위 m, 면 수를 줄인 보기용 모양)
- [parts.csv](parts.csv): 링크마다 들어간 부품과 무게
- 설계 파일: [hardware/yertle_c018](../../hardware/yertle_c018/README.md) · 무게 시험: [기록](../../experiments/yertle-c018-weight/README.md)

| 링크 | 무게 |
|---|---:|
| base_link (몸통, 엉덩이 서보 4개, 전장, 배터리, 눈·귀) | 1.246 kg |
| 어깨 하나 (허벅지·무릎 서보, 로커, 크랭크) | 0.206 kg |
| 허벅지 하나 (긴 링크 포함) | 0.061 kg |
| 정강이 하나 | 0.056 kg |

## 기존 모델과 다른 점

- 관절 이름은 같다 (`lf_shoulder`, `lf_thigh`, `lf_shin` …). **각도의 부호와 0도는 `baekgu.urdf`와 다르다.** 다리를 곧게 내린 자세가 0이고, 허벅지 +는 무릎이 뒤로, 정강이 -는 무릎이 굽는 쪽이다 (`robot/deploy/crawl_gait.py`와 같음).
- 엉덩이 높이 230 mm로 선 자세: 어깨 0, 허벅지 +0.518, 정강이 -1.063 rad.
- 엉덩이는 안쪽 5°, 바깥쪽 20°까지다.
- 무릎은 실제로 어깨의 서보가 링크로 움직인다. URDF는 고리를 표현하지 못해 독립 관절로 적었고, 허벅지와 무릎 서보가 서로 묶이는 한계는 `mujoco_sim/weight_test.py`의 `cut()`에 있다. URDF 한계만 쓰면 실제로 갈 수 없는 자세가 나온다.
- 로커와 크랭크는 어깨 링크에, 긴 링크는 허벅지 링크에 붙은 것으로 셈했다.

## Isaac Sim / Isaac Lab

```sh
python IsaacLab/scripts/tools/convert_urdf.py simulation/yertle_c018/baekgu_yertle_c018.urdf simulation/usd/baekgu_yertle_c018.usd --merge-joints --joint-target-type none --headless
```

USD로 변환해 [1호기 전용 저속 보행 시험](../../experiments/unit1-isaac-0101/README.md)을 실행했다. 생성된 USD와 하위 구성 파일을 함께 보관한다. `BAEKGU_USD_PATH`로 이 USD를 넣을 때는 `isaac_lab/yertle_cfg.py`의 시작 자세(허벅지 -0.6, 정강이 +0.9)가 한계 밖이므로 위의 선 자세로 바꿔야 한다. 정책 #6은 다리 비율, 부호, 기본 자세가 달라 그대로 쓸 수 없다.

원본 Yertle: Copyright (c) 2022 Jerome Alexander Graves, MIT License ([NOTICE](../../NOTICE.md)).

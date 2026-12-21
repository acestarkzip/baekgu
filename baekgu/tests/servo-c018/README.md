# 국내 조달 서보 평가: Feetech STS3215-C018 (2026-12-21)

상태: **시뮬레이션 근거만 있음, 실물 NOT_RUN.** 이 기록은 G04a/G04b 구매 판단의 근거 자료이며 어떤 관문의 PASS도 주장하지 않는다.

## 결정

- 구매 결정(사용자, 2026-12-21): 국내 유통사 브레인어스(brainus.io)에서 **ST-3215-C018 (12V, 1:345) × 12** (개당 42,000원), Waveshare 서보 드라이버 보드 × 1, DC 어댑터 **12V 5A(팔로워암용)** × 1. 유통사가 샘플 단위 판매를 하지 않아 G04a 샘플 단계를 건너뛰고 일괄 구매한다.
- 7.4V 변형(C001/C044/C046)은 아래 시험에서 정지 자세만으로 정격 토크를 넘어 제외.
- 카메라 모듈은 로드맵상 G06 이후(P2) 항목이라 보류.

## 후보 사양 (출처)

| 모델 | 전압 | 스톨 토크 | 정격 토크 | 무부하 속도 | 무게 |
|---|---|---|---|---|---|
| Yertle 원본 SPT5435LV | 7.4V | 35 kg·cm (BOM 표기) | - | - | 63 g (가정) |
| **ST-3215-C018** | 12V | 30 kg·cm (2.94 N·m) | 10 kg·cm | 45 rpm (4.71 rad/s) | 89 g |
| ST-3215-C001 | 7.4V | 19.5 kg·cm | 5 kg·cm | 약 45 rpm (추정) | 55 g |
| ST-3215-C044 | 7.4V | 16 kg·cm | 5.2 kg·cm | 86 rpm | 55 g |
| ST-3215-C046 | 7.4V | 14.4 kg·cm | 4.8 kg·cm | 106 rpm | 55 g |

출처: [Waveshare ST3215 12V](https://www.waveshare.com/st3215-servo.htm?sku=22414), [Seeed STS3215 30kg](https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html), [Seeed C001](https://www.seeedstudio.com/STS3215-19kg-cm-7-4V-Serial-Servo-p-6338.html), [C044 사양서](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf), [C046 사양서](https://akizukidenshi.com/goodsaffix/ST-3215-C046%20SEPC.pdf). 유통사 페이지에는 상세 사양이 없다. 원본 서보 무게 63 g는 측정값이 아닌 가정.

참고로 비교한 대안: STS3250(50 kg·cm, C018과 동일 외형 45.2×24.7×35 mm, 국내 재고 미확인), Dynamixel XM430(개당 약 33만원, 예산 초과), XL430(약 1.5 N·m, 토크 부족), ROBOTIS 로봇팔 키트(XL330/XL430 혼합, 다리용 부적합).

## 시험 1: PyBullet 정지 자세 (`servo_sim_headless.py`)

조건: `simulation/yertle.urdf`, 스톨 토크·무부하 속도 상한, 서보 무게 차이를 몸통에 가산. 서기 6 s, 다리 하나씩 들기(3점 지지), 0.8 s 주기 앉았다 일어서기. Ubuntu에서 재현(동일 수치).

| 모델 (로봇 질량) | 넘어짐 | 최대 관절 RMS / 정격 |
|---|---|---|
| C018 (2.14 kg) | 없음 | 82–96% |
| C018, 질량 ×1.2 (2.56 kg) | 없음 | 82–114% (서기 114%) |
| C001 (1.73 kg) | 없음 | 118–166% |
| C044 (1.73 kg) | 없음 | 94–118% |
| C046 (1.73 kg) | 없음 | 122–143% |

해석: 스톨 토크는 충분하나 C018도 정격 근처라 **발열이 주 위험**. 총질량 약 2.2 kg 이하를 설계 목표로 둔다. 위치 제어기 내부 반력이 토크에 포함되어 실제 부하보다 높게 나올 수 있다. 3점 지지 시 순간 피크는 모든 모델에서 스톨에 닿음(착지 충격).

## 시험 2: Isaac Lab 서기 GUI (`isaac_servo_stand.py`)

네 모델 모두 서기와 앉았다 일어서기 유지(h 0.197–0.230 m). 단, 2026-12-21 실행본은 `effort_limit`/`velocity_limit` 이름을 써서 **속도 제한이 적용되지 않았고**, implicit actuator의 `applied_torque`는 추정치라 네 모델 모두 상한값으로 표시되어 비교 근거로 쓸 수 없었다. 커밋된 스크립트는 `*_sim` 이름으로 수정됨(미재실행).

## 시험 3: Isaac Lab 평지 보행 학습 (`apply_c018_sim.sh` + `isaac_lab/train.py`)

환경: Ubuntu 24.04, RTX 5070 Ti Laptop, Isaac Sim 5.1, Isaac Lab 2.3.2, 4096 env, 500 iterations(약 4분), seed 0.

| 실행 | 설정 | 평균 보상 | base_contact 종료 | xy 속도 오차 | 관찰 |
|---|---|---|---|---|---|
| 3a | effort 2.94, 속도 제한 미적용(구 이름), base 1.85 kg 여부 미확인 | 38.4 | 1.3% | 0.13 m/s | - |
| 3b | effort 2.94 + velocity 4.71 (`*_sim`), base 1.85 kg | 37.9 | 0.2% | 0.15 m/s | **몸을 낮추고 기어감** |
| 3c | 3b + base_height 보상(-50, 목표 0.20 m) + feet_air_time 0.5 | 미수집 | 미수집 | 미수집 | **직립 보행, 보행 모양은 어색함** |

3c 근거: 학습 run `isaac_lab/runs/yertle_flat/2026-12-21_00-20-53/`(사용자 로컬), 재생 로그에서 Reward Manager 11개 항목에 `base_height -50.0`, `feet_air_time 0.5` 확인, 16 env 재생 화면 육안 확인. 학습 수치 로그는 수집하지 못함.

| 2. Isaac 서기 (4종) | 3b. C018 기어감 | 3c. C018 직립 보행 |
|---|---|---|
| ![](media/2_isaac_stand_4servos.jpg) | ![](media/3b_c018_crawl.jpg) | ![](media/3c_c018_upright_walk.jpg) |

교훈: 상속받은 `flat_env_cfg.py`에는 몸통 높이 보상이 없어 보상 수치만으로는 기는 정책을 걸러내지 못한다. 반드시 재생 화면을 함께 확인한다. Isaac Lab 2.3에서는 `ImplicitActuatorCfg`의 `velocity_limit`이 무시되므로 `velocity_limit_sim`을 써야 한다.

재현:

```bash
bash baekgu/tests/servo-c018/apply_c018_sim.sh           # 로컬 작업본만 수정, 커밋 금지
$LAB/isaaclab.sh -p $LAB/scripts/tools/convert_urdf.py simulation/yertle.urdf simulation/usd/yertle.usd --merge-joints --headless
$LAB/isaaclab.sh -p isaac_lab/train.py --task flat --headless --num_envs 4096 --max_iterations 500
RUN=$(ls -td isaac_lab/runs/yertle_flat/*/ | head -1)
$LAB/isaaclab.sh -p isaac_lab/play.py --task flat --checkpoint ${RUN}model_499.pt --num_envs 16 --steps 3000
```

체크포인트와 로그는 Git에 넣지 않는다(로컬 `isaac_lab/runs/`).

## 검증되지 않은 것

- 연속 보행 발열, 과열 보호(토크 차단) 동작, 기어 수명
- 실제 질량 분포: URDF는 몸통 1.5 kg + 다리 링크 각 25 g의 단순 모델이며 관성도 비물리적
- 토크-속도 곡선(스톨 토크는 정지 시 값), 백래시, 데드밴드, 버스 통신 지연
- 보행 품질: 3c는 500회 학습, 다중 seed·명령별 평가(G03 기준) 미실시
- C018 외형에 맞춘 다리 마운트(원본 STL·25T 혼과 불일치) 미설계

## 다음 단계

1. 서보 도착 시 `sts_test.py`로 1개씩 벤치 시험: `scan` → `monitor`(토크 OFF) → `move`(±10°, 토크 20%, 60 °C 정지). 결과를 이 폴더에 날짜별로 추가.
2. 다리 길이 지렛대 부하에서 10분 왕복 온도 기록 → 시뮬레이션 RMS 추정과 비교.
3. 보행 보상 개선(발 높이, 대칭, 트롯 리듬) 및 1500 iterations, 3 seed 평가.
4. `baekgu/hardware/`에 C018용 마운트 변형 설계, 3S LiPo 전원 검토.

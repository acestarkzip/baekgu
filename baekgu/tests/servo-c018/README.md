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
| **ST-3215-C018** | 12V | 30 kg·cm (2.94 N·m) | 10 kg·cm | 45 rpm (4.71 rad/s) | 55 g (명목, 2026-12-22 정정) |
| ST-3215-C001 | 7.4V | 19.5 kg·cm | 5 kg·cm | 약 45 rpm (추정) | 55 g |
| ST-3215-C044 | 7.4V | 16 kg·cm | 5.2 kg·cm | 86 rpm | 55 g |
| ST-3215-C046 | 7.4V | 14.4 kg·cm | 4.8 kg·cm | 106 rpm | 55 g |

출처: [Waveshare ST3215 12V](https://www.waveshare.com/st3215-servo.htm?sku=22414), [Seeed STS3215 30kg](https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html), [Seeed C001](https://www.seeedstudio.com/STS3215-19kg-cm-7-4V-Serial-Servo-p-6338.html), [C044 사양서](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf), [C046 사양서](https://akizukidenshi.com/goodsaffix/ST-3215-C046%20SEPC.pdf). 유통사 페이지에는 상세 사양이 없다. 원본 서보 무게 63 g는 측정값이 아닌 가정. C018 무게는 처음 89 g로 적었으나 출처를 다시 확인할 수 없어 2026-12-22 명목 55 g(같은 STS3215 계열 판매처 표기)로 정정했다. 실제 무게는 도착 점검에서 저울로 측정해 확정한다 ([servo-arrival](../servo-arrival/README.md)).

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

## 시험 4: 걷는 중 관절 부하 측정 (`eval_walk_load.py`, 2026-12-21)

조건: 64 env × 명령 6종(stop/forward/backward/left/right/turn) × 10 s, 고정 명령. 토크는 implicit actuator의 추정치(PD 계산값 clip), 전류는 |τ|/스톨 × 2.7 A로 추정.

| 정책 | 넘어짐 (6×64 중) | 속도 한계 도달 | 최악 관절 τ RMS | 토크 포화 비율 | 12개 합계 전류 평균 / p95 | 비고 |
|---|---|---|---|---|---|---|
| 원본 서보(3.0 N·m, 속도 제한 10 rad/s, 1.5 kg) + 3c 보상 | 회전 16, 후진 3 | 0% | 2.6–3.0 N·m (상한) | 12–17% | 10–12 A / 12–15 A | forward vx 0.24 (명령 0.30) |
| **C018 3c** | **0** | 0–4% | 2.8–2.9 N·m (상한) | 20–38% | 16–18 A / 18–22 A | forward vx 0.23 |
| C018 + 페널티 강(τ -0.002, 한계 -1.0, 포화 -1.0) | 전부 | - | - | - | - | **학습 붕괴**: 에피소드 8스텝, 일찍 넘어지는 정책 |
| C018 + 페널티 약(τ -0.0005, 한계 -0.3, 포화 -0.1) | 1–4 | 0% | 2.8–2.9 N·m | 13–16% | 15 A / 17–18 A | **걷지 않음**(vx 0), 에피소드 825, base_contact 26% |

해석:
- 원본 서보 정책도 정지 상태에서 무릎(shin)이 토크 상한에 붙어 있다. 서보가 아니라 **학습 설정 문제**다. 실물에서는 해당 서보가 계속 스톨 상태로 과열된다. 실물 적용 전 필수 수정 항목.
- 가설: base_height 목표 0.20 m가 Isaac 기본 자세 높이(약 0.23 m)보다 낮아 웅크린 자세를 유도해 무릎 토크가 커진다. 다음 시도는 목표 0.23 m.
- C018 속도는 충분(속도 한계 도달 ≤ 4%). C018 정책은 원본보다 넘어짐이 적었다.
- 전원: 12개 합계 추정 18–22 A(p95). 12V 5A 어댑터는 다리 1–2개 시험용, 전체 로봇은 3S LiPo 20C 이상(2200 mAh ≈ 44 A).
- 아직 C018의 연속 보행 발열 여유는 판단 불가(정책 수정 후 재측정 필요).

## 구매 목록 (2026-12-21 주문 확정, 브레인어스; 보드·어댑터·케이블은 1–2개, 권장 2개)

| 상품 | 옵션 | 수량 | 금액 |
|---|---|---|---|
| STS3215 서보 모터 | ST-3215-C018 (12V 1:345) | 12 | 504,000원 |
| 서보 드라이버 보드 | - | 2 | 78,000원 |
| DC 어댑터 | 12V 5A | 2 | 50,000원 |
| USB2.0 A to C 케이블 | - | 2 | 18,000원 |
| 합계 | | | 650,000원 |

보드·어댑터 2세트는 앞 6 / 뒤 6 전류 분산(측정 추정 합계 18–22 A, 어댑터 1개당 5 A)과 예비용. 전체 로봇 보행은 3S LiPo로 전환. 카메라는 보류(외부 기록용으로 추후). 이후 별도 구매: Raspberry Pi 5, IMU(BNO085), 5V 5A BEC, 3S 2200 mAh 20C+ 배터리와 충전기, XT60·퓨즈·스위치, 베어링·나사·필라멘트.

판매처 답변(2026-12-21, 브레인어스 메일): 서보에 연결 케이블·서보 혼·고정 나사 동봉. 서보 드라이버 보드는 Waveshare Bus Servo Adapter (A), **최대 5 A**. 12V 5A 어댑터를 보드에 직결 가능. 평일 13시 전 주문 당일 발송.

전원 계획: 보드 최대 5 A < 앞/뒤 각 추정 9–11 A이므로, 보드를 통한 서보 전원은 벤치·다리 단위 시험까지만 쓴다. 배터리 보행 단계에서는 3S LiPo → 퓨즈·스위치 → 배전 보드(또는 버스바)에서 다리별(서보 3개 체인)로 전원을 직접 주입하고, 드라이버 보드는 데이터(신호)와 공통 GND만 담당한다. 배전 부품과 배선 굵기는 전원 검토(G04b) 때 확정.

배선 원칙: 서보 ID 앞 1–6 / 뒤 7–12, 시뮬레이션 관절 순서와 매핑 표 일치, 두 버스는 같은 제어 주기에 sync write, 한쪽 버스 통신 손실 시 전체 정지, 배터리 1개에서 앞뒤로 분기, GND 공통.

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

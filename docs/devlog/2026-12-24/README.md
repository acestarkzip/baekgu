# 백구 1호기 개발일지 4 자료 (2026-12-23 저녁 \~ 12-24 15:00 KST)

개발일지 글을 쓸 때 쓰는 요약과 사진·영상 모음. 수치의 기준은 각 항목에 연결한 원래 기록이다.

**한 줄 요약:** 서보 12개의 무부하 시험을 마쳤고, 정책 #6은 새 물리 엔진(MuJoCo)에서도 걸었다. 관성을 바꾼 재학습은 모두 #6보다 나빴다. 로봇은 아직 조립 전이며, **실물 보행은 NOT_RUN**이다.

## 1. 실물 서보 (12-23 저녁, 혼·부하 없음)

- **개발:** 서보 가속도를 측정하고 설정하는 절차, 12개 걸음 추종 시험.
- **문제:** 최대 가속도(주소 85)를 254로 올려도 약 19.5 rad/s²에서 변하지 않았다. 걸음 추종 24번 중 16번은 느렸다 (8\~9 rad/s², 나머지 8번은 46\~48).
- **원인:** 85는 상한일 뿐이고, 실제 명령 가속도(주소 41)가 0이면 빨라지지 않는다. 느린 16번은 41번 쓰기가 빠진 것으로 판단했다.
- **개선:** 85와 41을 모두 254로 쓰고, 도구가 41번을 다시 읽어 확인하고 필요하면 다시 쓰게 했다.
- **전후:** ±10° 계단 시험은 19.5 → 30.5 rad/s². 기준 60에는 못 미쳐 **FAIL**. 걸음 추종은 재시험 12번이 모두 빨랐고, 마지막 확인 60번도 모두 43\~52 rad/s², 31\~35 °C였다.
- 12개 모두 85=254를 저장했고 전원을 껐다 켜도 남았다. 41은 0으로 돌아가므로 켤 때마다 써야 한다. 중심도 179.9\~180.0°로 다시 맞췄다.
- 서보 6개를 동시에 트롯으로 움직였을 때 최대 0.57 A. **부하, 발열, 통신 끊김 시험은 NOT_RUN.**

기록: [서보 도착과 측정](../../../experiments/servo-arrival/README.md), PR [103](https://github.com/acestarkzip/baekgu/pull/103), [104](https://github.com/acestarkzip/baekgu/pull/104), [107](https://github.com/acestarkzip/baekgu/pull/107)\~[111](https://github.com/acestarkzip/baekgu/pull/111), [113](https://github.com/acestarkzip/baekgu/pull/113), [114](https://github.com/acestarkzip/baekgu/pull/114), [116](https://github.com/acestarkzip/baekgu/pull/116)\~[118](https://github.com/acestarkzip/baekgu/pull/118)

## 2. 걷기 정책 (Isaac 시뮬레이션)

- **개발:** 회전자 관성 0.018 kg·m²를 넣어 재학습한 #6. 실측에 가까운 가속 30 rad/s²에서 전진 0.25 m/s, 전진 중 넘어짐 2번 (이전 #2는 408번).
- **문제:** 실제 서보의 관성을 아직 모르는데, #6은 이 값에 민감하다. 서보 쪽 가속 제한과 지연 40\~60 ms를 넣으면 관성 0.009\~0.018에서는 5\~12번, 0이나 0.028에서는 32\~191번 넘어졌다.
- **시도:** 관성을 무작위로 바꾸거나 고정해 다시 학습했다.

| 재학습 | 결과 |
|---|---|
| #7 (가속 40) | 실패. 회전 명령 0.80에 0.11\~0.15만 돎 |
| #8 (관성 무작위) | 실패. 관성 0.018에서 넘어짐 55번 (#6은 12번) |
| 관성 0.005 고정 | 실패. 자기 관성에서도 345번 넘어짐 |
| 관성 0.028 고정 | 실패. 0.028에서 209번 (#6은 70번, 목표 자르기 조건이 달라 완전히 같은 비교는 아님) |

- **결정:** #6을 유지하고, 관성만 바꾸는 재학습은 멈춘다. 다음은 추를 달아 서보 강성과 관성을 재는 것이다.

기록: [보행 기록](../../../experiments/gait-c018/README.md), PR [105](https://github.com/acestarkzip/baekgu/pull/105), [106](https://github.com/acestarkzip/baekgu/pull/106), [119](https://github.com/acestarkzip/baekgu/pull/119)\~[123](https://github.com/acestarkzip/baekgu/pull/123), [127](https://github.com/acestarkzip/baekgu/pull/127), [132](https://github.com/acestarkzip/baekgu/pull/132)

## 3. MuJoCo로 옮겨 보기 (CPU 시뮬레이션)

- **개발:** 백구 MuJoCo 모델. Isaac에서 학습한 #6을 그대로 옮겨 전진 0.23 m/s, 회전 0.63 rad/s로 걸었다.
- **문제와 원인 1:** 처음에는 96번 시험에서 124번 넘어졌다. 발을 6 mm 공으로 단순하게 만든 탓이었고, 발 모양을 고치자 7번이 됐다.
- **문제와 원인 2:** Ace가 창에서 튀며 넘어지는 현상을 발견했다. 감쇠를 거의 0(kv 0.39)으로 넣은 탓이었고, kv 2로 바꾸자 48번 시험에서 넘어짐이 120 → 15번이 됐다.
- **문제와 원인 3:** Ace가 명령이 없을 때 제자리걸음하며 도는 현상도 발견했다. 명령이 없으면 고정 자세를 유지하게 하자 회전이 2.96 → 0.00 °/s가 됐다. 시뮬레이션 창에만 넣었고 실물 실행기에는 아직 넣지 않았다.
- **서보 맞춤:** 실측 기록과의 오차가 2.51 → 0.45°로 줄었다. 지금 학습에 쓰는 강성 25 / 관성 0.018은 실측과 맞지 않는다.
- **mjlab 첫 학습 (우분투 노트북, 원래 기록에는 아직 없음):** 2000회를 약 24분에 마쳤다. 끝날 때 넘어짐은 없었지만 발을 4.3 mm만 들었다 (목표 30 mm). #6과의 비교는 15시 이후라 여기에 넣지 않았다.

기록: [MuJoCo 기록](../../../mujoco_sim/README.md), PR [129](https://github.com/acestarkzip/baekgu/pull/129)

## 4. 스마트서보의 강점 쓰기 (시뮬레이션과 브라우저 시험, 실물 NOT_RUN)

- **개발:** 서보 12개의 온도·전압·부하를 보여 주는 몸 상태 화면, 45 °C에서 천천히 걷고 55 °C에서 앉는 자기 보호, 관절 걸림 감지.
- **전후:** 정상 걸음 60번에서 잘못 멈춘 적은 없었고, 걸림은 20번 중 1번 → 14번 알아챘다. 6번은 아직 놓친다.

기록: [원본 Yertle과의 차이](../../YERTLE_VS_BAEKGU.md), PR [125](https://github.com/acestarkzip/baekgu/pull/125)

## 5. 다리 설계 (계산만, 출력 보류)

- Ace가 원본 Yertle 설계를 최대한 유지하기로 정했다.
- L 후보는 링크 하나가 힘을 다 받으면 9.612 MPa로 기준 10 MPa를 겨우 만족한다. 다음 후보는 3 mm 6061 알루미늄 크랭크이며, 굽힘·응력 집중·피로는 아직 계산하지 않았다.

기록: [D2 다리 설계](../../../hardware/d2/README.md), PR [124](https://github.com/acestarkzip/baekgu/pull/124)

## 사진과 영상

Ace가 찍은 화면에서 필요한 부분만 잘랐다. 영상은 소리를 뺐다. 실물 서보나 로봇을 카메라로 찍은 사진은 이 기간에 없다 (NOT_CAPTURED).

| 파일 | 구분 | 설명 |
|---|---|---|
| [01](media/01_servo_accel85_write_read_fail.png) | 실물 서보 | 2번 서보의 최대 가속도를 150 → 254로 쓴 직후 읽기에 실패한 화면. 나중에 다시 읽으니 254였다 |
| [02](media/02_servo_step10_cmd0.png) | 실물 서보 | 상한만 254로 올린 ±10° 시험. 약 19.5 rad/s²로 전과 같다 |
| [03](media/03_servo_step10_cmd254.png) | 실물 서보 | 명령 가속도도 254로 쓴 같은 시험. 약 30.5 rad/s²로 빨라졌다 |
| [04](media/04_servo_accel85_write_11.png) | 실물 서보 | 나머지 11개에 254를 쓰는 화면. 1번은 직후 읽기에 한 번 실패했다 |
| [05](media/05_servo_accel85_all12_254.png) | 실물 서보 | 12개 모두 254로 읽힌 화면 |
| [06 영상](media/06_mujoco_policy6_phone_drive.mp4) · [정지 화면](media/06_still.jpg) | 시뮬레이션 | 휴대폰용 조종 화면으로 #6을 전진·후진·좌우 회전·정지시키는 39초 영상 |
| [07 영상](media/07_mujoco_policy6_low_damping_bounce.mp4) · [정지 화면](media/07_still.jpg) | 시뮬레이션 | 감쇠가 거의 0일 때 튀며 넘어지는 14초 영상. 실제 서보가 이렇다는 증거는 아니다 |
| [08 영상](media/08_mujoco_policy6_idle_drift.mp4) · [정지 화면](media/08_still.jpg) | 시뮬레이션 | 고치기 전, 명령 없이 제자리걸음하며 도는 10초 영상 |
| [09](media/09_mujoco_heat_cool_stand.jpg) | 시뮬레이션 | 가짜 무릎 온도 60 °C로 멈춤 → 식은 뒤 대기 → 다시 일어섬 |
| [10](media/10_mujoco_walk_jam_stop.jpg) | 시뮬레이션 | 걷다가 오른쪽 뒤 허벅지 걸림을 알아채고 앉은 뒤 힘을 끊음. 화살표는 MuJoCo의 관절 축 표시다 |
| [11](media/11_mujoco_viewer_stand.jpg) | 시뮬레이션 | MuJoCo 창에 처음 띄운 백구 |
| [12](media/12_mujoco_viewer_leg_lift.jpg) | 시뮬레이션 | 슬라이더로 왼쪽 앞다리를 들고 세 다리로 선 백구 |

이미 저장소에 있는 자료: [#6 MuJoCo 걸음](../../media/baekgu-mujoco-policy6.webp), [몸 상태 화면](../../../robot/deploy/phone/media/body_screen_2026-12-24.jpg), [저속 걸음 화면](../../../experiments/low-speed-gait/media/crawl_gui_2026-12-24.jpg)

## 올리지 않은 것

자르지 않은 원본 화면, 서보 원시 로그, 정책 파일은 공개하지 않았다.

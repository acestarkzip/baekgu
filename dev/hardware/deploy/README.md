# 실물 배포 연결부 / Deploy bridge (2026-12-22)

학생 정책을 실물 백구에서 돌리기 위한 소프트웨어 연결부. **하드웨어에 아무 명령도 보내지 않는다** (직렬 포트를 열지 않음). 서보 쓰기 루프는 영점·방향 실측과 사용자 승인 뒤에 따로 추가한다.

| 파일 | 역할 | 실행 위치 |
|---|---|---|
| [export_policy.py](export_policy.py) | 학생 체크포인트를 `policy.npz`(가중치) + `policy.json`(입력 순서, 관절 순서, 기본 자세, 행동 크기, 트롯 시계) + `parity.npz`(시뮬레이션 입력·출력 기록)로 내보냄 | Isaac Lab 노트북 |
| [policy_runtime.py](policy_runtime.py) | numpy만으로 관측 구성, MLP, 잔차 트롯 목표 계산 (torch·Isaac 불필요) | 로봇 제어 컴퓨터 |
| [servo_map.py](servo_map.py) | 관절 각도 ↔ 엔코더 카운트. 무릎은 D2 링크 표로 변환·역변환. 영점 지그 보정값이 비어 있으면 거부 | 로봇 제어 컴퓨터 |
| [dry_run.py](dry_run.py) | `parity`: 시뮬레이션과 numpy 결과 비교. `range`: 모든 목표를 카운트로 바꿔 링크 표·카운트 범위 확인 | 어디서나 |
| [supervisor.py](supervisor.py) | 보행 루프 안전 감시: RUN / STAND(휴대폰 신호 끊김, 명령 0으로 제자리 서기) / STOP(래치, 토크 OFF: 서보 통신·온도·전압·부하, 기울기 0.6 rad, 관절 추종 오차 0.5 rad 0.3 s, 루프 지연, 휴대폰 정지 버튼, 잘못된 입력: 관절 값이 12개가 아님·NaN/inf·0.1 s보다 오래된 센서 값). 휴대폰 명령이 잘못되면 STAND. 명령은 첫 시연 범위(vx -0.2~0.3, vy ±0.15, wz ±0.8)로 제한, 가속 제한 | 로봇 제어 컴퓨터 |
| [phone/](phone/) | 휴대폰 조종: `phone_server.py`(표준 라이브러리만, 같은 Wi-Fi, URL 토큰)가 조종 화면을 띄우고 최신 명령을 보관. 조이스틱(전후·좌우), 회전 슬라이더, 정지 버튼(래치). 50 ms마다 전송, 손 떼면 0, 화면을 내리면 전송 중단 → 감시기가 제자리 서기. 시험 6개 | 로봇 제어 컴퓨터 + 휴대폰 |
| [test_deploy.py](test_deploy.py), [test_supervisor.py](test_supervisor.py) | 오프라인 시험 11개 + 11개 | 어디서나 |

```
# 노트북 (repo 루트)
$LAB/isaaclab.sh -p dev/hardware/deploy/export_policy.py --headless --checkpoint <distill run>/model_299.pt --out /tmp/baekgu_policy
python3 dev/hardware/deploy/dry_run.py parity --policy /tmp/baekgu_policy
python3 dev/hardware/deploy/dry_run.py range --policy /tmp/baekgu_policy --fake-cal
```

변환식은 [servo_zero_definition.md](../../tests/gait-c018/linkage/step_c/servo_zero_definition.md)를 따른다 (지그 자세 기준 보정, 다리마다 부호 실측, 거울 대칭 가정 안 함). 보정 CSV 형식은 [servo_calibration_template.csv](../../tests/gait-c018/linkage/step_c/servo_calibration_template.csv).

## 기록

1. 무엇을: 정책 내보내기, numpy 실행기, 관절↔서보 카운트 변환(D2 링크), 하드웨어 없는 검사 도구.
2. 문제: 정책은 Isaac Lab 안에서만 돌고, 출력은 관절 각도라서 서보 명령(엔코더 카운트, 무릎은 링크 거침)으로 바로 쓸 수 없다. Yertle의 [learning/deploy.py](../../../learning/deploy.py)는 PyBullet 48차원 관측·PWM 서보용이라 그대로 못 쓴다.
3. 원인: BAEKGU 정책 입력에 트롯 위상이 있고, 행동이 잔차 트롯(기본 자세 + 기준 궤적 + 제한된 잔차)이며, 무릎 서보가 링크로 무릎을 돌린다 (확인).
4. 개선: 시뮬레이션 함수(관측, `ResidualTrotAction`, `_ref_offsets`)를 numpy로 옮기고, 입력 순서·관절 순서는 내보낸 `policy.json`에서 읽어 맞춤. `parity.npz`로 시뮬레이션과 같은 값을 내는지 검사.
5. 결과: 오프라인 시험 11개 통과 (가짜 정책·가짜 보정 사용; 기준 궤적, 관측 배치, 클립, D2 왕복 변환 오차 < 0.006 rad, 빈 보정·표 밖 자세·카운트 범위 초과 거부). 실제 학생 정책 parity: 이 기록 작성 때는 NOT_RUN, 이후 **PARITY_OK** (바로 아래 기록). 실물 시험: NOT_RUN.

### 실제 학생 정책 일치 검사 (2026-12-22 오후, 노트북)

1. 무엇을: `yertle_flat_distill/2026-12-22_05-56-13/model_299.pt` 내보내기 + `dry_run.py parity` (5개 명령 × 150 스텝).
2. 문제: 관측(차이 1.7e-6)과 신경망 출력(3.4e-7)은 일치, 최종 관절 목표만 불일치 (처음 0.35 rad, 수정 1차 후 0.32 rad).
3. 원인 (확인, 역산 + Isaac Lab v2.3.2 `JointAction.process_actions` 소스): (a) 시뮬레이션 행동 항의 기준 자세(offset)가 0. 관측 기준인 관절 기본 자세(허벅지 0.35, 무릎 -0.52)와 다름 (export가 `OFFSETS action [0...]` 출력; 왜 0인지는 미확인). (b) Isaac Lab이 잔차를 더한 직후 한 번 클립하고, `ResidualTrotAction`이 기준 트롯을 더한 뒤 다시 클립함. 무릎 클립 상한이 -0.29 rad라서 offset 0 + 잔차(±0.25)는 항상 -0.29로 잘림 → **시뮬레이션에서 무릎 잔차는 효과가 없고, 무릎 목표 = -0.29 - 들기 궤적**.
4. 개선: export가 행동 항 offset을 기록(PR 40), numpy 실행기가 두 번 클립(이번 PR). 시뮬레이션 동작을 그대로 재현하는 것이 목적이라 실행기는 이 특성을 따라감.
5. 결과: 추종 오차 중앙값 0.072, p99 0.295, 최대 0.365 rad (감시기 0.5 rad 기준 내). 범위 검사 750개 목표 거부 0 (가짜 보정). 정지 자세 실측(시뮬레이션): 허벅지 1~15°, 무릎 -17~-19° (거의 편 다리), 앞다리 허벅지 잔차 53~55% 포화. 설계 자세(0.35/-0.52)는 실제로 쓰이지 않았음. 일치 재검사 **PARITY_OK** (노트북, 750 스텝): 관측 1.69e-06, 신경망 출력 3.42e-07, 관절 목표 6.34e-07 rad. 이 정책 파일(`/tmp/baekgu_policy`, 공개 안 함)은 편 다리 자세 정책이다. 이후 설계 자세로 재학습한 현재 후보(`2026-12-22_09-10-18`)도 PARITY_OK (6.79e-07 rad, [기록](../../tests/gait-c018/README.md#설계-자세-재학습-2-2026-12-23-아침)).

### 안전 감시기 입력 검증 (2026-12-22, 오프라인 시험만)

1. 무엇을: `Supervisor.step()`과 `sts_bus/safety.py`의 입력 검증.
2. 문제: 관절 값·목표·기울기·온도·부하·루프 시간이 NaN이거나 관절 배열이 3개뿐이어도 60 스텝 내내 RUN. 휴대폰 명령이 NaN이면 **최대 후진·옆걸음·회전 명령(-0.2, -0.15, -0.8)** 으로 바뀜 (휴대폰 서버가 NaN을 거부하므로 그 경로로는 들어오지 않음).
3. 원인 (확인, 수정 전 코드 실행): NaN 비교는 항상 거짓이고 `max(lo, nan)`은 `lo`를 돌려줌. `zip`은 짧은 쪽에 맞춰 조용히 자름. 센서 값의 시각은 받지 않았음.
4. 개선: 관절 값 정확히 12개, 모든 입력 유한값, 센서 값 0.1 s 이내가 아니면 즉시 STOP(래치). 휴대폰 명령·시각이 잘못되면 STAND. `sensor_time`은 필수 인자라 서보 루프를 만들 때 빠뜨릴 수 없음 (q·IMU·서보 상태 중 가장 오래된 읽기 시각을 넣음).
5. 결과: 같은 입력이 모두 STOP 또는 STAND. 감시기 시험 6 → 11개, `safety.py` 시험 5 → 6개 통과. `phone/sim_teleop.py`는 인자만 맞췄고 Isaac 실행은 NOT_RUN. 0.1 s는 예비값. 실물 NOT_RUN. 서보 전원을 끊는 비상정지 회로는 이 수정에 포함되지 않음.

영점·부호 기록: [sts_bus/capture_zero.py](../sts_bus/capture_zero.py) (토크 OFF, 읽기만)가 `servo_map.py`용 보정 CSV를 만든다.

### 휴대폰으로 시뮬레이션 조종 (2026-12-22, 화면 녹화에서 발췌)

![휴대폰 조종 시뮬레이션](phone/media/sim_teleop_2026-12-22.gif)

왼쪽 Isaac Sim, 오른쪽 휴대폰 조종 화면(같은 노트북에서 브라우저로 연 phone_server 페이지). 14초 발췌: 조이스틱 전진 0.29 m/s → 회전. 원본 88초 녹화, 8 fps로 줄임.

![전진, 옆걸음, 회전, 정지 버튼](phone/media/sim_teleop_states_2026-12-22.jpg)

전진 0.29 m/s / 옆걸음 0.15 m/s / 회전 0.80 rad/s / 정지 버튼(래치, "휴대폰 정지 버튼").

주의: 화면 속 정책은 `yertle_flat_distill/2026-12-22_02-44-43` (실물 오차 학습 학생). 이후 이 정책이 몸통 이동 속도를 입력으로 보고 있었고(학습 설정 오류) 거의 편 다리 자세였음이 밝혀졌다 ([정정](../../tests/gait-c018/README.md), 위 "실제 학생 정책 일치 검사"). 휴대폰 → 감시기 → 정책 경로가 동작한다는 근거로만 쓰고, 실물용 정책의 보행 근거로 쓰지 않는다. 시뮬레이션 결과이며 실물 아님.

남은 것: IMU 입력(각속도, 중력 방향), 서보 읽기/쓰기 루프(승인 후). 휴대폰 화면은 `python3 phone/phone_server.py`로 지금도 열어 볼 수 있다 (명령만 출력, 로봇 연결 없음). [phone/sim_teleop.py](phone/sim_teleop.py)는 같은 경로(휴대폰 → 감시기 → 정책)로 Isaac Lab GUI의 학생 정책을 조종한다 (시뮬레이션에서만 STOP 3초 뒤 자동 리셋). 2026-12-22 노트북 실행 확인: 실물 오차 학습 학생 정책으로 전진·옆걸음·회전·정지 버튼(래치, "휴대폰 정지 버튼" 표시) 동작, 6초 간격 프레임에서는 감시기의 기울기·추종 오차 정지가 보이지 않음 (화면 녹화 88초, 수치 로그 NOT_CAPTURED). 감시기 문턱값(기울기, 추종 오차)은 예비값: `dry_run.py parity`가 시뮬레이션 추종 오차를 출력하니 그 값으로 확인 후 조정.

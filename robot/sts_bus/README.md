# STS3215 두 버스 도구 (2026-12-21 작성, 2026-12-22 실물 무부하 사용)

BAEKGU 서보 12개를 앞 버스(ID 1\~6)와 뒤 버스(ID 7\~12)로 나눠 쓰기 위한 도구. 서보 도착 전에 작성했고, 2026-12-22에 실물 12개로 `setid`, `check`, `monitor`, `center`, `sts_char.py`(speed, step), `max_accel.py`를 무부하로 썼다 ([기록](../../experiments/servo-arrival/README.md)). 통신 끊김 정지, `hold`(C3, C4), `capture_zero.py`는 실물 NOT_RUN.

| 파일 | 내용 |
|---|---|
| [joints.py](joints.py) | ID와 관절 이름 매핑 (URDF 이름과 동일) |
| [safety.py](safety.py) | 안전 규칙: 3회 연속 무응답(버스 끊김 포함), 60°C 이상 0.5초, 10.5~12.8V 밖(벤치 도구는 즉시, 보행 감시기는 0.5초 지속), 9.0~13.5V 밖은 항상 즉시, 부하 80% 이상 1.5초 지속 → 정지 사유와 종류 반환. 서보 전체를 매번 검사해 가장 심각한 것을 먼저 알림 |
| [test_safety.py](test_safety.py) | 안전 규칙 단위시험 (`python3 test_safety.py`, 하드웨어 불필요) |
| [baekgu_bus.py](baekgu_bus.py) | `setid` / `check` / `monitor` / `center` / `prepare` ([시작 점검](#시작-점검-prepare-2026-12-23)). 움직이는 명령 없음 (`center`는 offset만 기록, 축 안 돎), 정지 시 두 버스 모두 토크 OFF |
| [sts_char.py](sts_char.py) | 특성 측정 기록기 (서보 1개): `log` (토크 OFF) / `speed` (C1) / `step` (C2) / `track` (목표값 파일을 50 Hz로 재생) / `hold` (C3, C4). 위치·속도·부하·전압·온도·전류를 한 번의 블록 읽기로 최대한 빠르게 CSV 저장, 요약 출력. 움직이거나 버티는 모드는 yes 확인, 종료·Ctrl+C·안전 정지 시 토크 OFF |
| [bus_bench.py](bus_bench.py) | 보드 하나의 6개: `timing` (움직임 없음, 개별 읽기 / sync read / sync write+read 사이클 시간), `multi` (6개 동시 트롯 50 Hz, 전압·전류·버스 시간 기록, 안전 정지 시 6개 토크 OFF). 시험: [test_bus_bench.py](test_bus_bench.py). 실물 2026-12-23 ([기록](../../experiments/servo-arrival/README.md)) |
| [max_accel.py](max_accel.py) | 최대 가속도(주소 85) 읽기·쓰기, 서보 1개, yes 확인, 토크 OFF. 시험: [test_max_accel.py](test_max_accel.py) |
| [test_prepare.py](test_prepare.py) | 가짜 SDK로 시작 점검 확인 (쓰기 누락, 85가 공장값, 무응답, EEPROM·토크 ON·목표 위치를 쓰지 않음) |
| [test_sts_char.py](test_sts_char.py) | 가짜 SDK(1차 지연 + 속도 상한 서보)로 분석 함수와 안전 정지 확인 (`python3 test_sts_char.py`) |

설치: `pip install feetech-servo-sdk`. 보드는 USB로 연결하면 보통 `/dev/ttyACM0`, `/dev/ttyACM1`. 권한 오류 시 `sudo usermod -aG dialout $USER` 후 재로그인.

## 서보 도착 첫날 절차 (각 단계 Ace 확인 후 진행)

1. 혼에 아무것도 달지 않은 서보 **1개만** 보드에 연결, 12V 어댑터 연결.
2. `python3 baekgu_bus.py setid --port /dev/ttyACM0 --new-id 1` → yes. 서보에 ID 라벨 붙이기.
3. 1\~2를 12개 반복 (1\~6은 앞, 7\~12는 뒤). 매핑은 joints.py.
4. 앞 6개를 한 보드에, 뒤 6개를 다른 보드에 데이지체인 연결.
5. `python3 baekgu_bus.py check --front /dev/ttyACM0 --rear /dev/ttyACM1` → 누락/예상 밖 ID 없어야 함.
6. `python3 baekgu_bus.py monitor --seconds 60` → 손으로 혼을 돌리며 각도 변화, 온도, 전압 확인. 보드 USB 하나를 뽑아 "통신 끊김" 안전 정지가 뜨는지 확인.
7. **혼을 끼우기 전에** 가운데 맞추기: `python3 baekgu_bus.py center --port <앞 보드>` → yes, 뒤 보드도 같게 (`--ids 2`로 1개만도 가능). 지금 축 위치가 2048 (180°)로 읽히도록 서보 EEPROM의 offset을 기록하고, 축은 돌지 않는다. 다시 읽어 2048±3이면 OK. 이후 전원을 껐다 켜고 `check`에서 180° 근처인지 확인 (2026-12-22 12개 모두 유지). 영점 기록(capture_zero)은 이 뒤에 한다.
8. 단일 서보 무부하 동작과 발열은 [sts_test.py](../../experiments/servo-c018/sts_test.py) `move`로 (토크 20%, ±10°).

## 특성 측정 (도착 점검 후, 단계마다 Ace 승인)

계획과 합격 기준은 [servo-arrival](../../experiments/servo-arrival/README.md) 2절. 처음에는 서보 1개, 혼에 아무것도 달지 않고 시작한다.

```
python3 sts_char.py log   --id 3 --seconds 10                        # 기록기 확인, 손으로 혼 돌리기
python3 sts_char.py speed --id 3 --degrees 60 --cycles 3 --torque-limit 1000   # C1 무부하 속도
python3 sts_char.py step  --id 3 --degrees 10 --cycles 3 --torque-limit 1000   # C2 계단 응답 (30도도)
python3 sts_char.py track --id 2 --file ../../experiments/low-speed-gait/bench_target_crawl.csv --column thigh_deg --torque-limit 1000 --accel 254   # 걸음 목표 추종 (무부하)
python3 sts_char.py hold  --id 3 --seconds 30  --torque-limit 1000 --label C3_500g   # C3, 100 mm 팔 + 추
python3 sts_char.py hold  --id 3 --seconds 600 --torque-limit 1000 --label C4_knee   # C4 발열 10분
```

안전 정지: 온도 60 °C 이상이 `--temp-hold-s`(기본 0.5초; 움직일 때 튀는 값은 1~3샘플, 약 1 ms) 동안 모든 샘플에서 이어질 때 (한 번 튄 값은 횟수만 출력), 전압 10.5~12.8 V 밖, 부하 80 %(`--max-load`)가 1.5초 이어질 때, 3회 연속 읽기 실패, 위치가 시작점 ±(각도 + 10°) 밖 (`log` 제외). `track`은 파일을 먼저 검사해 ±45° 초과, 한 번에 8° 초과로 뛰는 값, 시작 위치에서 시작하거나 끝나지 않는 파일을 거부하고, 안전 정지 뒤에는 목표를 더 보내지 않는다 (실물 NOT_RUN). 토크를 켜기 전에 41(가속)을 쓰고 다시 읽어, 요청한 값이 아니면 시작하지 않는다. `--accel` 기본값 0은 최대가 아니다 (약 20 rad/s²). 최대는 254. CSV와 같은 이름의 `.json`에 실행 설정과 읽은 41·85 값이 남고, 둘 다 `sts_char_logs/`에 저장된다. 요약의 속도는 위치 미분(10 ms 창) 기준이고, 순간 최대보다 95% 값(`vel_p95_rad_s`)을 대표값으로 쓴다.

기록: 각 단계 결과(ID, 전압, 온도, 이상 유무)를 experiments/ 아래 날짜별로 남긴다. 결과 없이 PASS로 적지 않는다.

## 시작 점검 (prepare, 2026-12-23)

1. **무엇을**: 출발 전에 12개 모두의 41(가속), 48(토크 상한)을 토크 OFF 상태에서 쓰고, 41·48·85를 다시 읽어 하나라도 다르면 "출발 금지". 보행 루프도 `prepare_servos()`를 그대로 부르고, 걷는 중 값이 바뀌면 감시기의 `config_fault`로 앉는다.
2. **문제**: 첫 추종 측정에서 24번 중 16번이 공장값 수준(8\~9 rad/s²)으로 느렸음 ([기록](../../experiments/servo-arrival/README.md#걸음-따라가기-12개-2026-12-23-20042007-kst-맥북-혼-없음-85--254)). `sts_char.py`는 41이 바뀌지 않아도 출력만 하고 계속했음. 서보 하나만 느려도 시뮬레이션에서 네박자 걸음이 넘어질 수 있음 ([계산](../../experiments/low-speed-gait/README.md)).
3. **원인**: 확인된 것은 "다시 읽고 다시 쓴 뒤로는 모두 빠름". 41 쓰기 누락과, 85 = 254가 전원 재시작이나 시간이 지난 뒤에야 반영된 것이 구분되지 않음. 41이 0이면 약 20 rad/s²였는데 느린 갈래는 8\~9라서, 41이 그냥 0으로 남았다는 설명과는 맞지 않음.
4. **개선**: `prepare`와 `sts_char.py`의 시작 거부. 읽은 값은 `sts_char_logs/`에 남김.
5. **전후** (실물, 2026-12-23 21:29 KST, 맥북, 두 보드, 토크 OFF, 전원 재시작 뒤): 쓰기 전 12개 모두 41 = 0, 85 = 254, 48 = 1000 → "출발 금지". `prepare` 뒤 12개 모두 41 = 254 → "출발 가능". 확인된 것: 85 = 254는 전원을 꺼도 12개 모두 유지되고, 41은 0으로 돌아간다. 몇 번 써야 들어갔는지는 NOT_CAPTURED (그때 도구가 세지 않음, 이제 `쓰기 N회`로 출력).
   느려졌던 원인은 아직 미확인. 12개 모두 이 상태에서 시작하므로 41 = 0(약 20 rad/s²)만으로는 8~9 rad/s²가 설명되지 않고, 85를 254로 쓴 직후 전원을 껐다 켜기 전에 측정한 것이 유력한 후보 (가설). 출발 전 점검이 두 경우를 모두 막으므로 진행을 막는 문제는 아니다.

원인을 가르는 순서 (움직임 없음, 토크 OFF): 전원을 껐다 켠다 → `--read-only` → `prepare` → 다시 `--read-only`. 첫 읽기에서 85가 254가 아니면 85 쪽, 85 = 254인데 `prepare` 쓰기 로그가 2회 이상이면 41 쓰기 쪽이다.

```
python3 baekgu_bus.py prepare --front /dev/ttyACM0 --rear /dev/ttyACM1 --read-only
python3 baekgu_bus.py prepare --front /dev/ttyACM0 --rear /dev/ttyACM1                       # 41 = 254, 48 = 400 (힘 40 %, 2027-01-01부터 기본값)
python3 baekgu_bus.py prepare --front /dev/ttyACM0 --rear /dev/ttyACM1 --torque-limit 1000   # 힘 제한 없음. 1호기 부품은 40 %로 계산했으므로 쓰지 않는다
```

41과 48은 RAM이라 전원이 꺼지거나 전압이 꺼지면 돌아간다. 48을 낮추면 서보가 부품에 주는 힘도 줄지만, 토크 상한과 실제 N·m의 관계는 측정 전이다 (C3).

## 가운데 맞추기 (baekgu_bus.py center, 2026-12-22)

- 왜: 2026-12-22 `check`에서 대부분 서보가 0°/360° 경계 근처 (예: 0.3°, 335.0°, 359.6°). 이대로 조립하면 관절이 움직일 때 위치 값이 0↔4095로 넘어가 각도가 튄다.
- 방법: Feetech/Waveshare SCServo 라이브러리의 `SMS_STS::CalibrationOfs(ID)`가 하는 것과 같이 주소 40(토크 켜기)에 128을 쓴다 ([waveshare/Servo-Driver-with-ESP32 SMS_STS.cpp](https://github.com/waveshare/Servo-Driver-with-ESP32/blob/main/SCServo/SMS_STS.cpp)). 서보가 offset(주소 31~32)을 저장해 현재 위치가 2048로 읽힌다. 축을 180°까지 실제로 돌리는 방식보다 안전해서 이쪽을 골랐다 (움직임 없음, 혼이 없을 때는 축 방향이 아무 의미 없음).
- 안전장치: 실행 전 yes, 128을 쓰는 동안 혹시 토크가 켜질 경우에 대비해 토크 상한 5 %와 목표 = 현재 위치, 직후 목표 2048과 토크 OFF, 다시 읽어 확인.
- 시험: `python3 test_center.py` (가짜 서보, 취소 시 기록 없음, 1개/전체, 다른 포트 ID 거부, 재실행). 실물: 2026-12-22 12개 완료, 전원 재시작 후 179.9\~180.0° 유지 ([기록](../../experiments/servo-arrival/README.md)).

## 영점 보정 기록 (capture_zero.py, 2026-12-22)

토크 OFF, 읽기만 한다. 다리를 영점 지그에 고정하고 `zero`로 12개 엔코더 값을 2초간 읽어 흔들림(4 counts 이내)을 확인한 뒤 저장. `sign`은 손으로 관절을 + 방향으로 조금 움직여 부호를 기록 (기어 서보를 손으로 돌려도 되는지 공급사 안내 확인, 천천히 작은 각도). 결과 CSV는 [deploy/unit1.py](../deploy/unit1.py)가 그대로 읽는다. 흔들린 관절은 값을 지우고 다시 하라고 알려 준다.

영점 자세는 다리마다 다르다. 1호기(`--robot unit1`, 기본)는 어깨 0, 허벅지 0.5179, 무릎 -1.0634 rad로 CAD 조립 자세와 같다. D2 다리(`--robot d2`)는 0, 0.35, -0.52 rad이며, **1호기를 이 자세로 억지로 맞추면 안 된다** (무릎 멈춤턱에 먼저 걸린다). 1호기용 지그는 아직 설계하지 않았다.

```
python3 capture_zero.py zero --front /dev/ttyACM0 --rear /dev/ttyACM1 --out calibration.csv
python3 capture_zero.py sign --front /dev/ttyACM0 --rear /dev/ttyACM1 --out calibration.csv
python3 capture_zero.py show --out calibration.csv
```
시험: `python3 test_capture_zero.py` (가짜 읽기, 4개 통과). 실물: NOT_RUN.

## 강성 측정 (stiffness.py, 2026-12-24)

혼에 단 팔에 아는 무게를 차례로 달고 처지는 각도로 서보 강성 kp를 잰다. 서보가 움직이는 실물 시험이라 **NOT_RUN**이고, Ace의 승인 뒤에만 한다. 가짜 SDK 시험은 `python3 test_stiffness.py`. 준비물, 안전 조건, 명령과 한계는 [stiffness.py](stiffness.py) 맨 위 설명에 있다.

# STS3215 두 버스 도구 (2026-12-21, 실물 NOT_RUN)

BAEKGU 서보 12개를 앞 버스(ID 1\~6)와 뒤 버스(ID 7\~12)로 나눠 쓰기 위한 도구. 서보 도착 전 작성, 가짜 SDK와 단위시험으로만 확인했다.

| 파일 | 내용 |
|---|---|
| [joints.py](joints.py) | ID와 관절 이름 매핑 (URDF 이름과 동일) |
| [safety.py](safety.py) | 안전 규칙: 3회 연속 무응답(버스 끊김 포함), 60°C 이상, 10.5~12.8V 밖, 부하 80% 이상 2초 지속 → 정지 사유 반환 |
| [test_safety.py](test_safety.py) | 안전 규칙 단위시험 (`python3 test_safety.py`, 하드웨어 불필요) |
| [baekgu_bus.py](baekgu_bus.py) | `setid` / `check` / `monitor`. 움직이는 명령 없음, 정지 시 두 버스 모두 토크 OFF |
| [sts_char.py](sts_char.py) | 특성 측정 기록기 (서보 1개): `log` (토크 OFF) / `speed` (C1) / `step` (C2) / `hold` (C3, C4). 위치·속도·부하·전압·온도·전류를 한 번의 블록 읽기로 최대한 빠르게 CSV 저장, 요약 출력. 움직이거나 버티는 모드는 yes 확인, 종료·Ctrl+C·안전 정지 시 토크 OFF |
| [test_sts_char.py](test_sts_char.py) | 가짜 SDK(1차 지연 + 속도 상한 서보)로 분석 함수와 안전 정지 확인 (`python3 test_sts_char.py`) |

설치: `pip install feetech-servo-sdk`. 보드는 USB로 연결하면 보통 `/dev/ttyACM0`, `/dev/ttyACM1`. 권한 오류 시 `sudo usermod -aG dialout $USER` 후 재로그인.

## 서보 도착 첫날 절차 (각 단계 Ace 확인 후 진행)

1. 혼에 아무것도 달지 않은 서보 **1개만** 보드에 연결, 12V 어댑터 연결.
2. `python3 baekgu_bus.py setid --port /dev/ttyACM0 --new-id 1` → yes. 서보에 ID 라벨 붙이기.
3. 1\~2를 12개 반복 (1\~6은 앞, 7\~12는 뒤). 매핑은 joints.py.
4. 앞 6개를 한 보드에, 뒤 6개를 다른 보드에 데이지체인 연결.
5. `python3 baekgu_bus.py check --front /dev/ttyACM0 --rear /dev/ttyACM1` → 누락/예상 밖 ID 없어야 함.
6. `python3 baekgu_bus.py monitor --seconds 60` → 손으로 혼을 돌리며 각도 변화, 온도, 전압 확인. 보드 USB 하나를 뽑아 "통신 끊김" 안전 정지가 뜨는지 확인.
7. 단일 서보 무부하 동작과 발열은 [sts_test.py](../../tests/servo-c018/sts_test.py) `move`로 (토크 20%, ±10°).

## 특성 측정 (도착 점검 후, 단계마다 Ace 승인)

계획과 합격 기준은 [servo-arrival](../../tests/servo-arrival/README.md) 2절. 처음에는 서보 1개, 혼에 아무것도 달지 않고 시작한다.

```
python3 sts_char.py log   --id 3 --seconds 10                        # 기록기 확인, 손으로 혼 돌리기
python3 sts_char.py speed --id 3 --degrees 60 --cycles 3 --torque-limit 1000   # C1 무부하 속도
python3 sts_char.py step  --id 3 --degrees 10 --cycles 3 --torque-limit 1000   # C2 계단 응답 (30도도)
python3 sts_char.py hold  --id 3 --seconds 30  --torque-limit 1000 --label C3_500g   # C3, 100 mm 팔 + 추
python3 sts_char.py hold  --id 3 --seconds 600 --torque-limit 1000 --label C4_knee   # C4 발열 10분
```

안전 정지: 온도 60 °C 이상이 `--temp-hold-s`(기본 0.5초; 움직일 때 튀는 값은 1~3샘플, 약 1 ms) 동안 모든 샘플에서 이어질 때 (한 번 튄 값은 횟수만 출력), 전압 10.5~12.8 V 밖, 3회 연속 읽기 실패, 위치가 시작점 ±(각도 + 10°) 밖 (`log` 제외). CSV는 `sts_char_logs/`에 저장된다. 요약의 속도는 위치 미분(10 ms 창) 기준이고, 순간 최대보다 95% 값(`vel_p95_rad_s`)을 대표값으로 쓴다.

기록: 각 단계 결과(ID, 전압, 온도, 이상 유무)를 dev/tests/ 아래 날짜별로 남긴다. 결과 없이 PASS로 적지 않는다.

## 영점 보정 기록 (capture_zero.py, 2026-12-22)

토크 OFF, 읽기만 한다. 다리를 영점 지그(어깨 0, 허벅지 0.35, 무릎 -0.52 rad)에 고정하고 `zero`로 12개 엔코더 값을 2초간 읽어 흔들림(4 counts 이내)을 확인한 뒤 저장. `sign`은 손으로 관절을 + 방향으로 조금 움직여 부호를 기록 (기어 서보를 손으로 돌려도 되는지 공급사 안내 확인, 천천히 작은 각도). 결과 CSV는 [deploy/servo_map.py](../deploy/servo_map.py)가 그대로 읽는다. 흔들린 관절은 값을 지우고 다시 하라고 알려 준다.

```
python3 capture_zero.py zero --front /dev/ttyACM0 --rear /dev/ttyACM1 --out calibration.csv
python3 capture_zero.py sign --front /dev/ttyACM0 --rear /dev/ttyACM1 --out calibration.csv
python3 capture_zero.py show --out calibration.csv
```
시험: `python3 test_capture_zero.py` (가짜 읽기, 4개 통과). 실물: NOT_RUN.


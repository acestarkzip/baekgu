# STS3215 두 버스 도구 (2026-12-21, 실물 NOT_RUN)

BAEKGU 서보 12개를 앞 버스(ID 1~6)와 뒤 버스(ID 7~12)로 나눠 쓰기 위한 도구. 서보 도착 전 작성, 가짜 SDK와 단위시험으로만 확인했다.

| 파일 | 내용 |
|---|---|
| [joints.py](joints.py) | ID와 관절 이름 매핑 (URDF 이름과 동일) |
| [safety.py](safety.py) | 안전 규칙: 3회 연속 무응답(버스 끊김 포함), 60°C 이상, 10.5~12.8V 밖, 부하 80% 이상 2초 지속 → 정지 사유 반환 |
| [test_safety.py](test_safety.py) | 안전 규칙 단위시험 (`python3 test_safety.py`, 하드웨어 불필요) |
| [baekgu_bus.py](baekgu_bus.py) | `setid` / `check` / `monitor`. 움직이는 명령 없음, 정지 시 두 버스 모두 토크 OFF |

설치: `pip install feetech-servo-sdk`. 보드는 USB로 연결하면 보통 `/dev/ttyACM0`, `/dev/ttyACM1`. 권한 오류 시 `sudo usermod -aG dialout $USER` 후 재로그인.

## 서보 도착 첫날 절차 (각 단계 Ace 확인 후 진행)

1. 혼에 아무것도 달지 않은 서보 **1개만** 보드에 연결, 12V 어댑터 연결.
2. `python3 baekgu_bus.py setid --port /dev/ttyACM0 --new-id 1` → yes. 서보에 ID 라벨 붙이기.
3. 1~2를 12개 반복 (1~6은 앞, 7~12는 뒤). 매핑은 joints.py.
4. 앞 6개를 한 보드에, 뒤 6개를 다른 보드에 데이지체인 연결.
5. `python3 baekgu_bus.py check --front /dev/ttyACM0 --rear /dev/ttyACM1` → 누락/예상 밖 ID 없어야 함.
6. `python3 baekgu_bus.py monitor --seconds 60` → 손으로 혼을 돌리며 각도 변화, 온도, 전압 확인. 보드 USB 하나를 뽑아 "통신 끊김" 안전 정지가 뜨는지 확인.
7. 단일 서보 무부하 동작과 발열은 [sts_test.py](../../tests/servo-c018/sts_test.py) `move`로 (토크 20%, ±10°).

기록: 각 단계 결과(ID, 전압, 온도, 이상 유무)를 baekgu/tests/ 아래 날짜별로 남긴다. 결과 없이 PASS로 적지 않는다.

# dev/ — BAEKGU 개발 영역

이 저장소는 [Yertle](https://github.com/Jerome-Graves/yertle)을 바탕으로 한 BAEKGU 저장소다. 루트의 design/, simulation/, software/, learning/, isaac_lab/, ros2/는 Yertle에서 물려받은 코드와 설계이며, 백구에 맞게 필요하면 직접 개선한다 (원 저작자 표기와 MIT 라이선스 유지). `dev/`에는 백구에서 새로 만든 시험 기록, 도구, 설계 자료를 둔다. (2026-12-22, 폴더 이름 `baekgu/` → `dev/`)

## 지금 들어 있는 것

| 폴더 | 내용 | 상태 |
|---|---|---|
| [tests/](tests/README.md) | 시험 기록과 스크립트: 서보 선정·부하 평가(servo-c018), 보행 학습·링크 비교·서보 모델(gait-c018), 서보 도착 점검·무부하 특성(servo-arrival), 저속 걸음 사전 검사(low-speed-gait) | 시뮬레이션 기록과 실물 서보 무부하 기록 있음. 조립·부하·발열 NOT_RUN |
| [hardware/](hardware/README.md) | 구매 내역, 서보 버스 도구와 특성 측정 기록기(sts_bus), D2 실물 설계 요구사항(d2), 네박자 걸음 실행기와 학생 정책 배포 연결부(deploy) | 서보 도구는 실물 12개로 무부하 사용. 걸음으로 서보를 움직이는 루프는 아직 없음 |
| [mujoco/](mujoco/README.md) | MuJoCo 모델, Isaac 정책 옮겨 보기(sim-to-sim), 실측 서보 맞춤, mjlab 학습 환경, 따라 하기 | CPU 시뮬레이션 결과 있음. mjlab 본 학습 NOT_RUN |
| [simulation/](simulation/README.md) | 로봇별 고정 색상 URDF 생성·검사 (백구 흰색, 황구 노란색, 흑구 검은색) | 사용 중 |

대표 수치는 [보행 기록의 현재 결과 표](tests/gait-c018/README.md#현재-결과-이-표가-대표-수치의-유일한-기준) 한 곳에만 둔다.

## 아직 계획만 있는 것

description (백구 URDF/USD 변형), firmware (온보드 펌웨어), ros2 (어댑터), swarm (다중 로봇), 모방학습. 각 폴더 README는 계획이며 구현이 아니다. control, learning, sim2real 폴더에는 코드가 없고, 휴대폰 조종·안전 감시는 [hardware/deploy](hardware/deploy/README.md), 보행 학습과 실측 서보 모델은 [tests/gait-c018](tests/gait-c018/README.md)에 있다.

## 실행 기준

[로드맵](../docs/QUAD-SWARM.md), [요구사항](../docs/REQUIREMENTS.md), [검증대장](../docs/VERIFICATION.md), [작업 흐름](../docs/WORKFLOW.md), [재현 순서](../docs/REPRODUCIBILITY.md). 1차 목표(실물 1호기 기립·보행·휴대폰 조종)가 우선이다 ([AGENTS.md](../AGENTS.md)).

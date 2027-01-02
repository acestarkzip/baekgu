# 시험 기록 / Experiments

시험 하나에 폴더 하나. 기록, 그 시험에 쓴 스크립트, 결과 자료를 함께 둔다. 합격 여부는 [검증대장](../docs/VERIFICATION.md)에서만 관리하고, 하지 않은 시험은 PASS로 쓰지 않는다.

## 백구 1호기 시험

- [1월 2일 저녁 시험](eve-0102/README.md) · 직진 보정 전후, 중량별 관절 부하와 확대 보류 근거
- [1월 2일 주간 시험](day-0102/README.md) · 영점 오차, 방향 이탈, 출력 제한과 제작 전 확인서
- [1월 2일 야간 중간 집계](night-0102/README.md) · 120초 전진, 시험편 4종과 별도 C++ 교차 시험
- [로봇용 코드 시험](unit1-runtime-0101/README.md) · 휴대폰 명령부터 엔코더 값까지, MuJoCo, 2.6 kg 60/60
- [Isaac Lab 저속 전진](unit1-isaac-0101/README.md) · 독립 환경 50,000대, 중량별 낙상과 부하, 재현 도구
- [MuJoCo 무게 시험](yertle-c018-weight/README.md) · Yertle 원본 비율과 C018을 적용한 1호기

## 구버전 D2

- [병렬 규모 선정](d2-capacity/README.md) · [6동작 평가](d2-preprint/README.md)

## 부품 및 기타 연구 기록

- [servo-c018](servo-c018/README.md): 2026-12-21 국내 조달 서보(STS3215-C018) 평가, 시뮬레이션 근거
- [gait-c018](gait-c018/README.md): 2026-12-21 C018 보행 (무릎 방향, 토크 벌점, 트롯 참고 걸음, PhysX 설정 원인 확인), 출력물 사전 점검, 시뮬레이션 근거. 대표 수치는 그 문서의 "현재 결과" 표
- [servo-arrival](servo-arrival/README.md): 서보 도착 점검과 무부하 특성 측정 (실물, 2026-12-22). 통신 끊김 정지·부하·발열은 NOT_RUN
- [low-speed-gait](low-speed-gait/README.md): 2026-12-23 실측 서보 가속도에서 저속 네박자 걸음 사전 검사와, 휴대폰 명령·감시기·실행기까지 넣은 확인 (CPU 시뮬레이션, 정책 없음). 실행하는 코드는 [mujoco_sim](../mujoco_sim/README.md)
- [ros2-nav](ros2-nav/README.md): 2026-12-24 MuJoCo에서 ROS 2 SLAM·Nav2로 방 안 주행 (CPU 시뮬레이션, 실물 NOT_RUN)

- [swarm-control](swarm-control/README.md): 백구·황구 가상 군집제어 시험과 진행 중 코드 안내. 실물 군집 및 정식 관문은 미검증
- [모방학습](../mujoco_sim/imitation/README.md)에서 네박자 걸음 시연으로 행동 복제 모델을 학습했습니다. MuJoCo 폐루프 성능 기준은 충족하지 못했습니다.

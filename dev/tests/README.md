# Tests

Planned static model checks, runtime standing, ROS interfaces, hardware bench and two-robot integration. Use ../../docs/VERIFICATION.md; do not mark unexecuted checks as passed.

- [servo-c018](servo-c018/README.md): 2026-12-21 국내 서보(STS3215-C018) 평가, 시뮬레이션 근거
- [gait-c018](gait-c018/README.md): 2026-12-21 C018 보행 (무릎 방향, 토크 벌점, 트롯 참고 걸음, PhysX 설정 원인 확인), 출력물 사전 점검, 시뮬레이션 근거. 대표 수치는 그 문서의 "현재 결과" 표
- [servo-arrival](servo-arrival/README.md): 서보 도착 점검과 무부하 특성 측정 (실물, 2026-12-22). 통신 끊김 정지·부하·발열은 NOT_RUN
- [low-speed-gait](low-speed-gait/README.md): 2026-12-23 실측 서보 가속도에서 저속 네박자 걸음 사전 검사와, 휴대폰 명령·감시기·실행기까지 넣은 확인 (CPU 시뮬레이션, 정책 없음)

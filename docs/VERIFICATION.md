# 백구 정량 검증대장

2026-12-17 계획 개정. 아래 수치는 BAEKGU가 채택한 **초기 제안 acceptance target**이며 제조사 보증, 안전 인증 또는 실측 결과가 아니다. 안전 정격/실측/위험 평가를 우선하고 필요 시 사전 변경 사유와 승인 기록을 남긴다. 모든 물리 테스트는 감독, 지지대, 보호구, 독립 정지 및 안전한 범위에서 시작한다.

## 현재 상태와 근거

**읽는 법:** 아래 관문은 실물 제작까지 이어지는 합격선이다. 표의 NOT_RUN은 그 조건 그대로 시험한 적이 없다는 뜻이다. 조건이 다른 시뮬레이션과 무부하 서보 시험의 결과는 [연구 근거 목록](EXPERIMENTS.md)에 있다.

2027-01-01 [C++ 분산 교차 제어](../experiments/swarm-control/equal_margin_20270101.md)는 평면 원판 모델의 비교이며 G08의 조건(가상 2대 leader/follower)이 아니다. G08 상태는 변경하지 않는다.

2027-01-01 [1호기 저속 전진](../experiments/unit1-isaac-0101/README.md)은 독립 환경의 단일 동작 시뮬레이션이다. 2.9 kg은 50,000개 환경에서 실험 내 선별 기준을 충족했으나 추가 시드에서는 추정 과부하 1건으로 미충족이다. 3 kg은 미충족이다. 실물 부하·발열·통신 끊김 정지와 정식 관문의 상태는 변경하지 않는다.

원본 기준선 9d04e2d2c1da07d5845807bd36b242b1d0eff843: 초기화 이전 122 tree entries, 98 blobs, 22 STL 및 원본 tag v1.0.0/MIT 일치가 기존 기록에 남아 있다. 이번 문서 수정 전 main ed547217d0bffb193897b0ca6a779e78000447b5. 원형 코드/파일 보존은 Git 검증이며 runtime 검증은 아니다. 원본 README의 실험은 upstream evidence. BAEKGU 자체 USD 생성, ROS 실행, 학습, 조립, 보행, 군집, LeRobot은 이 문서 개정에서 시험하지 않았다. Go2 환경 실습도 별개이다.

2026-12-21 서보 후보 평가(STS3215-C018 선택, 시뮬레이션 근거만, 실물 NOT_RUN): [experiments/servo-c018](../experiments/servo-c018/README.md). 유통사 샘플 판매 불가로 G04a 샘플 단계 없이 일괄 구매 결정; G04a/G04b 상태는 변경하지 않음.
2026-12-22 구매와 승인 구분: C018 12개, 드라이버 보드 2개, 시험용 12V 5A 어댑터 2개, USB 케이블 2개는 2026-12-21 구매함 ([구매 내역](../hardware/README.md)). 구매는 관문 통과가 아니며, 장착(fit)·전원 안전 검토·승인은 아직 없어 G04a/G04b는 BLOCKED 유지.
2026-12-21 C018 보행(수정 1~5차, 트롯 1~5단계, PhysX 반복 4/0 원인 확인 후 재학습)과 출력물 사전 점검(시뮬레이션/형상 분석만, 실물 NOT_RUN): [experiments/gait-c018](../experiments/gait-c018/README.md). 대표 수치는 그 문서의 "현재 결과" 표에만 둔다. 게이트 상태 변경 없음.
2026-12-22 실물 서보 12개 무부하 점검(ID, 통신, 가운데 맞추기, 지연·속도·가속 측정, 조립 전): [experiments/servo-arrival](../experiments/servo-arrival/README.md). G05의 준비 자료이며 관문 시험은 아니다. 통신 끊김 정지, 부하, 발열은 NOT_RUN. 게이트 상태 변경 없음.
2026-12-23 G03·G06과 현재 평가의 차이 (통과 주장 전에 맞출 것): 학습 seed는 0 하나(기준 3개), 평가 명령은 0.30 / -0.20 / ±0.15 m/s와 0.80 rad/s(기준 초기 예 ±0.1 m/s, ±0.3 rad/s), 추종은 평균만 출력(기준 RMSE), 지연은 40 ms까지 평가(실물 서보만 35~45 ms), 내보내기 일치 검사는 750 스텝(기준 1000 이상). G03·G06 상태 변경 없음.
2026-12-21 재현성 점검표(G11 준비 목록, 빠진 항목과 다음 조치): [REPRODUCIBILITY.md](REPRODUCIBILITY.md).

상태 정의: INHERITED = 파일 존재; PLANNED = 요구사항만; NOT_RUN = 해당 관문 조건의 BAEKGU 시험 미실시; BLOCKED = 선행 조건/증거 부족; PASS/FAIL = 날짜/커밋/로그가 있는 실제 시험 결과만. 현재 G00은 Git 기준선 기록만 존재, 로컬 환경 부분 NOT_RUN; 나머지는 NOT_RUN 또는 BLOCKED. 부분 검증을 전체 PASS로 승격하지 않는다.

## 관문 표

| Gate | 시험 및 초기 정량 합격 목표 | 현재 상태 |
|---|---|---|
| G00 | Git: 보호 대상 blob SHA 100% 일치; 환경: Mac/Ubuntu 2대에서 clean commit 일치, 버전 목록·실행 명령 기록; 라이선스 검토 | Git 기준선 기록; 로컬/권리 NOT_RUN |
| G01 | URDF 12/12 actuated joints 이름/축/limit/mesh 매핑; 누락 mesh 0; USD import 오류 0; mass/inertia 유효성; 10회 × 30초 안정 자세, 낙상/NaN/비의도 충돌 0, roll/pitch RMS ≤5° (평지) | NOT_RUN |
| G02 | ROS 2 12/12 관절 명령 매핑 및 invalid/NaN/limit rejection 100%; 10분 통신에서 20Hz 명령 nominal, loop latency p95 ≤50ms (측정 가능한 동일 시계), drop <1%; rosbag record/replay simulator-only, TF 중복/순환 0; stale/deadman 10/10 안전 전환 | NOT_RUN |
| G03 | RL smoke 1–16 env, 100 iterations NaN/inf 0; 이후 3 독립 seed, 각 5 command cases (stop/forward/backward/left/right) × 20 episodes × 10s, 300 episodes 전체; 안정 성공 ≥90%, hard-limit violations 0, vx RMSE ≤0.10 m/s, yaw-rate RMSE ≤0.30 rad/s; 명령별 결과 공개 | NOT_RUN |
| G04a | 샘플별 모델/치수/정격/공급 증거 100%, 무전원 fit 시험 계획과 개별 예산 승인; 전기 시험은 별도 전원 안전 검토 필요 | BLOCKED: 구매는 완료(샘플 단계 없이 C018 12개); 실물 치수·무전원 fit·전원 안전 검토 미완료 |
| G04 (G04b) | KR BOM 필수 부품 100% 수량/재고/모델/정격/치수/조달 증거, 샘플 fit pass; 전원 worst-case/peak current 검토, 정격 이내 및 검토된 여유율, 보호/충전/배선 승인; 미해결 critical 0 | BLOCKED: 서보·보드·시험용 전원만 구매 완료; fit, 보행용 배터리·전원 분배·보호 설계 및 승인 미완료 |
| G05 | 단일 서보→다리→전체: 12/12 방향/오프셋/범위/센서 provenance, 측정 도구로 각도 교정 목표 ≤5° MAE; 각 단계 10/10 동작, 정지 10/10, 10회 × 30초 지지된 자세; 승인된 전압·전류·온도 한계 초과 0, 기초 저속 보행 5/5 감독 시험 | BLOCKED G04 |
| G06 | 측정 가능한 관측 schema 100% 확인; unavailable/estimated 표시; export parity ≥1000 sampled observations max abs action diff ≤1e-4 (같은 precision/normalization); calibrated sim vs bench joint-step RMSE ≤5° 초기 목표; 지지된 시험 통과 후 평지 직진 1m 10회 중 ≥9 성공, 90° 회전 10회 중 ≥9 성공 (±15°), 낙상·한계 초과·비의도 재가동 0; 정지 fault 10/10 | BLOCKED G02/G03/G05 |
| G07 | 데이터 MVP 50 episodes 목표, usable timestamp/state/action 100%, 누출 0, train/val/test episode split 70/15/15 근사, 최소 3 seed 비교 RL-only/IL-only/hybrid, held-out ≥20 episodes/case, 성공률 ≥80% 및 실패 공개; 실제 학습 및 실물 적용은 별도 구분 | NOT_RUN 가상; 실물 BLOCKED |
| G08 | 가상 2대 독립 명령/namespace/TF 교차 오류 0; 20회 × 30초 leader/follower 성공 ≥90%, formation distance RMSE ≤0.20m, 비의도 충돌 0; 통신 끊김/leader loss 10/10 안전 전환 | NOT_RUN |
| G09 | 실물 2대 각각 G04/G05/G06, G08, 예산 승인; 저속 10회 × 30초 성공 ≥90%, 위치 오차/최소 분리 거리 실측, 충돌/낙상 0, 독립 정지/통신 손실 10/10 | BLOCKED |
| G10 | UI target selection/telemetry/command arbiter, 20회 command switching 교차 명령 0, deadman 10/10, rosbag replay simulation-only, 연결 끊김 후 자동 재활성화 0; G09 이전 실물 다중 UI 금지 | NOT_RUN |
| G11 | 공개 가능한 코드/환경/실행법/BOM/평가표/영상/실패 기록, 1회 이상 clean reproduction by second session; 모든 결과 PASS/FAIL/NOT_RUN 구분 | NOT_RUN |
| G12 | 헤드 별도 승인, 변경 전후 질량/CoG/clearance 실측 및 G01/G03/G05/G06 회귀 검증 (필요 시 G09) | HOLD |

## 시험 조건과 안전 규칙

- RL command cases 초기 예: stop 0, forward/backward ±0.1m/s, left/right ±0.3rad/s; 역방향/회전 제한은 실제 기구 및 성능에 따라 시험 전에 조정, 로그 기록. 성공 = 전 구간 no fall, no hard-limit violation 및 명령 추종 기준 통과. RMSE = sqrt(mean(error²)); timeout 자체는 성공이 아니다. 안정 자세 기준은 base roll/pitch 및 높이 drift를 기록하고 지면 기준 유지 여부 확인.
- 통신 목표는 실시간 인증이 아니다. watchdog 초기 후보 250ms stale detection; 20Hz command, 정지 상태 명령 차단까지 500ms 이내 초기 목표. 실제 기계 정지시간 및 거리도 별도 실측하고 안전거리 계산. 안전 정지가 torque-off인지 controlled stop인지 지지/낙하 위험 검토 후 결정. 무선 링크/PC 장애를 독립 정지 수단으로만 의존하지 않는다. 비상정지 실패 1회라도 즉시 중단.
- 실물 속도/온도/전류/전압 제한은 구매한 정확한 부품 datasheet와 실측으로 확정한다. 수치 미확정 시 전원 시험 금지. 가상 모터 effort 3 N·m, velocity 10 rad/s는 상속된 가정이며 실물 정격 아님.
- G08/G09 최소 분리 거리는 두 로봇의 footprint, 정지거리, 위치 불확실도, 여유를 합산하여 시험 전에 결정한다. 검증된 위치 추정이 없으면 실물 군집 시험 금지. 0.20m formation RMSE는 목표이고 안전 separation을 대체하지 않는다.
- p95 latency는 clock sync 또는 single monotonic trace로 측정; 실제 유실률은 sequence ID 사용. rosbag completeness, action timestamp alignment, source provenance 확인. 실물 로그에서 개인 영상/비밀정보 제거.
- 데이터 공개·모델 공개는 권리 및 개인정보 검토 후; 대형 데이터/정책은 별도 저장소/manifest/hash. 임의로 실험 완료율 생성 금지.

## 결과 기록 양식 (한 시험 = 한 행)

| ID | UTC/KST date | Git SHA / config hash | env & hardware ID | command / seed / sample count | expected | measured + units | log/video/hash | PASS/FAIL/NOT_RUN/BLOCKED | reviewer / next action |
|---|---|---|---|---|---|---|---|---|---|
| G00-local | — | — | — | — | 2대 동기화 | 미측정 | — | NOT_RUN | 로컬 수행 필요 |

실패 또는 환경 불일치 시 후속 물리 단계 금지. 문서 변경과 코드 실행 검증은 구분한다.

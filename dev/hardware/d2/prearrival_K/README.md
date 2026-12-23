# D2 대칭 링크·강도·질량 후보 — K

**상태: 설계 검토용 후보. 실물 출력 및 주문 승인이 아니다.** 계산에는 2.94 N·m 정지 토크와 사용자가 지정한 20 MPa 비교값(목표 10 MPa)을 사용했다. 실제 PLA+와 Bambu A1의 출력 강도, 핀·베어링 접촉, 층간 박리, 피로·충격을 검증한 결과가 아니다.

> **후속 후보 L:** 이 문서의 10 mm 크랭크, z=14 mm 스택, ±9.5 mm 외측 링크면 및 5.49 g 크랭크 질량은 K 검토 시점의 기록이다. 최신 재현 가능한 배치는 [prearrival_L](../prearrival_L/README.md)이다. L은 15 mm 크랭크, z=17.5 mm 중앙면, ±12.5 mm 링크면, 2.5 mm 축 간극, 출력축 연장부와 반대편 베어링을 검사한다. 아래 수치들은 K의 역사적 결과로 보존한다.

## 축 방향 대칭 배치

| 연결 | 중앙 부재 | 좌우 부재 각 1장 | 각 면의 중앙면 오프셋 | 가정한 축 간극 | 이상 합력 편심 |
|---|---:|---:|---:|---:|---:|
| S-C ↔ B-C | 크랭크 10 mm | B-C 링크 5 mm | ±9.5 mm | 크랭크 양쪽 2.0 mm | 0 mm at 50/50 |
| 허벅지 ↔ K-P | 허벅지 9 mm | K-P 크랭크 5 mm | ±9.5 mm | 허벅지 양쪽 2.5 mm | 0 mm at 50/50 |

동일한 두 링크에 하중이 똑같이 나뉘면 힘의 합력은 중앙면에 놓인다. 이 결과는 링크 두 장만으로 보장되지 않는다. B의 대칭 rocker, K와 P의 대칭 지지, 핀 강성, 조립 간극과 실제 하중 분담이 함께 대칭이어야 한다. 후보 배치는 B-C 링크뿐 아니라 rocker, A-P 링크, K-P 크랭크도 좌우 복제하고 shin은 중앙에 둔다.

첫 배치 시도는 왼쪽 링크가 어깨 캐리어와 servo 프록시에 겹쳐 탈락했다. 이를 피하려고 중앙면을 z=14 mm로 옮겼다. 현재 프록시 배치는 중앙 크랭크 z=9…19 mm, 허벅지 z=9.5…18.5 mm, 바깥쪽 링크 층 z=2…7 mm와 21…26 mm다. 기존 후보보다 중앙 크랭크 면이 8 mm, 허벅지 면이 7.5 mm 케이스 끝에서 멀어진다. 이 길이의 서보축·혼·어깨 받침은 아직 설계하지 않았다.

## 2.94 N·m 빔 응력 스크리닝

S-C 크랭크는 폭 12 mm와 두께 10 mm, 100% 인필·벽 6겹으로 계산했다. D2 304자세 중 가장 큰 링크 힘은 허벅지 +0.70 / 무릎 -0.30 rad에서 113.998 N이었다. 좌우가 이상적으로 절반씩 받으면 각 링크 힘은 약 57.0 N이고 크랭크의 면내 공칭 응력은 **9.156 MPa**다. 20 MPa 비교값으로 나눈 단순 비율은 2.18이다.

하중이 한쪽으로 치우치면 잔류 합력 편심이 생긴다. 이 보 모델에서 10 MPa 경계는 합력 편심 약 **1.972 mm**다. 링크 면이 중앙에서 9.5 mm 떨어져 있으므로 양쪽 하중 분담이 약 **39.6% / 60.4%**보다 더 치우치면 10 MPa를 넘는다. 실제 하중 분담은 측정 전이라 현재 결과는 **이상 50/50 가정에서만** 목표를 통과한다.

K점에서는 9 mm 허벅지 양쪽에 5 mm K-P 크랭크 두 장을 두고 각 2.5 mm 간극을 두면 각 부재 면이 허벅지 중앙에서 ±9.5 mm다. 짝을 이룬 P측 지지도 같은 면에 놓일 때 허벅지 단순 빔 스크리닝은 **8.082 MPa**다. K-P 짝의 질량과 축 배치는 이번 후보 입력, swept proxy, 질량표에 포함했다.

출력 방향은 넓은 면을 베드에 놓아 링크 면이 XY 층면과 나란하고 두께가 Z가 되도록 가정했다. 계산은 균질 보 모델이다. 혼 보스의 병합 채널, 크랭크 목 노치, 핀 구멍·접촉면 응력, 실제 층간 박리 응력은 계산에 들어가지 않았다. 따라서 9.156/8.082 MPa는 출력품 강도 합격값이 아니다.

## C030 파손 웹 반영

C030 조건에서 중심 레지스터와 M3 구멍 사이 웹은 `1.0 - 2g = 0.4 mm`로, 0.4 mm 노즐의 한 줄이다. 기본 여유 `g=0.20 mm`에서도 웹은 0.60 mm다. 둘 다 요구한 1.2 mm보다 얇으므로 [parametric_d2_single_leg.scad](../prearrival_G/parametric_d2_single_leg.scad)는 각 레지스터–M3 쌍을 **폭 1.2 mm 관통 채널로 합친다**. 허벅지 혼 결합부와 S-C 크랭크에 같은 규칙을 적용했다.

OpenSCAD에서 `HORN_FIT_CLEARANCE_MM=0.30`으로 크랭크 STL을 렌더링했고, 두 장 짝의 short-link 및 K-P 크랭크 STL도 렌더링했다. 이는 CSG 메시 생성 확인이며 C030 후속 출력 시험이나 체결 강도 시험은 아니다. 병합 채널이 혼 지지면과 국부 응력에 미치는 영향은 실물 확인이 필요하다.

## 304자세 및 스토퍼 경계 프록시 결과

| 검사 | 자세 | 포함 pair 비교 | 겹침 | 2 mm 미만 | 최소 간격 |
|---|---:|---:|---:|---:|---:|
| 허벅지 -0.05…+0.70, 무릎 -1.20…-0.30, 0.05 rad grid | 304 | 24,928 | 0 | 0 | 2.000 mm |
| 임시 stop 경계 허벅지 -0.07/+0.72, 무릎 -1.22/-0.28 | 74 | 6,068 | 0 | 0 | 2.000 mm |

최소 간격은 stop 경계 허벅지 -0.07 / 무릎 -1.22 rad에서 carrier와 왼쪽 A-P 링크 사이였다. 검사 쌍 수는 자세당 82개이며, 다음 의도된 접합 7쌍과 servo–carrier 중첩 2쌍은 핀 구멍이 없는 단순 프록시에서 clearance pair로 세지 않았다: 좌우 rocker–B-C, rocker–A-P, A-P–K-P 및 중앙 thigh–shin. 따라서 이것은 전체 조립 또는 연속 운동의 무간섭 증명은 아니다.

모든 결과는 2D 외곽을 기록된 Z 구간으로 압출한 프록시다. 실제 servo horn/shaft, 핀·633ZZ와 기타 베어링, 체결 귀, 원래 Yertle shoulder/chassis, 케이블, 스토퍼 솔리드, 제작 공차·변형은 빠져 있다. 특히 z=14 mm 축 중심을 지지할 어깨 구조와 축 길이를 설계한 뒤 다시 검사해야 한다.

## 질량 추정

PLA+ 밀도 1.24 g/cm³, 부품별 기존 체적 프록시와 입력에 기록한 인필 가정을 사용했다. 허벅지 40% 질량은 하나의 값 **15.03 g**으로 통일했다(절개부와 병합 채널을 반영한 계산, slicer 실측 전 추정).

| 부품 | 수량 | 인필 가정 | 추정 질량 |
|---|---:|---:|---:|
| 허벅지 9 mm | 1 | 40% | 15.03 g |
| shin plate 5 mm | 1 | 15–20% | 8.13–8.60 g |
| S-C 크랭크 10 mm | 1 | 100%, 벽 6겹 | 5.49 g |
| K-P 크랭크 5 mm | 2 | 100%, 벽 6겹 | 6.04 g |
| A-P long link 5 mm | 2 | 15–20% | 10.90–11.44 g |
| B-C short link 5 mm | 2 | 100%, 벽 6겹 | 6.58 g |
| A-T-B rocker 5 mm | 2 | 15–20% | 5.78–6.05 g |
| **위 플레이트 합계** |  | 허벅지 정확히 40% | **57.95–59.23 g** |

합계에는 서보, 혼, 나사, 핀, 베어링, 하드 스토퍼와 새 어깨 받침을 넣지 않았다. Rocker는 T 보어와 핀 구멍이 빠진 외곽 프록시라 추정 오차가 크다. 질량 입력과 결과는 [`reinforced_candidate_inputs.json`](reinforced_candidate_inputs.json), [`updated_mass_estimate.csv`](updated_mass_estimate.csv), [`reinforced_candidate_summary.json`](reinforced_candidate_summary.json)에 있다.

## 재현 명령

저장소 루트에서 실행한다.

```bash
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_I/run_relief_sweep.py
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_I/run_relief_sweep.py --stop-boundary
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_I/check_relief_geometry.py
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_K/calculate_reinforced_candidate.py
python3 dev/hardware/d2/prearrival_K/check_candidate_outputs.py
```

입력 배치, 두께, 가공 채널, 재료·인필 가정, 코드 버전, 출력의 SHA-256을 summary JSON에 남긴다. 계산 결과는 후보 설계 비교용이며 출력 승인을 의미하지 않는다.

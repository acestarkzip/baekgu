# D2 간섭·질량·몸통 수납 사전 검토

**상태: 검토 결과 / 제작 STL 승인 아님 / D2 완성 형상 기준 전 범위 간섭 합격 판정 불가.**

## 1) 간섭 검토와 계산 범위

PR #31은 열려 있고 mergeable=false입니다. 기준 설계는 허벅지·무릎 모터 하우징 모두 shoulder 고정이며, 링크 기준(130/134 mm), 허벅지 -0.35…1.57 rad, 무릎 -1.57…-0.23 rad를 보존합니다.

현재 로컬 CAD에는 원본 Yertle 조립품, Holder B 비하중 개념체, SO-ARM100 STS3215_03a 참조 모터가 있습니다. 실제 배송 C018 STEP/측정, 완성된 D2 크랭크/로드/캐리어의 3D 솔리드는 아직 없습니다. 따라서 아래 sweep은 **원본 thigh를 T축으로 회전한 참조 프록시**이며, 40개 허벅지 샘플 × 28개 무릎 샘플 = 1,120개 행으로 기록했습니다. knee 구동 링크의 솔리드가 없으므로 knee q가 clearance를 바꾸지 않습니다. 이를 D2 전체 가동범위 clearance 통과로 해석하면 안 됩니다.

| 기존 참조 쌍 | 최소 거리 | 위치 | <2 mm 자세 | 판독 |
|---|---:|---|---:|---|
| 허벅지 모터 프록시 ↔ 원본 femur | 0 mm (교차) | q_thigh 0.55…1.10 | 12/40 thigh samples; each repeats across all 28 knee samples | 원본 femur를 유지할 경우 간섭, D2 femur redesign/relief 필요 |
| 원본 femur ↔ 원본 servo arm | 0 mm (교차) | q_thigh 0.45…1.57 | 24/40; each repeats across 28 knee samples | 원본 servo arm은 D2 S-C crank로 대체 대상. 해당 arm을 제거하고 D2 crank/links로 다시 계산 |
| 무릎 모터 프록시 ↔ 원본 femur | 2.412 mm | q_thigh 0.80 | 0/40 | 참조 STEP 및 현재 배치만의 결과, 실물/공차 보장 아님 |
| femur ↔ Holder B carrier | 13.350 mm | q_thigh 1.25 | 0/40 | 이 pair에서 간섭 없음(참조 모델) |
| Holder B body ↔ Outer_Shoulder | overlap volume 13.714 mm³ | 고정 배치 | 겹침 | 기존 정적 충돌이 남아 있음; 실제 접촉 의도인지 판정하고 설계 수정 필요 |

<2 mm 자세 목록은 CSV에서 각 허벅지 값이 모든 28개 q_knee 값과 조합되어 있습니다. 값 0은 접촉이 아니라 CAD 공통체적이 계산된 상태입니다.

### 수정 권고

- **원본 서보암**: D2의 원본 arm을 제거하고 S-C crank와 B-C/A-P/K-P link를 실측 혼 기준으로 새로 배치합니다. link pin center 길이는 D2 잠금값 유지. 새 크랭크의 회전면/두께/클리비스는 실제 C018 혼 오프셋 측정 뒤 결정합니다.
- **허벅지-carrier/모터**: motor–femur 교차를 가공 여유로 해소할 수 있는지 D2 femur/holder 솔리드에서 먼저 검사합니다. 모터 케이스 바닥 및 커넥터 쪽에 비구조 relief를 두고, 130 mm 축간 거리와 T/K 축을 옮기지 않습니다. 실제 접촉 강도 및 최소 2 mm 여유를 CAD 공차 포함으로 목표화합니다.
- **외측 shoulder**: Holder B의 외측 shoulder와 겹치는 13.714 mm³를 제거하되, 축 지지/체결면을 깎지 않도록 국소 relief 또는 carrier 외곽 재구성. 간극은 실물 조립 공차를 반영해 다시 측정합니다.

## 2) 링크 질량 / COM / 관성 상태

이전 PR #27/E 패키지는 원본 CAD 부피에서 PLA 1.24 g/cm³ × 30% global infill proxy로 링크별 ESTIMATE를 채웠습니다. 원본 geometry 기반이며 D2 완성 파트 질량은 아닙니다. shoulder 구조체 추정 약 23.305 g/각, thigh 약 12.123 g/각, shin 약 14.585 g/각입니다. 질량, COM, 관성은 CSV에 있는 해당 `URDF_LINK_AGGREGATE` 행의 link-local 예상값으로 보존됩니다.

소유자 결정에 따라 **각 다리의 thigh motor 55 g + knee motor 55 g = shoulder당 110 g 공칭**으로 집계 대상이 바뀌었습니다. 그러나 각 모터의 link-local 위치/방향, 혼·케이블 포함 질량, CAD 변환이 비어 있어서 shoulder 링크에 더한 최종 COM 및 관성은 아직 계산되지 않았습니다. 4개 다리 모두 동일하게 적용할 때 두 구동 서보는 440 g이며, shoulder 구조체 4개 추정 약 93.22 g와 합쳐 최소 533.22 g의 1차 예산(브래킷·힌지·배선 제외)입니다. 이 값은 전체 로봇 무게가 아닙니다.

시뮬레이션 업데이트용으로 지금 안전하게 전달 가능한 것은 “각 shoulder에 2×55 g 별도 component mass를 배정, 추정 구조 link mass는 유지, motor COM/inertia는 TBD로 두고 sensitivity case를 따로 실행”입니다. motor 질량점을 축 중심에 임의로 넣어 확정치처럼 만들면 안 됩니다.

## 3) Base 내부 배치

Yertle 참조 electronics plate는 106.5×150×5 mm입니다. Waveshare Bus Servo Driver HAT (A)의 공식 외형은 65×57 mm, 부품 포함 높이는 기계 도면에서 약 21.15 mm입니다. 두 보드를 길이 방향으로 연속 배치하면 보드 면적의 bounding envelope는 65×114 mm로 plate의 106.5×150 mm 안에 들어갈 수 있습니다. 따라서 **보드 두 개만**은 면적 기준으로 잠정 수납 가능성이 있습니다. 체결홀, 커넥터, 케이블 굽힘 및 열 간격은 아직 미확인입니다.

그러나 전체 배치는 통과하지 않았습니다. 이전 reference motor placement에서 shoulder motor 하나가 electronics plate와 633.086 mm³, Inner_Shoulder와 1335.047 mm³ 교차했습니다. D2는 base에 shoulder 서보 4개가 필요하며, 배터리, Pi 5/냉각, IMU, power fuse/kill switch, wiring까지 포함한 최종 위치 CAD가 없습니다. 보드 면적 계산은 이 부품들과의 3D 동시 수납 증명이 아닙니다. 우선 중앙 plate에 두 HAT를 종방향으로 두고, 네 shoulder motors를 양쪽/전후 bay로 옮기는 후보를 설계하되, shaft axes와 shoulder geometry를 고정 조건으로 full 3D clash test 해야 합니다.

## 미확정 / 다음 측정·CAD 입력

1. 배송 C018 케이스 높이, 축/pilot, 혼 spline·볼트패턴, 케이블/커넥터 외피 및 실측 질량(혼/나사/케이블 포함·제외 분리).
2. D2 carrier, thigh, S-C crank, B-C/A-P/K-P rods, stop face, bearing/fastener의 완전한 3D 솔리드 및 링크 로컬 좌표 변환.
3. 모터 COM/inertia 및 shoulder mount transforms; 이를 포함한 URDF 링크 aggregate 재계산.
4. base 내 4개 shoulder servo, 2개 HAT, 배터리, Pi, IMU, DC/DC, fuse, E-stop, 배선의 동시 3D 배치와 정비공간.
5. 최종 전체 grid 1,120 pose에서 all-part min distance; <2 mm 상태 목록 및 tolerance stack-up.

출력 STL은 포함하지 않았습니다.

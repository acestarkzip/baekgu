# D2 왼쪽 앞다리 사전 설계 G — 2026-12-23

## 상태

**D2 링크 중심선 기반 파라메트릭 부품 초안과 추정표를 채웠습니다. 전체 하중부품 CAD는 아직 완성되지 않았고, 출력 승인 상태가 아닙니다.** PR #31의 OpenSCAD는 허벅지, 정강이, S-C 서보 크랭크, K-P 크랭크, A-P 링크, B-C 링크, 발 패드 placeholder를 생성하도록 되어 있습니다. `HORN_FIT_CLEARANCE_MM`와 `BODY_POCKET_CLEARANCE_MM`는 독립 변수로 유지됩니다. Gauge_0 결과가 아직 없으므로 몸체 공차는 0.00 mm 예비값입니다.

두 서보 하우징 모두 shoulder에 고정한다는 D2 조건은 유지했습니다. T/S 두 포켓을 가진 실제 load-bearing carrier, 상하 캡, cable guide, stops, pin stack은 아직 CAD에 없습니다. 따라서 지금 상태를 “다리 전체 완성” 또는 “D2 간섭 통과”라고 부르지 않습니다.

## 치수 및 프린터 가정

- T-K 허벅지 축간 거리: 130 mm, 고정
- shin axis에서 발 패드 접지면까지: 134 mm, 패드 3 mm 예비 포함
- D2 링크: S-C 33.9865 mm; K-P 32.67393 mm; A-P 126.76028 mm; B-C 36.34238 mm
- 기준 자세: 허벅지 +0.35 rad, 무릎 -0.52 rad
- **일상 보행 샘플 범위**: 허벅지 +0.10…+0.60 rad; 무릎 -0.52…-0.85 rad
- 별도의 mechanical/software full range는 기존 제한 thigh -0.35…1.57, knee -1.57…-0.23 rad를 유지하며, 해당 전체 범위의 새 3D collision check는 아직 안 했습니다.
- PLA+ 1.24 g/cm³, 15–20% infill, 0.4 mm nozzle, 0.2 mm layer, 3 perimeter lines, top/bottom 4 layers 가정

## 움직임 범위 간섭 결과

`gait_range_reference_proxy_sweep.csv`는 11개 thigh 값 × 8개 knee 값 = **88개 조합**을 기록합니다. 사용한 3D solids는 기존 Yertle femur/holder와 SO-ARM100 STS3215_03a 서보 proxy입니다. D2의 moving links/crank와 새 carrier solid는 없으므로 knee 값은 해당 정적 proxy pair에서 반복됩니다.

| 확인 pair | 최소 거리/상태 | 자세 | 해석 |
|---|---:|---|---|
| thigh C018 proxy ↔ 원본 femur | 2.473 mm @ thigh 0.50; collision at 0.55 and 0.60 | knee sweep 8개 값 모두 반복 | 0.55는 가동 범위 내부다. 현재 원본 femur/proxy 배치를 수정하거나 새 D2 femur 3D를 만들어야 함 |
| knee C018 proxy ↔ 원본 femur | 7.425 mm @ thigh 0.60 | knee -0.52…-0.85 | reference only; D2 link/connector clearance 미포함 |
| thigh ↔ 기존 Holder B/carrier | reference gap > 15 mm in this range | — | Holder B는 비하중 concept이며 최종 carrier로 쓰지 않음 |
| original femur ↔ original servo arm | arm overlap is present near upper gait angles | — | original arm is removed in D2 and replaced by S-C crank + B-C/A-P/K-P; not a D2 clearance result |

Thigh motor/femur proxy collision volume is about 1.60 mm³ at thigh 0.55 and 59.57 mm³ at 0.60. Thus this range fails the old reference pair; do not print the current femur outline as a load-bearing part. The exact D2 3D assembly needs the new horn boss and D2 rods substituted before a final minimum-clearance report.

## 질량 및 출력 견적

`LF_D2_part_mass_estimate.csv` has per-part estimates and flags servo/screw inclusion. For the six flat PLA+ plates only, the estimated printed mass is **26.1–27.5 g net**. Add 10% purge/brim allowance: **28.7–30.2 g filament** (about 9.6–10.1 m of 1.75 mm filament). Estimated machine time is **1.5–3.0 hours** for these six parts, not a slicer prediction. The separate 24×18×3 mm foot pad placeholder is not included because the final elastomer and compressed thickness are unknown.

Estimate method: capsule-like plate volume from the D2 center distances, with the v0.3 horn recess/pilot/four M3 holes subtracted where applicable; equivalent FDM solid fraction accounts for 3 walls, 4 top/bottom layers and 15–20% infill. These are geometry estimates, not Bambu Studio output. The carrier and caps are excluded, so this is not a whole-leg quote.

Servo mass is entered separately: two shoulder-mounted C018 motors = **110 g nominal**, excluding any kit item not yet weighed. The body-mounted shoulder DOF servo is another 55 g, owned by `base_link`, and is excluded from the detachable leg subtotal. Original Yertle shoulder reference estimate 23.31 g is not a D2 carrier estimate. The closed-chain crank/rod masses have no defensible single URDF link owner yet; keep those rows separate until the simulator maps the mechanism or documents a lumped-mass approximation.

## 출력 방향 및 분할

Six plate-like components (thigh, shin, S-C crank, K-P crank, A-P link, B-C link) print with their broad flat faces on the bed, holes vertical. This is supportless in the current plate geometry. The horn seat and counterbore face upward; export each part separately. Use the same printer/material/profile as the fit coupons. No carrier or cable tunnel is in this set yet, so no supportless claim is made for those parts.

## 조립 hardware — provisional

- Known order candidate: 8× M3×6 low-profile stainless screws for the four horn-to-part holes on the thigh horn interface and the knee servo crank horn interface (4 each). Confirm the head style/fit against the delivered horns.
- Each servo’s central horn retaining screw and body screws are reported as supplied. Do not substitute M3×6 for the central retaining screw; confirm its thread and safe engagement with the test coupon/side photo.
- Original Yertle tibia reference has two `bearing_13mm` CAD components, each envelope Ø13×5 mm, with Ø3 mm through hole; associated screw proxy is about M3×10. These are **reference candidates**, not verified purchased bearing specs or final D2 stack.
- Five mechanism axis locations beyond servo output need the actual assembly stack mapped (K, P, A/B/C rockers as appropriate). Pivot screw lengths, nuts/washers, and bearing count cannot be made order-ready until cross-section/stack geometry is defined. Do not order final pivot lengths from these estimates.

## Remaining gates

1. Confirm the horn coupon and Gauge_0 fit. Change only the two separate clearance variables with measured fit results.
2. Add an actual shoulder carrier for two shoulder-fixed motor bodies at T and S. Clear original outer shoulder; include case retention, wire exit, and screw engagement.
3. Use replacement D2 S-C / B-C / A-P / K-P solids in a 3D collision sweep over the 88 gait poses, then the complete mechanical range. Provide minimum mm clearance and every pose below 2 mm.
4. Define pivot/bearing stack, hard-stop load path and foot-pad compression. Preserve all D2 pin centers and 130/134 mm reach.
5. Slice the final STLs with the chosen Bambu printer profile, then update mass from slicer and physical scales.


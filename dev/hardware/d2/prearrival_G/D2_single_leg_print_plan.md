# D2 single-leg print preparation — I (preliminary)

**Status: PARAMETRIC STARTER / awaiting measurement / not approved for printing as a load-bearing leg.**
This adds a parametric OpenSCAD datum and fit starter plus a measurement form. Real STL export is gated until required interface values are entered. It is not a validated production CAD: transverse stack-up, bearings/fasteners, structural strength, and stop contact geometry remain open.

## Locked baseline

- Thigh T–K center distance: 130 mm.
- Shin K-to-foot contact surface: 134 mm including pad. The CAD sets shin_axis_to_pad_back = 134 - pad thickness.
- Stance reference: thigh 0.35 rad, knee -0.52 rad.
- D2 stance centerline points T/S/K/P/A/B/C from step_d jig_stance_coordinates.csv. These are 2D stance datums, not hole diameters or full 3D assembly geometry.
- Allowed ranges: thigh -0.35…1.57 rad; knee -1.57…-0.23 rad.
- Preliminary mechanical stop targets 0.02 rad outside the software range: thigh -0.37 and 1.59; knee -1.59 and -0.21 rad. This margin is provisional and must be tuned to real clearances. Do not change URDF/simulation limits.
- Owner-locked D2 actuator ownership: both the thigh-servo and knee-servo housings are fixed to the shoulder link. Thigh actuator axis T drives q_thigh; knee actuator axis S drives the S-C, B-C, A-P, K-P linkage. See D2_servo_axis_ownership.csv.

## Knee-servo mounting gate

Owner-confirmed D2 condition: both thigh-servo and knee-servo housings are fixed to the shoulder link. The knee motor at S drives the knee using the D2 S-C, B-C, A-P, K-P linkage. URDF parent/child relations define joint kinematics, not servo housing ownership. A sampled C018 reference-envelope placement at T/S does not show the two motor bodies are impossible to place, but intersections with original servo arms/femur and the provisional carrier/outer shoulder remain; full-range D2 linkage clearance and structural strength are unverified. See D2_knee_servo_mount_ownership_review.md. Keep this owner decision fixed while revising the carrier; report if a clean 3D layout cannot be achieved.

## CAD use

File: parametric_d2_single_leg.scad

Use PART="preview" to inspect D2 datum points and link reach. PART="shoulder_axis_gauge" creates only a non-load-bearing T/S axis-spacing gauge, not a servo holder. Enter measured interfaces and export each trial part independently. Example command uses demonstration values only and must not be used as-is:

    openscad -o thigh.stl -D 'PART="thigh"' -D 'axis_pin_d=5' parametric_d2_single_leg.scad

For any non-preview part, OpenSCAD asserts if servo, horn, pin, cable connector, or pad variables remain unset. The shown 5 mm is not a recommendation. Fill servo_measurement_form.csv and enter the actual measurements in the SCAD first.

FEETECH's C018 drawing gives a 12.5 mm output-axis offset from the case longitudinal centerline (the drawing datum is interpreted as the body centerline). The SO-ARM100 STS3215_03a STEP has the axis exactly 12.5 mm from the body center and about 10.2 mm from its near case end (45.4 mm BREP length). FEETECH's nominal case length is 45.2 mm; use the SO-ARM100 holder reference length of 45.4 mm for the CAD datum relationship, so 10.2 mm from end maps to 12.5 mm from center. The nominal vendor length is not substituted for the pocket datum. Do not treat the STEP as proof that the delivered C018 is identical.

Use three separate physical fit controls in the SCAD:
- `HORN_FIT_CLEARANCE_MM`: set from the labeled v0.3 horn coupon that seats the included horn by hand without force. C010/C020/C030 correspond to +0.10/+0.20/+0.30 mm per side.
- `BODY_POCKET_CLEARANCE_MM`: signed per-side adjustment applied to the SO-ARM100 STEP pocket reference (45.4 × 24.6 × 35.5 mm). Start at 0.00 mm pending the Gauge_0 check. A positive value expands each pocket side; a negative value reduces it. If Gauge_0 fits as intended, keep zero. If too tight, choose a positive correction; if too loose, choose a negative correction. Do not infer an exact correction from a photo alone.
- `SERVO_AXIS_FROM_CASE_END_MM`: start at 10.2 mm from the near short case end. The 45.4 mm holder datum maps this to 12.5 mm from the centerline at the default.

The C018 nominal case envelope (45.2 × 24.7 × 35 mm), the 03a STEP shaft/horn geometry, the D2 link dimensions and axis positions remain fixed. SO-ARM100 README identifies the 12 V/30 kg·cm STS3215 as the follower-arm motor option; C018 is treated as the same 03a mechanical envelope for this design. The v0.3 coupon governs the horn-to-link counterbore and M3 pass-hole fit; the SO101 Assembly STEP is the reference for the spline-driven horn, center retainer screw and four-bolt horn-to-part connection.

The SCAD now has a shared `c018_servo_pocket_void()` primitive using the Base/Wrist STEP reference dimensions and BODY_POCKET_CLEARANCE_MM. The present starter still has no load-bearing shoulder-carrier outer shape to subtract it from, so this parameter is ready for the carrier CAD but does not yet yield a shoulder-holder STL.

The print form needs no caliper readings. Record the labeled horn coupon result, Gauge_0 fit (tight / acceptable / loose), and an orthogonal side photo showing the near case end, shaft and installed horn. Use Gauge_0 only for BODY_POCKET_CLEARANCE_MM and the coupon only for HORN_FIT_CLEARANCE_MM. Structural pin/fastener/cable/stop design gates remain separate engineering items and still block release of a load-bearing leg STL until resolved.

## Stops and cables

The orange rings in preview only mark joint-axis regions; they are not load-bearing stop faces. Final stop faces must be placed using the actual local angle datum and transverse position, and must bear directly between structural joint links. Servo gears, rod ends, pins, and bearings must not carry the stop impact. Check the entire requested range for collision and the stop margin outside it.

Cable channel starts from a provisional 4 mm cable OD plus 1.5 mm clearance. Replace both with the measured harness/connector. Sweep through full joint range and verify no pulling, pinching, rubbing, or interference with linkage and stops.

## Print order

1. Print the v0.3 horn-coupon layout and Gauge_0 at 100% scale.
2. With the servo unpowered, try the horn by hand and record the best labeled seat; check the body in Gauge_0 without forcing it.
3. Record the horn coupon clearance and Gauge_0 result separately. Use the coupon only for HORN_FIT_CLEARANCE_MM and Gauge_0 only for BODY_POCKET_CLEARANCE_MM.
4. Take an orthogonal side photo of the horn installed on the servo, with the near case end and output axis visible; retain 10.2 mm as the starting datum unless the photo evidence shows a different case-end relation.
5. After structural gates are cleared, print one leg, assemble unpowered, and verify links, stance, range, cable routing, stop contact, and 134 mm loaded contact distance.
6. Record changes. If any locked link length or axis position changes, notify simulation and revalidate gait.
7. After the first leg passes, verify mirrored handedness and cable exit direction separately, then print the other three.

## Items not yet approved

- Servo pocket, horn connection, and final mount STL.
- Load-bearing mechanical-stop shape and strength.
- 134 mm loaded foot contact distance after pad compression.
- Cable path and strain relief across full travel.
- Strength and safe standing of the complete robot.

The SCAD is a parametric starting point, not a substitute for physical fit or strength checks. Store measurement photos, STL hashes, material/printer settings, and revision with the first-leg test record.


## SO-ARM100 source references

- SO-ARM100 README: 12 V / 30 kg·cm follower-arm STS3215 option: https://github.com/TheRobotStudio/SO-ARM100/blob/main/README.md
- Body pocket reference: `STEP/SO101/Motor_holder_SO101_Base.step` and `Motor_holder_SO101_Wrist.step` at commit `141aea7bcac2744d92998e30268c413202a56f96`.
- Output shaft, horn and assembly relationship: `STEP/SO100/STS3215_03a.step` and `STEP/SO101/SO101 Assembly.step` at commit `141aea7bcac2744d92998e30268c413202a56f96`.
- Gauge_0 file: `STL/Gauges/Gauge_0.STL` at the same commit.


---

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

Servo mass is entered separately: two shoulder-mounted C018 motors = **110 g nominal**, excluding any kit item not yet weighed. The body-mounted shoulder DOF servo is another 55 g, owned by `base_link`, and is excluded from the detachable leg subtotal. Original Yertle shoulder reference estimate 23.31 g is not a D2 carrier estimate. D2 closed-chain crank and rod masses do not yet have a defensible single URDF owner; keep them separate until the simulator maps them or documents a lumped approximation.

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


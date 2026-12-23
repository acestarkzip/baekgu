# BAEKGU LF C018 horn-fit coupon + servo-body gauge — v0.3

## Status

**Print-preparation package.** The v0.2 horn geometry is retained as confirmed by Ace. The coupon is only a fit specimen; it is not a load-bearing robot part. The actual included horn has not yet been physically tested against it.

## v0.3 changes

- Raised the coupon support floor from **1.6 mm to 3.0 mm** beneath the horn seat.
- Added engraved **10 / 20 / 30** labels on the rim. These mean radial clearances of 0.10 / 0.20 / 0.30 mm.
- Added the upstream SO-ARM100 **Gauge_0** servo-body fit gauge to the print list and print-plate STL.

## Files to print

Recommended first print: `BAEKGU_LF_C018_coupon3_plus_Gauge_0_v0.3.stl`. It places all three coupons and Gauge_0 on one plate. Separate files are included if the printer bed or slicer layout needs a different arrangement:

The combined STL footprint is approximately **142.236 × 34.700 mm** with a maximum model height of **10.000 mm**.

| Part | File | Purpose |
|---|---|---|
| Three coupons together | `LF_C018_horn_coupon_3variant_layout_v0.3.stl` | Compares the three horn-seat clearances |
| C010 | `LF_C018_horn_coupon_C010_v0.3.stl` | 0.10 mm radial clearance; engraved “10” |
| C020 | `LF_C018_horn_coupon_C020_v0.3.stl` | 0.20 mm radial clearance; engraved “20” |
| C030 | `LF_C018_horn_coupon_C030_v0.3.stl` | 0.30 mm radial clearance; engraved “30” |
| Servo-body gauge | `SO-ARM100_Gauge_0.STL` | Checks printed servo-body fit; not a horn gauge |

Gauge_0 is provided unchanged from TheRobotStudio/SO-ARM100 at commit `141aea7bcac2744d92998e30268c413202a56f96`, path `STL/Gauges/Gauge_0.STL`. Its source dimensions from the STL bounds are about **51.236 × 34.700 × 10.000 mm**. Print at 100% scale and compare the C018 body fit by hand. The gauge checks the body envelope; it does not establish output-axis location, cable clearance, or horn fit.

## Coupon geometry and screw-clearance rule

The retained reference geometry is a Ø19.95 mm horn seat, 2.5 mm horn flange recess basis, Ø9 mm center relief, and four M3 pass holes on a 14 mm pitch circle. Variant-specific radial gaps are 0.10 / 0.20 / 0.30 mm. The 3.0 mm floor separates the coupon seat from the surface beneath it; the central and four screw holes remain through-holes.

For the final thigh coupling, select the actual screw length from the measured stack. In the assembled condition, the screw tip must not touch the servo case, and any free protrusion toward the case must be **0.5 mm or less**. Preserve adequate thread engagement in the horn/output shaft; do not shorten a screw below the needed engagement. Check the same condition on the printed coupon when testing with the horn installed on the servo.

The body-holder design is not defined by this coupon. On the C018 outline drawing, interpret 12.5 mm as the distance from the case longitudinal centerline to the output-axis center, not from the end face. The SO-ARM100 STS3215_03a STEP has the axis 12.5 mm from its body center and 10.2 mm from the near end of its 45.4 mm reference envelope. FEETECH's C018 nominal case length is 45.2 mm; this design follows the 45.4 mm SO-ARM100 holder-pocket datum so the 10.2 mm end offset maps to 12.5 mm from center. The SO-ARM100 README names a 12 V / 30 kg·cm follower-arm STS3215 option; BAEKGU treats C018 as sharing the 03a mechanical reference for initial CAD, then checks fit with the horn coupons and Gauge_0.

## Separate D2 fit parameters

Use three independent CAD values after the print check:

- `HORN_FIT_CLEARANCE_MM`: choose from the marked horn coupons, C010/C020/C030 = 0.10/0.20/0.30 mm per side. This controls the horn seat, center register, and four fastener pass holes.
- `BODY_POCKET_CLEARANCE_MM`: signed adjustment per side for the body pocket reference. Start at 0.00 mm until Gauge_0 is checked. Positive expands each side; negative reduces each side. Keep zero if Gauge_0 fits appropriately.
- `SERVO_AXIS_FROM_CASE_END_MM`: start at 10.2 mm from the near short case end. The SO-ARM100 holder pocket datum length of 45.4 mm maps this to 12.5 mm from the centerline.

The holder-pocket basis is approximately **45.4 × 24.6 × 35.5 mm**, from the SO-ARM100 `Motor_holder_SO101_Base.step` and `Motor_holder_SO101_Wrist.step` references. This is a pocket reference, distinct from the FEETECH C018 nominal case envelope of 45.2 × 24.7 × 35 mm. Gauge_0 adjusts only the body-pocket value; the horn coupon adjusts only the horn value.

## Reference dimensions

- C018 manufacturer data: 45.2 × 24.7 × 35 mm nominal body, 55 ± 1 g, 25T / OD 5.9 mm output shaft, and M3 × 6 output-shaft retaining screw.
- Horn-seat and four-hole coupon geometry: retained from v0.2 reference CAD / drawing inputs and confirmed by Ace for this coupon. Final physical fit remains to be reported after printing.
- SO-ARM100 STEP: reference model only; not used to claim that every C018 body datum is identical.

## Print setup

- Place coupons with the flat bottom on the build plate; use the Gauge_0 source orientation as supplied.
- Suggested starting profile: PLA, 0.4 mm nozzle, 0.20 mm layers, 3 walls, 4 top/bottom layers, 15–20% infill, no supports.
- Keep scale at 100%. Measure the coupon floor and gauge after printing if dimensional accuracy is being assessed.
- The earlier 30-minute target is not confirmed; check the slicer estimate for the actual printer and profile.
- Test by hand only. Do not hammer or force the aluminum horn into a coupon.

## Sources

- FEETECH ST-3215-C018 product specification: https://www.feetechrc.com/Data/feetechrc/upload/file/20240507/6385067068652648096680943.pdf
- SO-ARM100 servo reference STEP: https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO100/STS3215_03a.step
- SO-ARM100 Base/Wrist pocket references: https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO101
- SO-ARM100 horn-to-part assembly reference: https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO101/SO101%20Assembly.step
- SO-ARM100 Gauge_0 source: https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/STL/Gauges/Gauge_0.STL
- Gauge instructions: https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/README.md

The Gauge_0 mesh is included unmodified for convenience. Keep the upstream attribution when sharing the package.

The SCAD file is the editable source. The FCStd and STEP are mesh-derived solid exports that match the print STLs; use SCAD for dimensional edits.

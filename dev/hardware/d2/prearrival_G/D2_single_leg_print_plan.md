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

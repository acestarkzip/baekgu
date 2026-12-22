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
- Knee servo body is provisionally assigned to the shoulder link per the previous D2 mass package; confirm against actual assembly CAD.

## Knee-servo mounting gate

The source Yertle URDF puts each original shin joint under its thigh link. The D2 linkage model has a different assumption: servo axis S remains fixed relative to thigh pivot T while the knee/link points move with q_thigh. Therefore the current D2 calculations imply a shoulder-side fixed knee-servo housing; this is a redesign from the original Yertle topology, not a confirmed original mount. A prior C018 static-layout concept still had nearby frame/electronics intersections and was explicitly non-load-bearing. The physical D2 mount is not yet confirmed. See D2_knee_servo_mount_ownership_review.md. Do not release the shoulder mount until ownership, 3D axis datum, and full-range collision checks pass.

## CAD use

File: parametric_d2_single_leg.scad

Use PART="preview" to inspect D2 datum points and link reach. Enter measured interfaces and export each part independently. Example command uses demonstration values only and must not be used as-is:

    openscad -o thigh.stl -D 'PART="thigh"' -D 'axis_pin_d=5' parametric_d2_single_leg.scad

For any non-preview part, OpenSCAD asserts if servo, horn, pin, cable connector, or pad variables remain unset. The shown 5 mm is not a recommendation. Fill servo_measurement_form.csv and enter the actual measurements in the SCAD first.

The servo nominal envelope 45.2×24.7×35 mm is not enough to finalize a pocket. Also measure shaft center offsets from a case datum, output pilot, horn splines/bolt pattern and angle, mounting ear/holes, and cable/connector envelope. Pin/fastener and foot-pad loaded thickness require separate measurements.

## Stops and cables

The orange rings in preview only mark joint-axis regions; they are not load-bearing stop faces. Final stop faces must be placed using the actual local angle datum and transverse position, and must bear directly between structural joint links. Servo gears, rod ends, pins, and bearings must not carry the stop impact. Check the entire requested range for collision and the stop margin outside it.

Cable channel starts from a provisional 4 mm cable OD plus 1.5 mm clearance. Replace both with the measured harness/connector. Sweep through full joint range and verify no pulling, pinching, rubbing, or interference with linkage and stops.

## Print order

1. Complete measurement form and update the parameter file.
2. Print a clearance coupon and pin-hole gauge first; check by hand without forcing the servo.
3. Print one leg, assemble unpowered, and verify links, stance, range, cable routing, stop contact, and 134 mm loaded contact distance.
4. Record changes. If any locked link length or axis position changes, notify simulation and revalidate gait.
5. After the first leg passes, verify mirrored handedness and cable exit direction separately, then print the other three.

## Items not yet approved

- Servo pocket, horn connection, and final mount STL.
- Load-bearing mechanical-stop shape and strength.
- 134 mm loaded foot contact distance after pad compression.
- Cable path and strain relief across full travel.
- Strength and safe standing of the complete robot.

The SCAD is a parametric starting point, not a substitute for physical fit or strength checks. Store measurement photos, STL hashes, material/printer settings, and revision with the first-leg test record.

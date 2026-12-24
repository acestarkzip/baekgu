# D2 first-leg servo zero and calibration plan

**Status: procedure prepared; no physical calibration performed.** Apply after the one-leg assembly has passed unpowered fit checks and the actual servo communication/configuration is known.

## Locked stance and actuator ownership

- One-leg fixture pose: shoulder neutral, q_thigh = 0.35 rad, q_knee = -0.52 rad.
- Thigh servo case and knee servo case are both fixed to the shoulder link. Thigh actuator axis is T; knee actuator axis is S.
- Knee actuator drives the D2 S-C crank, B-C, A-P, K-P linkage.
- URDF q_knee = 0 (straight knee) is outside the permitted knee range. Never use it as a home/calibration pose.
- The owner-requested physical joint working ranges are thigh [-0.05, 0.70] rad and knee [-1.20, -0.30] rad. Actual policy clipping, software limits and servo-register configuration are not yet implemented or verified. The earlier wider simulation envelope is historical. Mechanical stops are backup protection, not normal homing features.
- S motor angle depends on both joint angles: a fixed servo register window cannot by itself express an exact knee joint limit over every thigh angle. Validate and clip in joint coordinates, use the coupled D2 mapping, and confirm physical feedback/zero and allowable motor travel before selecting register settings. See ../prearrival_I/README.md.

## Owner-selected limit hierarchy (design only)

1. Interpret the policy output as joint targets using the policy's documented action scale and offset. Clamp the resulting thigh and knee **joint targets** to [-0.05, +0.70] and [-1.20, -0.30] rad before the D2 motor mapping. Account for any trajectory interpolation so intermediate commands also stay inside the requested range.
2. Use calibrated joint feedback and the continuous coupled D2 mapping to monitor actual motion. A clipped command does not alone prove that the moving joint stayed inside its bound during lag, inertia or disturbances. Failure and communication-stop behavior still needs to be designed and tested.
3. Configure verified servo position registers as a slightly wider final safety envelope, only after device semantics, actual positions, branch continuity, zero/sign, reachable extrema and tolerances have been measured. The fixed S servo register range cannot alone express every knee-relative bound because m depends on both joints; it does not replace joint-space limiting. Register values and the size of the extra margin are not yet selected or written.
4. Retain physical stop candidate targets at thigh [-0.07, +0.72] and knee [-1.22, -0.28] rad (0.02 rad outside the requested working limits), pending actual stop geometry, tolerance, deceleration and structural load verification. These are design targets, not a claim that functional stops already exist. Confirm actual register behavior and physical overtravel clearance before any powered motion.

No policy, controller, register, servo or physical stop has been modified by this record.

## Preparation (unpowered)

1. Confirm all three servo labels/IDs for the first leg, actual C018 variants, supported protocol, baud rate, position mode, encoder count/scale, wrap behavior, and configured limits. Do not assume 4096 counts maps directly to a writable 0…4095 position register until verified.
2. Check the printed fixture references the actual T, S, and K axes. Align stance using the jig, not a presumed encoder midpoint.
3. Check actual horn spline, bolt pattern, and clocking. Do not force the horn or back-drive a geared servo unless supplier guidance allows it.
4. Record each servo serial/ID and its installed owner link. Keep the leg mechanically supported.

## Reference count and sign

For each leg axis, record the live encoder count at the fixture stance as n_ref and the observed physical sign s in {-1,+1}. Establish sign only after an approved, isolated, unloaded, current-limited motion check. Do not copy signs across mirrored legs.

For the thigh axis, the stance-relative command is:
n_cmd = n_ref_thigh + s_thigh * counts_per_rev/(2*pi) * (q_thigh - 0.35)

For the knee axis, use the validated continuous D2 motor mapping m(q_thigh,q_knee):
n_cmd = n_ref_knee + s_knee * counts_per_rev/(2*pi) * unwrap(m(q_thigh,q_knee)-m(0.35,-0.52))

The knee mapping depends on both q_thigh and q_knee. Do not use a constant 1:1 mapping or a single fixed torque ratio over the full gait. Keep the mapping branch continuous. Record actual counts-per-revolution and supported travel from the device.

## Controlled verification sequence

1. With power disconnected, align the stance fixture and record the reference pose and horn index.
2. Remove the fixture before any powered motion. Check E-stop, separate servo power, current limits, communication, and all three axis IDs.
3. If the hardware lead approves powered motion, jog only one unloaded servo at a time through a small safe increment; verify observed direction and encoder feedback, then update n_ref/sign. Stop on unexpected motion, current, sound, or temperature.
4. Verify the D2 thigh/knee command mapping at stance and a few interior positions at low speed with the leg supported. Do not drive into hard stops or the mathematical knee-zero pose.
5. Save all raw counts, angles, firmware/mode settings, and the D2 model revision in D2_zero_calibration_record.csv before any loaded standing test.

No powered test was performed as part of this preparation. Do not use the procedure to authorize a loaded test; current limits, power source, E-stop, and supervision must be in place first.

## IMU calibration

After mounting the IMU rigidly near the body COM, record sensor-to-base_link rotation and translation. Confirm the board axes against URDF +X forward, +Y left, +Z up. With the robot stationary, record gyro bias; verify gravity direction in the policy frame and check angular-rate signs by a small manual tilt. Store sensor model, sample rate, filter, transform, and bias with the calibration record.

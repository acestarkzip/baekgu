# C018 thigh-servo interference — pre-arrival design note

**Status: reference STEP proxy only; not a D2 clearance pass or print release.** The simulated/fixture stance remains fixed at thigh 0.35 rad, knee -0.52 rad. This sweep did not change T, K, 130 mm thigh length, knee linkage dimensions, or the zero fixture.

## Search

- Servo proxy: SO-ARM100 `STS3215_03a.step`, not the delivered ST-3215-C018.
- Thigh geometry: original Yertle femur proxy, rotated about T using the preliminary URDF/CAD mapping.
- Focus range: q_thigh 0.55…0.76 rad at 0.01 rad spacing (22 poses).
- Search variable: servo case roll around the output axis, 0…350° in 10° steps (36 rolls; 792 pose/roll samples).
- Collision metric: exact CAD common volume with the original femur; 0 means no intersection. The 2D D2 linkage and knee-side moving links are not in this scan.

## Results

| Case roll | Max motor/femur overlap in 22 poses | Motor vs Holder B body | Motor vs outer shoulder | Motor vs original servo arm | Reading |
|---:|---:|---:|---:|---:|---|
| 90° (existing reference pose) | 8.085 mm³ | 0.000 mm³ | 0.000 mm³ | 117.284 mm³ | Best balance among sampled angles; still intersects femur and the original arm is obsolete for D2. |
| 140° (least femur overlap sampled) | 8.053 mm³ | 1422.830 mm³ | 2409.566 mm³ | 154.162 mm³ | Femur reduction is negligible; creates major shoulder/carrier clashes. Reject as a simple roll fix. |

No 10°-spaced roll candidate removed the motor/femur intersection across the target range. Roll-only redesign is therefore not a useful fix in this reference assembly.

## Recommended design direction

1. Keep the T output axis and shoulder-fixed motor owner unchanged.
2. Preserve the stance and zero fixture at 0.35/-0.52 rad, and preserve the 130 mm T–K center distance.
3. After C018 case/horn measurements, construct the **swept motor-case envelope** for q_thigh 0.55…0.76 rad and form a local relief on the proximal thigh. Keep the T bearing/pin boss and the main tensile/compressive load path intact; add the selected manufacturing clearance to the measured envelope.
4. Replace the original servo arm with the D2 S-C crank/link solids and redo the complete two-joint sweep. This scan cannot validate D2 crank/rod clearance.
5. Only if the C018 shape or required T-axis output interface makes the proximal relief structurally unacceptable, explore a new transverse stack-up/shaft adapter. Do not shift T or silently change D2 linkage lengths.

The current reference STEP has overall BREP bounds 45.4×24.8×39.6 mm while C018 nominal case size is 45.2×24.7×35 mm. Some overlap may be due to reference-only end/output features, but that is unconfirmed; use tomorrow's measurements before cutting geometry. Photos can settle model, accessories and orientation but not the clearance dimensions precisely.

## Files

- `thigh_servo_roll_summary.csv`: one summary row per 10° roll.
- `thigh_servo_roll_sweep_055_076.csv`: full 792-row roll/pose sample.

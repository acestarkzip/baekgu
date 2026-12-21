# BAEKGU C018 linkage optimization C — 2026-12-21
**PRELIMINARY / SIMULATION INPUT ONLY / NOT FOR PRINT / PHYSICAL NOT_RUN**

## Frozen constraints
Knee-back, q_thigh 0.35, q_knee -0.52 rad stance. Full rectangle thigh [-0.35,1.57], knee [-1.57,-0.23]. Thigh 130 mm, shin to foot 134 mm, hip x +115/-124 mm, mass goal <=2.2 kg; unchanged. Planar CAD T/S axes fixed. Actual servo dimensions and spline/zero unconfirmed. No changes to upstream CAD/URDF, robot mass or learning code. User-provided 4.71 rad/s is assumed motor speed; not sustained speed under load.

## Results (all approximate)
Positive derivative branch; same CAD crank phases in C1–C4. Nominal full-range extrema on 241x241 grid (58,081 points). Exact planar circle tangency and selected-branch numerator-root checks also performed, see JSON. Ratios are |motor torque / knee joint torque| for an ideal frictionless linkage, thigh held fixed. Speed = 4.71/|dm/dq_knee|. Original has a selected-branch singularity, so any finite sampled peak is not a true upper bound.

| Candidate | stance ratio | sampled max ratio | sampled min knee speed rad/s | continuous planar singularity check | +/-0.1 mm screen |
|---|---:|---:|---:|---|---:|
| Original | 1.521 | 5134.53 (unbounded near singularity) | 0.495 | singular | 0/200 |
| C1 minimal relative change | .976 | 2.785 | 3.059 | none | 82/200 |
| C2 min max crank | .978 | 2.804 | 3.060 | none | 80/200 |
| C3 margin (primary Claude input) | .932 | 2.515 | 3.161 | none | 188/200 |
| C4 large | .765 | 1.051 | 3.139 | none | 200/200 |
| X1 phase change — NOT APPROVED | .970 | 2.475 | 3.319 | none | 197/200 |

C3 is the primary **simulation** candidate, NOT a final mechanical choice. Its short rocker radius 63.82 mm is 2.66x original, so housing/collision/mass risk is considerable. C1 smaller but tolerance margin insufficient. C4 is oversized. X1 shifts the knee crank phase by -0.54553 rad (-31.26 deg) and the short rocker phase by -0.23454 rad (-13.44 deg), in the CAD planar coordinates; this is NOT length-only and needs explicit user approval before CAD adoption. X1 is an exploratory tradeoff only, no changes made. No global optimum claim. Search bounds were engineering exploratory assumptions, not measured fit limits. Tolerance screen is 200 random independent uniform length variations ±0.1 mm (61x61 grid, no angle/axis errors, fixed seed); not a statistical manufacturing yield or worst-case certificate.

| Pin-center distance mm | Original | C1 | C2 | C3 | C4 | X1 |
|---|---:|---:|---:|---:|---:|---:|
| T–A long rocker | 26.89 |36.53|50.04|51.90|80.71|22.70|
| T–B short rocker |24.00|51.64|50.04|63.82|90.57|27.47|
| S–C servo crank |24.00|37.71|36.15|49.57|71.75|31.14|
| K–P knee crank |23.94|19.40|23.81|39.01|85.00|27.52|
| A–P long link |131.00|146.79|155.93|142.08|125.43|125.88|
| B–C short link |28.28|34.47|33.61|38.29|46.44|31.92|

## Claude integration
- linkage_sweep.csv = C3, same 49x35 grid as B; linkage_sweep_dense_C3.csv = 241x241. Each other candidate has own sweep. Header retains six B columns first, then explicit absolute torque ratio, fixed-thigh knee speed, relative stance motor angle, closure margins, valid_closure (not a collision/pass flag).
- Use radians and N·m. Let m1=q_thigh, m2=m(q_thigh,q_knee), a=dm_dthigh, b=dm_dknee. J=[[1,0],[a,b]]. Ideal virtual work: motor_knee_tau=tau_knee/b; motor_thigh_tau=tau_thigh-a*tau_knee/b. Motor velocity m2dot=a*q_thigh_dot+b*q_knee_dot. If motor signs invert, transform signed torque and velocity together. Do not multiply both joint torques by a single ratio. Fixed-thigh speed is not coupled gait speed; torque-speed curve and thermal limit remain unverified.
- At stance C3 a=1.39656, b=1.07323, |1/b|=.93177. Compare against original 0.99986, 0.65730, 1.52138. Sim evaluation must include thigh actuator coupling, speed, torque, mass/inertia changes once CAD design is known. Test original and C1/C3 separately; X1 optional sensitivity only. Do not change the training policy merely based on this model.
- For numerical use, interpolate a,b inside the grid, reject extrapolation; better call evaluate() with the chosen candidate dimensions. No clipping around singularities to hide failures. Actual pin centers/phase/URDF transforms must be calibrated before enabling hardware. Dense grid extrema not rigorous global torque/speed bounds. Analytic selected-branch singularity check assumes exact planar rigid geometry and no shape/stop interference.
- Reproducibility: original CAD from Yertle_Single_v2.step, B's kinematics_review.py coordinates; numpy/scipy. See optimize_linkage.py, broad.py, refine.py, robust.py, phase.py, export_results.py. JSON search outputs saved. Run export_results.py to regenerate tables; phase script is exploratory.
- Source reference: repository simulation/yertle.urdf blob 3e24d20c776e949f32076d08c06cdfe2b8795539 (all thigh/shin axes +Y; checked upstream joint origin offsets). The retrieved URDF still has original limits; gait-c018/apply_knee_back.py blob ee733eb418e4da92f6d9c00e45148437bc14b3c5 mirrors limits locally. User-supplied target limits used for this calculation. Neither file edited.

## Next mechanical gate
Confirm actual servo and horn measurements. User/Claude review C3 vs X1 first; do not commit a phase change absent approval. After choosing geometry, check swept 3D clearance, casing fastening, bearing support, crank/pin sections, mass, cable exits, mirrored legs and joint stops. Only then produce nonload fit coupon and single leg STL. All physical checks NOT_RUN.

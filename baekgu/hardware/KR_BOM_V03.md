# KR BOM v0.3 — 2026-12-18
Purchase HOLD. All new simulator results NOT_RUN until operator execution.

## Existing evidence
Operator screenshots in chat at ~10:19–10:20 KST show HWANGGU yellow and HEUKGU black shell in Isaac Sim 5.1.0, with four legs visible. White BAEKGU already observed and fixed-base 12/12 PASS (7ffe11f). Yellow/black visual-only PASS; their dynamics and full G01 remain NOT_RUN. Original 30 s standing final CSV not provided. No raw image archive is claimed.

## Catalog and mechanical differences
Original BOM design/README.md names SPT5435LV-180W x12, 6V SBEC 20A, PCA9685, 25T horns, long/short links and bearings. Source URLs in servo_profiles_v03.py. Catalog retrieved 2026-12-18; not a purchase/stock verification.
- SPT 180W: 35 kgf.cm at 6V, .14s/60deg, 70g, 40.5x20x40.5mm, 25T Futaba, PWM, 180deg, no external angle feedback per catalog. Continuous torque unknown. Catalog rated current 1.4A is not rated torque.
- ST3215 C018: 30 kgf.cm at 12V, .222s/60deg, rated 10 kgf.cm, 55 +/-1g, A/B/C 45.2/24.7/35mm, 25T OD5.9mm, TTL, 360deg. Vendor voltage range and gear material differ across documents. Rated torque is not a verified thermal duty cycle.
- XL430: 1.4 Nm and 57rpm at recommended 11.1V, 1.5 Nm/61rpm at 12V. 28.5x46.5x34mm. e-manual 57.2g vs US listing 65g; US listing estimates continuous torque .28 Nm at 11.1V (20% stall). TTL protocol 2, no current-control mode in model e-manual; present load inferred. New horn/frame system, not 25T RC horn. 
- TD8320: 20.5 kgf.cm and .22s/60deg at 4.8V; manufacturer page contradicts itself for 22.8 kgf.cm at 7.4 vs 8.4V; exclude high-voltage point. 40.8x20.5x40mm, 60 +/-5g, PWM. Spline, hole pitch, usable travel, continuous torque and stall current unknown.
- Bounding-box comparison is not fit: SPT width 20 vs TD 20.5 and ST B=24.7; XL different form factor. Dimensions not aligned to verified CAD datum. Candidate STEP, output shaft position, mounting hole pitch, horn offset, cable bend, swept link clearance, backlash and actual samples absent. No drop-in claim.
- 12-motor catalog mass: SPT .840kg; ST .660kg nominal; XL .6864–.780kg; TD .660–.780kg. Do not add these to URDF 1.825kg: mass allocation of upstream base 1.5kg and 13x.025kg unknown. Box inertia is only uniform cuboid proxy about its center, not rotor/reflected inertia or true link inertia. XL mass conflict deliberately not reduced to one value. ST tolerance +/-1g. No calibrated mass/inertia applied to USD.

## 12-channel mapping from original firmware
Joint order in this table is by leg, not Isaac tensor index. Source software/ESP32/firmware/yertle_lib.h defaultLimits, ServoId, defaultDirection, servoOffsets and yertle_lib.cpp angleToPWM / Ik. Offset is upstream PWM channel units, not radians. Directions apply to firmware PWM mapping only, not a verified motor/joint transform.

| leg | shoulder channel/direction/offset | thigh | shin |
|---|---|---|---|
| lf | 15/1/-62 | 11/1/9 | 7/0/0 |
| rf | 14/1/17 | 10/0/-144 | 6/1/0 |
| lb | 13/0/-45 | 9/1/-88 | 5/0/66 |
| rb | 12/0/-116 | 8/0/-66 | 4/1/0 |

All four shoulders -45..45deg, thighs -90..20deg, shins 13..90deg in firmware and approximately in URDF. Firmware IK uses 13cm+13cm nominal segments; URDF thigh-to-shin origin 0,0,-.130m. Existing long/short link geometry means no verified unit transmission ratio, especially shin linkage. For every joint define r=d(motor output angle)/d(joint angle), tau_joint=eta*r*tau_motor, omega_motor=r*omega_joint (local Jacobian; not constant in general). Actual r, eta, backlash, offsets and travel coverage unknown for all 12. Screen with r=1, eta=1 only; optional r sensitivity is not a linkage solution. FreeCAD inventory script lists STEP solids/cylinders in mm without modifying original; need identify parts and mates in assembly and extract pivot centers, axis, link lengths, interference across sweep. Installation fit NOT_VERIFIED. Do not modify original design.

## Simulation
Use same white USD for all tests. Explicit PD command proxy Kp25 Kd.5, dt 1/120s, zero implicit stiffness/damping; torque saturation versus speed computed per step. Baseline retains rectangular inherited 3Nm/10rad/s cap but uses new explicit PD, NOT same solver as earlier successful implicit baseline. Candidate curve linear from stall/no-load endpoints, symmetric magnitude approximation, not measured N-T or regeneration model. No thermal/current/battery physics. Peak is optimistic short-duration envelope; 30s peak case is not a valid thermal test. Derated20 is same hypothetical 20% fraction for all, not a manufacturer rating. Rated scenario ST/XL only, XL estimated. Delay 0ms default and optional artificial 0–100ms quantized to physics steps; real command latency unknown; PWM frequency and baud do not establish end-to-end delay. Joint velocity hard cap and commanded torque proxy logged; applied motor torque not measured. CAD/geometry, inertia and ratios are intentionally held constant. Failures under explicit PD do not prove hardware infeasibility; compare to explicit baseline first. G01 status unchanged.

Run servo_screen_v03.py for each motor/mode with separate output. Fixed-base +.1rad joint steps, 30s free stance; stop on nonfinite/limit/fall. Summary per joint: tracking error, maximum commanded torque, max velocity, saturation fraction; no contact coverage. Do not use for procurement or hardware drive. Next: G01 repeat/contact checks, measure CAD, source candidate drawings, validate single servo on approved bench, fit and electrical review, only then purchase gate.

# Knee linkage ratio tables (preliminary)

The original Yertle knee servo sits on the body and drives the knee through a linkage, so the
servo torque is not the simulated knee joint torque. `eval_walk_load.py --linkage <csv>`
converts thigh and knee torque/speed to the servo side.

| File | Source | Status |
|---|---|---|
| [yertle_original_prelim.csv](yertle_original_prelim.csv) | Original Yertle CAD link lengths, planar closure, 49 x 35 grid over thigh -0.35..1.57, knee -1.57..-0.23 rad. Computed 2026-12-21 in a separate CAD session (holder B package). | Preliminary: URDF zero and sign assumed, no stops or collisions, not measured |

Servo/knee torque ratio (1 / dm_dknee) at thigh 0.35: knee -0.9 about 1.19, -0.52 about 1.52,
-0.37 about 2.0, -0.27 about 4. Replace with the redesigned crank lengths and with measured
servo angles after assembly.

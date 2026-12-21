# Knee linkage ratio tables (preliminary)

The original Yertle knee servo sits on the body and drives the knee through a linkage, so the
servo torque is not the simulated knee joint torque. `eval_walk_load.py --linkage <csv>`
converts thigh and knee torque/speed to the servo side.

| File | Source | Status |
|---|---|---|
| [yertle_original_prelim.csv](yertle_original_prelim.csv) | Original Yertle CAD link lengths, planar closure, 49 x 35 grid over thigh -0.35..1.57, knee -1.57..-0.23 rad. Computed 2026-12-21 in a separate CAD session (holder B package). | Preliminary: URDF zero and sign assumed, no stops or collisions, not measured |
| [step_c/](step_c/) | Crank/link length optimization (STEP C), same CAD session, 2026-12-21. Leg lengths, hip positions, knee-back and stance 0.35/-0.52 unchanged. One sweep CSV per candidate on the same grid, plus scripts, servo zero definition, calibration template, jig coordinates and a draft one-leg BOM. Details: [step_c/GPT_README.md](step_c/GPT_README.md). The 11.9 MB dense C3 grid and a duplicate of the original sweep were left out. | Preliminary ideal planar model, NOT FOR PRINT; X1 changes pin angles and needs Ace's approval |
| [step_d/](step_d/) | Coupled optimization (STEP D), same CAD session, 2026-12-21: adds the thigh reaction ratio R = dm/dthigh ÷ dm/dknee to the objective and allows pin angle changes (Ace allowed X1-style candidates). D1–D5 sweeps on the same grid, scripts, held-out tolerance screen. Details: [step_d/GPT_README.md](step_d/GPT_README.md). Stance R: X1 0.863, D2 0.745, D4 0.768, D5 0.703. | Preliminary ideal planar model, NOT FOR PRINT |

STEP C candidates (CAD session numbers; servo/knee torque ratio at stance, max over the joint range, min knee speed at 4.71 rad/s with thigh fixed, ±0.1 mm length screen):

| Candidate | Stance ratio | Max ratio | Min knee speed | ±0.1 mm screen | Note |
|---|---:|---:|---:|---:|---|
| Original | 1.52 | unbounded (singular) | 0.50 | 0/200 | |
| C1 minimal change | 0.98 | 2.79 | 3.06 | 82/200 | |
| C3 margin | 0.93 | 2.51 | 3.16 | 188/200 | short rocker 63.8 mm (2.7x original) |
| C4 large | 0.77 | 1.05 | 3.14 | 200/200 | cranks too large |
| X1 pin angle change | 0.97 | 2.47 | 3.32 | 197/200 | not length-only, unapproved |

At stance C3 also has dm/dthigh 1.40 (original 1.00), so the thigh servo carries more of the knee
reaction. Compare candidates with servo-side walking torque, not the stance ratio alone.

Servo-side walking comparison with the stance 4 policy (2026-12-21, one rollout, 2.3 kg): the
thigh servo becomes the worst actuator for every candidate. Moving RMS / rated: original
198–235%, C1 206–245%, C3 180–213%, C4 147–172%, X1 132–153%. Thigh reaction ratio
(dm/dthigh ÷ dm/dknee) at stance: 1.55, 1.53, 1.31, 0.99, 0.86. Full table in the
[gait record](../README.md#서보-기준-링크-비교-2026-12-21-학습-없음-자세-4-정책-그대로).

Original-linkage servo/knee torque ratio (1 / dm_dknee) at thigh 0.35: knee -0.9 about 1.19, -0.52 about 1.52,
-0.37 about 2.0, -0.27 about 4. Replace with the redesigned crank lengths and with measured
servo angles after assembly.

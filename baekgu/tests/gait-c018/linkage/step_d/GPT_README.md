# BAEKGU C018 STEP D — coupled actuator linkage optimization
2026-12-21 · PRELIMINARY / SIMULATION INPUT ONLY / NOT FOR PRINT / PHYSICAL NOT_RUN

## Why
Claude stance-4 rollout (2.3 kg, same joint trajectories converted to servo side): movement RMS/rated C3 180–213%, X1 132–153%; thigh reaction contributed strongly. Source: https://github.com/acestarkzip/baekgu/blob/main/baekgu/tests/gait-c018/README.md (servo-side linkage comparison). This package does NOT rerun Isaac Lab or report new walking torque RMS; it optimizes ideal planar geometry. User now allows X1-style pin angle changes as candidates.

Frozen: thigh 130 mm, shin to foot 134 mm, hip +115/-124 mm, knee-back; stance (0.35,-0.52) rad; full ranges thigh [-0.35,1.57], knee [-1.57,-0.23]. Neither axis locations nor URDF nor training policy changed. Max mass target 2.2 kg, 2.3 kg test mass.

## Formula
With m1=q_thigh and m2=m(q_thigh,q_knee), a=dm_dthigh, b=dm_dknee, J=[[1,0],[a,b]].
tau_m2=tau_knee/b; tau_m1=tau_thigh-(a/b)*tau_knee.
m2dot=a*q_thigh_dot+b*q_knee_dot. Signs must be preserved; use measured motor rotation signs later. Reaction coefficient R=a/b; absolute value for sizing. In this planar two-stage model R is independent of the second transmission stage (the common derivative multiplier cancels); geometry of the long-link stage primarily changes it. Fixed-thigh knee speed at 4.71 rad/s motor no-load speed = 4.71/abs(b), not actual loaded speed nor simultaneous-motion speed. Do not use a constant stance ratio for full trajectories.

## Results
Nominal 241x241 grid (58081 combinations per candidate); continuation / no singularities via analytic circle margin and numerator-root checks on same selected CAD branch. No collisions/strength/stops/thermal check, physical sign and zero not calibrated. Uniform-grid RMS of reaction coefficient is NOT motion/torque RMS.

| Candidate | stance R | max abs R | grid RMS R | stance knee torque ratio | max knee ratio | min fixed-thigh knee speed rad/s | independent ±0.1 mm and ±0.5° screen |
|--|--:|--:|--:|--:|--:|--:|--:|
| C3 | 1.301 | 3.149 | 1.359 | .932 | 2.515 | 3.161 | not run held-out |
| X1 | .863 | .863 | .813 | .970 | 2.475 | 3.319 | not run held-out |
| D1 | .755 | .779 | .729 | .936 | 2.207 | 3.251 | 177/200 |
| D2 | .745 | .770 | .717 | .944 | 2.195 | 3.256 | 184/200 |
| D3 | .753 | .782 | .732 | .949 | 2.212 | 3.258 | 186/200 |
| D4 | .768 | .785 | .735 | .931 | 1.839 | 3.266 | 161/200 |
| D5 | .703 | .741 | .681 | .943 | 2.758 | 3.188 | 200/200 |

D5 primary for simulation: stance reaction 18.5% below X1, 46.0% below C3; uniform-grid reaction RMS 16.2% below X1. Tradeoff: max knee torque ratio worse than X1 (2.758 vs 2.475), still under 3 nominal. D2 alternate to balance both; D4 improves max knee ratio but larger crank and weaker tolerance screen. D5 held-out samples worst stance ratio .964, max knee ratio 2.826, min speed 3.036, stance reaction .713, max reaction .747. This is a random screen, not a worst-case or production yield certificate. 200 additional tuning samples separate from held-out; D5 constraint-generation used tuning set. Screen criteria stance knee ratio <=1, max <=3, min speed >=3, positive closure, transmission signs consistent and stance reaction below nominal X1. X1/C3 screening in JSON additionally uses this stricter reaction criterion, so their counts differ from STEP C. Sample tolerances are hypothetical and not supplier/printing tolerances. D5 still needs full motion-dynamics evaluation. No global optimum claim.

## D5 pin center distances (mm)
T-A 20.65686, T-B 24.68480, S-C 33.40798, K-P 28.00168, A-P 128.04255, B-C 35.89050. These are optimization model values, not toleranced machining dimensions. Relative to original CAD, P phase -0.6382464 rad (~-36.57°) and B phase -0.59490047 rad (~-34.09°), see exact rounded model values in JSON. Rotation in local U rear/V up plane, not servo encoder offset. Max crank radius 33.41 mm (~39% greater than original 24 mm servo crank). Long link length 128.04 mm vs original 131 mm. T/S/K positions unchanged. D5 a=.74575,b=1.06081 at stance; R=.7030. Predicted entire motor angle span 2.334 rad (133.72°), before calibration/limits.

## Handoff to Claude
- linkage_sweep.csv = D5; also separate D1–D5 tables, 49x35 full rectangle, existing six header columns preserved and added signed/absolute reaction columns. No extrapolation outside domain. Use dm_dthigh and dm_dknee directly, NOT precomputed RMS values.
- Compare X1 (already in repository) vs D2, D4, D5 using identical stance-4 trajectory, mass 2.3 kg, no retraining first. Report each actuator RMS, peak, saturation, speed, individual joint and total current estimates, standing and movement including turning. Then assess 1.8/2.0/2.2/2.3 kg mass sensitivity; if improved, train with actual servo-side torque/velocity constraints. Do not lower thermal/torque criteria just to obtain a pass.
- Input files preserve the old schema. Candidate_comparison.csv/json, heldout_tolerance.json, jig_stance_coordinates.csv; no CAD print files yet. D5 selected only as first SIM candidate, not a physical design release.
- Reproduction: model.py, optimize_D.py, extra.py, robust_D.py, validate_D.py, validation_helpers.py, heldout.py; numpy/scipy. Run validate_D.py and heldout.py from this directory using saved candidate JSONs. Optimization scripts are provided; extra.py writes D4, robust_D.py writes D5 separately; combine their outputs into extra_candidates.json if rerunning optimization. Geometry is copied from STEP C CAD-derived planar model and provisional URDF zero assumptions.
- Next CAD gate: actual C018 and horn measurements, actual URDF phase mapping, body and link swept clearance, bearing and pin structural review, size/weight; only after candidate acceptance and physical test plan. No production STL; no GitHub change.

# D2 knee-servo mount ownership and fit review

**Owner decision (2026-12-22): LOCKED D2 DESIGN ASSUMPTION.** The thigh-servo body and knee-servo body are both fixed to the shoulder link, the side that does not rotate with the thigh. The knee is driven by the D2 linkage S-C crank, B-C, A-P, and K-P. Do not put either housing on the moving thigh in this design revision.

The design owner is confirmed. The exact load-bearing 3D holder, measured C018 datums, and full-motion clearance are still being verified.

## Why the mass/linkage mapping uses shoulder

In the D2 planar linkage model, the thigh pivot T is the reference and the knee-servo axis S stays fixed while K and linkage points move with q_thigh. This is the selected kinematic convention. The servo body reference therefore stays on the shoulder-side parent frame, while the actuator rotates its crank about S.

URDF parent/child relations define joint kinematics. They do not by themselves define where the physical servo housing is fixed. The original Yertle URDF is therefore not evidence against the owner-confirmed D2 body placement.

The mass manifest assigns both thigh-servo and knee-servo housing masses to the per-leg shoulder link. Their mass is still the 55 g nominal value; COM and inertia are unmeasured.

## Static 3D envelope result

A previous FreeCAD reference assembly check placed the SO-ARM100 STS3215_03a STEP proxy at T (thigh servo) and S (knee servo), with its CAD body rolls set to 90° and 270°. The whole STEP proxy BREP bounding box is 45.4 × 24.8 × 39.6 mm, so it is not the delivered BrainUs C018 measured case. The product page's 45.2 × 24.7 × 35.0 mm is nominal; actual case, shaft, horn, and cable remain unmeasured. In this candidate static arrangement:

| Pair/check | Result |
|---|---:|
| Thigh vs knee motor-body overlap | 0 mm³ |
| Each motor body vs provisional carrier body | 0 mm³ |
| Each motor body vs inner/outer shoulder and electronics plate | 0 mm³ |
| Thigh motor body vs original femur | 8.072 mm³ |
| Thigh motor body vs original servo arm | 117.284 mm³ |
| Knee motor body vs original servo arm | 26.028 mm³ |
| Provisional carrier vs outer shoulder | 13.714 mm³ |

**Interpretation:** this sampled static arrangement does not show that two servo bodies at T/S are impossible. It is also not a clean fit pass: original servo-arm geometry intersects both envelopes, the thigh motor has a small femur intersection, and the provisional carrier intersects the outer shoulder. The original arms must be compared with the replacement D2 linkage and the carrier must be revised. No full-range moving-link collision check or structural/load check was run. The STEP motor is a reference model, not a measurement of the delivered C018 plus horn/cable.

## CAD and simulation gates

1. Keep thigh and knee motor housings on the shoulder link in all D2 files and mass rows.
2. Use actual C018, horn, bolt, and cable measurements to place both housings at T and S.
3. Repair carrier/outer-shoulder intersection and remove conflicts with original arms/femur while retaining D2 pin centers and the locked 130/134 mm reach.
4. Check the four-bar moving links and both motor bodies throughout the full thigh/knee ranges, plus shoulder range and mirrored legs.
5. Check that hard-stop loads pass through structural links and not servo gears, horns, or cable.
6. Recompute linkage and servo-load results only if the S/T datum, linkage geometry, actuator ownership, or joint-angle convention changes.

## Sources

- Owner-confirmed D2 actuator-ownership instruction in the project conversation, 2026-12-22.
- D2 source model: experiments/gait-c018/linkage/step_d/model.py.
- D2 pin reference: experiments/gait-c018/linkage/step_d/jig_stance_coordinates.csv.
- Original assembly reference: design/CAD/Yertle_Single_v2.step.
- Original URDF: simulation/yertle.urdf; used for kinematic joint definitions only, not inferred actuator housing location.

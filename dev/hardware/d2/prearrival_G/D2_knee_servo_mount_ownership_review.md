# D2 knee-servo mount ownership review

**Status: geometry-model interpretation checked; physical D2/C018 mount is not validated.**

## Finding

The purchased actuator is STS3215-C018. D2 is the candidate linkage and does not itself establish that the physical motor body fits the original Yertle mount.

The preserved Yertle URDF represents the original knee joint as a child of the thigh link. For example, joint lf_shin has parent lf_thigh, child lf_shin, and a 130 mm joint origin. This records the original direct knee-joint topology; it does not prove where a redesigned D2 remote actuator case should be mounted.

The D2 planar linkage model instead holds knee-servo axis S fixed in the coordinate frame of thigh pivot T while the knee point K and moving linkage are transformed with q_thigh. That model therefore assumes the knee-servo case is fixed to the non-thigh-moving parent side, provisionally named the shoulder-side structure in the current package. This is a model inference from the transform, not physical confirmation from the original URDF.

## Design consequence

If the C018 knee servo body is attached to the moving thigh, the current D2 motor-angle mapping and its derivative/load calculations do not match the hardware. Recompute the linkage mapping before using those results.

If the intended design keeps S fixed to the shoulder-side parent, this is a remount from the original Yertle knee topology. The mount, C018 case retention, horn/shaft datum, linkage clearance, and load path need to be designed and checked as new hardware.

A previous C018 static assembly concept review found unresolved nearby intersections with the circuitry mounting plate and inner shoulder, plus a small outer-shoulder intersection. That concept was explicitly non-load-bearing and is not a fit pass. It must not be treated as validation of the D2 mount.

## CAD gate

Do not release the shoulder mount in parametric_d2_single_leg.scad as a production part until all of the following are done:

1. Confirm which physical part carries the C018 knee servo body, and record the part/link name and fixed reference frame.
2. Locate S from the D2 datum in the full 3D Yertle assembly, including the transverse axis and mounting-face coordinates.
3. Insert the real C018 STEP envelope, actual horn and cable/connector; check full thigh/knee/shoulder sweep against the shell, frame, links, wiring, and adjacent motors.
4. Define a load-bearing mount and hard-stop path that bypasses servo gears and cable.
5. Recompute the URDF/link mapping and load model if the measured S datum or mount ownership differs from the D2 model.

## Sources

- Yertle source URDF: simulation/yertle.urdf; the lf_shin joint is parented to lf_thigh, with equivalent mirrored leg chains.
- D2 source model: dev/tests/gait-c018/linkage/step_d/model.py; K and linkage points depend on q_thigh while S is a constant datum.
- D2 stance coordinate reference: dev/tests/gait-c018/linkage/step_d/jig_stance_coordinates.csv.
- Full Yertle assembly STEP reference in this repo: design/CAD/Yertle_Single_v2.step.

# BAEKGU Smart Head r0.1 / 백구 스마트 헤드

**Geometry prototype only; no manufacturing or installation approval.** The original Yertle body is unchanged. A hollow rounded shell with two ears and a nominal 16 mm optical aperture has been generated as an independent CAD concept. The separate undrilled 80 x 45 x 3 mm plate is a disconnected envelope coupon, not a functional bracket. Local +Y = proposed forward, +Z up; body front is not verified. No camera has been selected.

The user's FreeCAD inventory (2070 exported rows, including 1616 with zero solids and mixed local coordinates) is not a physical BOM. References: cover width 114 mm (Part__Feature/001/002/003), frame width 110 mm (frame), plate 106.5 x 150 x 5 mm (Part__Feature020). Bounding-box sizes do not establish bolt patterns, positions or clearances. STEP direct read measured X187.25, Y431.19, Z208.80 mm, 388 valid solid bounding boxes. Raw user CSV is not published.

## Reproduce

Use a separate environment with CadQuery 2.8.0; do not replace the BAEKGU .venv. Run `python build_head.py` here. Outputs: head_shell.step/stl, mount_envelope_coupon.step/stl, smart_head_preview.step and geometry_report.json in generated/. Generated artifacts are ignored in Git. Open STEP in FreeCAD. Optional preview_on_yertle.FCMacro uses the original STEP and downloaded/generated head STEP; edit paths and FRONT_SIGN before executing. It opens a new document with a floating visual placement only; FreeCAD execution not tested. No source files overwritten.

## Approval gates

1. Confirm body front, screw centers/diameters, wall and frame thickness; select load-bearing mount and verify cable access.
2. Select camera and confirm optical aperture, dimensions, field of view, cable strain relief and power.
3. Check leg sweep, static and dynamic clearance, minimum shell thickness, slicer and test coupon. Do not use current coupon as an adapter.
4. Create real detachable bracket, weigh total installed assembly and measure centre of gravity. 100 g total is a provisional target, not a certified limit.
5. Update URDF mass/inertia and fixed transform after measurement; verify stance, then revalidate locomotion. No powered tests without a safe stop and support.
6. Future: separate pan/tilt 2 DOF, camera ROS 2 topics/TF, tracking and multi-robot perception; no feature implementation claimed.

Original Yertle attribution and MIT license remain at root; asset-level rights and trademark review pending. No upstream file changed.

# BAEKGU servo zero and fixture definition — preliminary
**No powered test authorization.** Motor encoder actual direction, multi-turn/wrap behavior, horn indexing, firmware limits and offsets NOT measured.

## Axes and references
- URDF base +X front, +Z up; shoulder axis +X; all thigh/shin axes +Y (repo URDF). q_thigh positive moves knee behind hip (at shoulder zero); q_knee negative bends lower link toward front relative to thigh. CAD planar local U=rear (+Y in original CAD), V=up (+Z); positive planar rotation from +U toward +V. q=0 straight downward; actual distal cylinder ray used as CAD phase proxy, not exact URDF foot contact registration. Shoulder q=0 is neutral lateral angle; per-leg servo physical sign remains unresolved.
- T thigh axis, S knee motor axis, K knee, A/B rocker pins, C motor crank pin, P knee crank pin. Jig origin T; S=(-20,-20) mm (CAD estimate). Stance q_thigh=0.35 rad=20.0535°, q_knee=-0.52 rad=-29.7938°, shin absolute -0.17 rad=-9.7403° relative to vertical. Knee pin K=(44.5767,-122.1184) mm; ideal foot ray endpoint (21.9063,-254.1868) mm. The straight knee q=0 is **outside requested knee range**; it is only a mathematical reference, never a commanded calibration pose.
- At stance C3 m2_CAD=1.09376 rad relative to original C crank direction; absolute C3 crank ray in local UV is 197.722° from +U (equiv -162.278°). NOT motor encoder zero. Across requested rectangle the predicted C3 motor offset from stance ranges -1.99258 to +2.25126 rad (unwrapped on branch). Requires ~243.15° logical motor travel, physical stops and encoder range unverified.

## Mapping
For each leg i and actuator a store real encoder count n_ref[i,a] at fixture stance and sign s[i,a] in {-1,+1}, obtained separately. With ideal 4096 counts/rev (confirm real device register mode):
- thigh: n_cmd = n_ref_thigh + s_thigh * 4096/(2*pi)*(q_thigh-0.35)
- knee: n_cmd = n_ref_knee + s_knee * 4096/(2*pi)*(unwrap(m(q_thigh,q_knee)-m(0.35,-0.52)))
- shoulder: n_cmd = n_ref_shoulder + s_shoulder * 4096/(2*pi)*q_shoulder
Round to integer; use the actual drive-supported range/wrap mode, do not blindly modulo or write servo offset/calibration register. Per-leg sign must be measured; mirrored legs not assumed. Read and record at known pose; verify both directions and compare predicted derivative; branch must remain continuous. Software offset is preferred initially to modifying EEPROM. For telemetry invert the same mapping; knee requires numerical inversion or lookup for measured m2 given measured q_thigh on validated monotonic branch.
- Virtual URDF zero count may fall outside physical allowed travel; retain a stance-relative calibration instead. Do not home to invalid angles.
- Use a paper/CAD alignment diagram and mechanical stops while unpowered. Stance fixed by T,K and ideal foot ray, not by assuming encoder 2048. Use fixture at shoulder neutral and supported leg; horn engagement position determined by actual spline/bolt pattern. No forcing or manual rotation of a geared motor unless supplier permits. If powered verification is later approved, use qualified supervisor/current limited setup, no load, emergency isolation, short single-servo movement; remove the fixture before powered movement. Check unloaded observed rotation and position before any full-leg load.

## Fixture concept (not a printable file)
Flat registration plate with two independent axis pointers, T and S, removable knee locator K, and shin orientation bar. Pin-center coordinates in jig_stance_coordinates.csv are centerlines, not drill diameters. Locate the fixture on actual bearing/axis datum rather than cosmetic shell; do not constrain linkage by all pins simultaneously (overconstraint). A/B/C/P are visual reference positions; optional removable sight lines only. Fixture thickness, hole/shaft diameters, offsets in transverse X, clearances, material, and mounting interface TBD after measurements. Use actual CAD/physical endpoint to verify the shin reference; do not use ideal foot ray as a physical hole. Print no fixture yet.

## Calibration record template
leg,axis,serial_id,reference_q_rad,reference_encoder_count,physical_sign,observed_positive_direction,verified_range_rad,notes
LF/RF/LB/RB each: shoulder/thigh/knee; leave measurements blank until confirmed. Keep mapping version with firmware and simulation metadata.

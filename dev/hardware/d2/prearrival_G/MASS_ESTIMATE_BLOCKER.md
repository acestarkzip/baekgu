# D2 링크 질량 ESTIMATE — 주의 사항

2026-12-22 · STATUS: PRELIMINARY ESTIMATE AVAILABLE · legacy Yertle mesh proxy only

13개 링크 행의 status=ESTIMATE 질량/COM/inertia와 infill별 질량 sensitivity는 mass_properties_link_local.csv 및 mass_estimate_infill_scenarios.csv에 있습니다. 이 값은 사용자가 요청한 volume × density × infill 근사를 현재 repository의 Yertle OBJ와 기존 URDF visual transforms에 적용한 수치입니다.

Assumptions: PLA 1.24 g/cm³, 30% scalar infill. This material and infill were not selected by the user. OBJ mesh volume, centroid and inertia are derived from the legacy Yertle geometry. The fixed shell mesh is folded into base_link because the requested table lists base_link but not the fixed child frame.

**이 값은 D2 CAD 기반 추정값이 아닙니다.** D2 knee-back/C018 holder, linkages, bearings, pins, fasteners, wires and mounts are not in those OBJ meshes. FDM wall/perimeter/skin mass is excluded by the simplified infill multiplier. So the result is suitable only as a rough sensitivity seed and is likely low for the redesigned mechanical assembly. Servo masses (12 × 55 g nominal) and 3S battery (180 g nominal) remain separate component rows, with accessory/COM/inertia gaps explicit. Pi, DC/DC and other electronics remain unweighed.

Do not present these rows as final D2 mass properties or as physical measurements. Replace them after D2 CAD and slicer data are available, transform each object to its actual URDF link frame, add each component once, then check aggregate mass, COM and inertia before final simulation.

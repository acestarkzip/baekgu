# Source basis / revision record

- Repository baseline: BAEKGU main on 2026-12-22. Existing URDF link names and visual transforms were read from simulation/baekgu.urdf, Git blob SHA c249886cc4298fc64604044d08f5d119b780767e.
- Link-mesh proxy calculation uses the current simulation OBJ geometry: frame.obj, shell.obj, four shoulder OBJ files, femur.obj and tibia.obj. Source Git blob SHAs and enclosed mesh volumes are listed in mass_estimate_proxy_sources.csv.
- The numerical link rows use an assumed PLA density of 1.24 g/cm3 and an assumed 30% scalar infill multiplier. Neither setting was selected by the user. This calculation deliberately omits FDM perimeter/skin mass and all D2-only hardware.
- Fixed D2 values were copied from BAEKGU_D2_mass_E_preliminary.zip and BAEKGU_D2_integration_F_requirements.zip, both created 2026-12-22.
- C018 mass 55 g each and 3S 2200mAh pack mass 180 g are nominal values from the prior user handoff. Per-unit motor/accessory masses and installed transforms remain unmeasured.
- Power current numbers are user-provided simulation estimates, not hardware readings. Pi 5 5V/5A is a separate regulator target from official Raspberry Pi guidance.
- D2 model geometry inference for knee motor housing: S remains fixed in the thigh-joint parent coordinate chart in step_d/model.py while K/P change with q_thigh; provisional owner is the corresponding *_shoulder link. Physical CAD verification remains required.
- Date labels use Korea time: 2026-12-22; motor arrival was described by the user as 12/23.

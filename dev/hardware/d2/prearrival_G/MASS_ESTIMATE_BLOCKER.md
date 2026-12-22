# D2 링크 질량 ESTIMATE — 입력 부족 기록

2026-12-22 · STATUS: ESTIMATE NOT GENERATED · D2 geometry unchanged

## 왜 숫자를 만들지 않았나

요청한 식(printed CAD volume × material density × infill factor)은 **부품별 CAD volume이 해당 URDF link로 귀속될 때만** 의미가 있습니다. 현재 저장소의 mass_E/cad_reference_geometry.csv는 Yertle original STEP와 비하중 B draft에서 선택된 82개 solid의 CAD 전역 부피/중심/단위밀도 관성 표입니다. 각 행의 urdf_owner는 UNASSIGNED이고, 여러 행은 좌우 파트/부속/중복 버전이 혼합돼 있습니다. 이 데이터는 final D2 leg/body assembly와 일치하지 않습니다.

또한 단순히 solid volume에 infill percent를 곱하면 FDM shell/perimeter/top-bottom mass를 빠뜨립니다. slicer 결과의 volume/material mass가 있다면 그 값을 우선해야 합니다. COM과 관성 tensor는 infill 배치가 균일하다고 가정할 때에도 실제 part geometry, print orientation, link-local frame 변환이 있어야 계산할 수 있습니다.

따라서 현재 13개 aggregate link 행을 모두 비워 둡니다. This is deliberate: blank means no supportable D2 estimate; it does not mean zero mass. Upstream Yertle URDF's base 1.5 kg / per-leg-link 25 g / generic inertia values are also not adopted as D2 estimates because they are generic placeholder inertials, and adding C018 mass could double-count existing assemblies.

## 필요한 입력

1. D2 assembly STEP/FCStd at the current geometry revision, plus per-part names and explicit URDF link ownership.
2. Each printed part's selected material and supplier density, plus slicer estimate or settings: wall loops, top/bottom layers, infill pattern/percentage, print orientation and support handling.
3. Component inventory convention for every link: servo body, horn, fasteners, bearings, pins, rocker, rods, wire strain relief, foot pad. Each object exactly once.
4. Transform from CAD global coordinates to each URDF link frame, validated axes and origin.
5. For electronics/battery and servo: unit mass measured or vendor-confirmed and mass-center location in the installed frame.

## ESTIMATE workflow (when those inputs arrive)

- Prefer slicer's per-part filament mass (including walls, skins and support disposition) over volume × infill approximation.
- Where only watertight solid volume is available, calculate material-full part mass as volume_cm3 × density_g_cm3, then use a justified effective fill factor only as a rough screen. Record the factor and assumptions. Do not call it a measured mass.
- Convert CAD COM and inertia into the URDF link frame; combine all owned components with the parallel-axis theorem. Record full tensor terms ixx, iyy, izz, ixy, ixz, iyz in kg·m², about aggregate COM.
- Label every result ESTIMATE with source files, CAD hashes/revision, material, slicer settings, transformation and uncertainty. Provide lower/nominal/upper cases so simulation can run sensitivity sweeps. Replace with scale measurements after printing.

## Motor ownership note

The D2 planar model keeps S fixed and transforms K/P as the thigh angle changes. This supports the current model assumption that the knee-servo housing is mounted upstream on the corresponding shoulder link. The model cannot establish final physical attachment without D2 assembly CAD. If physical housing is mounted on the thigh, update the linkage model and actuator-side Jacobian before using its servo-load results.

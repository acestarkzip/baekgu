# 검토 및 보완 기록 (2026-12-22)

## 무릎 서보 하우징 귀속

step_d/model.py의 planar geometry는 S축 좌표를 고정해 두고 K/P를 q_thigh로 회전시키며, motor angle을 m=angle(c)-angle(C)로 계산합니다. 즉 이 linkage solve에서 actuator stator는 thigh와 함께 회전하지 않는 것으로 모델링됩니다. URDF에서 thigh joint의 parent는 각 다리의 *_shoulder 링크이므로, 각 무릎 서보 하우징을 *_shoulder에 임시 귀속했습니다. 네 다리 mass CSV를 모두 고쳤습니다.

이는 D2 CAD의 실물 하우징 배치를 확인한 결론이 아니라, 현재 계산 모델과 일치하는 장착 가정입니다. 실제 S축을 thigh에 고정하면 m(q_thigh,q_knee)와 actuator-side Jacobian 및 부하 계산을 다시 해야 합니다.

## 질량·COM·관성 추정

13개 링크 행에 status=ESTIMATE 값을 넣었습니다. 소스는 기존 Yertle simulation OBJ mesh이고, 현재 URDF visual origin을 각 link frame으로 적용했습니다. 단순 가정은 PLA 1.24 g/cm³ × scalar infill 30%입니다. COM과 관성은 mesh geometry에서 계산했으며 inertias are about the estimated link COM in URDF link axes.

이것은 시뮬레이션에 수치를 먼저 넣어 감도 확인을 시작하기 위한 **legacy geometry proxy**입니다. D2 전용 bracket/linkage/fasteners는 geometry에 없고, 단순 인필 곱셈은 FDM walls/skins를 누락하므로 실제 D2 총질량을 뜻하지 않으며 낮은 값일 수 있습니다. 인필 15/30/50/100 민감도 표도 추가했습니다. C018 12개 × 55 g nominal과 배터리 180 g nominal은 separate component rows로 둡니다. Pi, 냉각, DC/DC, 컨트롤러, IMU 및 케이블은 무게가 아직 없습니다.

## 토크 레버와 Pi 전원

- 레버 표에 100 mm × 1 kg → 0.98067 N·m 행을 추가했습니다. 계산 참고점이며 C018 제조사 연속 정격이나 지그 허용하중이라는 뜻은 아닙니다. 0.98 N·m continuous rating is not verified; manufacturer data reviewed so far does not provide it.
- 배선도에 servo rail에서 분리된 Pi 5 전용 5 V / 5 A DC/DC를 추가했습니다. 최종 converter, input-side fuse and wiring ratings remain to be selected from measured loads and system requirements.

## 최종 D2 데이터로 교체하려면

D2 assembly STEP/FCStd, part-to-link map, material and slicer profile, hardware inventory, and measured servo/accessory/electronics masses are needed. Then convert all component COM/inertia to the actual link frames, combine each part exactly once, verify total/body COM, and replace legacy proxy estimates before treating the result as D2.

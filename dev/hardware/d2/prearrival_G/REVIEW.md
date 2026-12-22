# 검토 및 보완 기록 (2026-12-22)

## 수정 사항

1. **무릎 서보 housing owner**: step_d/model.py에서 S는 상수 축 위치이고, K/P는 q_thigh에 따라 회전합니다. 모터 각도는 m=angle(c)-angle(C)로 계산됩니다. 따라서 해당 계산은 knee servo housing이 thigh와 함께 돌지 않고 thigh joint의 parent frame에 고정된 경우를 모델링합니다. 현재 URDF chain에서 이 링크는 *_shoulder입니다. 기존 표의 *_thigh 할당은 이 모델과 맞지 않아 모두 *_shoulder로 바꿨습니다. 최종 CAD에서 S축 고정을 확인하기 전까지는 운동학 모델 가정입니다. 실제 motor body가 thigh에 고정된다면 m(q_thigh,q_knee)와 모든 actuator-side 변환 및 부하 결과를 다시 계산해야 합니다.

2. **100 mm × 1 kg 토크 점**: 하중표에 0.98067 N·m 계산 행을 추가했습니다. 이는 레버 계산점일 뿐입니다. 0.98 N·m를 C018의 확인된 연속 정격으로 부르지 않으며, 제조사 연속토크 자료는 확보되지 않았습니다. 이 수치를 출력 레버의 허용하중 또는 시험 승인으로 사용하지 않습니다. 실제 지그 재료/고정/부하 검토와 토크센서 또는 보호된 시험계획이 필요합니다.

3. **Pi 전원**: 배선도에 서보 레일과 별도인 Pi 5용 5 V / 5 A DC/DC 분기를 명확히 표기했습니다. 변환기 및 입력 배선/보호 정격은 최종 전장 검토가 필요합니다.

## 링크 질량 예비값 및 적용 제한

요청하신 CAD volume × material density × infill 계산을 D2 링크별로 적용하려면, 먼저 부피를 base_link, 각 *_shoulder, *_thigh, *_shin에 귀속시키고 각 출력 부품의 재료와 슬라이서 구조를 알아야 합니다. 저장소의 mass_E/cad_reference_geometry.csv는 기존 Yertle STEP 및 non-load-bearing B draft에서 뽑은 82개 solid reference이며 urdf_owner=UNASSIGNED입니다. 이는 완성된 D2 load-bearing CAD가 아닙니다. 밀도·벽수/상하단 두께·인필율도 고정되어 있지 않고 CAD global 좌표를 URDF link-local로 변환한 자료도 없습니다. 이 값을 D2 링크 ESTIMATE로 써 넣으면 실제로는 추측을 CAD 추정으로 표시하게 되므로 여전히 공란으로 두었습니다.

최종 D2 값으로 바꾸기 위해 필요한 입력은 다음과 같습니다.

- D2의 현재 assembly STEP/FCStd와 각 부품의 URDF link owner 또는 링크별 분리 형상
- 프린트 부품별 재료 밀도와 슬라이서 설정(인필, 벽수, 상·하단 두께, 출력 방향)
- 서보 혼/나사/베어링/핀/링크/배터리/전장 질량 포함 기준
- CAD global → URDF link frame 변환과 질량중심 기준 inertia 계산

입력이 오기 전에는 simulation owner가 기존 Yertle/URDF baseline이나 독립 sensitivity case를 명시적으로 사용하되, 그것을 D2 실측/estimate로 혼용하지 않아야 합니다. D2 geometry lock 및 URDF geometry는 이 변경에서 건드리지 않았습니다.

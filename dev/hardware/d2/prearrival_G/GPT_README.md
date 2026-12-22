# BAEKGU D2 — 서보 도착 전 준비 패키지

상태: **PRELIMINARY / 설계 준비용 / 실측 전 / 출력·통전 승인 아님**. 모든 D2 링크 길이, 엉덩이 위치, knee-back 자세와 관절 범위를 고정했습니다. CAD/실물 값이 없는 질량·좌표·관성·치수는 빈칸 또는 TBD입니다.

## 포함 파일
1. `mass_properties_link_local.csv` — base_link + 4개 다리 shoulder/thigh/shin의 URDF 링크 프레임 표. 링크 행은 기존 Yertle OBJ의 체적·도심·관성을 기존 URDF visual origin으로 옮기고 PLA 1.24 g/cm³ × 30% 단순 인필을 적용한 ESTIMATE입니다. D2 전용 bracket/linkage와 FDM 벽·상하단 skin은 빠져 있으므로 실제 D2 값이 아닌 낮은 legacy geometry proxy이며, 민감도 표와 한계는 MASS_ESTIMATE_BLOCKER.md 및 mass_estimate_infill_scenarios.csv에 기록했습니다. C018 서보 12개는 별도 component 행으로 공칭 55 g씩만 기입(총 660 g)하고 장착 link/구동 joint를 구분했습니다. 무릎 서보 하우징은 D2 step_d 모델이 S축을 thigh parent frame에 고정하므로 *_shoulder로 임시 배정했습니다. 이는 운동학 모델 가정이며 최종 CAD에서 S축 장착을 확인해야 합니다.
2. `servo_test_jig_concept.scad`, `servo_test_plan.md`, `torque_thermal_log_template.csv`, `lever_torque_reference.csv` — 공칭 외형을 참고한 받침 + 50/75/100 mm 하중 위치 레버 블랭크이며, 100 mm × 1 kg의 계산 참고값 0.98067 N·m 행을 추가했습니다. 이를 제조사 연속 정격으로 간주하지 않습니다. 혼 결합부는 실측 뒤 추가합니다. 파일은 출력 승인 도면이 아닙니다. 정지 토크/발열 시험은 보호·전류제한·계측/온도 센서와 짧은 시험 계획이 필요합니다.
3. `zero_fixture_concept.md`, `zero_jig_measurement_template.csv`, `servo_zero_definition.md` — STEP C 지그 자세를 보존했습니다. 축 구멍/혼 규격은 미확정입니다.
4. `power_distribution_preliminary.svg`, `power_and_mounting_plan.md` — 배터리-퓨즈-E-stop-별형 서보 분배와 신호 보드 분리를 표현했습니다. Pi 5용 별도 5 V/5 A DC/DC 레일을 서보 레일과 분리했습니다. 전류 수치는 시뮬레이션 추정일 뿐이고 퓨즈/배선 정격은 미확정입니다.
5. `D2_geometry_lock.json`, `unresolved_values.csv` — 잠금 조건과 실측 후 바꿀 목록.

## 질량 행의 의미
링크 행은 최종 URDF에 넣을 **집계값** 자리이며 현재 공란입니다. 별도 서보 행은 질량 중복 방지를 위한 component ledger입니다. 링크 최종 행의 질량/COM/관성은 그 링크에 실제 부착된 서보, 출력 혼, 구조 부품과 패스너를 정확히 한 번씩 포함해야 합니다. CSV의 각 관성은 질량중심 기준, URDF link local axes 기준, SI 단위(kg·m²)로 입력하도록 설정했습니다. URDF `<inertial><origin xyz>`에 옮길 때 COM은 m 단위, 회전행렬/축과 전체 관성 tensor를 변환합니다. CAD global 값은 변환 전 입력하지 않습니다.

## 내일 실물 도착 뒤 순서
1. 서보 ID/옵션 라벨, 공급된 혼/나사/케이블 구성 확인. 각 서보 bare, 혼 포함, 포함 부속 전체를 나누어 무게 측정합니다. 모터를 손으로 억지 회전시키거나 전원 연결하지 않습니다.
2. 케이스 최대 외형, 축/혼 파일럿과 스플라인·볼트 PCD/나사, 케이블 출구, 허용 전압 표시를 버니어/정밀 도구로 기록합니다. 혼 체결은 공급사 지침 확인 후.
3. 치수를 지그 변수에 반영하고 출력 전 조립 간극/케이블 경로를 CAD에서 확인합니다.
4. 링크별 프린트/부품 질량은 재료·프린터·인필 설정의 슬라이서 예상과 완성품 실측을 함께 남깁니다.
5. 실제 3S 전압 범위, 보호회로, 배터리 방전능력, 전류/전압강하/온도 시험 후 fuse/배선 확정.
6. 몸통 조립체와 전체 로봇의 COM을 별도로 계산하고 Claude 시뮬레이션 담당자에게 링크별 frame-local aggregate를 전달합니다.

## 근거 링크
- D2 geometry and prior mass-prep: `https://github.com/acestarkzip/baekgu/tree/main/dev/hardware/d2/mass_E`
- D2 integration requirements: `https://github.com/acestarkzip/baekgu/tree/main/dev/hardware/d2/integration_F`
- Servo zero definition: `https://github.com/acestarkzip/baekgu/blob/main/dev/tests/gait-c018/linkage/step_c/servo_zero_definition.md`
- URDF link names/parent chain (baseline only): `https://github.com/acestarkzip/baekgu/blob/main/simulation/baekgu.urdf`
- FEETECH C018 official specification: `https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/`
- Raspberry Pi 5 board dimensions and recommended power: `https://www.raspberrypi.com/documentation/computers/sbcs.html` and `https://www.raspberrypi.com/documentation/computers/getting-started.html`

## 중요한 해석 제한
이 패키지는 D2 요구에 맞춘 **측정·검증 템플릿과 출력 전 개념**입니다. D2 최종 질량은 아직 확인되지 않았습니다. 현재 숫자는 legacy Yertle mesh proxy만 제공합니다. 확정 장착부, 실제 전류/발열, 안전 정격, 시뮬레이션 재평가 또는 인쇄 가능한 최종 STEP/STL도 포함하지 않습니다. 기존 시뮬레이션 링크 길이·범위·URDF는 변경하지 않았습니다.

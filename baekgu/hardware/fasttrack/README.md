# BAEKGU FAST TRACK — 1호기 투자자 시연 준비 (2026-12-18)
**HOLD — 주문·실물 구조 부품 출력 미승인.** 2026-12-21은 목표이며 확인되지 않은 납기는 사실로 처리하지 않는다.

## 공급 후보 (조회 2026-12-18 KST)
| 모델/판매처 | 가격 | 재고/출고 근거 | 판정 |
|---|---:|---|---|
| FEETECH ST-3215-C018 12V 1:345 / 브레인어스 | 42,000원 | 모델 옵션 재고 있음, 결제 후 1~2영업일 내 출고 안내, 12/14개 수량 비공개 | 설계 검토 1순위/발주 HOLD |
| FEETECH C018 / 엘레파츠 | 문의 | 평균 10 근무일과 24시간 표시 상충 | HOLD |
| Waveshare ST3215 / 갓파츠 | 52,140원 표시, VAT 별도 표기와 검색 요약 상충 | 평균 약 3일 발송; 정확한 제조사 모델·국내 재고 미확인 | HOLD |
| SMG DVSG-02 / 디바이스마트 | 44,000원 VAT 포함 | 해외 1주 준비, C018 동일성 미확인 | 즉시 국내 조건 제외 |
| DFRobot SER0070 / 디바이스마트 | 45,958원 VAT 포함 | 73개 표시, 해외/주문 조달 1주/반품 불가 | 즉시 국내 조건 제외 |
| Hiwonder HTS-20H / 팰콘샵 | 20,000원 | 10개 표시(추가 없음), 12개 미달, 다른 프로토콜/기구 | 제외 |
| XL430-W250-T / ROBOTIS | 31,900원 VAT 포함 | 사용자 제공 제조사 공식 회신, 2027-01-22 예상 출고 | 1호기 제외, 장기 재검토 |
| HTS-35H / Hiwonder | 미확인 | 국내 12~14개 재고 확인 못함 | HOLD |
정확히 동일한 모델 C018만 수량 합산 가능; C047, C044/C046/C001, 이름만 ST3215인 재판매 제품과 혼용 금지. 12개 504,000원/14개 588,000원/36개 1,512,000원은 할인 전 모터 가격만. 직접 확인된 판매처 공개 페이지의 상태이지 공급사 회신·재고 예약·구매 결과가 아님.

판매처 문의: 브레인어스 053-939-3991 / cs@brainus.io. 아래 공급사 질문을 전달하고 실제 회신(날짜, 정확한 SKU, 수량, 출고 예측, 사진, 도면)을 프로젝트 비공개 증빙으로 보존. 결제하지 않는다.

## 자료 출처
- [Brainus STS3215 옵션](https://www.brainus.io/product_detail?PROD_CD=10108)
- [FEETECH 정확한 C018 공식 위키](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/)
- [제조사 A/0 2023-07-20 PDF 사본, 6~7쪽 치수·혼](https://akizukidenshi.com/goodsaffix/STS3215-C018.pdf)
- [원본 SPT 제조사](https://www.reacherbrushless.com/product/product-19-462.html)
- [엘레파츠](https://www.eleparts.co.kr/goods/view?no=19070038), [갓파츠](https://godparts.co.kr/content/time/view?it_id=G003197635)
- [디바이스마트 DVSG-02](https://www.devicemart.co.kr/goods/view?no=16214777), [SER0070](https://www.devicemart.co.kr/goods/view?no=15924729)
- [팰콘샵 HTS-20H](https://www.falconshop.co.kr/shop/goods/goods_view.php?category=026005012&goodsno=100092917)
- [ROBOTIS](https://shop-kr.robotis.com/shop/item.php?it_id=902-0135-000)
- [Open Yertle BOM](../../../design/README.md) — attribution/license unchanged.

## Mechanical evidence
Baseline main 73882964cd88887405d5ac7ced311d5889f7b292. PR #1 reviewed head 97cec0a9316dedd258e07a7cf21e238dd8ddf1e2; neither changed.
All 21 source STL files individually downloaded by Git blob SHA; FreeCAD 1.0 mesh inventory: 19 closed-solid tests, Left/Right_Servo_Mount failed Mesh.isSolid() (not proof of a physical flaw, requires mesh diagnostics/repair validation). Original BOM 51 printed pieces of 21 types. Original source mesh volumes are solid-model geometry, **not** slicer material weight or print time. No material, orientation, load strength or cost approval.
- SPT motor 40.5×20×40.5 mm, 35 kgf·cm stall at 6 V, 0.14 s/60°, PWM, 70 g; C018 45.2×24.7×35 mm catalog, 30 kgf·cm stall / 10 kgf·cm rated at 12 V, 0.222 s/60°, 55±1 g; TTL 1 Mbps max. C018 drawing page 6 face dimensions 45.23×24.73; conservative overall side span 36.5 (not full mechanical model). Both have 25T spline designation, but actual diameter, horn height, seating, bolt circle and strength compatibility must be confirmed.
- Actual section of Inner_Shoulder_Frame.stl z=-27.51 mm at y=60.1, x=-62: two openings 20.30 mm wide, main rectangle 40.30 mm long. C018 body face longer by 4.93 mm and wider by 4.43 mm assuming matching orientation. At 0.30 mm per side trial centered 25.33×45.83 opening, sampled gap to adjacent screw hole approximately 0.098 mm either end at x=-64.1; this is a sampled sectional gap, not global or structural analysis. The plotted centered cut also approaches/crosses portions of the existing outer contour. **Do not just widen the holes**. A new frame layout and/or load-bearing bracket preserving joint axes must be designed and load checked after obtaining the exact motor and detailed CAD. No original mount STL or assembly STEP rewritten.
- Full 33.9 MB assembly STEP was not transferred/inspected in this execution; user has it in Mac/Ubuntu repository. Read-only full-assembly scan script supplied; full assembly alignment and linkage Jacobian still required.
- Production frame design path: align rotation axes and horn/secondary bearing seat to original STEP; explicitly measure housing screw centers, pitch and permitted engagement with exact suffix. Relocate incompatible frame fasteners only as a coordinated redesign (mating outer frame, connectors and screws reviewed). Check wall thickness and connector access over full 12-joint travel; verify load transfer to bearing, not servo housing only. Keep shell/legs only after sweep, cable/electronics clearance, bearing and slicer review.

## CAD/print output
`generated/FIT_CHECK_ONLY_C018.FCStd`: parametric FreeCAD document. Reference-only envelope and three ring gauges (0.20/0.30/0.50 mm per side). `REFERENCE_ONLY_C018_envelope.step` is a rectangular conservative extent, NOT a detailed servo model. Gauge STEP + STL files are valid closed solids, roundtrip-tested, **NOT load-bearing robot mounts**. Their purpose is short single sample output and actual caliper test. If printed, mark each clearance, inspect internal width & length, ensure it seats without force. No purchase or print has been placed.
`original_print_manifest.csv` all quantity and geometry, HOLD/QUOTE_ONLY flags. QUOTE_ONLY is not production release. Source STL and firmware were not duplicated here.
`fit_check_result.json`, `mount_section_screen.json`, `original_stl_inventory.json` direct FreeCAD outputs as evidence. `mount_section_screen.png` is a section visualization from the actual original STL, not a manufacturing drawing.

## Electrical and dynamics screen (NOT final electrical schematic)
C018 rated 0.981 Nm and stall 2.942 Nm (not continuous); 4.717 rad/s no-load by 0.222 s/60°. 12 simultaneous stall currents would sum 32.4 A, an upper arithmetic scenario, not sustained current draw or approved supply rating. Need actual current logging, fuse protection, wire and connector ratings, voltage drop, thermal cutoff, isolated safe power and independent enable/stop before bench. Manufacturer product table and PDF conflict about gear material and allowed voltage, so only specified 12 V design point assumed; do not connect unverified battery or connector pinout. Old 6 V PCA9685 PWM cannot send C018 TTL packets. Candidate controller: dedicated FEETECH-compatible half-duplex bus adapter, host/ROS2 backend retaining same gait cmd_vel; unique IDs and per-joint zero/sign/limits based on physical mapping. Local watchdog, stop and controlled low torque testing required. No hardware command implementation enabled.
At 2.5 kg, simple static two-leg support illustration: each support reaction 12.26 N under equal load, at 80 mm moment arm ~0.98 Nm. Not actual knee/hip motor torque: linkage ratio, support geometry, acceleration, friction, load distribution and duty matter. Prior shin observed ~10.37 rad/s in v0.4.1 diagnostic cannot be directly equated to motor output; no verified gear geometry. C018 slow compared to original no-load 7.48 rad/s; original virtual limit 10 rad/s/3 Nm. Need use torque-speed envelope and existing v0.3/v0.5 screening, not relax previous criteria. First demo slow walking can be analyzed as separate operating mode, not claim old trial PASS or prove dynamic gait. No new training required to start fit work.
 
## Timeline and release checklist
Dec 18–19: vendor confirmed 14 identical units, exact revision/complete kit, obtain STP/CAD drawing or sample, written dispatch and future replenishment; reserve print capacity and obtain separate conditional quote. 
Dec 19–20: finish assembly datum, shaft/horn/fastener mapping, proof fit/swept interference, power review, candidate torque-speed screen, identify remaining prints. Expedite coupon if possible; receipt of actual sample before final full structural prints is preferred. 
Dec 21 target: release only when verified. A supplier 1–2 business-day dispatch after Fri Dec 18 is Mon/Tue Dec 21–22, delivery can be later. If proof unavailable, hold structural parts, reserve queue/quote cosmetic parts only (do not order automatically). 
Jan early: assembly as parts arrive; demo: stable stand, repeated low-speed forward/back/turn/stop with watchdog, log failures/currents/temperature, no fall or overheating. After confirmed funding, parallel production of inherited validated Rev1 BOM for 2 and 3 (24 motors + agreed spares, 102 printed pieces if BOM unchanged), schedule reserve before funding without placing order. Actual duration determined by shop.
Release gates: stock/quote + 12/14 identical pieces **UNCONFIRMED**; geometry and actual fit **FAIL/HOLD**; full assembly STEP fit study **NOT_RUN**; motor suitability/thermal **NOT_RUN**; power/driver **NOT_RUN**; quote and material **UNCONFIRMED**. Approval manual only; no threshold relaxation.

## Reproduce on Mac or Ubuntu (FreeCAD Python console)
Fetch the new FAST TRACK branch, create a separate worktree rather than reset or checkout over active development. For example:
```sh
cd ~/projects/baekgu  # Mac: use your actual checkout path instead
git fetch origin feat/fasttrack-hardware-fit-20261218
git worktree add --detach "$HOME/baekgu-fasttrack" origin/feat/fasttrack-hardware-fit-20261218
```
If the worktree exists, choose a new path. Open FreeCAD's Python console (View > Panels > Python console), then:
```python
import os
from pathlib import Path
os.environ["BAEKGU_REPO"] = str(Path.home() / "baekgu-fasttrack")
os.environ["BAEKGU_FASTTRACK_OUT"] = str(Path.home() / "baekgu_runs" / "fasttrack_fit_check_run01")
p = Path(os.environ["BAEKGU_REPO"]) / "baekgu/hardware/fasttrack/build_fit_check.py"
exec(compile(p.read_text(), str(p), "exec"))
```
Use a fresh external output directory each run. For full STEP census run `inspect_full_step.py` from the same console setting BAEKGU_STEP_REPORT to a fresh external path. This reports candidate solids and cylinder datum inventory; does not align/verify the actual motor. Source protected; no backup deletion/reset or merge needed.

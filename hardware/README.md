# Hardware / KR BOM

Status (2026-12-23): 12 servos arrived and passed unloaded communication, centering and small-motion checks ([record](../experiments/servo-arrival/README.md)); fit, load and thermal tests are NOT_RUN. First print coupons ordered. Source: ../../design/README.md.

## 구매 내역 (2026-12-21, 브레인어스)

| 품목 | 수량 | 금액 | 근거 |
|---|---|---|---|
| Feetech STS3215-C018 (12V, 1:345, 30 kg·cm) | 12 | 504,000원 | [servo-c018](../experiments/servo-c018/README.md) |
| 서보 드라이버 보드 (버스 어댑터, 최대 5 A) | 2 | 78,000원 | 앞/뒤 버스 분리 |
| DC 어댑터 12V 5A | 2 | 50,000원 | 줄 연결 시험용 전원 |
| USB 2.0 A-C 1 m | 2 | 18,000원 | 노트북 연결 |
| 합계 | | 650,000원 (배송비 포함) | |

## 누적 지출 / Spend ledger

새 구매나 주문이 생기면 여기에 한 줄씩 더한다. 금액은 실제 결제액(배송비 포함 여부 표시), 미확인은 NOT_CAPTURED.

| 날짜 | 항목 | 업체 | 금액 | 근거 |
|---|---|---|---|---|
| 2026-12-21 | 서보 세트 (위 구매 내역) | 브레인어스 | 650,000원 (배송비 포함) | 위 표 |
| 2026-12-23 | 혼 맞춤 시험편 3개 + Gauge_0 출력 (FDM, PLA+ 화이트, 뱀부랩 A1/A2L 요청) | 크몽 더밸런스 (출력 대행) | 25,600원 (배송비 포함) | [print_I](d2/print_I/README.md) |
| | 누계 | | 675,600원 (배송비 포함) | |

아직 기록할 것: 실측 무게와 치수, 동봉 케이블 길이, 보드 나사 구멍 위치 (ID/통신/전압/온도 검수는 2026-12-22 완료). 아직 사지 않은 것: IMU, 제어 컴퓨터, 배터리·충전기, 퓨즈·비상 정지·전원 분배, 베어링·핀·나사. 보행 단계 배터리는 보드 5 A 한도 때문에 별도 전원 분배가 필요하다 (보드는 신호와 GND만).

Older planning note: track original part, quantity, domestic supplier/model, stock date, price, dimensions, electrical ratings, source, fit evidence and approval. Prioritize servo mount, spline/horn, bearing/bushing and peak-current power design. Print a fit sample before ordering full sets.

Tools: [sts_bus](../robot/sts_bus/README.md) (two-bus STS3215 setid/check/monitor/center, the settings check before every start (`prepare`, first run on all 12 on 2026-12-23 (torque OFF, no motion)), unloaded characterization, max-acceleration register; used on the 12 physical servos 2026-12-22, safety stops on hardware NOT_RUN).

## Baseline first / 원형 우선

Legs are the exception since 2026-12-21: the original leg parts do not fit the STS3215-C018, so unit #1 uses the redesigned D2 leg ([d2](d2/README.md), draft in PR 31, not printable yet), and the inherited PWM firmware does not drive bus servos. For everything else (body, shell, layout) stay with the original Yertle design for the first physical BAEKGU. The custom smart-head CAD prototype is retired; do not generate, print or install it. Defer new head design until the original-form physical robot is built and basic locomotion and Sim2Real are validated. Any later head must be designed anew and revalidated for mounting, mass, inertia, centre of gravity and clearance.

## Procurement and safety gates

Follow [G04/G05](../docs/VERIFICATION.md) and [R04–R06](../docs/REQUIREMENTS.md). Research begins now in parallel with simulation. The 2026-12-21 servo set was bought in one order because the distributor does not sell samples; that purchase does not pass G04a/G04b, and fit and power approval are still open. For anything else, buy only individually approved samples after verified fit/electrical ratings; bulk printing, full procurement and powered tests require separate gates. Second complete robot requires first robot validation and separate budget approval. Actual servo feedback availability and actuator measurements must inform the training observation and model. No head files or custom exterior development.

- [deploy/](../robot/deploy/README.md): 네박자 걸음 실행기, 몸 상태 화면과 자기 보호(`body_state.py`), 학생 정책 내보내기, numpy 실행기, 관절↔서보 카운트 변환(D2 링크). 하드웨어 명령 없음.

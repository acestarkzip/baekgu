# Hardware / KR BOM

[한국어](README.md) · **English**

## Current unit 1 · Yertle proportions and C018 mounts

[Design and STEP](yertle_c018/README.md) · [Print STL files](yertle_c018/stl/) · [Print settings](yertle_c018/prints.csv) · [Unit 1 URDF](../simulation/yertle_c018/README.md)

Print one each of `leg_mount_front_left`, `rocker_left`, `crank_left` and `link_left` first. Check servo, horn and bearing fit before considering the rest. Keep [legacy D2](d2/README.md) parts separate.

## Purchase and test history


Status (2026-12-23): 12 servos arrived and passed unloaded communication, centering and small-motion checks ([record](../experiments/servo-arrival/README.md)); fit, load and thermal tests are NOT_RUN. First print coupons ordered. Original parts list: [Yertle design](../yertle/design/README.en.md).

## Purchases (2026-12-21, Brainus)

| Item | Quantity | Price | Evidence |
|---|---|---|---|
| Feetech STS3215-C018 (12V, 1:345, 30 kg·cm) | 12 | 504,000 KRW | [servo-c018](../experiments/servo-c018/README.md) |
| Servo driver board (bus adapter, up to 5 A) | 2 | 78,000 KRW | separate front and rear bus |
| DC adapter 12V 5A | 2 | 50,000 KRW | supply for tethered tests |
| USB 2.0 A-C 1 m | 2 | 18,000 KRW | laptop connection |
| Total | | 650,000 KRW (shipping included) | |

## Spend ledger

One line per purchase. Amounts are what was paid; unknown values are NOT_CAPTURED.

| Date | Item | Supplier | Amount | Evidence |
|---|---|---|---|---|
| 2026-12-21 | Servo set (above) | Brainus | 650,000 KRW (shipping included) | table above |
| 2026-12-23 | 3 horn-fit coupons + Gauge_0 (FDM, PLA+ white, Bambu Lab A1/A2L requested) | The Balance on Kmong (print service) | 25,600 KRW (shipping included) | [print_I](d2/print_I/README.md) |
| | Total | | 675,600 KRW (shipping included) | |

Still to record: measured weight and dimensions, length of the supplied cables, hole positions of the boards (ID, communication, voltage and temperature checks were done on 2026-12-22). Not bought yet: IMU, control computer, battery and charger, fuses, emergency stop and power distribution, bearings, pins and screws. The walking battery needs its own power distribution because the boards are limited to 5 A (boards carry signal and GND only).

Older planning note: track original part, quantity, domestic supplier/model, stock date, price, dimensions, electrical ratings, source, fit evidence and approval. Prioritize servo mount, spline/horn, bearing/bushing and peak-current power design. Print a fit sample before ordering full sets.

Tools: [sts_bus](../robot/sts_bus/README.md) (two-bus STS3215 setid/check/monitor/center, the settings check before every start (`prepare`, offline tests only), unloaded characterization, max-acceleration register; used on the 12 physical servos 2026-12-22, safety stops on hardware NOT_RUN).

## Compatibility with earlier parts

D2 was an earlier leg design. Unit 1 keeps Yertle’s leg proportions with C018-specific mounts. The inherited PWM firmware cannot drive the bus servos. The custom smart-head CAD prototype is retired; do not generate, print or install it. Defer new head design until the original-form physical robot is built and basic locomotion and Sim2Real are validated. Any later head must be designed anew and revalidated for mounting, mass, inertia, centre of gravity and clearance.

## Procurement and safety gates

Follow [G04/G05](../docs/VERIFICATION.md) and [R04–R06](../docs/REQUIREMENTS.md). Research begins now in parallel with simulation. The 2026-12-21 servo set was bought in one order because the distributor does not sell samples; that purchase does not pass G04a/G04b, and fit and power approval are still open. For anything else, buy only individually approved samples after verified fit/electrical ratings; bulk printing, full procurement and powered tests require separate gates. Second complete robot requires first robot validation and separate budget approval. Actual servo feedback availability and actuator measurements must inform the training observation and model. No head files or custom exterior development.

- [deploy/](../robot/deploy/README.md): crawl gait runner, body-state page and self-protection (`body_state.py`), student policy export, numpy runtime, joint-to-servo-count conversion (D2 linkage). Sends no hardware commands.

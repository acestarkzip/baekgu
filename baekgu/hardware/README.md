# Hardware / KR BOM

Status: planning; procurement not approved. Source: ../../design/README.md.

Track original part, quantity, domestic supplier/model, stock date, price, dimensions, electrical ratings, source, fit evidence and approval. Prioritize servo mount, spline/horn, bearing/bushing and peak-current power design. Print a fit sample before ordering full sets. No candidate or price is yet verified.

Tools: [sts_bus](sts_bus/README.md) (two-bus STS3215 setid/check/monitor with safety stop; not yet run on hardware).

## Baseline first / 원형 우선

Use the original Yertle CAD, STL, URDF and firmware for the first physical BAEKGU. The custom smart-head CAD prototype is retired; do not generate, print or install it. Defer new head design until the original-form physical robot is built and basic locomotion and Sim2Real are validated. Any later head must be designed anew and revalidated for mounting, mass, inertia, centre of gravity and clearance.

## Procurement and safety gates

Follow [G04/G05](../../docs/VERIFICATION.md) and [R04–R06](../../docs/REQUIREMENTS.md). Research begins now in parallel with simulation. Buy only individually approved samples after verified fit/electrical ratings; bulk printing, full procurement and powered tests require separate gates. Second complete robot requires first robot validation and separate budget approval. Actual servo feedback availability and actuator measurements must inform the training observation and model. No head files or custom exterior development.

# BAEKGU development workspace

New research modules are planned here. The original Yertle code remains at design/, simulation/, software/, learning/, isaac_lab/ and ros2/. Some modules remain documented placeholders; C018 tests and STS bus tools are implemented as experiments. See the [evidence index](../docs/EXPERIMENTS.md) for exact status.

- hardware: Korean BOM, CAD variants and print validation
- firmware: BAEKGU-specific calibration and transport changes
- description: robot model variants and asset validation
- simulation: Isaac Sim integration and scenes
- learning: RL/IL experiments and evidence
- ros2: adapters, launch and namespaces
- swarm: leader/follower and multi-robot coordination
- control: operator interface and safety arbitration
- sim2real: bench calibration and transfer
- tests: validation plans, scripts and results
- tools: private local run backup and provenance

## Execution / 실행 기준

See [parallel roadmap](../docs/QUAD-SWARM.md), [requirements](../docs/REQUIREMENTS.md), [verification](../docs/VERIFICATION.md), [workflow](../docs/WORKFLOW.md), and [reproduction](../docs/REPRODUCIBILITY.md). New modules remain planned until actual implementation and evidence exist. Original Yertle body first; no custom head work. Start ROS 2 interface and BOM research in parallel with URDF/USD checks; use small RL smoke before scaling.

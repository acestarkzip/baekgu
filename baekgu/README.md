# BAEKGU development workspace

New research modules are planned here. The original Yertle code remains at design/, simulation/, software/, learning/, isaac_lab/ and ros2/. Each directory below starts as a documented placeholder, not a working implementation.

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

## Execution / 실행 기준

See [parallel roadmap](../docs/QUAD-SWARM.md), [requirements](../docs/REQUIREMENTS.md), [verification](../docs/VERIFICATION.md), and [workflow](../docs/WORKFLOW.md). New modules remain planned until actual implementation and evidence exist. Original Yertle body first; no custom head work. Start ROS 2 interface and BOM research in parallel with URDF/USD checks; use small RL smoke before scaling.

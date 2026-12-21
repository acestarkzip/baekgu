# Research evidence index / 연구 근거 인덱스

Updated: 2026-12-21. This page points to evidence already present in the repository and records gaps that matter for reproduction. It does not turn a simulation result into a hardware PASS.

## BAEKGU-specific experiments

| Experiment | Environment and setup recorded | Result recorded | Evidence and reproduction | Limits / missing provenance |
|---|---|---|---|---|
| STS3215-C018 candidate and standing-load comparison | Ubuntu; PyBullet and Isaac Sim 5.1 / Isaac Lab 2.3.2; candidate servo limits and mass assumptions | C018 avoids falling in the described PyBullet scenarios, but estimated joint load is near rating. The Isaac standing run has an actuator-limit naming issue and is not a valid cross-model torque comparison. | [C018 report](../baekgu/tests/servo-c018/README.md), [simulation script](../baekgu/tests/servo-c018/servo_sim_headless.py), [Isaac script](../baekgu/tests/servo-c018/isaac_servo_stand.py) | Physical servo was not tested. The 3c training log/checkpoint are local and not in Git. Run-specific source SHA and complete raw logs were not captured in the report. |
| C018 gait reward and command evaluation | Ubuntu 24.04; RTX 5070 Ti Laptop; Isaac Sim 5.1; Isaac Lab 2.3.2; flat task; 4096 training environments; 64 evaluation environments and six command cases | Trot on fixed PhysX settings (solver 16/2) at 2.3 kg: four-leg trot, zero falls, forward command tracked; estimated torque above servo rating. Numbers live only in the report's current-results table. Fix 1–5, weight test and trot steps 1–5 ran on broken physics (solver 4/0) and are history only. | [Five-step report and metrics](../baekgu/tests/gait-c018/README.md), [evaluation script](../baekgu/tests/servo-c018/eval_walk_load.py) | Actuator torque/current are simulator estimates, not measured servo current. Torque above rating and crouched standing posture remain concerns. The exact run SHA and raw training/evaluation logs were not committed. No physical test or acceptance-gate PASS. |
| Two-bus STS safety utility | Python utility with a fake SDK; two-bus mapping and safety-rule unit tests | The changelog records fake-SDK checks; no hardware motion command is implemented. | [Tool guide](../baekgu/hardware/sts_bus/README.md), [safety test](../baekgu/hardware/sts_bus/test_safety.py). Re-run: `python3 baekgu/hardware/sts_bus/test_safety.py`. | Actual servos, USB buses, voltage/temperature telemetry, and torque-off behavior are NOT_RUN. |
| Yertle simulation demos | Existing PyBullet and Isaac Lab media in the inherited pipeline | Demo assets are available for software/simulation context. | [Isaac Lab GIF](../isaac_lab/media/yertle_isaac_walk.gif), [PyBullet MP4](../media/yertle_demo.mp4) | These are simulation demonstrations and must not be presented as a physical BAEKGU result. |

## How to record the next experiment

Create or update the relevant experiment report under `baekgu/tests/<experiment-name>/` and add a row here. Record unknown data as `NOT_CAPTURED`; do not infer it from the current checkout.

```text
Experiment ID and question:
Date/time and timezone:
Repository commit SHA (git rev-parse HEAD):
Dirty working tree / local patch:
Host model, OS, CPU, GPU, driver:
Simulator, framework, Python, dependencies:
Model/actuator/config revision and hash:
Exact command(s):
Seed, environment count, episode count, duration:
Expected metrics and acceptance threshold:
Measured results with units:
Raw log, checkpoint, video, or plot path and SHA-256:
Status: PASS / FAIL / NOT_RUN / BLOCKED
What the result establishes:
What it does not establish:
Next action:
```

Keep raw logs and large checkpoints outside Git when appropriate, but preserve a manifest with their path, content hash, configuration, seed, and source commit. Link a plot or short clip only when its origin, experiment, and simulation/hardware status are explicit.

## Evidence rules

- Cite an experiment report and executable script next to every headline metric.
- Separate inherited Yertle evidence, BAEKGU simulation evidence, and physical BAEKGU evidence.
- A result can be called PASS only when the test definition, run conditions, source SHA, measured output, and acceptance check are recorded. Otherwise state the narrower observed result and mark missing provenance.
- Do not hide failed runs, unsafe saturation, unsupported assumptions, or missing measurements.
- Keep the full gate status in [VERIFICATION.md](VERIFICATION.md); use this index for a short, navigable summary.

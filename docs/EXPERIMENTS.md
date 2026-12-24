# Research evidence index / 연구 근거 인덱스

Updated: 2026-12-23. This page points to evidence already present in the repository and records gaps that matter for reproduction. It does not turn a simulation result into a hardware PASS.

## BAEKGU-specific experiments

| Experiment | Environment and setup recorded | Result recorded | Evidence and reproduction | Limits / missing provenance |
|---|---|---|---|---|
| STS3215-C018 candidate and standing-load comparison | Ubuntu; PyBullet and Isaac Sim 5.1 / Isaac Lab 2.3.2; candidate servo limits and mass assumptions | C018 avoids falling in the described PyBullet scenarios, but estimated joint load is near rating. The Isaac standing run has an actuator-limit naming issue and is not a valid cross-model torque comparison. | [C018 report](../dev/tests/servo-c018/README.md), [simulation script](../dev/tests/servo-c018/servo_sim_headless.py), [Isaac script](../dev/tests/servo-c018/isaac_servo_stand.py) | Physical servo was not tested. The 3c training log/checkpoint are local and not in Git. Run-specific source SHA and complete raw logs were not captured in the report. |
| C018 gait training and command evaluation | Ubuntu 24.04; RTX 5070 Ti Laptop; Isaac Sim 5.1; Isaac Lab 2.3.2; flat task; 4096 training environments; 64 evaluation environments and six command cases; servo model with D2 linkage, delay, strength and zero-error randomization | Current policy: student #6 (47 deployable inputs, trained with an estimated rotor inertia) walks at 2.3 kg with a few falls; backward is slow and its estimated servo load is around the rating. Numbers live only in the report's current-results table. Runs on solver 4/0, with teacher observations, or with the stance-offset bug are marked invalid there. | [Five-step report and metrics](../dev/tests/gait-c018/README.md), [evaluation script](../dev/tests/servo-c018/eval_walk_load.py) | Actuator torque/current are simulator estimates, not measured servo current. Torque above rating and crouched standing posture remain concerns. The exact run SHA and raw training/evaluation logs were not committed; every training run used seed 0. Commands were 0.30 / -0.20 / ±0.15 m/s and 0.80 rad/s, not the G03 set. No physical test or acceptance-gate PASS. |
| Retraining with the measured servo response (#3–#5) and diagnosis | Same setup; setpoint acceleration 8.7 or 19.5 rad/s², delay 20–40 ms | FAIL: no falls, but the policies hardly move. The walking policy #2 also collapses below about 45 rad/s². The simulated servo matches the unloaded hardware step time. | [Diagnosis](../dev/tests/gait-c018/README.md#진단-실측-서보-가속에서-왜-못-걷나-2026-12-23-오후), [step_response.py](../dev/tests/gait-c018/step_response.py), [finetune_curriculum.sh](../dev/tests/gait-c018/finetune_curriculum.sh) | Cause of the from-scratch failure is a hypothesis. The fine-tune curriculum from #2 failed too (no falls, but 0.16 m/s at 60 and 0.11 m/s at 45 rad/s² for a 0.30 m/s command). |
| Low-speed crawl reference check | CPU, MuJoCo, simplified model, open loop, no policy | A one-foot-at-a-time crawl at 0.1 m/s stays upright at 19.5 rad/s² (30/30 with ±0.03 rad zero error) inside the leg CAD joint range, hardly moves at the factory 8.7 rad/s² and falls at 0.15 m/s; the open-loop trot does not stay up. Numbers and gait settings corrected on 2026-12-23 after the PR 92 servo-profile fix. | [Record and script](../dev/tests/low-speed-gait/README.md) | Feasibility of the reference motion only; not Isaac Lab, not hardware, rotor inertia not measured on C018. |
| Crawl with the robot-side code in the loop | CPU, MuJoCo; phone script → supervisor → crawl controller → encoder counts; servo limits behind the D2 linkage, servo response measured unloaded on 2026-12-23 | Upright and seated at the end in 140/140 runs (demo sequence, random joystick, lost phone link, 40–50 % torque limit). With one of 12 servos at the factory acceleration only 15/20 stay up. | [Record and script](../dev/tests/low-speed-gait/README.md#로봇-실행기까지-넣은-확인-2026-12-23-밤), [controller](../dev/hardware/deploy/crawl_gait.py) | Not Isaac Lab, not hardware. Rotor inertia, gains and loaded servo response are not measured; flat floor, point feet, rigid legs. |
| Check before walking and soft legs (torque limit) | CPU, MuJoCo, same crawl path with random friction, zero error, servo acceleration and reading noise | 24/24 healthy robots pass; 24/24 slow servos and 24/24 swapped connections are kept from walking. With a 40 % limit a blocked leg presses with 9.1 instead of 18.4 N and walking stays upright (6/6). | [Record and script](../dev/tests/low-speed-gait/README.md) | Not hardware, not connected to the real servo loop. Limits were chosen on the same simulation. Play in horn or screws is not found; the push on a wall drops only from 9.5 to 7.5 N. |
| Self-protection from servo readings (body state) | CPU, MuJoCo, same crawl path as above; temperatures and a stuck joint are injected | No false stop in 60/60 normal walks; 20/20 slow down and sit when one knee heats up; a stuck joint is noticed in 14/20 runs (1/20 without it). | [Record and script](../dev/tests/low-speed-gait/README.md#몸-상태를-넣은-확인-2026-12-24), [module](../dev/hardware/deploy/body_state.py) | Not hardware. Thresholds are preliminary; heating, cooling by slower walking and the real load register under a leg are not measured. |
| Policy #6 in MuJoCo (sim-to-sim) and servo identification | CPU, MuJoCo 4.2.0; policy exported from Isaac Lab; servo model fitted with mujoco.sysid to the unloaded C018 logs of 2026-12-23 | Same speeds as in Isaac Lab, 7 falls in 96 runs of 10 s (Isaac: 12 in 384). Fitted servo model: 0.45° RMS on six servos not used for the fit (previous values: 2.51°). The logs give only the ratio of stiffness to rotor inertia and hardly the damping; with the stiffer pairs that fit, #6 overloads the servos and falls more, how much depends on the damping. | [Record and scripts](../dev/mujoco/README.md) | Not hardware. Stiffness, damping and rotor inertia are not separated until a loaded test; masses are placeholders; logs and policy are private. mjlab training NOT_RUN. |
| Student export and phone teleoperation path | Isaac Lab export, numpy runtime, supervisor, phone page | Export parity PARITY_OK (750 steps); phone drove an earlier policy in simulation. | [Deploy record](../dev/hardware/deploy/README.md) | G06 asks for at least 1000 parity samples. The recorded teleoperation used a policy later marked invalid for deployment. No servo write loop or IMU input exists. |
| STS3215-C018 arrival check and unloaded characterization (physical servos) | MacBook, two bus boards, 12 servos, no horn, 2026-12-22 and 2026-12-23 | 12/12 IDs, communication and centering; pure delay about 0.03 s; top speed about 5.0 rad/s; register 85 limits acceleration (8.7 / 14.9 / 19.5 / 30.5 rad/s² at 50 / 100 / 150 / 254 on ID 2, 10° steps). Following the crawl targets, all 12 servos fit 43–52 rad/s² with 40–45 ms delay once register 41 is written and read back. | [Servo record](../dev/tests/servo-arrival/README.md), [sts_char.py](../dev/hardware/sts_bus/sts_char.py) | Unloaded only. Communication-loss stop, load (C3), thermal (C4), weight and dimensions NOT_RUN. Raw CSV logs are not in Git. |
| Two-bus STS safety utility | Python utility with a fake SDK; two-bus mapping and safety-rule unit tests | Unit tests pass offline. `setid`, `check`, `monitor` and `center` also ran on the 12 physical servos (2026-12-22). | [Tool guide](../dev/hardware/sts_bus/README.md), [safety test](../dev/hardware/sts_bus/test_safety.py). Re-run: `python3 dev/hardware/sts_bus/test_safety.py`. | Safety stops on hardware (communication loss, over-temperature) are NOT_RUN. A voltage dip to 10.4 V did stop a characterization run. |
| Yertle simulation demos | Existing PyBullet and Isaac Lab media in the inherited pipeline | Demo assets are available for software/simulation context. | [Isaac Lab GIF](../isaac_lab/media/yertle_isaac_walk.gif), [PyBullet MP4](../media/yertle_demo.mp4) | These are simulation demonstrations and must not be presented as a physical BAEKGU result. |

## How to record the next experiment

Create or update the relevant experiment report under `dev/tests/<experiment-name>/` and add a row here. Record unknown data as `NOT_CAPTURED`; do not infer it from the current checkout.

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

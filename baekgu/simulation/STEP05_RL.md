# BAEKGU STEP05 — upstream-first RL integration (2026-12-18)

## Protected evidence
STEP04 baseline branch baseline/isaac-trio-joy-20261218:
9db5d7393f449c590e140cd6a54632a82adcc653. Ubuntu run
/home/ace/baekgu_runs/trio_joy_BQnnS5, 50 s, 10000/10000 steps,
4/4 synthetic Joy phases, 17/17 recorded topics, ROS/physics/cleanup PASS.
Actual gamepad not verified. STEP03, STEP02 and walk baselines unchanged.
No new training in this development session.

## Original upstream audit
Jerome-Graves/yertle main 9d04e2d2c1da07d5845807bd36b242b1d0eff843:
GitHub recursive main tree 122 entries, not truncated; no .pt/.pth/.onnx/
.ckpt/.zip/.safetensors. One branch main, one release v1.0.0 published
2026-08-27 with zero uploaded assets, Actions artifacts total_count=0.
Sources:
- https://github.com/Jerome-Graves/yertle/tree/main/isaac_lab
- https://github.com/Jerome-Graves/yertle/releases/tag/v1.0.0
- https://api.github.com/repos/Jerome-Graves/yertle/git/trees/main?recursive=1
- https://api.github.com/repos/Jerome-Graves/yertle/actions/artifacts
Original .gitignore excludes generated USD and training runs.
No pretrained policy acquired. Other hosting/author distribution not ruled out.
Never use an unrelated robot checkpoint or untrusted downloaded pickle.

Original source classes retained: flat and rough PPO (RSL-RL OnPolicyRunner),
flat StudentTeacher (DistillationRunner). Flat actor/critic 128/128/128,
rough 256/128/64, student/teacher 128/128/128, ELU; original action scale .25.
Flat policy has privileged body linear velocity; student omits it and height
scan. Rough has height scanner. Student is not a LeRobot dataset or proof of
hardware deployment.

Existing locally trained original model_1499.pt SHA256
75b112cd9ab1a65ed308df2fc684544eb09b38f9b26f807137da2a1a9e43c67a
previously failed forward locomotion (mild ~4cm/12s, medium ~2.5cm/12s,
target 1.8m); not an upstream pretrained model. No repeat sweeps or
distilling this exact failed checkpoint. Other local checkpoints are
unverified candidates; inventory never auto-selects or deserializes.

## Integration
Opt-in --policy-task flat|rough|student in existing play_original_trio.py
uses original task/observation/runner configs, existing colored USDs,
raw actions and existing metrics. The STEP05 profile upstream_capped_v1
only updates actuator limit field names to effort_limit_sim=3 and
velocity_limit_sim=10; original pose, gains, solver and rewards unchanged.
Evaluation uses nominal fixed forward command, disables randomization
as previous replay. Existing auto/keyboard/ROS/Joy controller unchanged.
RL is an isolated policy replay session, not live ROS/Joy-to-RL switching.
No new authority on existing controller. Rough replay is diagnostic only;
a terrain-specific qualification remains missing.

## Run (clean Ubuntu terminal)
Inventory only:
    python3 baekgu/simulation/run_step05_policy.py --mode inventory --out <new-output>
Scans ~/baekgu_runs for latest named .pt per run (no symlink traversal,
no automatic selection, no model load). Candidate task/profile and
provenance must be confirmed from original params. File names alone
are not model type evidence.

Explicit trusted matching local checkpoint:
    python3 baekgu/simulation/run_step05_policy.py --mode eval --task flat --checkpoint <trusted-flat.pt> --source ~/baekgu_runs/trio_XUyDw1 --out <new-output>
Use --task rough or student for matching weights; --gui for visible
replay, no training. Headless default. A full 600-policy-step raw
rollout at .15 m/s (12s expected), no resets, height >=.12m, tilt <=25,
sampled speed <=10.1rad/s, no sampled nonshin contacts, forward
.5-1.5x target, lateral <=.25m, four shins >=2 touchdowns overall
and in second half, second-half forward >=.5x requested,
tracking RMSE <=.075m/s, all 3 robots, exact checkpoint and asset hashes,
shape 3x12, clean supervisor exit. These are development checks, not
certification; sampled physics metrics do not certify instantaneous torque.
Rough never receives PASS from this flat screen.

Optional *explicit* training, not part of inventory or evaluation:
    python3 baekgu/simulation/run_step05_policy.py --mode train --task flat --allow-training --iterations 1500 --num-envs 512 --source ~/baekgu_runs/trio_XUyDw1 --out <new-output>
Original PPO runner, external output, no automatic retry. Rough analogous.
Use only when a compatible teacher cannot be obtained and a single run
is intentionally authorized. No repeated tuning or background jobs.
Training output is TRAINED_NOT_EVALUATED; replay it separately.

Distill only a passing flat teacher with exact replay and clean execution:
    python3 baekgu/simulation/run_step05_policy.py --mode distill --checkpoint <teacher.pt> --teacher-report <eval-output>/policy/summary.json --allow-training --iterations 300 --num-envs 512 --source ~/baekgu_runs/trio_XUyDw1 --out <new-output>
Original DistillationRunner, teacher frozen by upstream implementation,
student checkpoint must include student weights. No automatic distillation.
Then evaluate final.pt with --mode eval --task student.
No claim of matching teacher or hardware until observed. Config API
matches upstream Isaac Lab 2.3.x/RSL-RL 3.x style; exact installed package
runtime and all three new policy modes remain unverified.

Artifacts: inventory.json or policy.log, policy/summary.json (evaluation)
or policy/training.json, final.pt, params (training), execution.json.
Static CI tests teacher gate and inventory. Real Isaac runtime required.
Original CAD/STL/URDF/firmware, STEP04 baseline, learned checkpoints
and PR1 protected. Purchase HOLD.

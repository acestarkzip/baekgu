#!/usr/bin/env python3
"""Turn a policy trained with mjlab_task.py into the export folder that policy_walk.py and robot/deploy read.

    python3 mjlab_export.py <policy.onnx> <new folder> [v03]        # needs onnx, which mjlab installs

v03 = trained with the joint range of the printed leg (the -C018 tasks).
Every training run writes the .onnx next to its checkpoints. The folder is private, like any trained policy. A policy of
Baekgu-Velocity-Flat has no trot reference: both trot amplitudes are 0 and the policy makes the whole gait.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "robot/deploy"))
from policy_runtime import StudentPolicy  # noqa: E402
from policy_walk import JOINTS, REFERENCE, leg_limits  # noqa: E402

TERMS = dict(base_ang_vel=("base_ang_vel", 3), projected_gravity=("projected_gravity", 3), joint_pos=("joint_pos", 12),
             joint_vel=("joint_vel", 12), actions=("actions", 12), command=("velocity_commands", 3),
             gait_phase=("gait_phase", 2))


def export(onnx_file, folder, leg="old"):
    import onnx
    from onnx.numpy_helper import to_array
    from onnx.reference import ReferenceEvaluator
    model = onnx.load(str(onnx_file))
    meta = {p.key: p.value for p in model.metadata_props}
    std = next(n.input[1] for n in model.graph.node if n.op_type == "Div")          # its name depends on the torch version
    w = {t.name: to_array(t) for t in model.graph.initializer}
    names = meta["observation_names"].split(",")
    if set(names) - set(TERMS) or set(map(float, meta["observation_terms_scale"].split(","))) != {1.0}:
        raise SystemExit(f"unexpected observations: {names}, scales {meta['observation_terms_scale']}")
    joints, stand = meta["joint_names"].split(","), [float(x) for x in meta["default_joint_pos"].split(",")]
    limits = dict(zip(JOINTS, leg_limits(leg)[0].tolist()))
    trot = dict(raw_limit=REFERENCE["raw_limit"], clip=[limits[j] for j in joints], trot=REFERENCE["trot"])
    free = dict(raw_limit=1e9, clip=None, trot={**REFERENCE["trot"], "thigh_swing": 0.0, "shin_lift": 0.0})
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    (folder / "policy.json").write_text(json.dumps(dict(
        checkpoint=meta["run_path"], step_dt=0.02, obs_terms=[dict(name=TERMS[n][0], dim=TERMS[n][1], scale=None, clip=None) for n in names],
        obs_joint_names=joints, action_joint_names=joints, default_joint_pos=stand, obs_default_joint_pos=stand,
        action_scale=float(meta["action_scale"]), **(trot if "gait_phase" in names else free)), indent=1))
    layers = sorted((k for k in w if k.endswith(".weight")), key=lambda k: int(k.split(".")[-2]))
    np.savez(folder / "policy.npz", obs_mean=w["obs_normalizer._mean"][0], obs_std=w[std][0],
             **{f"W{i}": w[k] for i, k in enumerate(layers)}, **{f"b{i}": w[k.replace("weight", "bias")] for i, k in enumerate(layers)})
    ours, ref, rng = StudentPolicy(folder), ReferenceEvaluator(model), np.random.default_rng(0)
    worst = max(np.abs(ours.mlp(x) - ref.run(None, {"obs": x[None].astype(np.float32)})[0][0]).max()
                for x in (w["obs_normalizer._mean"][0] + 2 * w[std][0] * rng.normal(size=ours.obs_dim) for _ in range(200)))
    print(f"{folder}: {ours.obs_dim} inputs, largest difference to the onnx file {worst:.1e}")
    if worst > 1e-3:
        raise SystemExit("PARITY_FAIL")


if __name__ == "__main__":
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    export(*sys.argv[1:])

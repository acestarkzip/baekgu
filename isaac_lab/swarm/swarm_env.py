"""Isaac Lab (PhysX) side of the formation task: DirectMARLEnv with 2 to 4 BAEKGU per world.

Two levels. Every 0.1 s each agent chooses a velocity command. Every 0.02 s the frozen, exported walking policy of
that robot turns it into joint targets, and every 5 ms the servo model of experiments/gait-c018 limits them: the same
policy reader, delay, acceleration limit and linkage torque limit as experiments/servo-c018/eval_walk_load.py.

Import only after AppLauncher has started Isaac Sim (run_isaac.py does).
"""
from __future__ import annotations

import sys
import types
from pathlib import Path

import isaaclab.sim as sim_utils
import torch
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectMARLEnv, DirectMARLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.sim.spawners.from_files import GroundPlaneCfg, spawn_ground_plane
from isaaclab.utils import configclass

from ..yertle_cfg import YERTLE_CFG
from .swarm_core import OBS_DIM, SwarmTask, TaskCfg

REPO = Path(__file__).resolve().parents[2]
for _p in ("experiments/servo-c018", "mujoco_sim"):
    if str(REPO / _p) not in sys.path:
        sys.path.insert(0, str(REPO / _p))
from exported_policy import BatchPolicy, set_action  # noqa: E402

# experiments/gait-c018 is a folder of single files that import each other as a package; apply_*.py copies them into
# isaac_lab/ on the training computer. Read them from their own folder, so this works in a clean clone.
_pkg = types.ModuleType("baekgu_gait_c018")
_pkg.__path__ = [str(REPO / "experiments/gait-c018")]
sys.modules.setdefault("baekgu_gait_c018", _pkg)
from baekgu_gait_c018 import gait_prior, servo_model  # noqa: E402

LINKAGE = str(REPO / "experiments/gait-c018/linkage/step_d/linkage_sweep_D2.csv")
PHYSICS_DT, WALK_EVERY, TASK_EVERY = 0.005, 4, 20        # physics steps per walking step (50 Hz) and per task step (10 Hz)
COLOURS = dict(baekgu=(0.9, 0.9, 0.9), hwanggu=(0.85, 0.6, 0.2), heukgu=(0.08, 0.08, 0.08), geomgu=(0.35, 0.35, 0.4))
TOTAL_KG = 2.3
FALL_HEIGHT, FALL_TILT = 0.12, 0.5                       # m (standing 0.25); cosine, 0.5 = 60 degrees


@configclass
class SwarmEnvCfg(DirectMARLEnvCfg):
    decimation = TASK_EVERY
    episode_length_s = 30.0
    possible_agents = ["baekgu", "hwanggu"]
    action_spaces = {"baekgu": 3, "hwanggu": 3}
    observation_spaces = {"baekgu": OBS_DIM, "hwanggu": OBS_DIM}
    state_space = -1                                     # all observations together, for the critic of MAPPO
    sim: SimulationCfg = SimulationCfg(
        dt=PHYSICS_DT, render_interval=WALK_EVERY,
        # with the ground below: friction 0.8 / 0.6, as in the walking evaluation
        physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=1.0, dynamic_friction=1.0, friction_combine_mode="multiply"))
    scene: InteractiveSceneCfg = InteractiveSceneCfg(num_envs=16, env_spacing=6.0, replicate_physics=True)


def make_cfg(robots, num_envs, seed, seconds):
    from .swarm_core import NAMES
    cfg = SwarmEnvCfg()
    cfg.possible_agents = list(NAMES[:robots])
    cfg.action_spaces = {a: 3 for a in cfg.possible_agents}
    cfg.observation_spaces = {a: OBS_DIM for a in cfg.possible_agents}
    cfg.scene.num_envs, cfg.seed, cfg.episode_length_s = num_envs, seed, seconds
    return cfg


def robot_cfg(name, usd, stand):
    """stand: joint name -> angle, the pose the walking policy was exported with."""
    return YERTLE_CFG.replace(
        prim_path=f"/World/envs/env_.*/{name.capitalize()}",
        spawn=YERTLE_CFG.spawn.replace(usd_path=usd, visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=COLOURS[name])),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.257), joint_pos=stand, joint_vel={".*": 0.0}),
        actuators={"legs": ImplicitActuatorCfg(joint_names_expr=[".*_shoulder", ".*_thigh", ".*_shin"], effort_limit_sim=2.94,
                                               velocity_limit_sim=10.0, stiffness=25.0, damping=0.5, armature=0.018)})


OFF = ("sensor", "delay", "accel", "strength", "zero", "pairs")          # what can be switched off to look for the cause of falls


class _WalkView:
    """What the servo and trot code reads from an environment, for one robot and in 0.02 s steps."""

    def __init__(self, env):
        self.scene, self.num_envs, self.device, self.physics_dt = env.scene, env.num_envs, env.device, env.physics_dt
        self.step_dt = PHYSICS_DT * WALK_EVERY
        self.episode_length_buf = torch.zeros(env.num_envs, dtype=torch.long, device=env.device)
        self.cmd = torch.zeros(env.num_envs, 3, device=env.device)
        self.command_manager = self

    def get_command(self, _name):
        return self.cmd


class Walker:
    """The frozen walking policy and the servos of one robot in every world."""

    def __init__(self, env, name, folder, leg, off, hold, zero_range=0.03):
        noise = "sensor" not in off
        from policy_walk import JOINTS, leg_limits
        self.robot, self.view, self.noise = env.scene.articulations[name], _WalkView(env), noise
        self.policy, self.hold = BatchPolicy(folder, env.num_envs, env.device), hold
        self.still = torch.zeros(env.num_envs, 1, device=env.device)      # 0 = policy, 1 = plain standing pose
        self.inertia = torch.full((env.num_envs,), 0.018)
        meta, names = self.policy.meta, list(self.robot.joint_names)
        lim = self.robot.data.joint_pos_limits[0]
        if any(float(lim[names.index(j), 1]) > 0 for j in names if j.endswith("_shin")):
            raise SystemExit("this USD bends the knees forward (original Yertle). Use the one made after "
                             "experiments/gait-c018/apply_knee_back.py: --usd <file>")
        work, stops = leg_limits(leg)
        if stops is not None:
            order = [JOINTS.index(j) for j in names]
            hard = torch.tensor(stops[order], dtype=torch.float32, device=env.device).expand(env.num_envs, -1, -1)
            self.robot.write_joint_position_limit_to_sim(hard.clone())
        cfg = servo_model.ServoLimitedTrotActionCfg(
            asset_name=name, joint_names=[".*_shoulder", ".*_thigh", ".*_shin"], linkage_csv=LINKAGE,
            delay_min_steps=2, delay_steps=2 if "delay" in off else 3,
            accel_limit=0.0 if "accel" in off else 40.0, profile_linkage=True,
            strength_range=0.0 if "strength" in off else 0.2, offset_range=0.0 if "zero" in off else zero_range)
        trot = meta["trot"]
        amplitudes = (trot["thigh_swing"], trot["shin_lift"])
        if getattr(gait_prior, "_swarm_amplitudes", amplitudes) != amplitudes:
            raise SystemExit("all robots need walking policies with the same trot reference")
        gait_prior._swarm_amplitudes = amplitudes
        set_action(meta, cfg, gait_prior)
        cfg.clip = {j: tuple(map(float, work[i])) for i, j in enumerate(JOINTS)}
        self.servos = cfg.class_type(cfg, self.view)
        self.seen = [names.index(j) for j in meta["obs_joint_names"]]
        self.sent = [meta["action_joint_names"].index(j) for j in self.servos._joint_names]

    def draw_servos(self, seed):
        """Every robot another rotor inertia, kp and kv out of those that fit the measured no-load logs."""
        from policy_walk import servo_pair
        r = self.robot
        u = torch.rand(2, r.num_instances, 1, generator=torch.Generator().manual_seed(seed))
        J, kp, kv = (x.expand(-1, r.num_joints).clone().to(r.device) for x in servo_pair(u[0], u[1]))
        self.inertia = J[:, 0].cpu()
        r.write_joint_armature_to_sim(J)
        r.write_joint_stiffness_to_sim(kp)
        r.write_joint_damping_to_sim(kv)
        for act in r.actuators.values():
            act.armature[:], act.stiffness[:], act.damping[:] = (x[:, act.joint_indices] for x in (J, kp, kv))

    def draws(self):
        """What this robot got for the current episode, one value per world."""
        s = self.servos
        return dict(inertia=self.inertia, weakest=s._strength.min(1).values.cpu(), zero_error=s._zero_err.abs().max(1).values.cpu(),
                    zero_twist=(s._zero_err ** 2).mean(1).sqrt().cpu(), delay=s._delay.float().cpu())

    def set_mass(self, total):
        """Bring the robot to `total` kg by changing the body."""
        view, b = self.robot.root_physx_view, self.robot.body_names.index("base_link")
        m, inertia, ids = view.get_masses().clone(), view.get_inertias().clone(), torch.arange(self.robot.num_instances)
        new = m[:, b] + total - m.sum(1)
        if (new <= 0).any():
            raise SystemExit("the links alone are heavier than the wanted total")
        inertia[:, b] *= (new / m[:, b]).unsqueeze(-1)
        m[:, b] = new
        view.set_masses(m, ids)
        view.set_inertias(inertia, ids)
        return float(m[0].sum())

    def reset(self, ids):
        self.servos.reset(ids)
        self.policy.reset(ids)
        self.view.episode_length_buf[ids] = 0
        self.view.cmd[ids] = 0.0
        self.still[ids] = 0.0

    def think(self):
        d, v = self.robot.data, self.view
        raw = self.policy.act(d.root_ang_vel_b, d.projected_gravity_b, v.cmd, d.joint_pos[:, self.seen], d.joint_vel[:, self.seen],
                              v.episode_length_buf * v.step_dt, noise=self.noise)
        if self.hold:
            # as in mujoco_sim/policy_walk.py: without a command slide to the standing pose in 0.4 s, back to the policy in 0.1 s
            moving = v.cmd[:, :2].norm(dim=1) + v.cmd[:, 2].abs() > self.policy.meta["trot"]["stand_cmd"]
            self.still = (self.still + torch.where(moving, -0.2, 0.05).unsqueeze(1)).clamp(0, 1)
            raw = (1 - self.still) * raw                                  # raw 0 = the pose; the policy still sees its own output
        self.servos.process_actions(raw[:, self.sent])
        v.episode_length_buf += 1


class SwarmEnv(DirectMARLEnv):
    cfg: SwarmEnvCfg

    def __init__(self, cfg, task_cfg: TaskCfg, usd, policy, leg="v03", off=(), hold=True, render_mode=None, zero_range=0.03):
        import json
        self._usd = usd
        meta = json.loads((Path(policy) / "policy.json").read_text())
        self._stand = dict(zip(meta["obs_joint_names"], meta["obs_default_joint_pos"]))
        super().__init__(cfg, render_mode)
        self.task = SwarmTask(task_cfg, self.num_envs, self.device)
        self.walkers = [Walker(self, a, policy, leg, off, hold, zero_range) for a in cfg.possible_agents]
        self.mass = [w.set_mass(TOTAL_KG) for w in self.walkers]
        if "pairs" not in off:
            for i, w in enumerate(self.walkers):
                w.draw_servos(1000 * (cfg.seed or 0) + i)
        self._tick = 0

    def _setup_scene(self):
        robots = {a: Articulation(robot_cfg(a, self._usd, self._stand)) for a in self.cfg.possible_agents}
        spawn_ground_plane("/World/ground", GroundPlaneCfg(physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=0.8, dynamic_friction=0.6, friction_combine_mode="multiply")))
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=["/World/ground"])
        self.scene.articulations.update(robots)
        light = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light.func("/World/Light", light)

    def _pre_physics_step(self, actions):
        cmd = self.task.command(torch.stack([actions[a] for a in self.cfg.possible_agents], 1))
        for i, w in enumerate(self.walkers):
            w.view.cmd = cmd[:, i].clone()

    def _apply_action(self):
        for w in self.walkers:
            if self._tick % WALK_EVERY == 0:
                w.think()
            w.servos.apply_actions()
        self._tick += 1

    def _state(self):
        """Pose relative to the world's origin, body speed, fallen."""
        pose, vel, down = [], [], []
        for w in self.walkers:
            d = w.robot.data
            q = d.root_quat_w                                                                 # w, x, y, z
            yaw = torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
            pose.append(torch.cat([(d.root_pos_w - self.scene.env_origins)[:, :2], yaw.unsqueeze(-1)], -1))
            vel.append(torch.cat([d.root_lin_vel_b[:, :2], d.root_ang_vel_b[:, 2:3]], -1))
            down.append((d.root_pos_w[:, 2] < FALL_HEIGHT) | (d.projected_gravity_b[:, 2] > -FALL_TILT))
        pose, vel, down = torch.stack(pose, 1), torch.stack(vel, 1), torch.stack(down, 1)
        if not (torch.isfinite(pose).all() and torch.isfinite(vel).all()):
            raise RuntimeError("the simulation returned a value that is not a number")
        return pose, vel, down

    def _get_dones(self):
        before = len(self.task.finished)
        self._reward, failed, timeout = self.task.advance(*self._state())
        new = self.task.finished[before:]
        mean = lambda k: torch.tensor(sum(float(r[k]) for r in new) / len(new))  # noqa: E731
        self.extras["log"] = {f"Episode/{k}": mean(k) for k in ("fall", "collision", "gap_rmse", "slot_rmse", "seconds")} if new else {}
        return {a: failed for a in self.cfg.possible_agents}, {a: timeout for a in self.cfg.possible_agents}

    def _get_rewards(self):
        return {a: self._reward[:, i] for i, a in enumerate(self.cfg.possible_agents)}

    def _get_observations(self):
        obs = self.task.observe()
        return {a: obs[:, i] for i, a in enumerate(self.cfg.possible_agents)}

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        ids = torch.as_tensor(env_ids, device=self.device)
        pose = self.task.start_poses(ids)
        for i, w in enumerate(self.walkers):
            root, r = w.robot.data.default_root_state[ids].clone(), w.robot
            root[:, :3] += self.scene.env_origins[ids]
            root[:, :2] += pose[:, i, :2]
            root[:, 3:7] = 0.0
            root[:, 3], root[:, 6] = torch.cos(pose[:, i, 2] / 2), torch.sin(pose[:, i, 2] / 2)
            root[:, 7:] = 0.0
            r.write_root_pose_to_sim(root[:, :7], ids)
            r.write_root_velocity_to_sim(root[:, 7:], ids)
            q = r.data.default_joint_pos[ids].clone()
            r.write_joint_state_to_sim(q, torch.zeros_like(q), None, ids)
            r.set_joint_position_target(q, env_ids=ids)
            w.reset(ids)
        self.task.reset(ids, pose)

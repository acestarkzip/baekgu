#!/usr/bin/env python3
"""BAEKGU in mjlab (Isaac Lab's manager style on MuJoCo Warp): learn to walk on flat ground, straight in MuJoCo.

    pip install mjlab==1.6.2                    # tested with this version; its own environment, not Isaac Lab's
    python3 mjlab_task.py train Baekgu-Velocity-Trot          # NVIDIA GPU, 4096 robots
    python3 mjlab_task.py play  Baekgu-Velocity-Trot --checkpoint-file <model_*.pt>
    python3 mjlab_task.py check [task]         # half a minute per task on a CPU: builds it, measures the delay, stands, learns two steps

Six tasks with the same robot and rewards, all without the teacher and student of policy #6. The policy
sees only what the robot can measure (IMU, joint angles and speeds, its last action, the command):
    Baekgu-Velocity-Flat   finds its own gait.
    Baekgu-Velocity-Trot   adds the trot reference and clock of policy #6; the policy corrects it by at most 0.25 rad.
    Baekgu-Velocity-C018   Trot with the joint range of the printed leg v0.3, and every robot gets another servo out of
                           those that fit the measured logs (policy_walk.py: J_RANGE, KP_PER_J, DAMPING_RATIO).
    Baekgu-Velocity-C018-Accel   the same plus the measured limit of 40 rad/s^2 on how fast the servo's goal speeds up.
    Baekgu-Velocity-C018-Free    Flat (its own gait) with the leg and servos of -C018. Do not train: without the limit
                           the stiff servos throw over even a policy that walks in the evaluation (README section 5, run 7).
    Baekgu-Velocity-C018-Free-Accel   the same plus the limit of -C018-Accel, and a cost for legs spread to their stops.
mjlab_export.py turns the .onnx of any into the folder that policy_walk.py and robot/deploy read.
In the training: C018 torque limit, target delay 40-60 ms, rotor inertia, gains, floor friction and zero error at random.
Not in the training: knee linkage, torque-speed curve, acceleration limit (except in the two -Accel tasks). Judge a result with those before any hardware.
Masses are the placeholders of baekgu.xml (2.3 kg in total).
"""
import math
import sys
from dataclasses import dataclass
from functools import partial
from pathlib import Path

import mujoco
import torch
from mjlab.actuator import BuiltinPositionActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionAction, JointPositionActionCfg
from mjlab.managers.event_manager import EventTermCfg, requires_model_fields
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.envs import mdp as envs_mdp
from mjlab.rl import RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg, ObjRef, RingPatternCfg
from mjlab.tasks.registry import register_mjlab_task
from mjlab.tasks.velocity import mdp
from mjlab.tasks.velocity.rl import VelocityOnPolicyRunner
from mjlab.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg
from mjlab.utils.spec_config import CollisionCfg
from policy_walk import REFERENCE, leg_limits, servo_pair

FREE, TROT, C018, C018_ACCEL, C018_FREE, C018_FREE_ACCEL = TASKS = [f"Baekgu-Velocity-{x}" for x in (
    "Flat", "Trot", "C018", "C018-Accel", "C018-Free", "C018-Free-Accel")]
JOINTS = [f"{leg}_{part}" for leg in ("lf", "rf", "lb", "rb") for part in ("shoulder", "thigh", "shin")]
REF = REFERENCE["trot"]                            # the same trot as policy #6: 0.5 s, knee lift 0.4 rad
XML = Path(__file__).resolve().parent / "baekgu/baekgu.xml"
LEGS = ("lf", "rf", "lb", "rb")
FEET = tuple(f"{leg}_foot" for leg in LEGS)
STEP = 0.0025                                      # physics step (s); 8 of them = the 50 Hz of the robot


def robot_spec(leg="old"):
    """baekgu.xml without what the training brings itself: actuators, sensors, keyframe, linkage tendons."""
    s = mujoco.MjSpec.from_file(str(XML))
    for thing in [*s.actuators, *s.keys, *s.sensors, *s.tendons]:
        s.delete(thing)
    if leg != "old":
        for name, stops in zip(JOINTS, leg_limits(leg)[1]):
            s.joint(name).range = stops
    site, imu = mujoco.mjtObj.mjOBJ_SITE, "imu"
    s.add_sensor(name="imu_ang_vel", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=site, objname=imu)
    s.add_sensor(name="imu_lin_vel", type=mujoco.mjtSensor.mjSENS_VELOCIMETER, objtype=site, objname=imu)
    s.add_sensor(name="root_angmom", type=mujoco.mjtSensor.mjSENS_SUBTREEANGMOM, objtype=mujoco.mjtObj.mjOBJ_BODY, objname="base_link")
    return s


def robot(leg="old"):
    return EntityCfg(
        spec_fn=partial(robot_spec, leg),
        init_state=EntityCfg.InitialStateCfg(pos=(0, 0, 0.257), joint_vel={".*": 0.0}, joint_pos={
            ".*_shoulder": 0.0, ".*_thigh": 0.35, ".*_shin": -0.52}),
        collisions=(CollisionCfg(geom_names_expr=(".*_foot", "base"), contype=0, conaffinity=1, condim=3, priority=1),),
        articulation=EntityArticulationInfoCfg(soft_joint_pos_limit_factor=1.0, actuators=(BuiltinPositionActuatorCfg(
            target_names_expr=(".*_shoulder", ".*_thigh", ".*_shin"), stiffness=25.0, damping=0.5, effort_limit=2.94,
            armature=0.018, delay_min_lag=round(0.04 / STEP), delay_max_lag=round(0.06 / STEP),
            delay_update_period=10**9, delay_per_env_phase=False),)))              # one delay per robot and episode; hold_prob=1 means NO delay up to mjlab 1.6.2


def phase(env):
    return (env.episode_length_buf * env.step_dt / REF["period"]) % 1.0


def gait_phase(env):
    p = 2 * math.pi * phase(env)
    return torch.stack([torch.sin(p), torch.cos(p)], dim=-1)


def speed_up_limited(sp, v, goal, accel, dt, vmax=5.0):
    """low_speed_gait_check.profile in torch: where the servo's own goal is after dt, on its way to the target."""
    e, dv = goal - sp, accel * dt
    want = torch.sign(e) * (torch.sqrt((0.5 * dv) ** 2 + 2 * accel * e.abs()) - 0.5 * dv).clamp(max=vmax)
    new = v + (want - v).clamp(-dv, dv)
    nxt = sp + new * dt
    land = ((goal - nxt) * e <= 0) & (v.abs() <= dv)
    return torch.where(land, goal, nxt), torch.where(land, 0.0, new)


class ServoAction(JointPositionAction):
    """Joint targets; with cfg.accel the servo's own goal runs to them no faster than the measured limit."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.sp, self.speed = self._offset.clone(), torch.zeros_like(self._offset)
        self.new = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)

    def reset(self, env_ids=None):
        super().reset(env_ids)
        self.new[slice(None) if env_ids is None else env_ids] = True

    def process_actions(self, actions):
        if self.new.any():                                  # after a reset the servo starts where the joint is
            self.sp[self.new] = self._entity.data.joint_pos[:, self._target_ids][self.new]
            self.speed[self.new], self.new[:] = 0.0, False
        super().process_actions(actions)

    def apply_actions(self):
        """Every physics step. The limit sits at the joints; the real one is on the servo side of the knee linkage."""
        if self.cfg.accel is not None:
            self.sp, self.speed = speed_up_limited(self.sp, self.speed, self._processed_actions, self.cfg.accel, STEP)
            self._entity.set_joint_position_target(self.sp - self._entity.data.encoder_bias[:, self._target_ids], joint_ids=self._target_ids)
        else:
            super().apply_actions()


class TrotAction(ServoAction):
    """target = pose + 0.25 * clamp(raw, +-1) + trot reference. The same sums as StudentPolicy.targets in robot/deploy."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.thigh, self.shin = ([self.target_names.index(f"{leg}_{part}") for leg in REF["legs"]] for part in ("thigh", "shin"))
        self.half = torch.tensor([0.0, 0.0, 0.5, 0.5], device=self.device)

    def process_actions(self, actions):
        super().process_actions(actions.clamp(-REFERENCE["raw_limit"], REFERENCE["raw_limit"]))
        cmd = self._env.command_manager.get_command("twist")
        moving = (cmd[:, :2].norm(dim=1) + cmd[:, 2].abs() > REF["stand_cmd"]).float().unsqueeze(1)
        s = (phase(self._env).unsqueeze(1) + self.half) % 1.0
        stance, u = s < 0.5, (s % 0.5) / 0.5
        swing = (REF["thigh_swing"] * cmd[:, 0:1] / 0.30).clamp(-REF["max_amp"], REF["max_amp"])
        target = self._processed_actions.clone()
        target[:, self.thigh] += moving * swing * torch.where(stance, 2 * u - 1, 1 - 2 * u)
        target[:, self.shin] -= moving * REF["shin_lift"] * torch.where(stance, 0.0, torch.sin(math.pi * u))
        self._processed_actions = target.clamp(self._clip[..., 0], self._clip[..., 1])


@dataclass(kw_only=True)
class ServoActionCfg(JointPositionActionCfg):
    accel: float | None = None
    trot: bool = False

    def build(self, env):
        return (TrotAction if self.trot else ServoAction)(self, env)


@requires_model_fields("dof_armature", "actuator_gainprm", "actuator_biasprm", recompute=dr.joint_armature.recompute)
def measured_servos(env, env_ids, asset_cfg):
    """One servo type per robot, on the line of kp and J that the no-load logs allow, and +-10 % between its joints."""
    asset, n = env.scene[asset_cfg.name], env.num_envs
    ids = torch.arange(n, device=env.device) if env_ids is None else env_ids.long()
    J, kp, kv = servo_pair(*torch.rand(2, len(ids), 1, device=env.device))
    near = 0.9 + 0.2 * torch.rand(3, len(ids), 12, device=env.device)
    ctrl, dof = asset.indexing.ctrl_ids.long(), asset.indexing.joint_v_adr.long()
    model = env.sim.model
    model.dof_armature[ids[:, None], dof] = J * near[0]
    model.actuator_gainprm[ids[:, None], ctrl, 0] = kp * near[1]
    model.actuator_biasprm[ids[:, None], ctrl, 1] = -kp * near[1]
    model.actuator_biasprm[ids[:, None], ctrl, 2] = -kv * near[2]


def hold_pose(env, env_ids, asset_cfg):
    """After a reset the servos hold the pose they are in. mjlab up to 1.6.2 sends them to 0 until the first delayed target
    arrives (40-60 ms), and a stiff servo then throws the robot over."""
    asset = env.scene[asset_cfg.name]
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids
    asset.set_joint_position_target(asset.data.joint_pos[ids].clone(), env_ids=ids)


class track_mean_velocity:
    """mjlab's tracking rewards for the speed averaged over about one step (0.25 s), without bobbing, roll and pitch.
    Stiff servos shake the body, and judged at every instant a robot that stands still earns more than one that walks."""

    def __init__(self, cfg, env):
        self.mean = torch.zeros(env.num_envs, 3, device=env.device)

    def reset(self, env_ids=None):
        self.mean[slice(None) if env_ids is None else env_ids] = 0.0

    def __call__(self, env, std, command_name, yaw):
        data, cmd = env.scene["robot"].data, env.command_manager.get_command(command_name)
        now = torch.cat([data.root_link_lin_vel_b[:, :2], data.root_link_ang_vel_b[:, 2:]], dim=1)
        self.mean += (now - self.mean) * env.step_dt / 0.25
        error = (cmd - self.mean)[:, 2:] if yaw else (cmd - self.mean)[:, :2]
        return torch.exp(-error.square().sum(dim=1) / std**2)


def hip_spread(env, asset_cfg):
    """Squared angle of the four hips. The pose reward fades to nothing far from the pose, so runs 8 and 9 kept the legs spread
    to the hard stops for free; this keeps pulling."""
    return env.scene["robot"].data.joint_pos[:, asset_cfg.joint_ids].square().sum(dim=1)


def env_cfg(play=False, task=FREE):
    trot, c018 = task in (TROT, C018, C018_ACCEL), "C018" in task
    leg = "v03" if c018 else "old"
    c = make_velocity_env_cfg()
    c.scene.num_envs = 4096
    c.scene.entities = {"robot": robot(leg)}
    c.scene.terrain.terrain_type, c.scene.terrain.terrain_generator = "plane", None
    c.decimation, c.sim.mujoco.timestep = 8, STEP
    c.sim.mujoco.cone, c.sim.mujoco.impratio = "elliptic", 10
    c.sim.njmax, c.sim.nconmax = 200, None
    c.viewer.body_name, c.viewer.distance = "base_link", 1.0

    # flat floor: no terrain scan
    c.scene.sensors = tuple(s for s in c.scene.sensors if s.name != "terrain_scan")
    for s in c.scene.sensors:
        s.frame = tuple(ObjRef(type="site", name=f, entity="robot") for f in FEET)           # foot_height_scan
        s.pattern = RingPatternCfg.single_ring(radius=0.01, num_samples=4)
        s.debug_vis = False
    c.scene.sensors += tuple(ContactSensorCfg(
        name=name, primary=ContactMatch(mode="geom", pattern=geoms, entity="robot"),
        secondary=ContactMatch(mode="body", pattern="terrain"), fields=("found", "force"), reduce="netforce", num_slots=1,
        track_air_time=name == "feet_ground_contact") for name, geoms in (("feet_ground_contact", FEET), ("body_ground_contact", ("base",))))
    for group in ("actor", "critic"):
        c.observations[group].terms.pop("height_scan")
    c.observations["actor"].terms.pop("base_lin_vel")                                        # the robot cannot measure it

    limits = dict(zip(JOINTS, map(tuple, leg_limits(leg)[0].tolist())))
    c.actions["joint_pos"] = ServoActionCfg(
        entity_name="robot", actuator_names=(".*",), scale=REFERENCE["action_scale"], trot=trot,
        clip=limits if trot or c018 else None, accel=40.0 if task.endswith("-Accel") else None)      # the robot clips there too
    if trot:
        for group in ("actor", "critic"):
            c.observations[group].terms["gait_phase"] = ObservationTermCfg(func=gait_phase)
    twist = c.commands["twist"]
    twist.ranges.lin_vel_x, twist.ranges.lin_vel_y, twist.ranges.ang_vel_z = (-0.2, 0.3), (-0.15, 0.15), (-0.8, 0.8)
    twist.heading_command, twist.ranges.heading, twist.rel_heading_envs = False, None, 0.0
    twist.rel_standing_envs = 0.2
    c.curriculum = {}

    # rewards: the go1 set of mjlab, scaled to a robot that is 25 cm high and walks 0.3 m/s
    r = c.rewards
    r["track_linear_velocity"].params["std"], r["track_angular_velocity"].params["std"] = 0.12, 0.35
    if task == C018_FREE_ACCEL:
        for name, yaw in (("track_linear_velocity", False), ("track_angular_velocity", True)):
            r[name].func = track_mean_velocity
            r[name].params["yaw"] = yaw
        c.scene.entities["robot"].articulation.soft_joint_pos_limit_factor = 0.9             # keep off the hard stops of the leg
        r["dof_pos_limits"].weight = -10.0
        r["hip_spread"] = RewardTermCfg(func=hip_spread, weight=-5.0, params=dict(
            asset_cfg=SceneEntityCfg("robot", joint_names=(".*_shoulder",))))
    r["upright"].params["asset_cfg"].body_names = r["body_ang_vel"].params["asset_cfg"].body_names = ("base_link",)
    r["pose"].params.update(running_threshold=9.0, std_standing={".*": 0.05}, std_walking={
        ".*_shoulder": 0.12, ".*_thigh": 0.25, ".*_shin": 0.35}, std_running={".*": 0.35})
    for name in ("foot_clearance", "foot_slip"):
        r[name].params["asset_cfg"].site_names = FEET
    r["foot_clearance"].params["target_height"] = r["foot_swing_height"].params["target_height"] = 0.03
    r["air_time"].weight = 0.5
    r["air_time"].params.update(threshold_min=0.1, threshold_max=0.4, command_threshold=0.05)
    r["torque"] = RewardTermCfg(func=envs_mdp.joint_torques_l2, weight=-0.02)                # rated torque is 0.98 N.m

    e = c.events
    e["foot_friction"].params["asset_cfg"].geom_names = FEET
    e["base_com"].params.update(asset_cfg=SceneEntityCfg("robot", body_names=("base_link",)),
                                ranges={0: (-0.015, 0.015), 1: (-0.01, 0.01), 2: (-0.015, 0.015)})
    e["encoder_bias"].params["bias_range"] = (-0.03, 0.03)
    e["push_robot"].interval_range_s = (4.0, 8.0)
    e["push_robot"].params["velocity_range"] = {"x": (-0.2, 0.2), "y": (-0.2, 0.2), "yaw": (-0.4, 0.4)}
    e["rotor_inertia"] = EventTermCfg(mode="startup", func=dr.joint_armature, params=dict(
        asset_cfg=SceneEntityCfg("robot", joint_names=(".*",)), operation="abs", ranges=(0.005, 0.028)))
    e["gains"] = EventTermCfg(mode="startup", func=dr.pd_gains, params=dict(
        asset_cfg=SceneEntityCfg("robot"), operation="scale", kp_range=(0.8, 1.2), kd_range=(0.8, 1.2)))
    e["hold_pose"] = EventTermCfg(mode="reset", func=hold_pose, params=dict(asset_cfg=SceneEntityCfg("robot")))
    if c018:
        e["rotor_inertia"] = EventTermCfg(mode="startup", func=measured_servos, params=dict(asset_cfg=SceneEntityCfg("robot")))
        e.pop("gains")
    e["strength"] = EventTermCfg(mode="startup", func=dr.effort_limits, params=dict(
        asset_cfg=SceneEntityCfg("robot"), operation="scale", effort_limit_range=(0.8, 1.2)))

    c.terminations.pop("out_of_terrain_bounds")
    c.terminations["fell_over"].params["limit_angle"] = math.radians(45)
    c.terminations["body_down"] = TerminationTermCfg(func=mdp.illegal_contact, params=dict(sensor_name="body_ground_contact"))
    if play:
        c.episode_length_s = 1e9
        c.observations["actor"].enable_corruption = False
        e.pop("push_robot")
    return c


def rl_cfg(name):
    def net(**k):
        return RslRlModelCfg(hidden_dims=(256, 128, 64), activation="elu", obs_normalization=True, **k)
    return RslRlOnPolicyRunnerCfg(
        actor=net(distribution_cfg=dict(class_name="GaussianDistribution", init_std=1.0, std_type="scalar")), critic=net(),
        algorithm=RslRlPpoAlgorithmCfg(entropy_coef=0.01, learning_rate=1e-3, schedule="adaptive", desired_kl=0.01),
        experiment_name=name.lower().replace("-", "_"), save_interval=100, num_steps_per_env=24, max_iterations=2000,
        logger="tensorboard", upload_model=False)                                             # nothing leaves the computer


for task in TASKS:
    register_mjlab_task(task, env_cfg(task=task), env_cfg(play=True, task=task), rl_cfg(task), VelocityOnPolicyRunner)


def measured_delay(env):
    """Send a target that counts physics steps and see how old the one is that reaches the servos: (least, most) seconds."""
    robot, sent = env.scene["robot"], 60
    for k in range(sent):                           # straight to the servos, so without the limit of -Accel
        robot.set_joint_position_target(torch.full((env.num_envs, 12), k * 1e-3, device=env.device))
        env.scene.write_data_to_sim()
    age = (sent - 1 - robot.data.data.ctrl * 1e3) * STEP
    return age.min().item(), age.max().item()


def check(task):
    """Does the task build, does the robot stand on zero actions, does the learning loop run? Says nothing about walking."""
    import tempfile
    from dataclasses import asdict

    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.rl import RslRlVecEnvWrapper
    c = env_cfg(play=True, task=task)
    c.scene.num_envs = 8
    c.commands["twist"].rel_standing_envs = 1.0
    env = ManagerBasedRlEnv(cfg=c, device="cpu")
    env.reset()
    delay = measured_delay(env)
    print(f"{task}: servo target delay {delay[0] * 1000:.0f}-{delay[1] * 1000:.0f} ms (wanted 40-60)")
    assert 0.04 - 1e-6 <= delay[0] <= delay[1] <= 0.06 + 1e-6, "the servo delay is not simulated"
    env.reset()
    falls = 0
    for _ in range(150):                                                                      # 3 s
        _, _, fell, _, _ = env.step(torch.zeros(8, 12))
        falls += int(fell.sum())
    height = env.scene["robot"].data.root_link_pos_w[:, 2]
    print(f"{task}: standing 3 s, 8 robots: falls {falls}, height {height.min():.3f}..{height.max():.3f} m")
    env.close()
    c, a = env_cfg(task=task), rl_cfg(task)
    c.scene.num_envs = 8
    with tempfile.TemporaryDirectory() as log:
        env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=c, device="cpu"))
        print("policy input:", env.unwrapped.observation_manager.active_terms["actor"])
        VelocityOnPolicyRunner(env, asdict(a), log, "cpu").learn(num_learning_iterations=2)
        env.close()
    assert falls == 0 and height.min() > 0.22, "does not stand"
    print("CHECK_OK (the task runs; nothing learned yet)")


if __name__ == "__main__":
    mode = sys.argv.pop(1) if len(sys.argv) > 1 else ""
    if mode == "check":
        for name in [sys.argv[1]] if len(sys.argv) > 1 else TASKS:
            check(name)
    elif mode in ("train", "play"):
        from importlib import import_module
        import_module(f"mjlab.scripts.{mode}").main()
    else:
        sys.exit(__doc__)

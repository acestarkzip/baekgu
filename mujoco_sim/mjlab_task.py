#!/usr/bin/env python3
"""BAEKGU in mjlab (Isaac Lab's manager style on MuJoCo Warp): learn to walk on flat ground, straight in MuJoCo.

    uv pip install mjlab                       # 1.6.0 used here; its own environment, not Isaac Lab's
    python3 mjlab_task.py train Baekgu-Velocity-Trot          # NVIDIA GPU, 4096 robots
    python3 mjlab_task.py play  Baekgu-Velocity-Trot --checkpoint-file <model_*.pt>
    python3 mjlab_task.py check                # two minutes on a CPU: builds both tasks, stands, learns two steps

Two tasks with the same robot, rewards and randomization, both without the teacher and student of policy #6. The policy
sees only what the robot can measure (IMU, joint angles and speeds, its last action, the command):
    Baekgu-Velocity-Flat   finds its own gait.
    Baekgu-Velocity-Trot   adds the trot reference and clock of policy #6; the policy corrects it by at most 0.25 rad.
mjlab_export.py turns the .onnx of either into the folder that policy_walk.py and robot/deploy read.
In the training: C018 torque limit, target delay 40-60 ms, rotor inertia, gains, floor friction and zero error at random.
Not in the training: knee linkage, torque-speed curve, acceleration limit. Judge a result with those before any hardware.
Masses are the placeholders of baekgu.xml (2.3 kg in total).
"""
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import mujoco
import torch
from mjlab.actuator import BuiltinPositionActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionAction, JointPositionActionCfg
from mjlab.managers.event_manager import EventTermCfg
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
from policy_walk import LIMITS, REFERENCE

FREE, TROT = "Baekgu-Velocity-Flat", "Baekgu-Velocity-Trot"
REF = REFERENCE["trot"]                            # the same trot as policy #6: 0.5 s, knee lift 0.4 rad
XML = Path(__file__).resolve().parent / "baekgu/baekgu.xml"
LEGS = ("lf", "rf", "lb", "rb")
FEET = tuple(f"{leg}_foot" for leg in LEGS)
STEP = 0.0025                                      # physics step (s); 8 of them = the 50 Hz of the robot


def robot_spec():
    """baekgu.xml without what the training brings itself: actuators, sensors, keyframe, linkage tendons."""
    s = mujoco.MjSpec.from_file(str(XML))
    for thing in [*s.actuators, *s.keys, *s.sensors, *s.tendons]:
        s.delete(thing)
    site, imu = mujoco.mjtObj.mjOBJ_SITE, "imu"
    s.add_sensor(name="imu_ang_vel", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=site, objname=imu)
    s.add_sensor(name="imu_lin_vel", type=mujoco.mjtSensor.mjSENS_VELOCIMETER, objtype=site, objname=imu)
    s.add_sensor(name="root_angmom", type=mujoco.mjtSensor.mjSENS_SUBTREEANGMOM, objtype=mujoco.mjtObj.mjOBJ_BODY, objname="base_link")
    return s


def robot():
    return EntityCfg(
        spec_fn=robot_spec,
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


class TrotAction(JointPositionAction):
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
class TrotActionCfg(JointPositionActionCfg):
    def build(self, env):
        return TrotAction(self, env)


def env_cfg(play=False, trot=False):
    c = make_velocity_env_cfg()
    c.scene.num_envs = 4096
    c.scene.entities = {"robot": robot()}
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

    c.actions["joint_pos"].scale = 0.25
    if trot:
        c.actions["joint_pos"] = TrotActionCfg(entity_name="robot", actuator_names=(".*",), scale=REFERENCE["action_scale"], clip=LIMITS)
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


for task in (FREE, TROT):
    register_mjlab_task(task, env_cfg(trot=task == TROT), env_cfg(play=True, trot=task == TROT), rl_cfg(task), VelocityOnPolicyRunner)


def measured_delay(env):
    """Send a target that counts physics steps and see how old the one is that reaches the servos: (least, most) seconds."""
    robot, sent = env.scene["robot"], 60
    for k in range(sent):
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
    c = env_cfg(play=True, trot=task == TROT)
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
    c, a = env_cfg(trot=task == TROT), rl_cfg(task)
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
        for name in (FREE, TROT):
            check(name)
    elif mode in ("train", "play"):
        from importlib import import_module
        import_module(f"mjlab.scripts.{mode}").main()
    else:
        sys.exit(__doc__)

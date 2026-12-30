"""swarm_env.py against stand-ins for Isaac Lab: python3 test_swarm_env.py

Checks our side only (joint order, clocks, resets, limits, shapes). The stand-ins move joints straight to their targets
and leave the body where it was put: no physics, so this says nothing about walking or about Isaac Lab itself.
"""
import json
import sys
import tempfile
import types
from pathlib import Path

import numpy as np
import torch

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO), str(REPO / "mujoco_sim")]
LEGS, PARTS = ("lf", "rf", "lb", "rb"), ("shoulder", "thigh", "shin")
JOINTS = [f"{leg}_{p}" for leg in LEGS for p in PARTS]             # order of the exported policy
SIM_JOINTS = [f"{leg}_{p}" for p in PARTS for leg in LEGS]         # Isaac Lab goes part by part


class Cfg:
    """A configuration class: any keyword, class attributes as defaults."""

    def __init__(self, *_, **kw):
        self.__dict__.update(kw)

    def replace(self, **kw):
        c = type(self)(**{**self.__dict__, **kw})
        return c


class NameSpace(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return type(name, (Cfg,), {"func": staticmethod(lambda *a, **k: None)})


class ArticulationCfg(Cfg):
    InitialStateCfg = type("InitialStateCfg", (Cfg,), {})


class View:
    def __init__(self, n):
        self.m, self.i = torch.full((n, 13), 0.025), torch.ones(n, 13, 9)
        self.m[:, 0] = 1.85

    get_masses, get_inertias = (lambda s: s.m), (lambda s: s.i)
    set_masses, set_inertias = (lambda s, x, ids: setattr(s, "m", x)), (lambda s, x, ids: setattr(s, "i", x))


class Articulation:
    N, made = 3, []

    def __init__(self, cfg):
        n, self.cfg, self.device, self.num_instances, self.num_joints = self.N, cfg, "cpu", self.N, 12
        self.joint_names, self.body_names = SIM_JOINTS, ["base_link"] + [f"b{i}" for i in range(12)]
        q0 = torch.tensor([cfg.init_state.joint_pos[j] for j in SIM_JOINTS]).repeat(n, 1)
        lim = torch.tensor([[-0.79, 0.79]] * 4 + [[-0.35, 1.57]] * 4 + [[-1.57, -0.23]] * 4).repeat(n, 1, 1)
        root = torch.zeros(n, 13)
        root[:, 2], root[:, 3] = 0.257, 1.0
        z = lambda *s: torch.zeros(n, *s)  # noqa: E731
        self.data = types.SimpleNamespace(
            joint_names=SIM_JOINTS, default_joint_pos=q0, joint_pos=q0.clone(), joint_vel=z(12), applied_torque=z(12), joint_pos_limits=lim,
            default_root_state=root, root_pos_w=root[:, :3].clone(), root_quat_w=root[:, 3:7].clone(), root_lin_vel_b=z(3), root_ang_vel_b=z(3),
            projected_gravity_b=torch.tensor([0.0, 0, -1]).repeat(n, 1))
        self.actuators = {"legs": types.SimpleNamespace(effort_limit=z(12) + 2.94, armature=z(12), stiffness=z(12), damping=z(12),
                                                        joint_indices=slice(None))}
        self.root_physx_view, self.goal, self.goals = View(n), q0.clone(), []
        Articulation.made.append(self)

    def find_joints(self, _keys, preserve_order=False):
        return list(range(12)), SIM_JOINTS

    def set_joint_position_target(self, x, joint_ids=None, env_ids=None):
        self.goal[slice(None) if env_ids is None else env_ids] = x

    def write_joint_position_limit_to_sim(self, x):
        self.data.joint_pos_limits = x

    def write_root_pose_to_sim(self, x, ids):
        self.data.root_pos_w[ids], self.data.root_quat_w[ids] = x[:, :3], x[:, 3:]

    def write_joint_state_to_sim(self, q, qd, _j, ids):
        self.data.joint_pos[ids], self.data.joint_vel[ids] = q, qd

    write_root_velocity_to_sim = write_joint_effort_limit_to_sim = write_joint_armature_to_sim = lambda *a: None
    write_joint_stiffness_to_sim = write_joint_damping_to_sim = lambda *a: None


class Scene:
    def __init__(self, n):
        self.num_envs, self.articulations, self.env_origins = n, {}, torch.arange(n).float().view(-1, 1) * torch.tensor([[6.0, 0, 0]])

    clone_environments = filter_collisions = reset = lambda *a, **k: None

    def __getitem__(self, name):
        return self.articulations[name]


class DirectMARLEnv:
    """The order of calls of Isaac Lab 2.3.2."""

    def __init__(self, cfg, render_mode=None):
        self.cfg, self.num_envs, self.device, self.physics_dt = cfg, Articulation.N, "cpu", cfg.sim.dt
        self.step_dt, self.scene, self.extras = cfg.sim.dt * cfg.decimation, Scene(Articulation.N), {a: {} for a in cfg.possible_agents}
        self.agents = self.possible_agents = cfg.possible_agents
        self.unwrapped = self
        self._setup_scene()

    def _reset_idx(self, ids):
        self.scene.reset(ids)

    def reset(self):
        self._reset_idx(torch.arange(self.num_envs))
        self.obs_dict = self._get_observations()
        return self.obs_dict, self.extras

    def step(self, actions):
        self._pre_physics_step(actions)
        for _ in range(self.cfg.decimation):
            self._apply_action()
            for r in self.scene.articulations.values():
                r.goals.append(r.goal.clone())
                r.data.joint_pos = r.goal.clone()
        dead, late = self._get_dones()
        reward = self._get_rewards()
        ids = (next(iter(dead.values())) | next(iter(late.values()))).nonzero().flatten()
        if len(ids):
            self._reset_idx(ids)
        self.obs_dict = self._get_observations()
        return self.obs_dict, reward, dead, late, self.extras


class JointPositionAction:
    def __init__(self, cfg, env):
        self.cfg, self._env, self._asset, self.num_envs, self.device = cfg, env, env.scene[cfg.asset_name], env.num_envs, env.device
        _, self._joint_names = self._asset.find_joints(cfg.joint_names)
        self._joint_ids, self.action_dim, self._raw_actions = slice(None), 12, torch.zeros(env.num_envs, 12)
        self._offset = torch.tensor([cfg.offset[j] for j in self._joint_names])
        self._clip = torch.tensor([cfg.clip[j] for j in self._joint_names]).repeat(env.num_envs, 1, 1)

    def process_actions(self, a):
        self._raw_actions[:] = a
        self._processed_actions = torch.clamp(a * self.cfg.scale + self._offset, self._clip[..., 0], self._clip[..., 1])

    def reset(self, ids=None):
        self._raw_actions[ids] = 0.0

    def apply_actions(self):
        self._asset.set_joint_position_target(self._processed_actions, joint_ids=self._joint_ids)


def install():
    def module(name, **kw):
        m = NameSpace(name)
        m.__dict__.update(kw)
        sys.modules[name] = m
        return m

    pkg = types.ModuleType("isaac_lab")
    pkg.__path__ = [str(REPO / "isaac_lab")]
    sys.modules["isaac_lab"] = pkg
    top = module("isaaclab")
    top.sim = module("isaaclab.sim")
    module("isaaclab.sim.spawners")
    module("isaaclab.sim.spawners.from_files", spawn_ground_plane=lambda *a: None)
    module("isaaclab.actuators")
    module("isaaclab.managers")
    module("isaaclab.scene")
    module("isaaclab.assets", Articulation=Articulation, ArticulationCfg=ArticulationCfg)
    module("isaaclab.assets.articulation", ArticulationCfg=ArticulationCfg)
    module("isaaclab.utils", configclass=lambda c: c)
    module("isaaclab.utils.math", quat_apply=None)
    module("isaaclab.envs", DirectMARLEnv=DirectMARLEnv, DirectMARLEnvCfg=type("DirectMARLEnvCfg", (Cfg,), {}))
    module("isaaclab.envs.mdp")
    module("isaaclab.envs.mdp.actions")
    module("isaaclab.envs.mdp.actions.actions_cfg", JointPositionActionCfg=type("JointPositionActionCfg", (Cfg,), {}))
    module("isaaclab.envs.mdp.actions.joint_actions", JointPositionAction=JointPositionAction)


def policy(folder):
    """A policy that always asks for its own small offset at every joint, whatever it sees."""
    stand = [0.0, 0.35, -0.52] * 4
    terms = [("base_ang_vel", 3), ("projected_gravity", 3), ("joint_pos", 12), ("joint_vel", 12), ("actions", 12), ("velocity_commands", 3)]
    (folder / "policy.json").write_text(json.dumps(dict(
        checkpoint="test", step_dt=0.02, obs_terms=[dict(name=n, dim=d, scale=None, clip=None) for n, d in terms], obs_joint_names=JOINTS,
        action_joint_names=JOINTS, default_joint_pos=stand, obs_default_joint_pos=stand, action_scale=0.25, raw_limit=1e9, clip=None,
        trot=dict(period=0.5, thigh_swing=0.0, shin_lift=0.0, stand_cmd=0.05, legs=["lf", "rb", "rf", "lb"], max_amp=0.25))))
    bias = np.arange(1, 13) * 0.02
    np.savez(folder / "policy.npz", W0=np.zeros((12, 45)), b0=bias)
    return dict(zip(JOINTS, np.array(stand) + 0.25 * bias))


def main():
    install()
    from isaac_lab.swarm.swarm_core import OBS_DIM, TaskCfg
    from isaac_lab.swarm.swarm_env import SwarmEnv, make_cfg
    with tempfile.TemporaryDirectory() as tmp:
        want = policy(Path(tmp))
        for kw, top in ((dict(), 0.03), (dict(zero_range=0.01), 0.01), (dict(zero_range=0.0), 0.0), (dict(off=("zero",)), 0.0)):
            env = SwarmEnv(make_cfg(3, Articulation.N, 0, 2.0), TaskCfg(robots=3, seconds=2.0), "x.usd", tmp, **kw)
            env.reset()
            worst = max(float(w.draws()["zero_error"].max()) for w in env.walkers)
            assert worst <= top and (top == 0 or worst > 0.7 * top), (kw, worst)
        for robots in (2, 3):
            env = SwarmEnv(make_cfg(robots, Articulation.N, 0, 2.0), TaskCfg(robots=robots, seconds=2.0, drop=0.0, outage=0.0), "x.usd", tmp,
                           off=("sensor", "strength", "zero"))
            d = env.walkers[0].draws()
            assert all(v.shape == (3,) for v in d.values()) and float(d["zero_error"].max()) == 0 and float(d["weakest"].min()) == 1
            names = env.possible_agents
            assert len({r.cfg.prim_path for r in env.scene.articulations.values()}) == robots
            assert all(abs(m - 2.3) < 1e-4 for m in env.mass)
            obs, _ = env.reset()
            assert set(obs) == set(names) and all(o.shape == (3, OBS_DIM) for o in obs.values())
            w, r = env.walkers[1], env.walkers[1].robot
            start = r.data.default_joint_pos[0]
            for _ in range(3):
                obs, reward, dead, late, _ = env.step({n: torch.ones(3, 3) for n in names})        # a clear command, or the robots stand still
            # the body does not move, but every joint must have reached the target meant for the joint of that NAME
            goal = torch.tensor([want[j] for j in SIM_JOINTS], dtype=torch.float32)
            assert torch.allclose(r.goal, goal.expand(3, -1), atol=1e-4), (r.goal[0], goal)
            assert float((r.goals[0] - start).abs().max()) < 2.1 * 40 * 0.005 ** 2       # it starts slowly: 40 rad/s^2 at the servos
            assert int(w.view.episode_length_buf[0]) == 15 and len(r.goals) == 60        # 0.3 s: 15 walking steps, 60 physics steps
            assert float(r.data.joint_pos_limits[0, SIM_JOINTS.index("lb_shin"), 1]) == np.float32(-0.265)      # leg v0.3
            assert reward[names[0]].shape == (3,) and not bool(dead[names[0]].any() | late[names[0]].any())
            assert abs(float(env.task.pose[2, 1, 0]) + 0.8) < 0.13                       # world origin removed
            # one robot falls over in world 1: that world starts again, the others go on
            env.scene.articulations["hwanggu"].data.root_pos_w[1, 2] = 0.05
            _, _, dead, _, extras = env.step({n: torch.zeros(3, 3) for n in names})
            assert dead["baekgu"].tolist() == [False, True, False] and float(extras["log"]["Episode/fall"]) == 1.0
            assert [int(x) for x in w.view.episode_length_buf] == [20, 0, 20]
            assert float(env.task.t[1]) == 0 and abs(float(r.data.root_pos_w[1, 2]) - 0.257) < 1e-5
            for _ in range(16):
                _, _, dead, late, _ = env.step({n: torch.zeros(3, 3) for n in names})
            assert late["baekgu"].tolist() == [True, False, True]
            assert env.task.finished[0]["who"] == ["hwanggu"]
            # no command for 0.4 s: plain standing pose; with a command the policy is back at once
            env.reset()
            for _ in range(8):
                env.step({n: torch.zeros(3, 3) for n in names})
            assert torch.allclose(r.goal, start.expand(3, -1), atol=1e-4)
            for _ in range(5):
                env.step({n: torch.ones(3, 3) for n in names})
            assert torch.allclose(r.goal, goal.expand(3, -1), atol=1e-4)
            print(f"{robots} robots: joint order, servo start, clocks, limits, mass, reset ok")
    print("SWARM_ENV_WIRING_OK (no physics)")


if __name__ == "__main__":
    main()

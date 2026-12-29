"""skrl 1.4.3 (comes with Isaac Lab 2.3.2): settings, training and evaluation for both simulators."""
import torch

from . import swarm_core as core


def agent_cfg(algorithm, steps, folder, name, seed, checkpoint_every="auto"):
    """steps: control steps of 0.1 s per world."""
    net = lambda out: dict(clip_actions=False, output=out, network=[dict(  # noqa: E731
        name="net", input="OBSERVATIONS", layers=[128, 128], activations="elu")])
    scaler = {k: "RunningStandardScaler" for k in ("state_preprocessor", "value_preprocessor")}
    if algorithm == "MAPPO":                                     # its critic sees what all robots see, IPPO's only its own robot
        scaler["shared_state_preprocessor"] = "RunningStandardScaler"
    return dict(
        seed=seed,
        models=dict(separate=True,
                    policy=dict({"class": "GaussianMixin"}, clip_log_std=True, min_log_std=-5.0, max_log_std=1.0, initial_log_std=-1.0, **net("ACTIONS")),
                    value=dict({"class": "DeterministicMixin"}, **net("ONE"))),
        memory={"class": "RandomMemory", "memory_size": -1},
        agent={"class": algorithm, "rollouts": 32, "learning_epochs": 5, "mini_batches": 4, "discount_factor": 0.98, "lambda": 0.95,
               "learning_rate": 5e-4, "learning_rate_scheduler": "KLAdaptiveLR", "learning_rate_scheduler_kwargs": {"kl_threshold": 0.01},
               **scaler, **{k + "_kwargs": None for k in scaler},
               "random_timesteps": 0, "learning_starts": 0, "grad_norm_clip": 1.0, "ratio_clip": 0.2, "value_clip": 0.2,
               "clip_predicted_values": True, "entropy_loss_scale": 0.0, "value_loss_scale": 2.0, "kl_threshold": 0.0,
               "rewards_shaper_scale": 1.0, "time_limit_bootstrap": True,
               "experiment": {"directory": folder, "experiment_name": name, "write_interval": "auto", "checkpoint_interval": checkpoint_every}},
        trainer={"class": "SequentialTrainer", "timesteps": steps, "environment_info": "log", "close_environment_at_exit": False})


def make_runner(env, cfg, checkpoint=None):
    """env: Isaac Lab or KinematicSwarm environment."""
    from skrl.envs.wrappers.torch import wrap_env
    from skrl.utils.runner.torch import Runner
    runner = Runner(wrap_env(env, "isaaclab-multi-agent"), cfg)
    if checkpoint:
        runner.agent.load(checkpoint)
    return runner


def learned(runner, names):
    """obs (n, R, dim) -> actions (n, R, 3), without exploration noise."""
    runner.agent.set_running_mode("eval")

    def act(obs):
        out = runner.agent.act({a: obs[:, i] for i, a in enumerate(names)}, timestep=0, timesteps=0)
        return torch.stack([out[-1][a].get("mean_actions", out[0][a]) for a in names], 1)
    return act


def play(env, act, seed, started=lambda: None):
    """One episode in every world. started() runs right after the reset. Returns the finished episodes."""
    base = env.unwrapped
    task, names = base.task, list(base.possible_agents)
    torch.manual_seed(seed)
    task.finished.clear()
    with torch.no_grad():
        obs, _ = env.reset()
        started()
        for _ in range(round(task.cfg.seconds / task.cfg.dt) + 1):
            a = act(torch.stack([obs[k] for k in names], 1))
            obs = env.step({k: a[:, i] for i, k in enumerate(names)})[0]
    return core.first_episodes(task.finished, base.num_envs)


def compare(env, controllers, seeds, loss_at=15.0, episode_rows=None):
    """Every controller on the same seeds, once with the usual message losses and once with total loss at loss_at."""
    task, rows = env.unwrapped.task, []
    for name, act in controllers.items():
        for case, when in (("follow", None), ("messages lost", loss_at)):
            task.cfg.loss_at = when
            for seed in seeds:
                episodes = play(env, act, seed)
                if episode_rows is not None:
                    episode_rows.extend(dict(row, controller=name, seed=seed, scenario=case) for row in episodes)
                rows.append(core.report(f"{name}, {case}", episodes, task.cfg) | dict(controller=name, seed=seed))
    task.cfg.loss_at = None
    return rows


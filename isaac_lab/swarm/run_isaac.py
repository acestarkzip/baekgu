"""Several BAEKGU in Isaac Lab: check the setup, train, compare. Simulation only.

    P="$LAB/isaaclab.sh -p isaac_lab/swarm/run_isaac.py --headless --policy ~/policy_mjlab4 --usd <yertle.usd>"
    $P check --num_envs 16                                     # stand, walk alone, then follow with the hand-written rule
    $P train --num_envs 512 --steps 3200 --out <new folder>    # MAPPO; --algorithm IPPO for critics that see one robot only
    $P eval  --num_envs 64 --checkpoint <agent_*.pt>           # rule and learned policy on the same seeds
    $P eval  --num_envs 64 --checkpoint <agent_*.pt> --out <new folder> --episode_details \
             --eval_rule_gains 0.8 0.5 0.0 0.5               # add walking-tuned rule and local episode metrics

--steps counts control steps of 0.1 s in every world. Needs Isaac Lab 2.3.2 with skrl 1.4.3. The walking policy is an
exported folder (policy.json, policy.npz) and stays private. Nothing here talks to hardware.
The same seed does not prove identical trajectories. Episode details are first-episode summaries, not trajectories or
peak post-stop movement. Evaluate in simulation only; no hardware or safety validation is implied.
"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

import torch  # noqa: F401  (import order: before the Kit app, as in isaac_lab/train.py)
from isaaclab.app import AppLauncher

REPO = Path(__file__).resolve().parents[2]
p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("mode", choices=("check", "train", "eval", "falls", "tune"))
p.add_argument("--policy", required=True, help="exported walking policy, e.g. mjlab policy 4")
p.add_argument("--usd", required=True, help="robot USD with the knees bending back")
p.add_argument("--out", default=None, help="new folder outside the repository for checkpoints and result.json")
p.add_argument("--robots", type=int, default=2)
p.add_argument("--num_envs", type=int, default=16)
p.add_argument("--leg", choices=("v03", "old"), default="v03", help="joint range: printed leg v0.3 or the older, wider one")
p.add_argument("--stand", choices=("hold", "policy"), default="hold",
               help="with a zero command: fixed standing pose, or whatever the walking policy does")
p.add_argument("--nominal", action="store_true", help="identical servos and no sensor noise in the walking policy")
p.add_argument("--off", nargs="*", default=[], help="switch off: sensor delay accel strength zero pairs")
p.add_argument("--zero_range", type=float, default=0.03, metavar="RAD",
               help="zero error of every joint is drawn from -RAD..+RAD; 0.03 is what training used")
p.add_argument("--algorithm", choices=("MAPPO", "IPPO"), default="MAPPO")
p.add_argument("--steps", type=int, default=3200)
p.add_argument("--seed", type=int, default=0)
p.add_argument("--checkpoint", default=None)
p.add_argument("--eval_seeds", type=int, nargs="+", default=[101])
p.add_argument("--eval_rule_gains", type=float, nargs=4, metavar=("PULL", "TURN_PULL", "SWING", "FEED"),
               help="also evaluate a rule with these four gains (eval only)")
p.add_argument("--episode_details", action="store_true",
               help="save first-episode metrics locally in result.json (eval only; requires --out)")
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
if a.mode != "eval" and (a.eval_rule_gains is not None or a.episode_details):
    p.error("--eval_rule_gains and --episode_details are only supported in eval mode")
if a.episode_details and not a.out:
    p.error("--episode_details requires --out")
if not 0 <= a.zero_range <= 0.1:
    p.error("--zero_range must be between 0 and 0.1 rad")
if a.zero_range != 0.03 and ("zero" in a.off or a.nominal):
    p.error("--zero_range does nothing together with --off zero or --nominal")
for f in (Path(a.policy) / "policy.json", Path(a.policy) / "policy.npz", Path(a.usd)):
    if not f.expanduser().exists():
        sys.exit(f"not found: {f}")
a.policy, a.usd = str(Path(a.policy).expanduser().resolve()), str(Path(a.usd).expanduser().resolve())
if a.mode == "train" and not a.out:
    sys.exit("train needs --out")
out = Path(a.out).expanduser().resolve() if a.out else None
if out:
    if REPO in (out, *out.parents):
        sys.exit("--out must be outside the repository: checkpoints stay private")
    out.mkdir(parents=True, exist_ok=False)
if set(a.off) - {"sensor", "delay", "accel", "strength", "zero", "pairs"}:
    sys.exit(f"unknown --off {a.off}")
app = AppLauncher(a).app

sys.path.insert(0, str(REPO))
from isaac_lab.swarm import learn  # noqa: E402
from isaac_lab.swarm.swarm_core import TaskCfg, rule, rule_tuned, success  # noqa: E402
from isaac_lab.swarm.swarm_env import OFF, SwarmEnv, make_cfg  # noqa: E402


def commands(env, cases, seconds=5.0):
    """Every robot walks alone with a fixed command: what does the walking policy make of it?"""
    print("command vx vy yaw      robot     measured vx vy yaw      worlds where it fell / where boxes overlapped")
    for cmd in cases:
        env.reset()
        want = torch.tensor(cmd, device=env.device)
        total, n = 0.0, 0
        env.task.finished.clear()
        steps = round(seconds / 0.1)
        for k in range(steps):
            env.task.age[:] = 0.0                                   # no message losses here
            env.task.outage[:] = 0.0
            env.step({x: (want / env.task.high).expand(env.num_envs, 3) for x in env.possible_agents})
            if k >= steps // 3:
                total, n = total + env.task.vel, n + 1
        v = (total / n).mean(0)
        for i, name in enumerate(env.possible_agents):
            print(f"{cmd[0]:+.2f} {cmd[1]:+.2f} {cmd[2]:+.2f}      {name:8s}  {v[i, 0]:+.2f} {v[i, 1]:+.2f} {v[i, 2]:+.2f}      "
                  f"{len({r['world'] for r in env.task.finished if name in r['who']})} / "
                  f"{len({r['world'] for r in env.task.finished if r['collision']})} of {env.num_envs}", flush=True)


def falls(env, seeds):
    """When and with which servos do robots fall? Follow the rule once more and look at the first episode of each world."""
    middle = torch.cat([w.inertia for w in env.walkers]).median()
    for seed in seeds:
        rows = [r for r in learn.play(env, rule, seed) if r["fall"]]
        J = [float(env.walkers[env.possible_agents.index(x)].inertia[r["world"]]) for r in rows for x in r["who"]]
        print(f"falls, seed {seed}: {len(rows)}; in the first 2 s {sum(r['seconds'] <= 2 for r in rows)}; soft servos {sum(j <= middle for j in J)}, "
              f"stiff {sum(j > middle for j in J)}; worlds {[(r['world'], r['seconds'], *r['who']) for r in rows]}", flush=True)


def causes(env, seeds):
    """Which robots fall? Compares what they were given and told with the robots that stayed up. The tuned rule steers."""
    for seed in seeds:
        got = {}
        rows = learn.play(env, rule_tuned, seed, lambda: got.update({x: w.draws() for x, w in zip(env.possible_agents, env.walkers)}))
        down = {(r["world"], x) for r in rows for x in r["who"]}
        one = env.possible_agents
        print(f"causes, seed {seed}, off {a.off or 'nothing'}, zero {a.zero_range:g} rad, leg {a.leg}: worlds with a fall {sum(r['fall'] for r in rows)}/{len(rows)}, "
              f"robots {len(down)}/{len(rows) * len(one)}", flush=True)
        for key in got[one[0]]:
            v = {(i, x): float(got[x][key][i]) for x in one for i in range(env.num_envs)}
            f, s = [v[k] for k in v if k in down], [v[k] for k in v if k not in down]
            if f and s:
                print(f"causes   {key:11s} fell {sum(f) / len(f):.4f}   stayed up {sum(s) / len(s):.4f}")
        told = torch.tensor([t for r in rows for t in r["told"]])
        if len(told):
            still = told.abs().sum(1) < 0.05
            print(f"causes   last command of the fallen: standing {int(still.sum())}, forward {int((told[:, 0] > 0.05).sum())}, backward {int((told[:, 0] < -0.05).sum())}, "
                  f"mean |vx vy yaw| {[round(float(x), 3) for x in told.abs().mean(0)]}", flush=True)


def tune(env, seeds):
    """Look for the best gains of the rule with walking robots. Every world gets its own gains, so one run tries them all."""
    sets = [dict(pull=x, turn_pull=t, swing=s, feed=f) for x in (0.5, 0.8, 1.2, 1.8) for t in (0.5, 1.0, 1.5, 2.5) for s in (0.0, 0.8) for f in (0.5, 1.0)]
    if env.num_envs < len(sets):
        sys.exit(f"tune needs at least {len(sets)} worlds")
    half = len(seeds) // 2
    for part, keep in ((seeds[:half], 8), (seeds[half:], 1)):
        mine = [i % len(sets) for i in range(env.num_envs)]
        g = {k: torch.tensor([sets[i][k] for i in mine], device=env.device).unsqueeze(1) for k in sets[0]}
        ok, down, n = [0] * len(sets), [0] * len(sets), [0] * len(sets)
        for seed in part:
            for r in learn.play(env, lambda o: rule(o, **g), seed):
                i = mine[r["world"]]
                ok[i], down[i], n[i] = ok[i] + success(r, env.task.cfg), down[i] + r["fall"], n[i] + 1
        best = sorted(range(len(sets)), key=lambda i: -ok[i] / n[i])
        for i in best[:8]:
            print(f"tune {len(sets)} sets, seeds {part}: ok {ok[i]}/{n[i]}  falls {down[i]}  {sets[i]}", flush=True)
        sets = [sets[i] for i in best[:keep]]
    return sets[0]


def main():
    env = SwarmEnv(make_cfg(a.robots, a.num_envs, a.seed, 30.0), TaskCfg(robots=a.robots), a.usd, a.policy, a.leg,
                   off=tuple(x for x in OFF if x != "accel") if a.nominal else tuple(a.off), hold=a.stand == "hold", zero_range=a.zero_range)
    w = env.walkers[0]
    print(f"joints: {w.robot.joint_names}")
    print(f"range: {[[round(float(x), 3) for x in r] for r in w.robot.data.joint_pos_limits[0]]}")
    print(f"mass per robot {[round(m, 3) for m in env.mass]} kg; policy step 0.02 s, command step {env.step_dt:.2f} s, device {env.device}", flush=True)
    commit = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    result, who = dict(simulator="Isaac Lab, PhysX", commit=commit, args=vars(a)), {"rule": rule, "rule tuned": rule_tuned}
    if a.mode == "check":
        with torch.no_grad():
            commands(env, ((0, 0, 0), (0.15, 0, 0), (0.3, 0, 0), (-0.2, 0, 0), (0, 0.15, 0), (0, 0, 0.8)))
        falls(env, a.eval_seeds)
    if a.mode == "train":
        t0 = time.time()
        runner = learn.make_runner(env, learn.agent_cfg(a.algorithm, a.steps, str(out), "run", a.seed), a.checkpoint)
        runner.run()
        s = time.time() - t0
        print(f"trained {a.steps} steps x {a.num_envs} worlds in {s:.0f} s; GPU memory of torch {torch.cuda.max_memory_allocated() / 2**30:.1f} GB "
              "(PhysX not included, see nvidia-smi)" if torch.cuda.is_available() else f"trained in {s:.0f} s", flush=True)
        who[a.algorithm] = learn.learned(runner, env.possible_agents)
    if a.mode == "eval" and a.checkpoint:
        runner = learn.make_runner(env, learn.agent_cfg(a.algorithm, 32, "/tmp/baekgu_swarm_eval", "eval", a.seed), a.checkpoint)
        who[a.algorithm] = learn.learned(runner, env.possible_agents)
    if a.mode == "eval" and a.eval_rule_gains is not None:
        pull, turn_pull, swing, feed = a.eval_rule_gains
        who["rule Isaac"] = lambda o: rule(o, pull=pull, turn_pull=turn_pull, swing=swing, feed=feed)
    if a.mode == "train":                       # the rules on the same seeds come from the tune mode
        who = {a.algorithm: who[a.algorithm]}
    if a.mode == "tune":
        best = result["gains"] = tune(env, [401, 402, 403, 404, 405, 406, 407, 408])
        who = {"rule": rule, "rule Isaac": lambda o: rule(o, **best)}
    if a.mode == "falls":
        causes(env, a.eval_seeds)
    else:
        details = [] if a.episode_details else None
        result["rows"] = learn.compare(env, who, a.eval_seeds, episode_rows=details)
        if details is not None:
            result["episodes"] = details
    if out:
        (out / "result.json").write_text(json.dumps(result, indent=1, default=str))
    print(f"SWARM_{a.mode.upper()}_DONE {out or ''}")
    sys.stdout.flush()                       # app.close() can end the process and drop what is still buffered
    env.close()
    app.close()


if __name__ == "__main__":
    main()


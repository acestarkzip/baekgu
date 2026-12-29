"""Train and compare on the CPU with point robots (kinematic.py). No Isaac, no legs: a test of the task, not of walking.

    pip install torch skrl==1.4.3 gymnasium
    python3 isaac_lab/swarm/run_kinematic.py --steps 6000 --out <folder outside the repository>
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from isaac_lab.swarm import learn  # noqa: E402
from isaac_lab.swarm.kinematic import KinematicSwarm  # noqa: E402
from isaac_lab.swarm.swarm_core import TaskCfg, rule, rule_tuned  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--algorithm", choices=("MAPPO", "IPPO"), default="MAPPO")
    p.add_argument("--robots", type=int, default=2)
    p.add_argument("--num_envs", type=int, default=256)
    p.add_argument("--steps", type=int, default=6000, help="0 = only the hand-written rule")
    p.add_argument("--seed", type=int, default=0, help="of the training")
    p.add_argument("--eval_seeds", type=int, nargs="+", default=[101, 102, 103])
    p.add_argument("--eval_envs", type=int, default=100)
    p.add_argument("--out", required=True)
    a = p.parse_args()
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    test, who = KinematicSwarm(TaskCfg(robots=a.robots), a.eval_envs, 0), {"rule": rule, "rule tuned": rule_tuned}
    if a.steps:
        env = KinematicSwarm(TaskCfg(robots=a.robots), a.num_envs, a.seed)
        runner = learn.make_runner(env, learn.agent_cfg(a.algorithm, a.steps, str(out), "run", a.seed))
        t0 = time.time()
        runner.run()
        print(f"trained {a.steps} steps x {a.num_envs} worlds in {time.time() - t0:.0f} s")
        who[a.algorithm] = learn.learned(runner, env.possible_agents)
    rows = learn.compare(test, who, a.eval_seeds)
    (out / "result.json").write_text(json.dumps(dict(simulator="kinematic point robots", args=vars(a), rows=rows), indent=1))
    print(f"KINEMATIC_DONE {out}")


if __name__ == "__main__":
    main()

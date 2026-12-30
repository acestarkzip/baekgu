#!/usr/bin/env python3
"""Two simulated BAEKGU over ROS 2 with a bad command link, recorded with rosbag2 and judged from the recording. Simulation only.

    colcon build --base-paths robot/ros2 && source install/setup.bash     # ROS 2 Jazzy, plus: pip install mujoco numpy
    python3 mujoco_sim/link_test.py run --out /tmp/link --trials 10       # about 25 minutes
    python3 mujoco_sim/link_test.py report /tmp/link                      # reads the bag, writes /tmp/link/result.csv

/baekgu and /hwanggu each have their own MuJoCo world, C++ command guard, clock and TF frames, so they cannot touch each other:
this tests the command link and the names, not formation or collision. The operator sends 20 commands per second, and the
delay and loss are made here, before publishing. It is not a radio and not a DDS network test.

All times are simulated time, so a computer that cannot keep up does not change the result.
One trial: 8 s walking command (forward, next time backward), then silence for 3 s. A trial passes when the robot
  walked  at least 80 % of what the same robot walked with a perfect link in the same round (simulator truth, for judging only)
  halted  the guard put out zero within 0.65 s after the last command was sent (0.3 s timeout + 0.2 s ramp + 0.15 s margin)
  upright never tilted beyond 0.5 rad and the guard did not latch a stop (10 s without a usable command makes it sit down)
"""
import argparse
import bisect
import csv
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROBOTS = "baekgu", "hwanggu"
RATE, WALK, SILENCE, REST, SPEED = 20, 8.0, 3.0, 1.5, 0.1
# delay ms, loss %. Perfect first: it is what the others are compared with. 400 ms last: the robots sit down, and standing up again
# draws new servo strengths and calibration errors, so every round of LINKS is walked by two new robots
LINKS = [(0, 0), (100, 0), (200, 0), (0, 10), (0, 30), (0, 50), (0, 80), (200, 30), (400, 0)]
HALT, FAR, TILT = 0.65, 0.8, 0.5


def start(cmd, **kw):
    return subprocess.Popen(cmd, start_new_session=True, **kw)


def run(a):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    a.out.mkdir(parents=True)
    log = open(a.out / "nodes.log", "w")
    out = {"stdout": log, "stderr": subprocess.STDOUT}
    procs = [start([sys.executable, str(HERE / "ros2_bridge.py"), "--open", "--seed", str(k), "--ros-args", "-r", f"__ns:=/{r}"], **out)
             for k, r in enumerate(ROBOTS)]
    procs.append(start(["ros2", "launch", "baekgu_safety", "guards.launch.py", "robots:=" + ",".join(ROBOTS), "sim:=true"], **out))
    procs += [start(["ros2", "run", "tf2_ros", "static_transform_publisher", "--y", str(y), "--frame-id", "map", "--child-frame-id",
                     f"{r}/odom"], **out) for r, y in zip(ROBOTS, (0.5, -0.5))]
    topics = [f"/{r}/{t}" for r in ROBOTS for t in ("cmd_vel_in", "cmd_vel", "guard/state", "imu/data", "odom", "ground_truth", "clock")]
    procs.append(start(["ros2", "bag", "record", "-s", "mcap", "-o", str(a.out / "bag"), "/tf", "/tf_static", "/link_test/event", *topics], **out))

    rclpy.init()
    n, rng = rclpy.create_node("operator"), random.Random(a.seed)
    clock, seen, state, wait = {}, {}, {}, []
    pub = {r: n.create_publisher(TwistStamped, f"/{r}/cmd_vel_in", 1) for r in ROBOTS}
    event = n.create_publisher(String, "/link_test/event", 10)
    keep = [n.create_subscription(Clock, f"/{r}/clock", lambda m, r=r: clock.update({r: (m.clock,)}), 1) for r in ROBOTS]
    keep += [n.create_subscription(PoseStamped, f"/{r}/ground_truth", lambda m, r=r: seen.update({r: True}), 1) for r in ROBOTS]
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    keep += [n.create_subscription(String, f"/{r}/guard/state", lambda m, r=r: state.update({r: m.data}), latched) for r in ROBOTS]

    def sim(r):
        c = clock[r][0]
        return c.sec + c.nanosec * 1e-9

    def turn():
        rclpy.spin_once(n, timeout_sec=0.002)
        while wait and any(sim(w[1]) >= w[0] for w in wait):
            w = next(w for w in wait if sim(w[1]) >= w[0])
            wait.remove(w)
            pub[w[1]].publish(w[2])

    def tell(**kw):
        event.publish(String(data=json.dumps(kw)))

    def send(seconds, v=0.0, link=(0, 0), silent=False):
        """20 commands per simulated second to both robots, until both have lived through these seconds.
        v = 0 is a phone that is held but not touched: it keeps sending, otherwise the robots sit down after 10 s."""
        delay, loss = link
        begin, count = {r: sim(r) for r in ROBOTS}, dict.fromkeys(ROBOTS, 0)
        while any(sim(r) - begin[r] < seconds for r in ROBOTS):
            turn()
            for r in ROBOTS:
                if silent or sim(r) - begin[r] < count[r] / RATE or count[r] >= seconds * RATE:
                    continue
                count[r] += 1
                if rng.random() * 100 < loss:
                    continue
                m = TwistStamped()
                m.header.stamp = clock[r][0]                      # when it was sent, on the clock of that robot
                m.twist.linear.x = v
                wait.append((sim(r) + delay / 1000, r, m))

    def call(name):
        c = n.create_client(Trigger, name)
        if not c.wait_for_service(10):
            raise RuntimeError(f"no service {name}")
        f = c.call_async(Trigger.Request())
        while not f.done():
            send(0.05)

    def person(robots):
        """Clears a latched stop, so that one trial cannot fail the next ones. The robot stands up again."""
        for r in robots:
            call(f"/{r}/resume")
            call(f"/{r}/guard/reset")
        send(4)

    try:
        end = time.monotonic() + 60
        while len(clock) < 2 or len(seen) < 2 or event.get_subscription_count() < 1 or any(p.get_subscription_count() < 2 for p in pub.values()):
            if time.monotonic() > end or any(p.poll() is not None for p in procs):
                raise RuntimeError(f"not everything started, see {a.out}/nodes.log")
            rclpy.spin_once(n, timeout_sec=0.1)
        send(6)                                # stand up
        plan = [(link, k) for k in range(a.trials) for link in LINKS]        # all links in turn, so slow drift hits them equally
        for i, (link, k) in enumerate(plan):
            v = SPEED * (1 if k % 2 == 0 else -1)
            tell(kind="walk", trial=i, delay=link[0], loss=link[1], v=v)
            send(WALK, v, link)
            tell(kind="silence", trial=i)
            send(SILENCE, silent=True)
            tell(kind="end", trial=i)
            send(REST)
            down = [r for r in ROBOTS if state[r].startswith(("SIT", "STOP"))]
            if down:
                send(3)                        # let it finish sitting down
                person(down)
            print(f"{i + 1}/{len(plan)} delay {link[0]} ms, loss {link[1]} %, {v:+.1f} m/s", flush=True)
        for k in range(a.stops):                                  # stop one robot while both get commands
            r = ROBOTS[k % 2]
            v = SPEED * (1 if k // 2 % 2 == 0 else -1)
            tell(kind="stop_one", robot=r, trial=k, v=v)
            send(3, v)
            call(f"/{r}/guard/stop")
            tell(kind="stopped", robot=r, trial=k)
            send(5, v)
            tell(kind="stop_end", trial=k)
            send(1)
            person([r])
            print(f"stop only {r} {k + 1}/{a.stops}", flush=True)
    finally:
        for p in reversed(procs):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in procs:
            try:
                p.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        n.destroy_node()
        rclpy.try_shutdown()


def read(bag):
    """topic -> [(seconds, message)], seconds = when rosbag2 received it."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    kind = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    out = defaultdict(list)
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, kind[topic])))
    return out


def between(rows, a, b):
    return [m for t, m in rows if a <= t <= b]


def tilt(m):
    q = m.orientation
    return math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y))))


def to_sim(bag, r):
    """Bag time -> simulated time of robot r: a slow computer must not look like a slow guard."""
    c = [(t, m.clock.sec + m.clock.nanosec * 1e-9) for t, m in bag[f"/{r}/clock"]]
    times = [t for t, _ in c]
    return lambda t: c[max(0, bisect.bisect_right(times, t) - 1)][1]


def moved(rows, a, b):
    p = [m.pose.position for m in between(rows, a, b)]
    return math.dist((p[0].x, p[0].y), (p[-1].x, p[-1].y))


def wilson(k, n):
    z, p = 1.96, k / n
    mid, half = p + z * z / 2 / n, z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n)
    return (mid - half) / (1 + z * z / n), (mid + half) / (1 + z * z / n)


def report(a):
    bag = read(a.out / "bag")
    events = [(t, json.loads(m.data)) for t, m in bag["/link_test/event"]]
    rows, stops, now = [], [], {r: to_sim(bag, r) for r in ROBOTS}
    for (t0, e), (t1, _), (t2, _) in zip(events, events[1:], events[2:]):
        if e["kind"] == "walk":
            for r in ROBOTS:
                sent = [m.header.stamp for t, m in bag[f"/{r}/cmd_vel_in"] if t0 <= t <= t2 and m.twist.linear.x != 0]
                last_sent = max(t.sec + t.nanosec * 1e-9 for t in sent)
                moving = [t for t, m in bag[f"/{r}/cmd_vel"] if t0 <= t <= t2 and m.linear.x != 0]
                state = [m.data for m in between(bag[f"/{r}/guard/state"], t0, t2)]
                rows.append({"robot": r, "trial": e["trial"], "delay_ms": e["delay"], "loss_pct": e["loss"], "v": e["v"],
                             "received": len(sent), "distance_m": moved(bag[f"/{r}/ground_truth"], t0, t2),
                             "halt_s": now[r](max(moving)) + 0.02 - last_sent if moving else 0.0,
                             "tilt_rad": max(map(tilt, between(bag[f"/{r}/imu/data"], t0, t2))),
                             "stalls": sum(s.startswith("STAND") for s in state) - 1 if moving else 0,
                             "latched": any(s.startswith(("SIT", "STOP")) for s in state)})
        if e["kind"] == "stop_one":
            other = ROBOTS[1 - ROBOTS.index(e["robot"])]
            zero = [t for t, m in bag[f"/{e['robot']}/cmd_vel"] if t1 <= t <= t2 and m.linear.x != 0]
            stops.append({"robot": e["robot"], "zero_s": now[e["robot"]](max(zero)) + 0.02 - now[e["robot"]](t1) if zero else 0.0,
                          "crept_m": moved(bag[f"/{e['robot']}/ground_truth"], t2 - 1.5, t2), "other_m": moved(bag[f"/{other}/ground_truth"], t1, t2),
                          "other_state": [m.data for t, m in bag[f"/{other}/guard/state"] if t <= t2][-1]})
    good = {(x["robot"], x["trial"] // len(LINKS)): x["distance_m"] for x in rows if not x["delay_ms"] and not x["loss_pct"]}
    for x in rows:
        x["share"] = x["distance_m"] / good[x["robot"], x["trial"] // len(LINKS)]
        x["walked"], x["halted"] = x["share"] >= FAR, x["halt_s"] <= HALT
        x["upright"] = x["tilt_rad"] < TILT and not x["latched"]
        x["pass"] = x["walked"] and x["halted"] and x["upright"]
    with open(a.out / "result.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows([{k: round(v, 4) if isinstance(v, float) else v for k, v in x.items()} for x in rows])
    print(f"perfect link: {min(good.values()):.2f} to {max(good.values()):.2f} m in {WALK:.0f} s")
    print("| delay ms | loss % | pass | 95 % | walked | halted | upright | mean share of the perfect distance | stalls per trial | worst halt s |\n|" + "---:|" * 10)
    for link in LINKS:
        x = [y for y in rows if (y["delay_ms"], y["loss_pct"]) == link]
        if x:
            n, k = len(x), sum(y["pass"] for y in x)
            lo, hi = wilson(k, n)
            print(f"| {link[0]} | {link[1]} | {k}/{n} | {lo:.0%}-{hi:.0%} | " + " | ".join(str(sum(y[c] for y in x)) for c in ("walked", "halted", "upright"))
                  + f" | {sum(y['share'] for y in x) / n:.0%} | {sum(y['stalls'] for y in x) / n:.1f} | {max(y['halt_s'] for y in x):.2f} |")
    for s in stops:
        print("stop one:", {k: round(v, 3) if isinstance(v, float) else v for k, v in s.items()})
    parents = defaultdict(set)
    for t in "/tf", "/tf_static":
        for _, m in bag[t]:
            for x in m.transforms:
                parents[x.child_frame_id].add(x.header.frame_id)
    print("TF child <- parents:", {k: sorted(v) for k, v in sorted(parents.items())})
    for r in ROBOTS:
        c = bag[f"/{r}/clock"]
        s = [m.clock.sec + m.clock.nanosec * 1e-9 for _, m in c]
        print(f"/{r}: {len(c)} clock messages, simulated / real time {(s[-1] - s[0]) / (c[-1][0] - c[0][0]):.3f}, "
              f"longest gap {max(b[0] - a[0] for a, b in zip(c, c[1:])) * 1000:.0f} ms")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(required=True)
    q = s.add_parser("run")
    q.add_argument("--out", type=Path, required=True, help="a new folder")
    q.add_argument("--trials", type=int, default=10, help="per link and robot")
    q.add_argument("--stops", type=int, default=6)
    q.add_argument("--seed", type=int, default=0)
    q.set_defaults(go=run)
    q = s.add_parser("report")
    q.add_argument("out", type=Path)
    q.set_defaults(go=report)
    a = p.parse_args()
    a.go(a)


if __name__ == "__main__":
    main()

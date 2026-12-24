#!/usr/bin/env python3
"""BAEKGU deploy checks without hardware (no serial port is opened, nothing moves).

  parity  rebuild observation, action and joint targets from parity.npz with numpy and compare
          with the simulator values (export_policy.py output)
  range   push every recorded target through the D2 linkage and calibration to encoder counts;
          reports poses outside the linkage table or the count range, and how many targets leave
          the mechanical working range (servo_map.WORK_RANGE; the robot loop would clamp them)
          (--cal CSV from the zero jig; --fake-cal uses n_ref 2048, sign +1: table check only)

  python3 dry_run.py parity --policy /tmp/baekgu_policy
  python3 dry_run.py range  --policy /tmp/baekgu_policy --fake-cal
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from policy_runtime import StudentPolicy  # noqa: E402
from servo_map import AXES, LEGS, Cal, ServoMap, STANCE, WORK_RANGE, clamp_targets  # noqa: E402


def cmd_parity(a):
    pol = StudentPolicy(a.policy)
    r = np.load(Path(a.policy) / "parity.npz")
    eo = er = et = 0.0
    for i in range(len(r["t"])):
        pol.last_raw = r["prev_action"][i]
        o = pol.observation(r["ang_vel"][i], r["gravity"][i], r["command"][i], r["q"][i], r["qd"][i], r["t"][i])
        eo = max(eo, float(np.abs(o - r["obs"][i]).max()))
        er = max(er, float(np.abs(pol.mlp(r["obs"][i]) - r["raw"][i]).max()))
        et = max(et, float(np.abs(pol.targets(r["raw"][i], r["t"][i], r["command"][i]) - r["target"][i]).max()))
    trk = np.abs(r["q"][1:] - r["target"][:-1]).max(axis=1)   # joint vs previous step's target
    print(f"tracking |q - target| in sim: median {np.median(trk):.3f}, p99 {np.percentile(trk, 99):.3f}, "
          f"max {trk.max():.3f} rad (supervisor stops at 0.5 rad held 0.3 s; includes episode resets)")
    ok = eo < 1e-4 and er < 1e-3 and et < 1e-4
    print(f"steps {len(r['t'])}: max |obs diff| {eo:.2e}, |raw diff| {er:.2e}, |target diff| {et:.2e} rad")
    print("PARITY_OK" if ok else "PARITY_FAIL")
    return 0 if ok else 1


def cmd_range(a):
    pol = StudentPolicy(a.policy)
    r = np.load(Path(a.policy) / "parity.npz")
    if a.fake_cal:
        cal = {(l, x): Cal(2048, 1, STANCE[x]) for l in LEGS for x in AXES}
    elif a.cal:
        cal = a.cal
    else:
        sys.exit("--cal CSV or --fake-cal")
    sm = ServoMap(cal)
    bad, lo, hi, out, over = 0, {}, {}, 0, {}
    for tgt in r["target"]:
        _, cut = clamp_targets(dict(zip(pol.act_names, map(float, tgt))))
        out += bool(cut)
        for k, v in cut.items():
            over[k] = max(over.get(k, 0.0), abs(v))
        try:
            n = sm.to_counts(dict(zip(pol.act_names, map(float, tgt))))
        except ValueError as e:
            bad += 1
            if bad <= 3:
                print("  ", e)
            continue
        for k, v in n.items():
            lo[k], hi[k] = min(lo.get(k, v), v), max(hi.get(k, v), v)
    for k in sorted(lo):
        print(f"{k:12s} counts {lo[k]:5d} .. {hi[k]:5d}  (span {hi[k] - lo[k]:4d} = {(hi[k] - lo[k]) * 360 / 4096:5.1f} deg)")
    print(f"{len(r['target'])} targets, {bad} rejected" + ("  (FAKE calibration: table check only)" if a.fake_cal else ""))
    print(f"{out} of {len(r['target'])} targets leave the working range (thigh {WORK_RANGE['thigh']}, knee "
          f"{WORK_RANGE['knee']} rad)" + "".join(f"\n   {k:12s} by up to {v:.3f} rad" for k, v in sorted(over.items())))
    return 1 if bad else 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="cmd", required=True)
    x = s.add_parser("parity")
    x.add_argument("--policy", required=True)
    x = s.add_parser("range")
    x.add_argument("--policy", required=True)
    x.add_argument("--cal")
    x.add_argument("--fake-cal", action="store_true")
    a = p.parse_args()
    sys.exit({"parity": cmd_parity, "range": cmd_range}[a.cmd](a))


if __name__ == "__main__":
    main()

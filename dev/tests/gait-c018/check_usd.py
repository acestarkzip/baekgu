"""Print the joint limits/axes/drives actually stored in simulation/usd/yertle.usd (2026-12-21).

Run from the repo root:  $LAB/isaaclab.sh -p check_usd.py --headless
Why: in Isaac the knees collapse to -2.0 rad (URDF limit -1.57) at stall torque, while the same
URDF in PyBullet stands at 0.237 m with knee torque 0.1-0.3 N.m. Is the USD out of date?
"""
import functools
import os

from isaaclab.app import AppLauncher
import argparse

print = functools.partial(print, flush=True)  # noqa: A001
parser = argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

from pxr import Usd, UsdPhysics  # noqa: E402

usd = "simulation/usd/yertle.usd"
for f in ("simulation/yertle.urdf", usd):
    print(f"{f}: modified {os.path.getmtime(f):.0f} ({__import__('time').ctime(os.path.getmtime(f))})")
stage = Usd.Stage.Open(usd)
for prim in stage.Traverse():
    if prim.IsA(UsdPhysics.RevoluteJoint):
        j = UsdPhysics.RevoluteJoint(prim)
        name = prim.GetName()
        lo, hi = j.GetLowerLimitAttr().Get(), j.GetUpperLimitAttr().Get()
        axis = j.GetAxisAttr().Get()
        b0 = j.GetBody0Rel().GetTargets()
        b1 = j.GetBody1Rel().GetTargets()
        d = UsdPhysics.DriveAPI.Get(prim, "angular")
        drv = ""
        if d:
            drv = f" drive k={d.GetStiffnessAttr().Get()} d={d.GetDampingAttr().Get()} max={d.GetMaxForceAttr().Get()}"
        print(f"{name:12s} limit deg [{lo}, {hi}] axis {axis} {str(b0[0].name) if b0 else ''}->{str(b1[0].name) if b1 else ''}{drv}")
    if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
        a = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
        print(f"  collision {prim.GetPath()} approx {a}")
app.close()

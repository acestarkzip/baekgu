"""Collision geometry actually stored in simulation/usd/yertle.usd, in each link's own frame (2026-12-21).

Run from the repo root:  $LAB/isaaclab.sh -p check_collision.py --headless
Why: hanging in the air every joint tracks its target perfectly, but standing on the ground the knees
collapse even with a 20 N.m effort limit. So the ground contact point is suspect. In the URDF the shin
(tibia) collision reaches z = -0.134 m at the tip; PyBullet stands fine with that.
"""
import argparse
import functools

from isaaclab.app import AppLauncher

print = functools.partial(print, flush=True)  # noqa: A001
parser = argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

stage = Usd.Stage.Open("simulation/usd/yertle.usd")
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy, UsdGeom.Tokens.render, UsdGeom.Tokens.guide])
links = {}
for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        links[prim.GetPath()] = prim
print("rigid bodies:", [str(p.name) for p in links])
for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        continue
    body = prim
    while body and body.GetPath() not in links:
        body = body.GetParent()
    approx = ""
    if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
        approx = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
    rng = cache.ComputeRelativeBound(prim, body).ComputeAlignedRange() if body else None
    lo, hi = (rng.GetMin(), rng.GetMax()) if rng else (None, None)
    fmt = lambda v: "(" + ", ".join(f"{x:+.3f}" for x in v) + ")" if v is not None else "-"  # noqa: E731
    print(f"{str(body.GetPath().name) if body else '?':12s} {prim.GetTypeName():10s} approx {approx or '-':14s} "
          f"min {fmt(lo)} max {fmt(hi)}  {prim.GetPath()}")
app.close()

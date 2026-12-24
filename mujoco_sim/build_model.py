#!/usr/bin/env python3
"""Write baekgu/: baekgu.xml (the robot), scene.xml (robot + floor + light) and assets/ (meshes), from simulation/baekgu.urdf.

    pip install numpy mujoco
    python3 build_model.py                              # rewrites the folder baekgu/
    python3 -m mujoco.viewer --mjcf=baekgu/scene.xml    # look at it, move the joint sliders

baekgu.xml is plain text and is committed: read it and change numbers there to try something, or change the numbers
below and run this again to keep them.

Where the numbers come from
    geometry       simulation/baekgu.urdf (inherited from Yertle) with the knee-back stance of BAEKGU
    masses         2.3 kg in total, as in the Isaac evaluation (2.0 kg body, 12 links of 25 g). PLACEHOLDER, not weighed
    joint range    provisional leg stops: working range of servo_map.py + 0.02 rad (shoulder: URDF)
    servo          kp 25, kv 0.5, 2.94 N.m as in Isaac. armature 0.018 is an ESTIMATE (see sysid_servo.py)
    foot           the tip of tibia.obj, measured on the mesh: a rounded edge, 13 mm radius, 22 mm wide, 6 mm outside the
                   leg axis -> a cylinder. (A 6 mm ball there made the Isaac policy fall far more often.)
"""
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "baekgu"
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "robot/deploy"))
from crawl_gait import LEGS  # noqa: E402
from servo_map import STANCE, WORK_RANGE  # noqa: E402

BODY_KG, LINK_KG, STOP = 2.0, 0.025, 0.02
KP, KV, STALL, ARMATURE = 25.0, 0.5, 2.94, 0.018
FOOT_TIP, FOOT_R, FOOT_HALF, FOOT_OUT = 0.134, 0.013, 0.011, 0.006
PARTS = ("shoulder", "thigh", "shin")
COLOR = {"frame": "dark", "femur": "dark"}

SCENE = '''<!-- BAEKGU on a flat floor. Written by build_model.py. Open it:  python3 -m mujoco.viewer --mjcf=scene.xml -->
<mujoco model="baekgu scene">
  <include file="baekgu.xml"/>

  <statistic center="0 0 .15" extent=".6"/>
  <visual><headlight ambient=".45 .45 .45" diffuse=".5 .5 .5"/></visual>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".75 .82 .9" rgb2=".35 .42 .5" width="64" height="384"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".55 .6 .62" rgb2=".48 .53 .55" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="100 100"/>
  </asset>

  <worldbody>
    <light pos="0 0 1.5" dir="0 0 -1" type="directional"/>
    <geom name="floor" type="plane" size="20 20 .1" material="grid" friction="0.8 0.005 0.0001"/>
  </worldbody>
</mujoco>
'''


def fmt(*values):
    return " ".join(f"{v:.6g}" for v in values)


def quat(r, p, y):
    """URDF roll, pitch, yaw -> MuJoCo quaternion (w x y z)."""
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(v / 2), math.sin(v / 2)) for v in (r, p, y))
    return fmt(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def to_stl(obj, stl):
    """MuJoCo reads only the last group of an OBJ file, so every mesh becomes one binary STL."""
    verts, tris = [], []
    for line in obj.read_text(encoding="utf-8").splitlines():
        w = line.split()
        if w[:1] == ["v"]:
            verts.append(tuple(map(float, w[1:4])))
        elif w[:1] == ["f"]:
            i = [int(x.split("/")[0]) for x in w[1:]]
            i = [k - 1 if k > 0 else k for k in i]
            tris += [(i[0], i[k], i[k + 1]) for k in range(1, len(i) - 1)]
    with open(stl, "wb") as f:
        f.write(b"BAEKGU".ljust(80, b" ") + struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<12fH", 0, 0, 0, *(c for k in t for c in verts[k]), 0))
    return len(tris)


def build():
    urdf = ET.parse(ROOT / "simulation/baekgu.urdf").getroot()
    visual, joint, meshes = {}, {}, set()
    for link in urdf.iter("link"):
        v = link.find("visual")
        name, o = Path(v.find("geometry/mesh").get("filename")).stem, v.find("origin")
        meshes.add(name)
        visual[link.get("name")] = (f'<geom class="visual" mesh="{name}" material="{COLOR.get(name, "white")}" pos="{o.get("xyz")}" '
                                    f'quat="{quat(*map(float, o.get("rpy").split()))}"/>')
    for j in urdf.iter("joint"):
        joint[j.get("name")] = fmt(*map(float, j.find("origin").get("xyz").split()))

    legs = ""
    for leg in LEGS:
        s, t, k = (f"{leg}_{p}" for p in PARTS)
        legs += f'''
      <body name="{s}" pos="{joint[s]}">
        <inertial pos="0 0 0" mass="{LINK_KG}" diaginertia="5e-5 5e-5 5e-5"/>
        <joint name="{s}" class="shoulder"/>
        {visual[s]}
        <body name="{t}" pos="{joint[t]}">
          <inertial pos="0 0 0" mass="{LINK_KG}" diaginertia="5e-5 5e-5 5e-5"/>
          <joint name="{t}" class="thigh"/>
          {visual[t]}
          <body name="{k}" pos="{joint[k]}">
            <inertial pos="0 0 0" mass="{LINK_KG}" diaginertia="5e-5 5e-5 5e-5"/>
            <joint name="{k}" class="shin"/>
            {visual[k]}
            <geom name="{leg}_foot" class="foot" pos="0 {FOOT_OUT if leg[0] == "l" else -FOOT_OUT} {-(FOOT_TIP - FOOT_R):g}"/>
            <site name="{leg}_foot" pos="0 0 {-FOOT_TIP}"/>
          </body>
        </body>
      </body>'''
    order = [f"{leg}_{p}" for leg in LEGS for p in PARTS]
    stand = [STANCE["knee" if j.endswith("shin") else j.split("_")[1]] for j in order]
    th, kn = STANCE["thigh"], STANCE["knee"]
    height = 0.130 * math.cos(th) + (FOOT_TIP - FOOT_R) * math.cos(th + kn) + FOOT_R
    limits = {p: (WORK_RANGE[a][0] - STOP, WORK_RANGE[a][1] + STOP) for p, a in (("thigh", "thigh"), ("shin", "knee"))}
    space = "\n    "
    xml = f'''<!-- BAEKGU for MuJoCo. Written by build_model.py, which also says where the numbers come from.
     This file is the robot alone. Open scene.xml to see it on a floor.
     Units: m, kg, s, rad, N.m. x forward, y left, z up. -->
<mujoco model="baekgu">
  <compiler angle="radian" meshdir="assets" autolimits="true"/>
  <!-- small steps and an elliptic cone keep the light legs under a heavy body stable and the feet from creeping -->
  <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="50" noslip_iterations="4"/>

  <default>
    <!-- one STS3215-C018 servo per joint: position servo with a torque limit; armature = rotor inertia seen at the joint -->
    <joint armature="{ARMATURE}"/>
    <position kp="{KP:g}" kv="{KV:g}" forcerange="{-STALL} {STALL}" inheritrange="1"/>
    <default class="shoulder"><joint axis="1 0 0" range="-0.7854 0.7854"/></default>
    <default class="thigh"><joint axis="0 1 0" range="{fmt(*limits["thigh"])}"/></default>
    <default class="shin"><joint axis="0 1 0" range="{fmt(*limits["shin"])}"/></default>
    <default class="visual"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/></default>
    <default class="foot"><geom type="cylinder" size="{FOOT_R} {FOOT_HALF}" quat="1 1 0 0" friction="0.8 0.005 0.0001" solref="0.005 1" rgba=".9 .4 .2 1"/></default>
  </default>

  <asset>
    <material name="white" rgba=".95 .95 .95 1"/>
    <material name="dark" rgba=".28 .28 .28 1"/>
    {space.join(f'<mesh name="{n}" file="{n}.stl" inertia="shell"/>' for n in sorted(meshes))}
  </asset>

  <worldbody>
    <body name="base_link" pos="0 0 {height + 0.002:.4f}">
      <freejoint name="base"/>
      <inertial pos="0 0 0" mass="{BODY_KG}" diaginertia=".01 .01 .01"/>
      {visual["base_link"]}
      {visual["frame"]}
      <geom name="base" type="box" size=".14 .05 .035" group="3"/>
      <site name="imu"/>
      <camera name="follow" pos="0.75 -0.75 0.35" xyaxes=".707 .707 0 -.22 .22 .95" mode="trackcom"/>{legs}
    </body>
  </worldbody>

  <!-- The knee servo sits next to the thigh servo and drives the knee through the D2 linkage: its angle depends on BOTH
       joints. These tendons stand for the knee servo shafts. They do nothing here (armature 0); policy_walk.py in servo mode
       uses them to put the rotor inertia of the knee servo where it is on the robot. -->
  <tendon>
    {space.join(f'<fixed name="{leg}_knee_servo"><joint joint="{leg}_thigh" coef="0.7"/><joint joint="{leg}_shin" coef="1"/></fixed>' for leg in LEGS)}
  </tendon>

  <actuator>
    {space.join(f'<position name="{j}" joint="{j}"/>' for j in order)}
  </actuator>

  <sensor>
    <gyro name="gyro" site="imu"/>
    <accelerometer name="accelerometer" site="imu"/>
    <framequat name="orientation" objtype="site" objname="imu"/>
  </sensor>

  <keyframe>
    <key name="stand" qpos="0 0 {height + 0.002:.4f} 1 0 0 0  {fmt(*stand)}" ctrl="{fmt(*stand)}"/>
  </keyframe>
</mujoco>
'''
    return re.sub(r"[ \t]+\n", "\n", xml), meshes


def main():
    xml, meshes = build()
    (OUT / "assets").mkdir(parents=True, exist_ok=True)
    for n in sorted(meshes):
        print(f"assets/{n}.stl: {to_stl(ROOT / 'simulation/meshes' / f'{n}.obj', OUT / 'assets' / f'{n}.stl')} triangles")
    (OUT / "baekgu.xml").write_text(xml, encoding="utf-8")
    (OUT / "scene.xml").write_text(SCENE, encoding="utf-8")
    print("baekgu.xml, scene.xml")


if __name__ == "__main__":
    main()

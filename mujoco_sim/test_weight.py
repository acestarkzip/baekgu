"""python3 test_weight.py: 무게 시험 모델의 빠른 확인 (MuJoCo 짧은 실행 포함, 실물 아님)."""
import csv
import math

import mujoco
import numpy as np
import weight_test as w

links, joints = w.read_urdf()
base = w.robot_mass(links)
with open(w.URDF.parent / "parts.csv", encoding="utf-8") as f:
    parts = list(csv.DictReader(f))
for name, k in links.items():                                    # URDF 무게 = 부품표 무게
    assert abs(k["mass"] - sum(float(r["total_g"]) for r in parts if r["link"] == name) / 1000) < 1e-3, name
assert all((w.URDF.parent / m).is_file() for k in links.values() for m, _ in k["meshes"])
assert set(joints) == set(w.JOINTS)

# CAD에서 읽은 선 자세 (엉덩이 높이 230 mm): 무릎 서보 20.19도
thigh, knee = math.radians(29.674), math.radians(-60.927)
assert abs(math.degrees(w.knee_servo(thigh, knee)) - 20.19) < 0.05
q, c = w.cut(np.array([0.0, 2.0, 0.0] * 4), np.array([joints[j]["range"] for j in w.JOINTS]))
s = w.knee_servo(q[w.T], q[w.N])
assert c > 0 and np.all(s <= w.CRANK[1] + 1e-3) and np.all(s - (q[w.T] - math.pi / 4) <= w.COUPLE + 1e-3)

for total in (base, 3.0):                                       # 요청한 총무게가 그대로 들어간다
    m = mujoco.MjModel.from_xml_string(w.mjcf(total))
    assert abs(m.body_mass.sum() - total) < 1e-4, (total, m.body_mass.sum())
try:
    w.mjcf(2.0)
    raise AssertionError("설계보다 가벼운 무게를 받으면 안 된다")
except SystemExit:
    pass

# 가만히 서기: 한 발에 무게의 1/4이면 손계산으로 무릎 서보 0.45 N·m 안팎
r = w.walk(2.6, 1, speed=0.0, seconds=1.0, sway=0.0)
assert r["fell"] is None and r["lowest_m"] > 0.2, r
assert w.walk(6.0, 1, seconds=2.0)["lowest_m"] < 0.2              # 너무 무거우면 주저앉는 것이 보여야 한다
print("무게 시험 모델 확인 끝")

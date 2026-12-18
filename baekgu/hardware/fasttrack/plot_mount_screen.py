"""Reproduce read-only sectional visualization; use numpy + matplotlib."""
import argparse, struct
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle
p=argparse.ArgumentParser()
p.add_argument("--repo",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
a=p.parse_args()
raw=(a.repo/"design/STL/Frame/Inner_Shoulder_Frame.stl").read_bytes()
d=np.dtype([("normal","<f4",3),("v","<f4",(3,3)),("attribute","<u2")])
tr=np.frombuffer(raw[84:],dtype=d)["v"].astype(float)
segs=[]
for t in tr:
 h=[]
 for u,v in zip(t,np.roll(t,-1,axis=0)):
  if min(u[2],v[2])<-27.51<max(u[2],v[2]):h.append((u+(v-u)*((-27.51-u[2])/(v[2]-u[2])))[:2])
 if len(h)==2:segs.append(h)
fig,ax=plt.subplots(1,2,figsize=(13,6),layout="constrained",gridspec_kw={"width_ratios":[1.35,1]})
for x in ax:
 x.add_collection(LineCollection(segs,colors="#394857",linewidths=1))
 for cx in [-59,19]:
  x.add_patch(Rectangle((cx-12.665,59.2038-22.915),25.33,45.83,fill=False,edgecolor="#c24539",linewidth=2,linestyle="--"))
 x.set_aspect("equal");x.set_xlabel("X (mm)");x.set_ylabel("Y (mm)");x.grid(alpha=.15)
ax[0].set(xlim=(-77,37),ylim=(23,97),title="Original frame section, Z = -27.51 mm")
ax[0].text(-73,27,"Dashed red = trial C018 pocket (not a design)",color="#c24539",fontsize=9)
ax[1].set(xlim=(-67,-61),ylim=(32,40),title="Critical sampled hole-edge gap")
ax[1].axvline(-64.1,color="#1f7398",lw=1,linestyle=":")
ax[1].annotate("~0.098 mm gap\nat sampled X",xy=(-64.1,36.24),xytext=(-66.7,38.2),arrowprops=dict(arrowstyle="->",color="#c24539"),fontsize=11,color="#c24539",bbox=dict(facecolor="white",alpha=.9,edgecolor="none"))
fig.suptitle("BAEKGU / C018 dimensional screen — HOLD FOR REDESIGN",fontweight="bold")
fig.savefig(a.out,dpi=160)

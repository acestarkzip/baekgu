# ruff: noqa: F401,F403,F405,F811
"""5) Gap to the ORIGINAL Yertle body frame/shell vs shoulder roll (stance pose)."""
from check_clearance import *
from yertle_ref import O
import fcl
names={132:'top_shoulder',133:'inner_shoulder',140:'outer_shoulder',144:'bottom_shoulder',142:'side_beam',0:'shell_bottom',1:'shell_top',3:'shell_front'}
def obj_(m):
    b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(m.vertices,m.faces);b.endModel();return fcl.CollisionObject(b)
F={n:obj_(tm(O(i))) for i,n in names.items()}
ms=load();mv={k:obj_(v) for k,v in ms.items() if k in G}
X=xf(pose(.35,-.52))
for n,o in F.items():
    row=[]
    for r in np.arange(-.6,.61,.1):
        c,s=math.cos(r),math.sin(r);R=np.array([[c,0,s],[0,1,0],[-s,0,c]]);p=np.array([34,0,0]);t=p-R@p
        d=9
        for k,m in mv.items():
            M=X[G[k]];m.setTransform(fcl.Transform(R@M[:3,:3],R@M[:3,3]+t))
            if fcl.collide(o,m,fcl.CollisionRequest(),fcl.CollisionResult()): d=-1;break
            d=min(d,fcl.distance(o,m,fcl.DistanceRequest(),fcl.DistanceResult()))
        row.append(f'{r:+.1f}:{d:.1f}')
    print(n,' '.join(row))

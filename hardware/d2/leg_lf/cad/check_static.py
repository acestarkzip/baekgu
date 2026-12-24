"""3b) Overlap volume between every pair of parts/hardware in the stance pose (includes parts that move together)."""
# ruff: noqa: F403,F405
from lib import *
from paths import WORK
S={f.stem:rd(str(f)) for f in WORK.glob('out/*.brep')};k=sorted(S);n=0
for i,a in enumerate(k):
    A=S[a].BoundingBox()
    for b in k[i+1:]:
        B=S[b].BoundingBox()
        if A.xmax<B.xmin or B.xmax<A.xmin or A.ymax<B.ymin or B.ymax<A.ymin or A.zmax<B.zmin or B.zmax<A.zmin: continue
        v=sum(s.Volume() for s in S[a].intersect(S[b]).Solids());n+=1
        if v>.05: print(a,b,'overlap mm3 %.2f'%v)
print(n,'pairs checked')

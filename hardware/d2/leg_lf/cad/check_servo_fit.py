# ruff: noqa: F401,F403,F405,F811
"""8) Room between the real C018 case outline (STEP mesh, rounded corners included) and the pockets in 01 and 14, slice by slice.
Slices are used because the solid intersection in check_static.py missed a 0.34 mm corner overlap in v0.2. python check_servo_fit.py"""
import trimesh
from design import *
from paths import WORK
def mesh(s):
    v,f=s.tessellate(.02,.05);return trimesh.Trimesh([p.toTuple() for p in v],f)
def cut(m,axis,at):
    """section polygons in the two remaining axes"""
    n=np.eye(3)[axis];s=m.section(plane_origin=n*at,plane_normal=n)
    if s is None: return Polygon()
    keep=[i for i in range(3) if i!=axis];out=Polygon()
    for r in sorted((Polygon(c[:,keep]).buffer(0) for c in s.discrete if len(c)>3),key=lambda g:-g.area): out=out.symmetric_difference(r)
    return out
def fit(name,sv,part,axis,levels):
    a,b=mesh(sv),mesh(rd(str(WORK/f'out/{part}.brep')));worst=(9,0);hit=0
    for x in levels:
        p,q=cut(a,axis,x),cut(b,axis,x)
        if p.is_empty or q.is_empty: continue
        hit=max(hit,p.intersection(q).area);worst=min(worst,(p.distance(q),x))
    print('%-10s in %-18s smallest gap %.2f mm, overlap area %.3f mm2, %d slices'%(name,part,worst[0],hit,len(levels)))
def main():
    from body import servo_hip,HIP_Z0
    lv=np.arange(-15.5,14.,.5)
    fit('thigh',servo(T,T_DIR),'01_carrier',0,Z0+lv[Z0+lv<45]);fit('knee',servo(S,S_DIR),'01_carrier',0,Z0+lv[Z0+lv<45])
    y=HIP_Z0-lv;fit('hip',servo_hip(),'14_inner_shoulder',1,y[y>29.7])
if __name__=='__main__': main()

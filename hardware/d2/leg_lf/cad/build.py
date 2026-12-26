# ruff: noqa: F401,F403,F405,F811
"""2) Build all parts, write STL (print orientation) + STEP and re-check the STL files."""
from paths import *
from lib import *
from design import *
from body import build_body,servo_hip,side_beam,cover

os.makedirs(WORK/'out',exist_ok=True)
for n,w in {**build(),**build_body(),'17_front_cover':cover(),'side_beam_L':side_beam(),'servo_H':cq.Workplane(obj=servo_hip()),**{k:cq.Workplane(obj=v) for k,v in hardware().items()}}.items():
    c=cq.Compound.makeCompound(w.solids().vals());BRepTools.Write_s(c.wrapped,str(WORK/f'out/{n}.brep'))
from lib import *
import trimesh,numpy as np,glob,os,cadquery as cq,json
os.makedirs(LEG/'stl',exist_ok=True);os.makedirs(LEG/'step',exist_ok=True)
# rotation about Y so chosen X face is down
up={'13_outer_shoulder':((1,0,0),90),'14_inner_shoulder':((1,0,0),90),'15_top_beam':((0,0,1),0),'16_bottom_beam':((1,0,0),180),'17_front_cover':((1,0,0),90)}
down={'01_carrier':'-','02_thigh_hub':'+','03_femur':'-','04_rocker_inner':'-','05_rocker_outer':'+','06_short_link':'-','07_long_link':'-','08_crank':'-','09_tibia_inner':'+','10_tibia_outer':'-','11_spacer':'-','12_foot_pad':'-'}
asm=cq.Assembly(name='BAEKGU_LF_leg_v0.3')
for f in sorted(WORK.glob('out/[01]*.brep')):
    n=f.stem;s=rd(str(f));asm.add(cq.Workplane(obj=s),name=n)
    r=s.rotate(cq.Vector(0,0,0),cq.Vector(*up[n][0]),up[n][1]) if n in up else s.rotate(cq.Vector(0,0,0),cq.Vector(0,1,0),-90 if down[n]=='-' else 90)
    b=r.BoundingBox();r=r.translate(cq.Vector(-b.xmin,-b.ymin,-b.zmin))
    fn=f'{LEG}/stl/BAEKGU_LF_{n}_v0.3.stl';cq.exporters.export(cq.Workplane(obj=r),fn,tolerance=.02,angularTolerance=.1)
    cq.exporters.export(cq.Workplane(obj=s),f'{LEG}/step/BAEKGU_LF_{n}_v0.3.step')
    m=trimesh.load(fn)
    if not len(m.faces): print(n,'EMPTY');continue
    P,fi=trimesh.sample.sample_surface(m,6000,seed=1);N=m.face_normals[fi]
    o=P-N*1e-3;h,ri,_=m.ray.intersects_location(o,-N,multiple_hits=False);d=np.linalg.norm(h-o[ri],axis=1)
    th=np.full(len(P),99.);th[ri]=d
    dn=(N[:,2]<-.75)&(P[:,2]>.3);i=np.argsort(th)[:1]
    print(n,'watertight',m.is_watertight,'bodies',m.body_count,'size',m.extents.round(1),'cm3 %.1f'%(m.volume/1000),'min wall %.2f'%th.min(),'p1 %.2f'%np.percentile(th,1),'<1.2mm area%% %.1f'%(100*(th<1.2).mean()),'at',P[i[0]].round(1),'overhang mm2 %.0f'%(dn.mean()*m.area))
asm.export(str(LEG/'step/BAEKGU_LF_leg_assembly_v0.3.step'))

# ruff: noqa: F401,F403,F405,F811
"""3) Smallest gap between moving part groups: python check_clearance.py work|wide"""
import sys,numpy as np,trimesh,fcl,math,csv
from multiprocessing import Pool
from lib import rd
import cadquery as cq
from design import pose,T,S,A,B,C,P,K,T_DIR,S_DIR,Z0,cyl,ANG,st
from paths import WORK
def tm(s,tol=.05):
    v,f=s.tessellate(tol,.15);return trimesh.Trimesh([p.toTuple() for p in v],f)
def nohorn(s,ax):
    return cq.Workplane(obj=s).cut(cyl(ax,10.3,Z0+16.19,Z0+30)).val()
def load():
    d={f.stem:rd(str(f)) for f in WORK.glob('out/*.brep')}
    d['servo_T']=nohorn(d['servo_T'],T);d['servo_S']=nohorn(d['servo_S'],S)
    return {k:tm(v) for k,v in d.items()}
GRP={'body':['01_carrier','servo_T','servo_S'],'thigh':['02_thigh_hub','03_femur','11_spacer','bolts_T'],'rock':['04_rocker_inner','05_rocker_outer'],
 'short':['06_short_link'],'long':['07_long_link'],'crank':['08_crank','bolt_C'],'tib':['09_tibia_inner','10_tibia_outer','12_foot_pad','bolt_P']}
G={p:g for g,l in GRP.items() for p in l}
def xf(q):
    def about(c0,c1,a):
        R=np.eye(4);ca,sa=math.cos(a),math.sin(a);R[1:3,1:3]=[[ca,-sa],[sa,ca]]
        R[1:3,3]=np.array(c1)-R[1:3,1:3]@np.array(c0);return R
    a=lambda v,w:ANG(np.array(w))-ANG(np.array(v))
    return {'body':np.eye(4),'thigh':about(T,T,a(K,q['K'])),'rock':about(T,T,a(A,q['A'])),'crank':about(S,S,a(C-S,q['C']-S)),
      'short':about(B,q['B'],a(C-B,q['C']-q['B'])),'long':about(A,q['A'],a(P-A,q['P']-q['A'])),'tib':about(K,q['K'],a(P-K,q['P']-q['K']))}
ms=None
def init():
    global ms,obj
    ms=load();obj={}
    for k,m in ms.items():
        if k in G:
            b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(m.vertices,m.faces);b.endModel();obj[k]=fcl.CollisionObject(b)
def one(tk):
    X=xf(pose(*tk));r=[]
    for k,o in obj.items():
        M=X[G[k]];o.setTransform(fcl.Transform(M[:3,:3],M[:3,3]))
    ks=sorted(obj)
    for i,a in enumerate(ks):
        for b in ks[i+1:]:
            if G[a]==G[b]: continue
            if fcl.collide(obj[a],obj[b],fcl.CollisionRequest(),fcl.CollisionResult()): r.append((a,b,-1.));continue
            r.append((a,b,fcl.distance(obj[a],obj[b],fcl.DistanceRequest(),fcl.DistanceResult())))
    return tk,r
if __name__=='__main__':
    assert (WORK/'out/servo_T.brep').exists(), 'run extract_yertle.py and build.py first'
    lo=dict(work=((-.05,.70,.05),(-1.2,-.30,.05)),wide=((-.15,.85,.1),(-1.4,-.25,.0767)))[sys.argv[1] if len(sys.argv)>1 else 'work']
    pts=[(round(t,3),round(k,3)) for t in np.arange(lo[0][0],lo[0][1]+1e-6,lo[0][2]) for k in np.arange(lo[1][0],lo[1][1]+1e-6,lo[1][2])]
    best={};bad={}
    with Pool(4,init) as p, open(WORK/f'sweep_{sys.argv[1]}.csv','w') as f:
        w=csv.writer(f);w.writerow(['thigh_rad','knee_rad','part_a','part_b','gap_mm(-1=overlap)'])
        for tk,r in p.imap_unordered(one,pts,4):
            for a,b,d in r:
                w.writerow([*tk,a,b,round(d,3)])
                if d<best.get((a,b),(99,))[0]: best[a,b]=(d,tk)
                if d<0: bad.setdefault((a,b),[]).append(tk)
    print(len(pts),'poses')
    for k,v in sorted(best.items(),key=lambda x:x[1][0]):
        if v[0]<3: print(k,round(v[0],2),v[1],'n_overlap',len(bad.get(k,[])),bad.get(k,[])[:4])

# ruff: noqa: F401,F403,F405,F811
"""6) Leg vs front shoulder box over hip roll x thigh x knee (all inside the working range), then the hard stops.
python check_body.py"""
from check_clearance import *
FIX=['13_outer_shoulder','14_inner_shoulder','15_top_beam','16_bottom_beam','servo_H','side_beam_L','17_front_cover']
MOV=None
def rollm(r):
    c,s=math.cos(r),math.sin(r);R=np.eye(4);R[:3,:3]=[[c,0,-s],[0,1,0],[s,0,c]];p=np.array([34.,0,0]);R[:3,3]=p-R[:3,:3]@p;return R
def init2():
    global F,M
    def ob(m):
        b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(m.vertices,m.faces);b.endModel();return fcl.CollisionObject(b)
    d={f.stem:rd(str(f)) for f in WORK.glob('out/*.brep')}
    d['servo_T']=nohorn(d['servo_T'],T);d['servo_S']=nohorn(d['servo_S'],S)
    F={k:ob(tm(d[k])) for k in FIX if k in d};M={k:ob(tm(d[k])) for k in G}
    # hip servo without its horn (that part turns with the leg)
    h=cq.Workplane(obj=d['servo_H']).intersect(cq.Workplane('XY').box(200,200,200).translate((0,121.61,0))).val();F['servo_H']=ob(tm(h))
def two(q):
    r,t,k=q;R=rollm(r);X=xf(pose(t,k));o=[]
    for m,b in M.items():
        A=R@X[G[m]];b.setTransform(fcl.Transform(A[:3,:3],A[:3,3]))
        for f,a in F.items():
            if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()): o.append((f,m,-1.))
            else: o.append((f,m,fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())))
    return q,o
def self_(q):
    t,k=q;return q,[x for x in one((t,k))[1] if x[2]<.0]
def init3(): init();init2()
if __name__=='__main__':
    pts=[(r,t,k) for r in (-.25,-.17,-.08,0,.09,.18,.27,.35) for t in(-.05,.14,.32,.51,.70) for k in(-1.2,-.9,-.6,-.3)]
    best={};bad={}
    with Pool(4,init3) as p:
        for q,o in p.imap_unordered(two,pts,4):
            for f,m,d in o:
                if d<best.get((f,m),(99,))[0]: best[f,m]=(d,q)
                if d<0: bad[f,m]=bad.get((f,m),0)+1
        print(len(pts),'poses, overlapping pairs:',bad or 0)
        for k,v in sorted(best.items(),key=lambda x:x[1][0])[:14]: print(' ',k,round(v[0],2),'at roll/thigh/knee',v[1],'n',bad.get(k,0))
        print('hard stops: first touching parts just past each stop')
        for nm,qs in (('hip out',[(a,.35,-.52) for a in(.36,.375,.39)]),('hip in',[(a,.35,-.52) for a in(-.26,-.275,-.29)])):
            for q,o in p.map(two,qs): print(' ',nm,q[0],[(f,m) for f,m,d in o if d<0] or 'free')
        for nm,qs in (('thigh low',[(a,-.52) for a in(-.09,-.105,-.12)]),('thigh high',[(a,-.52) for a in(.74,.755,.77)]),
                      ('knee folded',[(t,k) for t in(-.05,.35,.7) for k in(-1.215,-1.24)]),('knee straight',[(t,k) for t in(-.05,.35,.7) for k in(-.28,-.26)])):
            for q,o in p.map(self_,qs): print(' ',nm,q,[x[:2] for x in o] or 'free')

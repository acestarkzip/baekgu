# ruff: noqa: F401,F403,F405,F811
"""7) Does the front design fit the whole robot? a) the same leg at the rear, b) room left inside the body.
Rear shoulder box and hip servos are the front ones mirrored about the body centre. python check_whole_body.py"""
import trimesh
from check_clearance import *
import check_body as CB
from yertle_ref import O
MID=109.67                 # body centre (Y)
REAR=239.34                # rear thigh axis in the original assembly (Y); original rear legs face the same way as the front ones
rdo=lambda n: rd(str(WORK/f'out/{n}.brep'))
fb=lambda s: s.mirror('XZ',(0,MID,0))
lr=lambda s: s.mirror('YZ',(-5,0,0))
def mesh(s):
    v,f=s.tessellate(.3,.4); return trimesh.Trimesh([p.toTuple() for p in v],f)
def coll(m):
    b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(m.vertices,m.faces);b.endModel();return fcl.CollisionObject(b)
def rear_leg():
    d={k:rdo(k) for k in G};d['servo_T']=nohorn(d['servo_T'],T);d['servo_S']=nohorn(d['servo_S'],S)
    hip=cq.Workplane(obj=rdo('servo_H')).intersect(cq.Workplane('XY').box(200,200,200).translate((0,121.61,0))).val()
    fix={'rear 14':fb(rdo('14_inner_shoulder')),'rear 13':fb(rdo('13_outer_shoulder')),'rear 15':fb(rdo('15_top_beam')),'rear 16':fb(rdo('16_bottom_beam')),
         'hip servo':fb(hip),'side beam':fb(rdo('side_beam_L')),'lower cover':O(0),'upper cover':O(1),'rear cover':O(2)}
    F={k:coll(mesh(v.translate(cq.Vector(0,-REAR,0)))) for k,v in fix.items()};M={k:coll(mesh(v)) for k,v in d.items()}
    bad={}
    for r in(-.25,0,.35):
        for t,k in((-.05,-1.2),(-.05,-.3),(.35,-.52),(.7,-1.2),(.7,-.3)):
            X=xf(pose(t,k))
            for m,b in M.items():
                A=CB.rollm(r)@X[G[m]];b.setTransform(fcl.Transform(A[:3,:3],A[:3,3]))
                for f,a in F.items():
                    if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()): bad.setdefault((f,m),{}).setdefault(r,[]).append((t,k))
    print('rear leg, 15 poses; touching pairs {hip roll: poses}')
    for k,v in sorted(bad.items()): print(' ',k,{r:len(x) for r,x in v.items()},v if len(v)==1 and len(list(v.values())[0])<3 else '')
def room():
    p14,sb,sv=rdo('14_inner_shoulder'),rdo('side_beam_L'),rdo('servo_H')
    obst=[p14,fb(p14),sb,lr(sb),O(0),O(1)]+[g(s) for s in(sv,lr(sv)) for g in(lambda x:x,fb)]
    bx=lambda x0,x1,dy,z0,z1,y=MID: cq.Workplane('XY').box(x1-x0,dy,z1-z0,centered=False).translate((x0,y-dy/2,z0)).val()
    items={'original battery 49x150x29':bx(-29.5,19.5,150,-44.1,-15.1),'original plate 106.5x150x5':bx(-58,48.5,150,-16.2,-11.2),
           'battery 3S 2200 mAh 35x106x23 (+1)':bx(-23,13,107,-43,-19,MID-16.5),'largest battery box 46x140x26':bx(-28,18,140,-43.5,-17.5),
           'plate 96x80x5':bx(-53,43,80,-16.2,-11.2),'Pi 5 85x56 with 35 mm height':bx(-33,23,85,-11,24),
           'two servo boards 42x33, 24 mm high, behind battery':bx(-26,16,33,-43,-19,MID+53.5),
           'DC/DC 40x25x20 front, between hip servos':bx(-25,15,25,-10.5,9.5,48),'fuse/switch 40x25x20 rear':bx(-25,15,25,-10.5,9.5,2*MID-48)}
    print('room inside the body: overlap with frame, covers and 4 hip servos (mm3)')
    for n,b in items.items(): print('  %-52s %.1f'%(n,sum(b.intersect(o).Volume() for o in obst)))
    ks=list(items)[2:]; ks.remove('largest battery box 46x140x26')
    print('  between chosen items:',round(sum(items[a].intersect(items[b]).Volume() for i,a in enumerate(ks) for b in ks[i+1:]),1))
if __name__=='__main__': rear_leg();room()

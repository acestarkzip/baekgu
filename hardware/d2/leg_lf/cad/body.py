# ruff: noqa: F401,F403,F405,F811
"""Front shoulder box (original Yertle shapes, changed only where the C018 leg needs it). Same axes as design.py.
Left/right symmetric about X=-5. Hip roll: axis along Y through X=34, Z=0; + = foot outward."""
from design import *
from lib import *
XC=-5.0; RX=34.0
HIP_Z0=37.8                       # servo STEP z=0 plane; horn outer face at Y=19.1
HIP_OUT,HIP_IN=.37,-.27           # hard stops (rad); working range +.35 / -.25
def extY(poly,y0,y1):
    """extrude shapely polygon (x,z) from Y=y0 to y1"""
    if poly.geom_type!='Polygon': poly=max(poly.geoms,key=lambda g:g.area)
    f=lambda c:cq.Workplane('XZ',origin=(0,y1,0)).polyline(list(c)[:-1]).close().extrude(y1-y0)
    w=f(poly.exterior.coords)
    for i in poly.interiors: w=w.cut(f(i.coords))
    return w
def cylY(x,z,r,y0,y1): return cq.Workplane('XZ',origin=(x,y1,z)).circle(r).extrude(y1-y0)
def cylX(y,z,r,x0,x1): return cq.Workplane('YZ',origin=(x0,y,z)).circle(r).extrude(x1-x0)
def bx(x0,x1,y0,y1,z0,z1): return cq.Workplane('XY').box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def flip(p): return aff.scale(p,-1,1,origin=(XC,0))
def both(w): return w.union(w.mirror('YZ',(XC,0,0)))
def servo_hip():
    s=SV.translate(cq.Vector(-12.5,0,0)).rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),90)   # body toward -y
    s=s.rotate(cq.Vector(0,0,0),cq.Vector(1,0,0),90)                                    # shaft toward -Y, body toward -Z
    return s.translate(cq.Vector(RX,HIP_Z0,0))
def plate_outline():
    f=max([x for x in O(140).Faces() if x.geomType()=='PLANE'],key=lambda x:x.Area()).outerWire()
    return Polygon([(p.x,p.z) for p in f.positions(np.linspace(0,1,241)[:-1])])
WINDOW=box(-25,-32,15,13.8).buffer(-6).buffer(6)
TOP_B=[(XC-8,19.8),(XC+8,19.8)]; BOT_B=[(-10,-38.2),(0,-38.2)]      # beam screws (bottom: original places)
YF0,YF1=-45.33,-40.33; YR0,YR1=29.66,34.66
def outer_shoulder():
    o=plate_outline().difference(WINDOW)
    keep=disk((RX,0),13.0)
    trim=box(44.8,-60,60,60).difference(keep)                       # crank and short link pass here when the hip rolls
    o=o.difference(trim).difference(flip(trim)).buffer(-1).buffer(1)
    w=extY(o,YF0,YF1)
    for s in(1,-1):
        x=RX if s>0 else 2*XC-RX
        w=w.cut(cylY(x,0,8.0+BRG_G,YF1-3.0,YF1+1)).cut(cylY(x,0,6.15,YF0-1,YF1+1))
    for x,z in TOP_B+BOT_B: w=w.cut(cylY(x,z,HOLE/2,YF0-1,YF1+1)).cut(cylY(x,z,3.1,YF0-1,YF0+2))
    return w
def hip_pocket():
    return placed(pocket_poly(),(RX,0),-90)
LUG_Y,LUG_Z=(63.0,77.0),.75                                         # side-beam bolts (the original screw places are now inside the servo)
def inner_shoulder():
    o=plate_outline().difference(WINDOW)
    w=extY(o,YR0,YR1)
    p=hip_pocket(); y1=HIP_Z0+15.9; y2=y1+4.0
    cup=box(18.95,-38.45,46.65,13.45).union(box(46,6.8,49.4,13.45)).union(box(46,-38.45,49.4,-19.7))
    c=extY(cup.buffer(-1).buffer(1),YR1-.1,y2)
    c=c.union(bx(35,43.3,y2-.1,81.5,-3.7,13.45))
    w=w.union(both(c))
    q=extY(p,0,y1).union(extY(p.buffer(LEAD),0,YR0+.8))
    loc=lambda x,y: tuple(placed(Point(x,y),(RX,0),-90).coords[0])
    win=placed(unary_union([box(-18,-9.7,1.5,9.7),box(1.4,-7.4,18.5,7.4)]),(RX,0),-90)
    q=q.union(extY(win.difference(box(34.9,-3.7,60,60)),y1-1,y2+1)).union(cylY(RX,0,10.4,y1-1,y1+.3))   # cable window; solid behind the lug
    for x,y in((4.2,10.2),(4.2,-10.2),(-20.3,10.2),(-20.3,-10.2)):
        a,b=loc(x,y); q=q.union(cylY(a,b,1.15,y1-1,y2+1)).union(cylY(a,b,2.4,y2-1.8,y2+8))
    for y in LUG_Y:
        q=q.union(cylX(y,LUG_Z,HOLE/2,30,50)).union(cq.Workplane('YZ',origin=(34,y,LUG_Z)).polygon(6,5.8/math.cos(math.pi/6)).extrude(3.6))
    w=w.cut(q).cut(q.mirror('YZ',(XC,0,0)))
    for x,z in TOP_B+BOT_B: w=w.cut(cylY(x,z,HOLE/2,YR0-1,YR1+1)).cut(cylY(x,z,3.1,YR1-2,YR1+1))
    return w
def beam(kind):
    """Trapezoid beam whose pads are the hip roll stops: the back wall of part 01 (X=14.7) lies flat on them at the stop angle."""
    a,z0,z1,pads,bolts=dict(top=(HIP_OUT,13.82,25.82,[(-30,-23.5),(-6.5,-1.5)],TOP_B),bottom=(HIP_IN,-44.18,-32.18,[(-36,-30.5),(-10.2,-5)],BOT_B))[kind]
    xs=lambda z: RX+(Z0-19.9-RX)/math.cos(a)-z*math.tan(a)          # carrier back wall X at height z when rolled by a
    prof_=lambda d: Polygon([(xs(z0)-d,z0),(xs(z1)-d,z1),(2*XC-xs(z1)+d,z1),(2*XC-xs(z0)+d,z0)])
    core=5.0 if kind=='top' else 2.0
    w=extY(prof_(core),YF1,YR0)
    for y0,y1 in pads: w=w.union(extY(prof_(0),y0,y1))
    for x,z in bolts:
        s=1 if x>XC else -1
        for y,d in((YF1,1),(YR0,-1)):
            w=w.cut(cylY(x,z,1.7,min(y,y+d*15),max(y,y+d*15)))
            a0,a1=sorted((y+d*7.5,y+d*10.4))
            w=w.cut(bx(*sorted((x-s*2.95,x+s*30)),a0,a1,z-2.95,z+2.95))
    # cover screws (original Y places), nut pockets on the inside face
    for y in(-21.6,10.9):
        for x in(XC,):
            zn=z0 if kind=='top' else z1; d=1 if kind=='top' else -1
            w=w.cut(cq.Workplane('XY',origin=(x,y,z0-1)).circle(1.7).extrude(z1-z0+2))
            w=w.cut(cq.Workplane('XY',origin=(x,y,zn-(.01 if d>0 else 3.2-.01))).polygon(6,5.8/math.cos(math.pi/6)).extrude(3.2))
    return w
COVER_SX=.86
def cover():
    """Original front cover, 14 % narrower so that crank and short link pass beside it; it now ends at the front plate."""
    c=O(3).translate(cq.Vector(-XC,0,0)).transformGeometry(cq.Matrix([[COVER_SX,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]])).translate(cq.Vector(XC,0,0))
    w=cq.Workplane(obj=c).cut(bx(-80,80,YF0-.1,0,-44.3,25.95))
    for x in(XC+5*COVER_SX,XC-5*COVER_SX): w=w.union(cq.Workplane('XY',origin=(x,-21.6,-46.18)).circle(3.2).extrude(1.9))   # old screw holes
    xs=lambda a,z: RX+(Z0-19.9-RX)/math.cos(a)-z*math.tan(a)
    for a,z0,z1 in((HIP_OUT,20,40),(HIP_IN,-60,-40)):
        r=Polygon([(xs(a,z0)-1.5,z0),(xs(a,z1)-1.5,z1),(90,z1),(90,z0)])
        w=w.cut(extY(r,-39.3,0)).cut(extY(flip(r),-39.3,0))
    for x,z in((XC,20),(XC,-60)): w=w.cut(cq.Workplane('XY',origin=(x,-21.6,z)).circle(1.7).extrude(20))
    return w
def side_beam():
    """Original left side beam, relieved for the hip servo and bolted sideways to the lugs. NOT part of the leg order."""
    w=cq.Workplane(obj=O(142)).union(bx(43.5,50,58.1,83.0,-6.5,6.0))
    w=w.cut(bx(40,46.9,34,58.1,-30,20)).cut(bx(40,50.1,34,34.7,-30,20))
    for y in LUG_Y: w=w.cut(cylX(y,LUG_Z,HOLE/2,40,55)).cut(cylX(y,LUG_Z,3.1,47.5,55))
    return w
def build_body():
    return {'13_outer_shoulder':outer_shoulder(),'14_inner_shoulder':inner_shoulder(),'15_top_beam':beam('top'),'16_bottom_beam':beam('bottom')}

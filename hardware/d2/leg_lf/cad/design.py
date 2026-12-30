# ruff: noqa: F401,F403,F405,F811
"""BAEKGU LF leg v0.3 parametric CAD (CadQuery). mm. X = lateral (+ = left/outboard, original Yertle CAD X),
Y = rear (U), Z = up (V); origin on thigh axis T. Original Yertle link plane X=70.9 is kept."""
import math, numpy as np, cadquery as cq
from shapely.geometry import Polygon, Point, LineString, box
from shapely.ops import unary_union
from shapely import affinity as aff
from yertle_ref import O, rd
from paths import SERVO_STEP
from kin import pose, D2
import model as M

# ---- fit values (per side) ----
HORN_G=0.20      # coupon 0.20: goes in easily, 4 screw holes align (hand test 2026-12-24)
BODY_G=0.30      # servo body pocket, NOT tested. Gauge_0 (about 0 per side) had to be forced on and scraped the paint (2026-12-25)
CORNER_G=0.60    # extra room at the four corners, where the paint came off first; body is held by 4 rear screws, not by the pocket
BRG_G=0.10       # bearing OD in printed ring (0.10 coupon = tight push)
HOLE=3.4         # M3 pass hole (same as coupon 0.20)
# ---- axial stack (X) ----
Z0=34.6                       # servo STEP local z=0
HORN_OUT=Z0+18.7              # 53.3
CR0,CR1,RIB1=HORN_OUT,59.3,65.3
IN0,IN1=60.2,65.4             # inner rocker cheek
L0,L1=65.9,75.9               # links (original)
OUT0,OUT1=76.4,81.7           # outer rocker cheek
HUB0=52.4; HUB1=65.95
T_DIR,S_DIR=136.,269.
st=pose(.35,-.52); T,S,A,B,C,P,K=[st[k] for k in 'TSABCPK']
_r2=[(2-2*math.sin(a),2-2*math.cos(a)) for a in np.linspace(0,math.pi/2,9)]        # the end away from the shaft has R2 corners, not chamfers
prof=([(-22.7+x,-12.4+y) for y,x in _r2]+[(19.7,-12.4),(22.7,-9.4),(22.7,9.4),(19.7,12.4)]+[(-22.7+x,12.4-y) for x,y in _r2])

def ext(poly,x0,x1):
    """extrude shapely polygon (u,v) from X=x0 to x1"""
    if poly.geom_type!='Polygon': poly=max(poly.geoms,key=lambda g:g.area)
    poly=poly.simplify(0.01)
    w=cq.Workplane('YZ',origin=(x0,0,0)).polyline(list(poly.exterior.coords)[:-1]).close().extrude(x1-x0)
    for i in poly.interiors: w=w.cut(cq.Workplane('YZ',origin=(x0,0,0)).polyline(list(i.coords)[:-1]).close().extrude(x1-x0))
    return w
def cyl(c,r,x0,x1): return cq.Workplane('YZ',origin=(x0,0,0)).center(*c).circle(r).extrude(x1-x0)
def hexa(c,af,x0,x1,rot=0): return cq.Workplane('YZ',origin=(x0,0,0)).center(*c).transformed(rotate=(0,0,rot)).polygon(6,af/math.cos(math.pi/6)).extrude(x1-x0)
def rotp(v,a): return M.rot(np.array(v,float),np.array(a))
def disk(c,r): return Point(*c).buffer(r,quad_segs=32)
def cap(a,b,r0,r1=None): return unary_union([disk(a,r0),disk(b,r1 or r0)]).convex_hull
def pcd4(c,a0=45.): return [(c[0]+7*math.cos(math.radians(a0+90*i)),c[1]+7*math.sin(math.radians(a0+90*i))) for i in range(4)]
def placed(pts_or_poly,ax,ang):
    p=aff.translate(pts_or_poly,-12.5,0); p=aff.rotate(p,ang+180,origin=(0,0)); return aff.translate(p,*ax)
ANG=lambda v:math.atan2(v[1],v[0])

RANGE=[(t,k) for t in np.arange(-.10,.801,.05) for k in np.arange(-1.25,-.249,.05)]
# --- servos -------------------------------------------------------------
SV=cq.importers.importStep(SERVO_STEP).val()
def pocket_poly():
    p=Polygon(prof); c=[(-22.1,-11.8),(-22.1,11.8),(21.2,-10.9),(21.2,10.9)]
    return unary_union([p.buffer(BODY_G,join_style=2)]+[p.buffer(CORNER_G,join_style=2).intersection(Point(*q).buffer(2.4)) for q in c]).buffer(.15).buffer(-.15)
LEAD=0.5         # wider mouth so that the case does not catch on the edge
def servo(ax,ang):
    s=SV.translate(cq.Vector(-12.5,0,0))
    s=s.rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),ang+180)
    # local (x,y,z)->(Y,Z,X): cyclic permutation = 120deg about (1,1,1)
    s=s.rotate(cq.Vector(0,0,0),cq.Vector(1,1,1),120)
    return s.translate(cq.Vector(Z0,ax[0],ax[1]))
# --- carrier ------------------------------------------------------------
def carrier():
    pin=pocket_poly()
    pk={n:placed(pin,ax,a) for n,ax,a in(('T',T,T_DIR),('S',S,S_DIR))}
    XB=Z0-15.9; XP=XB-4.0; XW=45.0
    outer=unary_union([p.buffer(3.2,join_style=1) for p in pk.values()]).buffer(4).buffer(-4)
    w=ext(outer,XP,XW)
    w=w.union(cq.Workplane('XY').box(XW-XP,14,21,centered=False).translate((XP,-38,-10.5)))
    rd_=cq.Workplane('XZ',origin=(34,21.4,0)).circle(12.6).extrude(15).union(cq.Workplane('XY').box(25.2,15,12.6,centered=False).translate((34-12.6-0,6.4,-12.6)))
    rd_=rd_.union(cq.Workplane('XY').box(34-XP,15,25.2,centered=False).translate((XP,6.4,-12.6)))
    rd_=rd_.intersect(cq.Workplane('XY').box(46.8-XP,60,60,centered=False).translate((XP,-30,-30)))
    w=w.union(rd_)
    for p in pk.values(): w=w.cut(ext(p,XB,XW+20)).cut(ext(p.buffer(LEAD),XW-.8,XW+20))
    loc=lambda ax,a:(lambda x,y: tuple(placed(Point(x,y),ax,a).coords[0]))
    for ax,a in((T,T_DIR),(S,S_DIR)):
        f=loc(ax,a)
        win=placed(unary_union([box(-18,-9.7,1.5,9.7),box(1.4,-7.4,18.5,7.4)]),ax,a)
        w=w.cut(ext(win,XP-1,XB+1))
        for x,y in((4.2,10.2),(4.2,-10.2),(-20.3,10.2),(-20.3,-10.2)):
            w=w.cut(cyl(f(x,y),1.15,XP-1,XB+1)).cut(cyl(f(x,y),2.4,XP-1,XP+1.8))
    # thigh hard stops: two posts reach over to the tooth on the hub
    for sg in(1,-1):
        c0=THIGH_MID+sg*THIGH_HALF                       # tooth direction at this stop; the post face is parallel to the tooth side
        d=np.array([math.cos(c0),math.sin(c0)]); n=np.array([-d[1],d[0]])*sg
        post=Polygon([d*12.6+n*TOOTH/2,d*22+n*TOOTH/2,d*22+n*(TOOTH/2+POST),d*12.6+n*(TOOTH/2+POST)]).intersection(box(-60,-40,20.4,60)).difference(disk(T,12.4))
        w=w.union(ext(post,44.0,59.2))
    # roll joint: rear C018 horn seat (axis Y through X=34,Z=0), front bearing pin screw (original position)
    yz=lambda y:cq.Workplane('XZ',origin=(34,y,0))   # extrude() goes to -Y
    w=w.cut(yz(21.5).circle(19.95/2+HORN_G).extrude(2.4)).cut(yz(21.5).circle(4.0).extrude(5.4))
    for px,pz in pcd4((0,0)):
        w=w.cut(yz(21.5).center(px,pz).circle(HOLE/2).extrude(30)).cut(yz(21.4-2.3-3.0).center(px,pz).circle(3.2).extrude(30))
        w=w.cut(yz(0).center(px,pz).circle(3.2).extrude(60))
    w=w.cut(yz(-28).circle(1.45).extrude(20))
    w=w.cut(cq.Workplane('XY').box(100,5,60,centered=False).translate((0,20.8,-30)))   # 0.8 clear of the hip servo case
    return w,pk
# --- thigh hub (horn adapter) and femur ----------------------------------
STOP_LO,STOP_HI=-.10,.75       # thigh hard stops (rad); working range -.05...70
THIGH_HALF=(STOP_HI-STOP_LO)/2; TOOTH=8.0; POST=13.0
THIGH_MID=math.radians(-4.0)   # tooth direction at mid range
FA=ANG(K)  # thigh direction in stance
def hub():
    h=cyl(T,11.6,HUB0,61.2).union(cyl(T,9.925,61.0,HUB1))
    a=THIGH_MID+.35-(STOP_LO+STOP_HI)/2              # tooth direction in stance
    d=np.array([math.cos(a),math.sin(a)]); n=np.array([-d[1],d[0]])*TOOTH/2
    h=h.union(ext(Polygon([d*8-n*1.6,d*12.3-n,d*20.3-n,d*20.3+n,d*12.3+n,d*8+n*1.6]),HUB0+1.3,59.2))
    h=h.cut(cyl(T,11.7,60.7,61.2).cut(cyl(T,11.0,60.7,61.2)))
    h=h.cut(cyl(T,19.95/2+HORN_G,HUB0-1,HORN_OUT)).cut(cyl(T,4.0,HUB0-1,HORN_OUT+3))
    for p in pcd4(T,math.degrees(FA)+45): h=h.cut(cyl(p,HOLE/2,HUB0-1,HUB1+1))
    return h
def femur():
    f=O(192).rotate(cq.Vector(0,0,0),cq.Vector(1,0,0),math.degrees(.35-M.TH0))
    d=np.array(K)/np.linalg.norm(K); n=np.array([-d[1],d[0]])
    far=Polygon([d*24+n*60,d*24-n*60,d*200-n*60,d*200+n*60])
    w=cq.Workplane(obj=f).intersect(ext(far,50,100))
    near=unary_union([disk(T,11.5),Polygon([d*26+n*10.45,d*26-n*10.45,d*25-n*10.5,d*25+n*10.5])]).convex_hull
    w=w.union(ext(near,66.01,78.51))
    # room for the outer rocker cheek
    w=w.cut(cyl(T,17.6,76.0,90))
    w=w.union(cyl(T,11.0,66.01,76.8)).union(cyl(T,9.925,76.7,80.8))
    for p in pcd4(T,math.degrees(FA)+45): w=w.cut(cyl(p,HOLE/2,66.0,90))
    return w
# --- rocker ---------------------------------------------------------------
def rocker_polys():
    aA=ANG(A)
    sw=[]
    for t,k in RANGE:
        q=pose(t,k); r=aA-ANG(q['A'])
        a,p=rotp(q['A'],r),rotp(q['P'],r); b,c=rotp(q['B'],r),rotp(q['C'],r)
        for s,e in((a,p),(b,c)):
            v=(e-s)/np.linalg.norm(e-s); sw.append(cap(s,s+v*34,4.9))
    sweep=unary_union(sw).buffer(.7)
    mid=(ANG(A)+ANG(B))/2
    sect=Polygon([(0,0)]+[(60*math.cos(mid+x),60*math.sin(mid+x)) for x in np.linspace(-.6,.6,20)])
    br=sect.intersection(disk(T,30)).difference(disk(T,13.0)).difference(sweep).buffer(-1).buffer(1)
    if br.geom_type!='Polygon': br=max(br.geoms,key=lambda g:g.area)
    ch=unary_union([disk(T,16.2),cap(T,A,6.0,5.6),cap(T,B,6.0,5.6),br]).buffer(4).buffer(-4)
    bolts=[(r*math.cos(mid),r*math.sin(mid)) for r in (18.0,25.5)]
    return ch,br,bolts
def rocker():
    ch,br,bolts=rocker_polys()
    i=ext(ch,IN0,IN1).union(ext(br,IN1-.1,OUT0))
    o=ext(ch,OUT0,OUT1)
    i=i.cut(cyl(T,13.5+BRG_G,61.1,70)).cut(cyl(T,12.2,50,70))
    o=o.cut(cyl(T,13.5+BRG_G,70,80.9)).cut(cyl(T,12.2,70,90))
    for j,p in enumerate([A,B]+bolts):
        i=i.cut(cyl(p,HOLE/2 if j>1 else 1.6,50,90)).cut(hexa(p,5.8,IN0-1,IN0+2.7,math.degrees(ANG(p))))
        o=o.cut(cyl(p,HOLE/2,70,90)).cut(cyl(p,3.1,80.4,90))
    return i,o
# --- links -----------------------------------------------------------------
def link(p,q):
    w=ext(cap(p,q,3.5),L0,L1).union(cyl(p,4.7,L0,L1)).union(cyl(q,4.7,L0,L1))
    for c in(p,q): w=w.cut(cyl(c,2.6,L0-1,L1+1))
    return w
# --- crank -------------------------------------------------------------------
def crank_polys():
    a0=ANG(C-S); Ts=[]
    for t,k in RANGE:
        q=pose(t,k); Ts.append(S+rotp(T-S,a0-ANG(q['C']-S)))
    def swept(r): return unary_union([cap(Ts[i],Ts[i],r) for i in range(len(Ts))]).buffer(.6)
    base=unary_union([disk(S,12.5),cap(S,C,12.0,7.0)])
    low=base.difference(swept(11.6)).buffer(-1.5).buffer(1.5)
    rib=base.difference(swept(16.2)).buffer(-1.5).buffer(1.5)
    pick=lambda g:g if g.geom_type=='Polygon' else max(g.geoms,key=lambda x:x.area)
    return pick(low),pick(rib)
def crank():
    low,rib=crank_polys()
    w=ext(low,CR0,CR1).union(ext(rib,CR1-.1,RIB1)).union(cyl(C,5.0,CR0,RIB1))
    w=w.cut(cyl(S,4.0,CR0-1,CR0+3.0))
    for p in pcd4(S,math.degrees(ANG(C-S))): w=w.cut(cyl(p,HOLE/2,CR0-1,90)).cut(cyl(p,3.2,CR0+5.5,90))
    w=w.cut(cyl(C,1.6,CR0-1,90)).cut(hexa(C,5.8,CR0-1,59.0,math.degrees(ANG(C-S))))
    return w
KNEE_LO,KNEE_HI=-1.215,-.32     # slot ends; the femur meets them at about -1.23 and -.265 rad (checked); working range -1.20..-.30
# --- tibia (original halves, only the P ear moved for D2) ---------------------
def to_stance(w):
    w=w.rotate((0,0,0),(1,0,0),math.degrees(.35-M.TH0))
    return w.rotate((0,K[0],K[1]),(1,K[0],K[1]),math.degrees(-.52-M.KN0))
def tibia(lo=None,hi=None):
    """returned in stance pose; list of (name, wp)"""
    Ko=np.array(M.K); u=np.array(M.P)/np.linalg.norm(M.P); Pn=Ko+rotp(u*D2[3],D2[6])
    n=np.array([-u[1],u[0]])
    cutp=Polygon([Ko+u*10.2+n*40,Ko+u*10.2-n*40,Ko+u*40-n*40,Ko+u*40+n*40])
    # room for the lower end of the femur, swept over knee -0.24..-1.35 rad (seen from the tibia)
    fd=-Ko/np.linalg.norm(Ko); sl=[]
    fdir=lambda k: rotp(fd,-(k-M.KN0))
    ks=np.linspace(lo or KNEE_LO,hi or KNEE_HI,34)   # the ends of this slot are the knee hard stops
    for k in ks:
        d=fdir(k); m=np.array([-d[1],d[0]])
        sl.append(Polygon([Ko-d*4.0+m*7.2,Ko-d*4.0-m*7.2,Ko+m*8.1,Ko+d*60+m*9.9,Ko+d*60-m*9.9,Ko-m*8.1]).convex_hull.buffer(.3))
    slot=unary_union(sl)
    # folded-knee stop: a web between the halves in front of the femur
    d=fdir(ks[0]); m=np.array([-d[1],d[0]])
    stop=Polygon([Ko+m*7,Ko+d*10+m*7,Ko+d*20+m*7.5,Ko+d*20+m*13,Ko+d*11+m*17,Ko+m*17-d*8,Ko+m*9-d*9]).buffer(-1.5).buffer(1.5)
    out=[]
    big=[s for s in O(220).Solids()]
    for nm,x0,x1,bs in(('inner',60.2,64.9,(62.5,65.4)),('outer',79.6,84.3,(76.4,82.0))):
        w=cq.Workplane(obj=max([s for s in big if (s.Center().x<72)==(nm=='inner')],key=lambda s:s.Volume()))
        w=w.cut(ext(cutp,50,100))
        ear=ext(cap(Ko,Pn,9.6,5.6),x0,x1).union(cyl(Pn,5.0,*bs))
        ear=ear.cut(cyl(Ko,6.65,50,100))
        w=w.union(ear)
        w=w.cut(cyl(Pn,1.6 if nm=='inner' else HOLE/2,50,100))
        if nm=='inner': w=w.cut(hexa(Pn,5.8,x0-1,x0+2.6,math.degrees(ANG(Pn-Ko))))
        w=w.union(ext(stop,*((x0,72.26) if nm=='inner' else (72.26,x1)))).cut(cyl(Ko,9.9,65.3,79.2)).cut(cyl(Ko,6.65,50,100))
        w=w.cut(ext(slot,65.3,79.2))
        out.append(to_stance(w))
    # original foot tread: a separate thin solid across both halves (not in the original STL list)
    out.append(to_stance(cq.Workplane(obj=min(big,key=lambda s:s.Center().z))))
    return out
def build():
    c,pk=carrier(); ri,ro=rocker(); ti,to,pad=tibia()
    P_={'01_carrier':c,'02_thigh_hub':hub(),'03_femur':femur(),'04_rocker_inner':ri,'05_rocker_outer':ro,
        '11_spacer':cyl(T,11.0,65.2,65.95).cut(cyl(T,10.1,60,70)),
        '06_short_link':link(B,C),'07_long_link':link(A,P),'08_crank':crank(),'09_tibia_inner':ti,'10_tibia_outer':to,'12_foot_pad':pad}
    return P_
def hardware():
    h={}
    h['servo_T']=servo(T,T_DIR);h['servo_S']=servo(S,S_DIR)
    ring=lambda c,ri,ro,a,b:cyl(c,ro,a,b).cut(cyl(c,ri,a-1,b+1)).val()
    h['brg_in']=ring(T,10,13.5,61.2,65.2);h['brg_out']=ring(T,10,13.5,76.8,80.8)
    h['bolt_C']=cyl(C,1.5,56.4,76.4).union(cyl(C,2.8,76.4,79.4)).union(cyl(C,3.4,75.95,76.4)).val()
    h['bolt_P']=cyl(P,1.5,60.2,85.2).union(cyl(P,2.8,84.8,87.8)).val()
    s=[cyl(p,2.8,80.8,83.8) for p in pcd4(T,math.degrees(FA)+45)]
    w=s[0]
    for q in s[1:]: w=w.union(q)
    h['bolts_T']=w.val()
    return h

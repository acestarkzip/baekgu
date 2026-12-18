"""Current-URDF geometric adapter for the original Yertle diagonal foot waveform.
No physics engine imports; dimensions and collision points come from original URDF/OBJ.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from original_yertle_gait import OriginalGait, LEGS, current_limits, ROOT

def add(a,b): return tuple(x+y for x,y in zip(a,b))
def sub(a,b): return tuple(x-y for x,y in zip(a,b))
def rx(v,q):
    x,y,z=v; c,s=math.cos(q),math.sin(q)
    return x,c*y-s*z,s*y+c*z
def ry(v,q):
    x,y,z=v; c,s=math.cos(q),math.sin(q)
    return c*x+s*z,y,-s*x+c*z
def rz(v,q):
    x,y,z=v; c,s=math.cos(q),math.sin(q)
    return c*x-s*y,s*x+c*y,z
def xyz(node,key="xyz"):
    return tuple(map(float,node.get(key,"0 0 0").split()))
def wrap(q): return (q+math.pi)%(2*math.pi)-math.pi

class Geometry:
    def __init__(self):
        self.limits=current_limits()
        root=ET.parse(ROOT/"simulation/yertle.urdf").getroot()
        joints={j.get("name"):j for j in root.findall("joint")}
        links={j.get("name"):j for j in root.findall("link")}
        self.legs={}
        self.nominal={}
        self.neutral=(0.,-.55,1.1)
        for leg in LEGS:
            js=[joints[leg+"_"+n] for n in ("shoulder","thigh","shin")]
            if [xyz(j.find("axis")) for j in js]!=[(1.,0.,0.),(0.,1.,0.),(0.,1.,0.)]:
                raise ValueError("Unexpected URDF joint axes")
            if any(xyz(j.find("origin"),"rpy")!=(0.,0.,0.) for j in js):
                raise ValueError("Unexpected URDF joint rotation")
            hip,thigh,shin=[xyz(j.find("origin")) for j in js]
            if abs(shin[0])+abs(shin[1])>1e-8 or shin[2]>=0:
                raise ValueError("Unexpected shin origin")
            collision=links[leg+"_shin"].find("collision")
            origin=collision.find("origin")
            r,p,y=xyz(origin,"rpy")
            trans=xyz(origin)
            mesh=ROOT/"simulation"/collision.find("geometry/mesh").get("filename")
            verts=[add(rz(ry(rx(tuple(map(float,line.split()[1:4])),r),p),y),trans)
                   for line in mesh.read_text().splitlines() if line.startswith("v ")]
            low=min(v[2] for v in verts)
            distal=[v for v in verts if v[2]<=low+.006]
            tip=tuple(sum(v[i] for v in distal)/len(distal) for i in range(3))
            self.legs[leg]=(hip,thigh,shin,tip,verts)
            self.nominal[leg]=self.fk(leg,self.neutral)
        self.spawn_z=-min(self.point(leg,self.neutral,v)[2] for leg in LEGS for v in self.legs[leg][4])+.002

    def point(self,leg,q,tip):
        hip,thigh,shin,_,_=self.legs[leg]
        a,b,c=q
        return add(hip,rx(add(thigh,ry(add(shin,ry(tip,c)),b)),a))
    def fk(self,leg,q): return self.point(leg,q,self.legs[leg][3])

    def ik(self,leg,target):
        hip,thigh,shin,tip,_=self.legs[leg]
        x,y,z=sub(target,hip)
        lateral=thigh[1]+tip[1]
        radial=y*y+z*z-lateral*lateral
        if radial<=0: raise ValueError("Unreachable shoulder target")
        zz=-math.sqrt(radial)
        a=wrap(math.atan2(z,y)-math.atan2(zz,lateral))
        x-=thigh[0]; zz-=thigh[2]
        l1=-shin[2]; l2=math.hypot(tip[0],tip[2])
        beta=math.atan2(-tip[0],-tip[2])
        cosine=(x*x+zz*zz-l1*l1-l2*l2)/(2*l1*l2)
        if not -1<=cosine<=1: raise ValueError("Unreachable leg target")
        bend=math.acos(cosine)
        b=math.atan2(-x,-zz)-math.atan2(l2*math.sin(bend),l1+l2*math.cos(bend))
        c=bend-beta
        q=(a,b,c)
        for joint,value in zip(("shoulder","thigh","shin"),q):
            lo,hi=self.limits[leg+"_"+joint]
            if not lo+.01<=value<=hi-.01:
                raise ValueError(f"{leg}_{joint}: IK target {value:.4f} outside current limits")
        if math.dist(self.fk(leg,q),target)>1e-7:
            raise ValueError("FK/IK round trip mismatch")
        return q

class Adapter:
    def __init__(self,geometry):
        self.geo=geometry
        self.original=OriginalGait()
    def targets(self,phase,amplitude=1.,roll=0.,pitch=0.,stride=.018,lift=.012):
        if not 0<=amplitude<=1: raise ValueError("Invalid gait amplitude")
        # GUI uses centimetres. Its lifted diagonal moves from +X to -X.
        # Reverse that trajectory's X component for positive world/body X swing.
        # Original gaitCalc is invoked unchanged, while URDF-specific IK replaces
        # the old GUI's incompatible servo angle convention.
        self.original.sliders.Slider2.v=lift*100
        self.original.sliders.Slider3.v=stride*100
        self.original.sliders.Slider4.v=0.
        self.original.pid.gaitCalc(phase%360.)
        result={}
        for leg in LEGS:
            x,y,z=self.geo.nominal[leg]
            dx,dy,_=getattr(self.original.pid,leg+"_gaitOffset")
            # Geometric tilt correction, scaled by upstream P gain .23.
            correction=max(-.01,min(.01,.23*(-math.radians(roll)*y+math.radians(pitch)*x)))
            target=(x-amplitude*dx/100,y,z-amplitude*dy/100+correction)
            q=self.geo.ik(leg,target)
            result.update({leg+"_"+j:v for j,v in zip(("shoulder","thigh","shin"),q)})
        return result

def self_test():
    g=Geometry(); a=Adapter(g)
    assert .15<g.spawn_z<.30,g.spawn_z
    for leg in LEGS:
        assert math.dist(g.ik(leg,g.nominal[leg]),g.neutral)<1e-7
    series=[a.targets(t,1.) for t in range(0,360,2)]
    for t in (90,270):
        lifted={leg for leg in LEGS if g.fk(leg,tuple(series[t//2][leg+"_"+j] for j in ("shoulder","thigh","shin")))[2]>g.nominal[leg][2]+.005}
        assert lifted==({"lf","rb"} if t==90 else {"rf","lb"}),lifted
    print("CURRENT_URDF_IK_SELF_TEST PASS", "spawn_z",round(g.spawn_z,5), "180 phases; no physics")
if __name__=="__main__": self_test()

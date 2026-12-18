"""Simulation-only operator controls using the existing original-waveform IK adapter."""
import math
from yertle_isaac_ik import Adapter, Geometry, LEGS, rx, ry

ROBOTS=("baekgu","hwanggu","heukgu")
MAX_STRIDE=.018
MAX_YAW=.12
MAX_HEIGHT=.008
MAX_TILT=math.radians(3)
DT=.02

def bounded(x,limit=1.):
    if not math.isfinite(x): raise ValueError("Nonfinite operator command")
    return max(-limit,min(limit,x))

def slew(old,new,step):
    return old+bounded(new-old,step)

class OperatorGait:
    def __init__(self,geo):
        self.base=Adapter(geo)
        self.geo=geo
        self.phase=0.
        self.motion=[0.,0.,0.]
        self.pose=[0.,0.,0.]

    def tick(self,command,pose,roll,pitch,dt=DT):
        if len(command)!=3 or len(pose)!=3 or not 0<dt<=.1:
            raise ValueError("Invalid command dimensions or time step")
        request=[bounded(v) for v in command]
        scale=max(1.,sum(abs(v) for v in request))
        request=[v/scale for v in request]
        self.motion=[slew(old,new,dt*2) for old,new in zip(self.motion,request)]
        self.pose=[slew(old,bounded(new,lim),dt*rate) for old,new,lim,rate in
                   zip(self.pose,pose,(MAX_HEIGHT,MAX_TILT,MAX_TILT),(.02,.1,.1))]
        vx,vy,wz=self.motion
        strength=max(abs(vx),abs(vy),abs(wz))
        if strength>1e-6: self.phase=(self.phase+.7*360*dt)%360
        height,body_roll,body_pitch=self.pose
        # Retain the original gaitCalc's diagonal phase and foot-lift curve.
        original=self.base.original
        original.sliders.Slider2.v=1.2
        original.sliders.Slider3.v=1.8
        original.sliders.Slider4.v=0.
        original.pid.gaitCalc(self.phase)
        result={}
        for leg in LEGS:
            x,y,z=self.geo.nominal[leg]
            dx,dy,_=getattr(original.pid,leg+"_gaitOffset")
            # Same longitudinal trajectory as the observed forward baseline.
            # New lateral/yaw mapping reuses its phase, not a new gait generator.
            wave=-dx/(100*MAX_STRIDE)
            correction=max(-.01,min(.01,.23*(-math.radians(roll)*y+math.radians(pitch)*x)))
            target=(x+wave*(MAX_STRIDE*vx-MAX_YAW*wz*y),
                    y+wave*(MAX_STRIDE*vy+MAX_YAW*wz*x),
                    z-strength*dy/100+correction-height)
            target=rx(ry(target,-body_pitch),-body_roll)
            q=self.geo.ik(leg,target)
            result.update({leg+"_"+j:v for j,v in zip(("shoulder","thigh","shin"),q)})
        return result

def self_test():
    g=Geometry()
    # Reproduce existing forward target at identical phase and full amplitude.
    c=OperatorGait(g); c.motion=[1.,0.,0.]; c.phase=90.-.7*360*DT
    expected=Adapter(g).targets(90.)
    actual=c.tick([1.,0.,0.],[0.,0.,0.],0.,0.)
    assert all(abs(actual[n]-q)<1e-8 for n,q in expected.items())
    # Commands, pose extremes and a smooth transition to a neutral stance.
    for command in ([1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1],[1,1,1]):
        c=OperatorGait(g)
        for _ in range(180): c.tick(command,[0,0,0],0.,0.)
        for _ in range(35): c.tick([0,0,0],[0,0,0],0.,0.)
        assert max(map(abs,c.motion))<1e-8
        q=c.tick([0,0,0],[0,0,0],0.,0.)
        assert all(abs(q[leg+"_"+j]-v)<1e-7 for leg in LEGS for j,v in zip(("shoulder","thigh","shin"),g.neutral))
    for h in (-MAX_HEIGHT,MAX_HEIGHT):
        for r in (-MAX_TILT,MAX_TILT):
            for p in (-MAX_TILT,MAX_TILT):
                c=OperatorGait(g)
                for _ in range(40): c.tick([0,0,0],[h,r,p],0.,0.)
    print("OPERATOR_IK_SELF_TEST PASS (target geometry only)")
if __name__=="__main__": self_test()

"""STEP04 pure SDL game-controller command router; no ROS or Isaac imports."""
import math
from trio_ros_ipc import ROBOTS, MAX_LINEAR, MAX_ANGULAR

JOY_TOPIC="/trio/joy"
STATE_TOPIC="/trio/joy_state"
DEADMAN=9
TIMEOUT=.3
ZERO=(0.,0.,0.)
CHOICES={0:(ROBOTS[0],),1:(ROBOTS[1],),2:(ROBOTS[2],),3:ROBOTS}

class JoyRouter:
    def __init__(self):
        self.selected=()
        self.speed=.5
        self.armed=False
        self.neutral_seen=False
        self.last=None
        self.prev=[0]*15
        self.reason="no_input"
        self.cmd=ZERO
        self.speed_changes=0
        self.timeouts=0
        self.releases=0
        self.received=0

    def disarm(self,reason):
        self.armed=False
        self.neutral_seen=False
        self.cmd=ZERO
        self.reason=reason

    def expire(self,now):
        if self.last is not None and not 0<=now-self.last<TIMEOUT:
            if self.reason!="input_timeout":
                self.timeouts+=1
                self.disarm("input_timeout")
                self.prev=[0]*15
            return True
        return False

    def accept(self,axes,buttons,now,valid_source=True):
        self.expire(now)
        self.received+=1
        self.last=now
        valid=(valid_source and len(axes)>=6 and len(buttons)>=15
               and all(math.isfinite(x) and abs(x)<=1.001 for x in axes)
               and all(x in (0,1) for x in buttons))
        if not valid:
            self.disarm("invalid_input")
            self.prev=[0]*15
            return self.output()
        pressed=[i for i in range(15) if buttons[i] and not self.prev[i]]
        self.prev=list(buttons[:15])
        sticks=[max(-1.,min(1.,axes[i])) for i in (1,0,2)]
        sticks=[0. if abs(x)<.10 else x for x in sticks]
        centered=not any(sticks)
        held=bool(buttons[DEADMAN])
        if not held:
            if self.armed: self.releases+=1
            self.armed=False
            self.neutral_seen=centered
            self.cmd=ZERO
            self.reason="deadman_released"
            selections=[i for i in CHOICES if i in pressed]
            if centered and len(selections)==1:
                self.selected=CHOICES[selections[0]]
            elif len(selections)>1: self.selected=()
            if centered and (11 in pressed)!=(12 in pressed):
                old=self.speed
                self.speed=max(.25,min(1.,self.speed+(.25 if 11 in pressed else -.25)))
                self.speed_changes+=int(old!=self.speed)
        elif any(buttons[i] for i in (*CHOICES,11,12,4)):
            self.disarm("change_requires_release")
        elif not self.armed:
            if self.neutral_seen and centered and self.selected and DEADMAN in pressed:
                self.armed=True
                self.reason="armed"
            else:
                self.disarm("rearm_at_neutral")
        if self.armed:
            self.cmd=tuple(x*self.speed*m for x,m in zip(sticks,(MAX_LINEAR,MAX_LINEAR,MAX_ANGULAR)))
            self.reason="active" if any(self.cmd) else "armed"
        return self.output()

    def output(self):
        return {n:self.cmd if self.armed and n in self.selected else ZERO for n in ROBOTS}

    def state(self):
        return dict(selected=list(self.selected),speed=self.speed,armed=self.armed,reason=self.reason,
                    received=self.received,speed_changes=self.speed_changes,timeouts=self.timeouts,
                    releases=self.releases,command=self.output())

def frame(*pressed,x=0.,y=0.,yaw=0.):
    axes=[y,x,yaw,0.,0.,0.]
    buttons=[int(i in pressed) for i in range(15)]
    return axes,buttons

def self_test():
    r=JoyRouter()
    t=0.
    def feed(*b,**a):
        nonlocal t
        t+=.05
        return r.accept(*frame(*b,**a),t)
    assert feed(DEADMAN,x=1)==dict.fromkeys(ROBOTS,ZERO)
    feed(0); feed(); feed(11); feed(); feed(11); feed()
    assert r.speed==1 and r.selected==(ROBOTS[0],)
    feed(DEADMAN)
    assert feed(DEADMAN,x=1)[ROBOTS[0]]==(.15,0.,0.)
    assert r.output()[ROBOTS[1]]==ZERO
    assert feed(DEADMAN,1,x=1)==dict.fromkeys(ROBOTS,ZERO)
    feed(); feed(3); feed(); feed(DEADMAN)
    assert all(v==(-.15,.15,-.5) for v in feed(DEADMAN,x=-1,y=1,yaw=-1).values())
    assert r.expire(t+.31) and not r.armed
    t+=.31
    assert feed(DEADMAN,x=1)==dict.fromkeys(ROBOTS,ZERO)
    feed(); feed(DEADMAN)
    assert all(v[0]==.15 for v in feed(DEADMAN,x=1).values())
    assert feed()==dict.fromkeys(ROBOTS,ZERO) and r.releases==1
    assert r.accept([float("nan")]*6,[0]*15,t+.01)==dict.fromkeys(ROBOTS,ZERO)
    print("STEP04_JOY_ROUTER PASS; DDS/hardware NOT_RUN")
if __name__=="__main__": self_test()

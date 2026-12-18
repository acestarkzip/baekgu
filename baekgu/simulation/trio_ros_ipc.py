"""Local-only IPC contract between native Isaac Python and system ROS Python."""
import json
import math
import os
from pathlib import Path
import socket
import time

ROBOTS=("baekgu","hwanggu","heukgu")
DOMAIN="76"
TIMEOUT=.5
MAX_LINEAR=.15
MAX_ANGULAR=.5

def isolated():
    if os.environ.get("ROS_DOMAIN_ID")!=DOMAIN or os.environ.get("ROS_LOCALHOST_ONLY")!="1":
        raise RuntimeError("STEP03 requires isolated ROS_DOMAIN_ID=76 and ROS_LOCALHOST_ONLY=1")

class Commands:
    def __init__(self):
        self.state={}
        self.received=dict.fromkeys(ROBOTS,0)
        self.rejected=dict.fromkeys(ROBOTS,0)
        self.expired=dict.fromkeys(ROBOTS,0)
        self.active=dict.fromkeys(ROBOTS,False)
    def accept(self,n,values,stamp,now):
        if n not in ROBOTS: return False
        if not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or not 0<=now-stamp<TIMEOUT:
            return False
        if n in self.state and stamp<self.state[n][0]: return False
        good=(isinstance(values,list) and len(values)==6 and all(isinstance(x,(int,float)) and math.isfinite(x) for x in values))
        if good:
            x,y,z,rx,ry,w=values
            good=abs(x)<=MAX_LINEAR and abs(y)<=MAX_LINEAR and abs(w)<=MAX_ANGULAR and max(abs(z),abs(rx),abs(ry))<=1e-6
        self.received[n]+=1
        if not good:
            self.rejected[n]+=1
        cmd=[x/MAX_LINEAR,y/MAX_LINEAR,w/MAX_ANGULAR] if good else [0.,0.,0.]
        self.state[n]=(stamp,cmd,"accepted" if good else "rejected")
        self.active[n]=any(cmd)
        return good
    def snapshot(self,now):
        result={}
        for n in ROBOTS:
            stamp,cmd,reason=self.state.get(n,(-1.,[0.,0.,0.],"no_command"))
            fresh=0<=now-stamp<TIMEOUT
            if not fresh:
                if self.active[n]: self.expired[n]+=1; self.active[n]=False
                cmd=[0.,0.,0.]
                reason="watchdog" if n in self.state else "no_command"
            result[n]={"command":cmd.copy(),"reason":reason,
                       "received":self.received[n],"rejected":self.rejected[n],"expired":self.expired[n]}
        return result

def bind(directory,name):
    directory=Path(directory)
    if not directory.is_dir() or directory.stat().st_uid!=os.getuid() or directory.stat().st_mode&0o077:
        raise ValueError("IPC directory must be private and owned by current user")
    path=directory/name
    s=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    s.bind(str(path)); s.setblocking(False)
    return s

def send(s,directory,name,data):
    try: s.sendto(json.dumps(data,allow_nan=False,separators=(",",":")).encode(),str(Path(directory)/name))
    except (BlockingIOError,FileNotFoundError,ConnectionRefusedError): return False
    return True

def drain(s):
    for _ in range(256):
        try: data=s.recv(65536)
        except BlockingIOError: break
        try:
            d=json.loads(data)
            if isinstance(d,dict): yield d
        except (ValueError,UnicodeError): pass

def self_test():
    c=Commands()
    assert c.snapshot(1.)["baekgu"]["reason"]=="no_command"
    assert c.accept("baekgu",[.15,0,0,0,0,0],1.,1.1)
    assert c.snapshot(1.2)["baekgu"]["command"]==[1.,0.,0.]
    assert c.snapshot(1.2)["hwanggu"]["command"]==[0.,0.,0.]
    assert c.snapshot(1.5)["baekgu"]["reason"]=="watchdog"
    assert c.snapshot(1.6)["baekgu"]["expired"]==1
    assert not c.accept("baekgu",[.15,0,0,0,0,0],1.,1.6)
    assert not c.accept("heukgu",[.16,0,0,0,0,0],2.,2.)
    assert c.snapshot(2.)["heukgu"]["reason"]=="rejected"
    assert not c.accept("heukgu",[float("nan"),0,0,0,0,0],2.1,2.1)
    assert c.accept("hwanggu",[0,.075,0,0,0,-.25],3.,3.)
    assert c.snapshot(3.)["hwanggu"]["command"]==[0.,.5,-.5]
    assert not c.accept("unknown",[0]*6,3.,3.)
    import tempfile
    with tempfile.TemporaryDirectory(prefix="bqtest_") as d:
        one=bind(d,"sim.sock"); two=bind(d,"ros.sock")
        try:
            assert send(two,d,"sim.sock",{"robot":"baekgu","values":[.15,0,0,0,0,0],"stamp":3.})
            pkt=list(drain(one))
            assert len(pkt)==1 and pkt[0]["robot"]=="baekgu"
            assert c.accept(pkt[0]["robot"],pkt[0]["values"],pkt[0]["stamp"],3.1)
            assert c.snapshot(3.2)["baekgu"]["command"]==[1.,0.,0.]
            assert c.snapshot(3.6)["baekgu"]["reason"]=="watchdog"
            assert send(one,d,"ros.sock",{"kind":"state","sim_time":3.})
            assert list(drain(two))==[{"kind":"state","sim_time":3.}]
        finally:
            one.close(); two.close()
    print("STEP03_CONTRACT_AND_LOCAL_IPC PASS; DDS/Isaac NOT_RUN")
if __name__=="__main__": self_test()

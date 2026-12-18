"""Use the pinned upstream GUI gait/IK/motor target methods without GUI or hardware IO."""
import ast
import hashlib
import math
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/"software/yertle_ui/yertle_ui.py"
SOURCE_BLOB="62ef3d5332f1d33b4327a711d443101bf6fb816b"
NAMES=tuple(f"{leg}_{joint}" for leg in ("lf","rf","lb","rb") for joint in ("shoulder","thigh","shin"))
LEGS=("lf","rf","lb","rb")

class Value:
    def __init__(self,v): self.v=v
    def get(self): return self.v

class Capture:
    POSITION_CONTROL=2
    def __init__(self): self.targets={}
    def setJointMotorControl2(self,robot,index,controlMode,force,targetPosition):
        if robot!=0 or controlMode!=self.POSITION_CONTROL or force!=35 or index not in range(1,13):
            raise ValueError("Unexpected original motor mapping")
        self.targets[NAMES[index-1]]=targetPosition

class OriginalGait:
    def __init__(self):
        raw=SOURCE.read_bytes()
        blob=hashlib.sha1(b"blob "+str(len(raw)).encode()+b"\0"+raw).hexdigest()
        if blob!=SOURCE_BLOB: raise ValueError("Original GUI source changed")
        tree=ast.parse(raw)
        # Load only reviewed pure computation methods; never execute module imports,
        # GUI, socket, threads, hardware constructors or keyboard hooks.
        wanted={"YertlePid":{"gaitCalc","writeBodyTranslationTick"},
                "YertleSimulation":{"calcIk","calcAllIk","updateBodyVals","SetServosSimulation"}}
        selected=[]
        for node in tree.body:
            if isinstance(node,ast.FunctionDef) and node.name=="clamp": selected.append(node)
            if isinstance(node,ast.ClassDef) and node.name in wanted:
                node.body=[m for m in node.body if isinstance(m,ast.FunctionDef) and m.name in wanted[node.name]]
                if {m.name for m in node.body}!=wanted[node.name]: raise ValueError("Missing upstream methods")
                selected.append(node)
        if len(selected)!=3: raise ValueError("Missing original computation classes")
        self.cap=Capture()
        self.sliders=NS(**{k:Value(0) for k in ("Slider2","Slider3","Slider4","bMoveSlider4","bMoveSlider5","bMoveSlider6")})
        parent=NS(gui=NS(gaitWindow=self.sliders),
            SerialY=NS(writeSerial=lambda _:None),UdpY=NS(send=lambda _:None))
        ns={"math":math,"p":self.cap,"app":parent,"dataActive":Value("1")}
        exec(compile(ast.fix_missing_locations(ast.Module(body=selected,type_ignores=[])),str(SOURCE),"exec"),ns)
        self.pid=ns["YertlePid"]()
        self.pid.parent=parent
        self.sim=ns["YertleSimulation"]()
        self.sim.robotID=0
        parent.simulation=self.sim
        for leg in LEGS:
            setattr(self.pid,leg+"_gaitOffset",[0,0,0])
            setattr(self.sim,leg+"_angles",[0,0,0])
        self.phase=0.
    def targets(self,roll=0.,pitch=0.,*,walking=True,phase_step=30.,lift=4.,stride=7.,body_x=3.,lift_speed=1.,kp=.23):
        self.sliders.Slider2.v=lift if walking else 0.
        self.sliders.Slider3.v=stride if walking else 0.
        self.sliders.bMoveSlider4.v=body_x if walking else 0.
        if walking:
            if self.phase>=360: self.phase=0.
            elif self.phase<180: self.phase+=phase_step
            else: self.phase+=phase_step+lift_speed
        self.pid.gaitCalc(self.phase)
        self.cap.targets.clear()
        # Original PID configuration uses P=.23, I=D=0, output +/-10.
        x=max(-10.,min(10.,kp*roll))
        y=max(-10.,min(10.,-kp*pitch))
        self.pid.writeBodyTranslationTick(x,y,0)
        if set(self.cap.targets)!=set(NAMES) or not all(math.isfinite(v) for v in self.cap.targets.values()):
            raise ValueError("Incomplete upstream IK output")
        return dict(self.cap.targets)

def current_limits():
    root=ET.parse(ROOT/"simulation/yertle.urdf").getroot()
    result={}
    for j in root.findall("joint"):
        if j.get("name") in NAMES:
            if j.get("type")!="revolute": raise ValueError("Expected current constrained model")
            lim=j.find("limit")
            result[j.get("name")]=(float(lim.get("lower")),float(lim.get("upper")))
    if set(result)!=set(NAMES): raise ValueError("Missing joints")
    return result

def self_test():
    g=OriginalGait()
    neutral=g.targets(walking=False)
    limits=current_limits()
    rejected=[n for n,v in neutral.items() if not limits[n][0]<=v<=limits[n][1]]
    assert set(rejected)=={n for n in NAMES if not n.endswith("shoulder")}, rejected
    assert round(math.degrees(neutral["lf_thigh"]))==55
    assert round(math.degrees(neutral["lf_shin"]))==-109
    series=[g.targets() for _ in range(24)]
    assert len({tuple(x.values()) for x in series})>5
    print("UPSTREAM_TARGET_AUDIT", {n:round(math.degrees(v),2) for n,v in neutral.items()})
    print("CURRENT_LIMIT_VIOLATIONS",rejected)
    print("SOURCE_REUSE_SELF_TEST PASS; physical walking NOT_RUN")

if __name__=="__main__": self_test()

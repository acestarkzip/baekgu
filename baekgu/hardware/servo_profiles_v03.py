"""KR BOM v0.3: catalog endpoints and explicitly hypothetical screening models.
No hardware I/O. All torque in Nm, velocity rad/s, mass kg, dimensions mm.
"""
import math
KGCM=.0980665
P={
"baseline":dict(model="Inherited virtual URDF",voltage=None,stall=3.,speed=10.,rated=None,mass=None,dimensions=None,travel=None,source="simulation/yertle.urdf",interface="virtual"),
"spt":dict(model="SPT5435LV-180W",voltage=6.,stall=35*KGCM,speed=math.pi/3/.14,rated=None,mass=.070,dimensions=(40.5,20.,40.5),travel=180,source="https://www.reacherbrushless.com/product/product-19-462.html",interface="PWM",stall_current=3.5),
"st3215":dict(model="ST-3215-C018",voltage=12.,stall=30*KGCM,speed=math.pi/3/.222,rated=10*KGCM,mass=.055,dimensions=(45.2,24.7,35.),travel=360,source="https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/",interface="TTL",stall_current=2.7),
"xl430":dict(model="XL430-W250-T",voltage=11.1,stall=1.4,speed=57*2*math.pi/60,rated=.28,mass=None,mass_range=(.0572,.065),dimensions=(28.5,46.5,34.),travel=360,source="https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/",rated_source="https://robotis.us/products/dynamixel-xl430-w250-t",interface="TTL",stall_current=1.3,rated_estimated=True),
"td8320":dict(model="TD-8320MG",voltage=4.8,stall=20.5*KGCM,speed=math.pi/3/.22,rated=None,mass=.060,mass_range=(.055,.065),dimensions=(40.8,20.5,40.),travel=None,source="https://www.tiankongrc.com/sale-51844601-tiankongrc-td-8320mg-20kg-waterproof-metal-gear-high-torque-digital-servo-motor-for-rc-hobby-crawler.html",interface="PWM"),
}
LEGS=("lf","rf","lb","rb")
JOINTS=tuple(f"{l}_{j}" for l in LEGS for j in ("shoulder","thigh","shin"))
def cap(profile,scenario):
    if scenario=="peak": return profile["stall"]
    if scenario=="derated20": return profile["stall"]*.2
    if scenario=="rated":
        return profile["rated"]
    raise ValueError(scenario)
def envelope(profile,scenario,omega,ratio=1.):
    """ratio= motor output angular speed / joint angular speed; eta=1 assumption.
    Symmetric motoring/braking magnitude proxy, not a measured curve.
    baseline peak is rectangular inherited limit, all candidates linear proxy.
    """
    c=cap(profile,scenario)
    if c is None: raise ValueError("No rated value")
    if ratio<=0: raise ValueError("ratio must be positive")
    if profile is P["baseline"]: return ratio*c
    return ratio*min(c,profile["stall"]*max(0.,1.-abs(omega)*ratio/profile["speed"]))
def box_inertia(m,mm):
    x,y,z=(i/1000 for i in mm)
    return [m*(y*y+z*z)/12,m*(x*x+z*z)/12,m*(x*x+y*y)/12]
if __name__=="__main__":
    import json
    for name,p in P.items():
        print(json.dumps({"id":name,**p,"box_inertia_kgm2":box_inertia(p["mass"],p["dimensions"]) if p["mass"] and p["dimensions"] else None,
        "twelve_motor_mass_kg":12*p["mass"] if p["mass"] else None,"curve_proxy_at_speed_fractions":[envelope(p,"peak",p["speed"]*f) for f in (0,.25,.5,.75,1)],
        "joint_mapping":{j:{"ratio_measured":None,"ratio_screening":1.,"delay_measured_ms":None} for j in JOINTS}}))

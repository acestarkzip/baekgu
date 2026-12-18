"""Pure-Python experimental joint-space gait; no hardware or simulator imports."""
import math

LEGS = ("lf", "rf", "lb", "rb")
COMMANDS = ("forward", "backward", "left", "right", "stop")
PHASES = {"crawl": {"lf":0., "rb":.25, "rf":.5, "lb":.75},
          "trot": {"lf":0., "rb":0., "rf":.5, "lb":.5}}
DUTY = {"crawl":.78, "trot":.55}
PERIOD = {"crawl":3.2, "trot":2.0}

def smooth(x):
    return .5-.5*math.cos(math.pi*max(0.,min(1.,x)))

def offsets(gait, command, t, gain=1.):
    """Return joint offsets (rad) and expected swing legs.
    left/right mean requested yaw, not lateral translation. No IK guarantee.
    """
    if gait not in PHASES or command not in COMMANDS:
        raise ValueError("Unknown gait/command")
    if not math.isfinite(t) or not math.isfinite(gain) or not 0 <= gain <= 1:
        raise ValueError("Bad time/gain")
    result = {}
    swing = set()
    for leg in LEGS:
        direction = {"forward":1., "backward":-1., "left":0., "right":0., "stop":0.}[command]
        if command in ("left","right"):
            direction = (1. if leg.startswith("r") else -1.) * (1. if command=="left" else -1.)
        if command=="stop":
            result.update({f"{leg}_{j}":0. for j in ("shoulder","thigh","shin")})
            continue
        p = (t/PERIOD[gait]+PHASES[gait][leg])%1.
        d = DUTY[gait]
        if p < d:
            sweep = -1.+2.*smooth(p/d)
            lift = 0.
        else:
            u = (p-d)/(1.-d)
            sweep = 1.-2.*smooth(u)
            lift = math.sin(math.pi*u)**2
            swing.add(leg)
        result[f"{leg}_shoulder"] = 0.
        result[f"{leg}_thigh"] = gain*(direction*.075*sweep-.09*lift)
        result[f"{leg}_shin"] = gain*.18*lift
    return result,swing

def self_test():
    for gait in PHASES:
        for command in COMMANDS:
            for i in range(1000):
                q,swing=offsets(gait,command,i*PERIOD[gait]/1000)
                assert len(q)==12 and all(math.isfinite(x) and abs(x)<=.18 for x in q.values())
                assert len(swing)<=(1 if gait=="crawl" else 2)
                if command=="stop":
                    assert not swing and all(x==0 for x in q.values())
    print("GAIT_MATH_SELF_TEST PASS; physics NOT_RUN")

if __name__=="__main__":
    self_test()

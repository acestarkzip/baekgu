"""Pure Python filter configuration and exploratory replay candidate screening."""
import math

NAMES=("baekgu","hwanggu","heukgu")
PROFILES=("raw","mild","medium")

def filter_parameters(profile,dt,scale):
    if not (math.isfinite(dt) and dt>0 and math.isfinite(scale) and scale>0):
        raise ValueError("Positive finite dt and action scale required")
    if profile=="raw":
        return 1.0,None
    tau,rate={"mild":(.025,6.),"medium":(.05,4.)}[profile]
    return -math.expm1(-dt/tau), rate*dt/scale

def assess(summary):
    reasons=[]
    try:
        duration=summary["steps"]*summary["step_dt"]
        speed=summary["requested_forward_m_s"]
        if summary["reason"]!="completed" or summary["steps"]!=summary["expected_steps"] or duration<5:
            reasons.append("incomplete rollout")
        if not (math.isfinite(duration) and math.isfinite(speed) and duration>0 and speed>0):
            return ["invalid duration/speed"]
        if set(summary["robots"])!=set(NAMES):
            return ["missing robots"]
        for n in NAMES:
            r=summary["robots"][n]
            values=[r[k] for k in ("forward_world_x_m","max_sampled_joint_velocity_rad_s",
                "min_sampled_root_height_m","max_sampled_tilt_deg","joint_accel_rms_rad_s2",
                "velocity_tracking_rmse_m_s","lateral_drift_m")]
            if any(v is None or not math.isfinite(v) for v in values):
                reasons.append(n+": invalid state/reset"); continue
            if not .5*speed<=r["forward_world_x_m"]/duration<=1.5*speed: reasons.append(n+": forward tracking")
            if abs(r["lateral_drift_m"])>.25: reasons.append(n+": lateral drift")
            if r["resets"] or r["min_sampled_root_height_m"]<.12 or r["max_sampled_tilt_deg"]>25: reasons.append(n+": stability")
            if r["max_sampled_joint_velocity_rad_s"]>10.1: reasons.append(n+": sampled joint speed")
            if r["nonshin_contact_samples"]: reasons.append(n+": nonshin contact")
            if len(r["shin_touchdowns"])!=4 or min(r["shin_touchdowns"].values())<2: reasons.append(n+": insufficient stepping evidence")
    except (KeyError,TypeError,ValueError):
        reasons.append("invalid evidence")
    return reasons

def sustained_failures(summary):
    failures=[]
    try:
        duration=(summary["steps"]-summary["expected_steps"]//2)*summary["step_dt"]
        speed=summary["requested_forward_m_s"]
        for n in NAMES:
            r=summary["robots"][n]
            distance=r["second_half_forward_m"]
            if duration<=0 or distance is None or not math.isfinite(distance) or distance<.5*speed*duration:
                failures.append(n+": insufficient sustained forward progress")
            if r["velocity_tracking_rmse_m_s"]>.075:
                failures.append(n+": excessive tracking error")
            late=r["second_half_touchdowns"]
            if len(late)!=4 or min(late.values())<2:
                failures.append(n+": insufficient sustained footfalls")
    except (KeyError,TypeError,ValueError):
        failures.append("invalid sustained evidence")
    return failures

def select(summaries):
    eligible={k:s for k,s in summaries.items() if not assess(s)}
    raw=summaries.get("raw")
    def accel(s,n): return s["robots"][n]["joint_accel_rms_rad_s2"]
    if raw and not assess(raw):
        # Do not trade any robot's smoothness for another's, nor worsen tracking materially.
        eligible={k:s for k,s in eligible.items() if k=="raw" or all(
            accel(s,n)<=.95*accel(raw,n) and
            s["robots"][n]["velocity_tracking_rmse_m_s"]<=raw["robots"][n]["velocity_tracking_rmse_m_s"]+.02
            for n in NAMES)}
    return min(eligible,key=lambda k:max(accel(eligible[k],n) for n in NAMES)) if eligible else None

def self_test():
    assert filter_parameters("raw",.02,.25)==(1.,None)
    a,d=filter_parameters("mild",.02,.25)
    b,e=filter_parameters("medium",.02,.25)
    assert 0<b<a<1 and 0<e<d
    assert abs(d*.25/.02-6)<1e-10
    import copy
    r=dict(forward_world_x_m=1.8,max_sampled_joint_velocity_rad_s=9.,min_sampled_root_height_m=.2,
        max_sampled_tilt_deg=10.,joint_accel_rms_rad_s2=100.,velocity_tracking_rmse_m_s=.03,
        lateral_drift_m=.02,resets=0,nonshin_contact_samples=0,shin_touchdowns=dict.fromkeys(("lf","rf","lb","rb"),5))
    s=dict(steps=600,expected_steps=600,step_dt=.02,requested_forward_m_s=.15,reason="completed",
        robots={n:dict(r) for n in NAMES})
    m=copy.deepcopy(s)
    for n in NAMES: m["robots"][n]["joint_accel_rms_rad_s2"]=70.
    assert not assess(s) and select({"raw":s,"mild":m})=="mild"
    m["robots"]["heukgu"]["forward_world_x_m"]=0.
    assert assess(m) and select({"raw":s,"mild":m})=="raw"
    s["robots"]["baekgu"]["max_sampled_joint_velocity_rad_s"]=10.2
    assert select({"raw":s,"mild":m}) is None
    for n in NAMES:
        m["robots"][n]["second_half_forward_m"]=.8
        m["robots"][n]["second_half_touchdowns"]=dict.fromkeys(("lf","rf","lb","rb"),3)
    assert not sustained_failures(m)
    m["robots"]["heukgu"]["second_half_forward_m"]=0.
    assert sustained_failures(m)
    print("SMOOTH_METRICS_SELF_TEST PASS (synthetic only)")

if __name__=="__main__":
    self_test()

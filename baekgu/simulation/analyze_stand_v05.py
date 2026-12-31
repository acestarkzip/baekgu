"""Read-only standard-library trace diagnostics. No Isaac Sim needed."""
import argparse
import csv
import json
import math
from pathlib import Path

def analyze(path):
    with path.open(newline="") as f:
        rows=list(csv.DictReader(f))
    if not rows:
        raise ValueError("Empty trace")
    times=[float(r["time_s"]) for r in rows]
    if any(not math.isfinite(t) for t in times) or any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError("Invalid time axis")
    report={"trace":str(path),"samples":len(rows),"last_time_s":times[-1],"joints":{}}
    for joint in ("lb_shin","lf_shin","rb_shin","rf_shin"):
        v=[float(r[joint+"_v_rad_s"]) for r in rows]
        err=[abs(float(r[joint+"_q_rad"])-float(r[joint+"_target_rad"])) for r in rows]
        tau=[abs(float(r[joint+"_torque_command_Nm"])) for r in rows]
        cap=[float(r[joint+"_available_proxy_Nm"]) for r in rows]
        if not all(math.isfinite(x) for x in v+err+tau+cap):
            raise ValueError("Nonfinite original telemetry")
        peak=max(range(len(v)),key=lambda i:abs(v[i]))
        windows={}
        for lo,hi in [(0,1),(1,5),(5,10),(10,30)]:
            ids=[i for i,t in enumerate(times) if lo<t<=hi+1e-9]
            if not ids: continue
            over=[i for i in ids if abs(v[i])>10.1]
            windows[f"{lo}-{hi}s"]={"samples":len(ids),"max_speed_rad_s":max(abs(v[i]) for i in ids),
                "over_limit_samples":len(over),"mean_tracking_error_rad":sum(err[i] for i in ids)/len(ids),
                "proxy_at_cap_fraction":sum(tau[i]>=cap[i]-1e-6 for i in ids)/len(ids),
                "sign_flips_above_0p5_rad_s":sum(v[i]*v[i-1]<0 and min(abs(v[i]),abs(v[i-1]))>.5 for i in ids[1:])}
        report["joints"][joint]={"peak_time_s":times[peak],"peak_speed_rad_s":abs(v[peak]),"windows":windows}
    return report

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("trace",type=Path,nargs="+")
    a=p.parse_args()
    print(json.dumps([analyze(x) for x in a.trace],indent=2,allow_nan=False))

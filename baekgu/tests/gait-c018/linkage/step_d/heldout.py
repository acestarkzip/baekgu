from validate_D import *
rng=np.random.default_rng(20261223)
ds=np.column_stack((rng.uniform(-.1,.1,(200,6)),rng.uniform(-np.deg2rad(.5),np.deg2rad(.5),(200,2))))
g=grid(81,81)
d=dict(**json.load(open('candidates.json')),**json.load(open('extra_candidates.json')))
report={}
for name,x in d.items():
 x=np.array(x); st=[metrics(x+delta,*g) for delta in ds]
 passed=[s['stance_torque_ratio']<=1 and s['max_torque_ratio']<=3 and s['min_knee_speed_rad_s']>=3 and s['min_closure_margin_mm']>0 and s['transmission_sign_consistent'] and s['stance_thigh_reaction_signed']<.862638 for s in st]
 report[name]=dict(passes=int(sum(passed)),n=len(st),worst_stance=max(s['stance_torque_ratio'] for s in st),worst_max_knee=max(s['max_torque_ratio'] for s in st),worst_speed=min(s['min_knee_speed_rad_s'] for s in st),worst_stance_reaction=max(s['stance_thigh_reaction_signed'] for s in st),worst_max_reaction=max(s['max_abs_thigh_reaction'] for s in st))
 print(name,report[name],flush=True)
Path('heldout_tolerance.json').write_text(json.dumps(report,indent=2))

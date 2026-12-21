from validation_helpers import *
def metrics(x,th,kn):
 st=stats(x,th,kn)
 _,a,b,*_=evaluate(x,th,kn)
 _,sa,sb,*_=evaluate(x,np.array([.35]),np.array([-.52]))
 rr=a/b
 st.update(stance_thigh_reaction_signed=float(sa[0]/sb[0]),max_abs_thigh_reaction=float(abs(rr).max()),mean_abs_thigh_reaction=float(abs(rr).mean()),rms_thigh_reaction_uniform_grid=float(np.sqrt(np.mean(rr**2))),min_signed_reaction=float(rr.min()),max_signed_reaction=float(rr.max()))
 return st
def screen(x,phase=False):
 rng=np.random.default_rng(20261222)
 offsets=rng.uniform(-.1,.1,(200,6))
 pha=rng.uniform(-np.deg2rad(.5),np.deg2rad(.5),(200,2)) if phase else np.zeros((200,2))
 result=[]
 for delta,dp in zip(offsets,pha):
  xx=x.copy();xx[:6]+=delta
  if len(xx)>6:xx[6:]+=dp
  s=metrics(xx,*grid(61,61))
  result.append(s)
 return dict(passes=sum(s['stance_torque_ratio']<=1 and s['max_torque_ratio']<=3 and s['min_knee_speed_rad_s']>=3 and s['min_closure_margin_mm']>0 and s['transmission_sign_consistent'] and s['stance_thigh_reaction_signed']<.862638 for s in result),worst_stance_ratio=max(s['stance_torque_ratio'] for s in result),worst_max_ratio=max(s['max_torque_ratio'] for s in result),worst_speed=min(s['min_knee_speed_rad_s'] for s in result),worst_reaction=max(s['max_abs_thigh_reaction'] for s in result),worst_stance_reaction=max(s['stance_thigh_reaction_signed'] for s in result),n=200)
def export_sweep(path,x,n=49,m=35):
 th,kn=grid(n,m);ma,a,b,g1,g2,tr=evaluate(x,th,kn);ms=evaluate(x,np.array([.35]),np.array([-.52]))[0][0]
 with open(path,'w') as f:
  w=csv.writer(f)
  w.writerow(['q_thigh_rad','q_knee_rad','motor_relative_CAD_rad','dm_dthigh','dm_dknee','dqknee_dm_fixed_thigh','motor_knee_torque_ratio_abs','knee_speed_fixed_thigh_rad_s_at_motor_4p71','motor_relative_stance_rad','closure_margin1_mm','closure_margin2_mm','valid_closure','thigh_reaction_ratio_signed','thigh_reaction_ratio_abs'])
  for i in range(len(th)):
   valid=g1[i]>0 and g2[i]>0 and np.isfinite(b[i]) and abs(b[i])>1e-12
   w.writerow([th[i],kn[i],ma[i],a[i],b[i],1/b[i] if valid else '',abs(1/b[i]) if valid else '',4.71/abs(b[i]) if valid else '',wrap(ma[i]-ms),g1[i],g2[i],int(valid),a[i]/b[i] if valid else '',abs(a[i]/b[i]) if valid else ''])
if __name__=='__main__':
 candidates={'X1':json.load(open('baseline_X1.json')),'C3':json.load(open('baseline_C3.json')),**json.load(open('candidates.json'))}
 if Path('extra_candidates.json').exists():candidates.update(json.load(open('extra_candidates.json')))
 report={}
 for name,raw in candidates.items():
  x=np.array(raw);s=metrics(x,*grid(241,241));cert=continuous(x);rng=np.random.default_rng(42);th=rng.uniform(-.34,1.56,100);kn=rng.uniform(-1.56,-.24,100);_,a,b,*_=evaluate(x,th,kn);h=1e-6
  fa=wrap(evaluate(x,th+h,kn)[0]-evaluate(x,th-h,kn)[0])/(2*h);fb=wrap(evaluate(x,th,kn+h)[0]-evaluate(x,th,kn-h)[0])/(2*h)
  report[name]={'dimensions':dict(zip(NAMES,map(float,x[:6]))),'phase_delta_rad':list(x[6:]) if len(x)>6 else [0.,0.],**s,**cert,'FD_error_max':float(max(abs(fa-a).max(),abs(fb-b).max())),'length_screen':screen(x),'length_and_phase_screen':screen(x,True),'stance_pins_local_mm':poses(x,.35,-.52)}
  if name.startswith('D'):export_sweep('linkage_sweep_'+name+'.csv',x)
  print(name,'stance reaction',s['stance_thigh_reaction_signed'],'max reaction',s['max_abs_thigh_reaction'],'RMS',s['rms_thigh_reaction_uniform_grid'],'stance knee',s['stance_torque_ratio'],'max knee',s['max_torque_ratio'],'min speed',s['min_knee_speed_rad_s'],'exact singularity free',cert['continuous_no_singularity'],'tolerance',report[name]['length_screen']['passes'],report[name]['length_and_phase_screen']['passes'],flush=True)
 Path('candidate_comparison.json').write_text(json.dumps(report,indent=2))
 with open('candidate_comparison.csv','w') as f:
  cols=['candidate',*NAMES,'p_phase_rad','b_phase_rad','stance_thigh_reaction_signed','max_abs_thigh_reaction','rms_thigh_reaction_uniform_grid','stance_torque_ratio','max_torque_ratio','min_knee_speed_rad_s','min_closure_margin_mm','continuous_no_singularity','length_screen_passes','length_phase_screen_passes']
  w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
  for n,d in report.items():w.writerow({'candidate':n,**d['dimensions'],'p_phase_rad':d['phase_delta_rad'][0],'b_phase_rad':d['phase_delta_rad'][1],**{k:d[k] for k in cols if k in d},'length_screen_passes':d['length_screen']['passes'],'length_phase_screen_passes':d['length_and_phase_screen']['passes']})

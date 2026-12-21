from optimize_linkage import *
from itertools import product
from scipy.optimize import minimize
out=Path(__file__).parent
def load(f):return np.array(json.loads((out/f).read_text()))
candidates={'original':ORIG,'C1_min_change':load('refine_min_change.json'),'C2_min_max_crank':load('refine_min_crank.json'),'C3_margin':load('robust_candidate.json'),'C4_large':np.round(load('broad_1.json'),2),'X1_phase_UNAPPROVED':np.round(load('phase_candidate.json'),5)}
def cos_roots(v,lo,hi):
 if abs(v)>1:return []
 a=np.arccos(np.clip(v,-1,1));return sorted(set(z+2*np.pi*k for z in [a,-a] for k in range(-3,4) if lo-1e-10<=z+2*np.pi*k<=hi+1e-10))
def cos_extrema(lo,hi):
 a=[lo,hi]+[i*np.pi for i in range(-8,9) if lo<=i*np.pi<=hi];return min(np.cos(a)),max(np.cos(a))
def continuous(x):
 ra,rb,rc,rp,L,l=x[:6];pp,bp=x[6:] if len(x)>6 else (0.,0.)
 # Stage 1 relative angle between thigh and knee crank
 lo,hi=np.array([-1.57,-.23])+angle(P)-angle(K)-KN0+pp
 cl,ch=cos_extrema(lo,hi);ds=np.sqrt(norm(K)**2+rp**2+2*norm(K)*rp*np.array([cl,ch]))
 m1=min(ra+L-ds[1],ds[0]-abs(ra-L))
 roots1=[]
 for r in (rp+L,rp-L):
  if abs(r)<1e-10:continue
  for a in cos_roots((ra**2-norm(K)**2-r*r)/(2*norm(K)*r),lo,hi):
   q=a-angle(P)+angle(K)+KN0-pp
   tr=evaluate(x,np.array([0.]),np.array([q]))[-1][0]
   if abs(tr[1])<1e-6:roots1.append(float(q))
 # Continuous unwrapped upper rocker B angle relative to S axis; only if stage 1 monotonic
 th=np.zeros(1001);kn=np.linspace(-1.57,-.23,len(th))
 p=rot(K,th-TH0)+rot(unit(P)*rp,th-TH0+kn-KN0+pp)
 a,_=circle(p,ra,L,SIG1)
 b0=np.unwrap(angle(a))+angle(B)-angle(A)+bp-angle(S)
 lo2=float(min(b0[0],b0[-1])-.35);hi2=float(max(b0[0],b0[-1])+1.57)
 cl,ch=cos_extrema(lo2,hi2);ds2=np.sqrt(norm(S)**2+rb**2-2*norm(S)*rb*np.array([ch,cl]))
 m2=min(rc+l-ds2[1],ds2[0]-abs(rc-l))
 roots2=[]
 for r in (rb+l,rb-l):
  if abs(r)<1e-10:continue
  for alpha in cos_roots((r*r+norm(S)**2-rc**2)/(2*r*norm(S)),lo2,hi2):
   b=rot(np.array([rb,0.]),np.array(alpha+angle(S)))
   c,_=circle(b-S,rc,l,SIG2)
   n=dot(c+S-b,J(b))/(l*rb)
   if abs(n)<1e-6:roots2.append(float(alpha))
 return dict(exact_circle_margin1_mm=float(m1),exact_circle_margin2_mm=float(m2),stage1_selected_branch_numerator_roots_rad=roots1,stage2_selected_branch_numerator_roots_rad=roots2,continuous_no_singularity=bool(m1>0 and not roots1 and m2>0 and not roots2),stage2_interval_valid=bool(m1>0 and not roots1))
def poses(x,th,kn):
 ra,rb,rc,rp,L,l=x[:6];pp,bp=x[6:] if len(x)>6 else (0.,0.)
 k=rot(K,np.array(th-TH0));p=k+rot(unit(P)*rp,np.array(th-TH0+kn-KN0+pp))
 a,_=circle(p,ra,L,SIG1);b=rot(unit(B)*rb,np.array(angle(a)-angle(A)+bp));c,_=circle(b-S,rc,l,SIG2)
 # URDF foot centerline length as required, not CAD distal cylinder point
 foot=k+rot(np.array([0.,-134.]),np.array(th+kn))
 return {k1: v.tolist() for k1,v in zip(['T','S','K','P','A','B','C','foot_URDF'],[np.zeros(2),S,k,p,a,b,c+S,foot])}
def save_sweep(name,x,th,kn):
 m,dt,dk,g1,g2,tr=evaluate(x,th,kn);ms=evaluate(x,np.array([.35]),np.array([-.52]))[0][0]
 with (out/name).open('w') as f:
  w=csv.writer(f);w.writerow(['q_thigh_rad','q_knee_rad','motor_relative_CAD_rad','dm_dthigh','dm_dknee','dqknee_dm_fixed_thigh','motor_knee_torque_ratio_abs','knee_speed_fixed_thigh_rad_s_at_motor_4p71','motor_relative_stance_rad','closure_margin1_mm','closure_margin2_mm','valid_closure'])
  for i in range(len(th)):
   valid=g1[i]>0 and g2[i]>0 and np.isfinite(dk[i]) and abs(dk[i])>1e-12
   w.writerow([th[i],kn[i],m[i],dt[i],dk[i],1/dk[i] if valid else '',abs(1/dk[i]) if valid else '',4.71/abs(dk[i]) if valid else '',wrap(m[i]-ms),g1[i],g2[i],int(valid)])
def tolerance(x):
 # fixed seed; illustrative independent length perturbations, not measured tolerances
 rng=np.random.default_rng(20261221); tests=[];g=grid(61,61)
 for delta in rng.uniform(-.1,.1,(200,6)):
  xx=x.copy();xx[:6]+=delta
  st=stats(xx,*g)
  tests.append(st)
 return dict(sample_n=200,perturbation_mm=.1,passes=sum(s is not None and s['stance_torque_ratio']<=1 and s['max_torque_ratio']<=3 and s['min_knee_speed_rad_s']>=3 and s['min_closure_margin_mm']>0 and s['transmission_sign_consistent'] for s in tests),worst_stance=max(s['stance_torque_ratio'] for s in tests if s),worst_ratio=max(s['max_torque_ratio'] for s in tests if s),worst_speed=min(s['min_knee_speed_rad_s'] for s in tests if s))
report={}
for name,x in candidates.items():
 st=stats(x,*grid(241,241));cert=continuous(x)
 # cross-check independent central difference 100 reproducible interior random points
 rng=np.random.default_rng(42);th=rng.uniform(-.34,1.56,100);kn=rng.uniform(-1.56,-.24,100)
 m,dt,dk,*_=evaluate(x,th,kn);h=1e-6
 fd1=wrap(evaluate(x,th+h,kn)[0]-evaluate(x,th-h,kn)[0])/(2*h)
 fd2=wrap(evaluate(x,th,kn+h)[0]-evaluate(x,th,kn-h)[0])/(2*h)
 report[name]={**dict(zip(NAMES,map(float,x[:6]))),'knee_crank_phase_delta_rad':float(x[6]) if len(x)>6 else 0,'rocker_short_phase_delta_rad':float(x[7]) if len(x)>6 else 0,**st,**cert,'FD_max_abs_error':float(max(np.max(abs(fd1-dt)),np.max(abs(fd2-dk)))),'tolerance_screen':tolerance(x),'stance_pins_local_mm_Y_back_Z_up':poses(x,.35,-.52)}
 if name=='C3_margin':save_sweep('linkage_sweep.csv',x,*grid(49,35));save_sweep('linkage_sweep_dense_C3.csv',x,*grid(241,241))
 else:save_sweep('linkage_sweep_'+name+'.csv',x,*grid(49,35))
 print(name,st['stance_torque_ratio'],st['max_torque_ratio'],st['min_knee_speed_rad_s'],cert,report[name]['tolerance_screen'],flush=True)
(out/'candidate_comparison.json').write_text(json.dumps(report,indent=2))
fields=['candidate',*NAMES,'knee_crank_phase_delta_rad','rocker_short_phase_delta_rad','stance_torque_ratio','max_torque_ratio','min_knee_speed_rad_s','min_dm_dknee','max_dm_dknee','min_closure_margin_mm','continuous_no_singularity','servo_angle_span_rad','FD_max_abs_error','tolerance_passes_of_200']
with (out/'candidate_comparison.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
 for name,d in report.items():w.writerow({**{k:d[k] for k in fields if k in d},'candidate':name,'tolerance_passes_of_200':d['tolerance_screen']['passes']})

"""Preliminary planar inverse linkage model, lengths in mm, angles in rad."""
import numpy as np
from scipy.optimize import differential_evolution, minimize
import csv,json
from pathlib import Path
T=np.array([140.5342,78.7032]); S=np.array([120.5342,58.7032])-T
K=np.array([232.458,-13.2207])-T
F=np.array([132.3777,-86.5378])-T
P=np.array([250.0922,2.9745])-T-K
A=np.array([159.5866,97.6832])-T
B=np.array([123.5455,95.6538])-T
C=np.array([103.5485,75.6568])-T-S
def norm(v):return np.linalg.norm(v,axis=-1)
def unit(v):return v/norm(v)[...,None]
def J(v):return np.stack((-v[...,1],v[...,0]),axis=-1)
def dot(a,b):return np.sum(a*b,axis=-1)
def cross(a,b):return dot(J(a),b)
def angle(v):return np.arctan2(v[...,1],v[...,0])
def wrap(x):return (x+np.pi)%(2*np.pi)-np.pi
def rot(v,t):return np.cos(t)[...,None]*v+np.sin(t)[...,None]*J(v)
TH0=wrap(angle(K)+np.pi/2); KN0=wrap(angle(F-K)-angle(K))
SIG1=np.sign(cross(K+P,A)); SIG2=np.sign(cross(B-S,C))
ORIG=np.array([norm(A),norm(B),norm(C),norm(P),norm(K+P-A),norm(B-S-C)])
NAMES=['rocker_long_crank_mm','rocker_short_crank_mm','servo_crank_mm','knee_crank_mm','long_link_mm','short_link_mm']
def circle(v,r,L,sgn):
    d=norm(v)
    a=(r*r-L*L+d*d)/(2*np.maximum(d,1e-9))
    h2=r*r-a*a
    u=v/np.maximum(d,1e-9)[...,None]
    h=np.sqrt(np.maximum(h2,1e-15))
    # signed distance to closest circle tangency (mm)
    margin=np.minimum(r+L-d,d-abs(r-L))
    return a[...,None]*u+sgn*h[...,None]*J(u),margin
def grid(n,m):return tuple(x.ravel() for x in np.meshgrid(np.linspace(-.35,1.57,n),np.linspace(-1.57,-.23,m),indexing='ij'))
def evaluate(x,th,kn):
    ra,rb,rc,rp,L,l=x[:6]
    p_phase,b_phase=(x[6:8] if len(x)>=8 else (0.,0.))
    k=rot(K,th-TH0); p_rel=rot(unit(P)*rp,th-TH0+kn-KN0+p_phase); p=k+p_rel
    a,margin1=circle(p,ra,L,SIG1)
    phi=wrap(angle(a)-angle(A)); b=rot(unit(B)*rb,phi+b_phase)
    c,margin2=circle(b-S,rc,l,SIG2)
    m=wrap(angle(c)-angle(C))
    d1=dot(a-p,J(a)); n1t=dot(a-p,J(p)); n1k=dot(a-p,J(p_rel))
    d2=dot(c+S-b,J(c)); n2=dot(c+S-b,J(b))
    with np.errstate(divide='ignore',invalid='ignore'):
        dt=n1t/d1*n2/d2; dk=n1k/d1*n2/d2
        # normalized signed transmission terms: zeros identify distinct singularities
        trans=np.stack((d1/(L*ra),n1k/(L*rp),d2/(l*rc),n2/(l*rb)),axis=-1)
    return m,dt,dk,margin1,margin2,trans
def stats(x,th,kn):
    m,dt,dk,g1,g2,tr=evaluate(x,th,kn)
    _,st,sk,*_=evaluate(x,np.array([.35]),np.array([-.52]))
    if not np.all(np.isfinite(dk)):return None
    return dict(stance_dm_dthigh=float(st[0]),stance_dm_dknee=float(sk[0]),stance_torque_ratio=float(abs(1/sk[0])),
      max_torque_ratio=float(np.max(1/np.maximum(abs(dk),1e-15))),min_knee_speed_rad_s=float(4.71/np.max(abs(dk))),min_dm_dknee=float(np.min(dk)),max_dm_dknee=float(np.max(dk)),
      min_closure_margin_mm=float(min(g1.min(),g2.min())),min_abs_transmission_term=float(np.min(abs(tr))),
      transmission_sign_consistent=bool(np.all(np.min(tr,axis=0)*np.max(tr,axis=0)>0)),
      dm_dthigh_min=float(dt.min()),dm_dthigh_max=float(dt.max()), servo_angle_span_rad=float(np.ptp(np.unwrap(np.unwrap(m.reshape(len(np.unique(th)),len(np.unique(kn))),axis=0),axis=1))),grid_n=len(th))
# positive branch derivative assumed to preserve original stance direction.
BOUNDS=[(16,42),(14,38),(12,35),(15,38),(112,150),(18,43)]
g=grid(23,23)
def loss(x,mode=0):
    m,dt,dk,g1,g2,tr=evaluate(x,*g)
    _,_,sk,*_=evaluate(x,np.array([.35]),np.array([-.52]))
    if not np.all(np.isfinite(dk)):return 1e9
    # robust target stronger than specs, avoids numerically near-tangent closures
    lo=np.min(dk); hi=np.max(dk); margin=min(g1.min(),g2.min()); tmin=np.min(abs(tr))
    v=np.array([max(0,.40-lo),max(0,hi-1.50),max(0,1.03-sk[0]),max(0,2-margin)/5,max(0,.12-tmin)])
    penalty=1e4*np.dot(v,v)+100*np.sum(v)
    # reduce changes and avoid excessive knee speed/torque excursions
    dist=np.mean(((x[:6]-ORIG)/ORIG)**2)
    if mode==0:return penalty+dist*3+0.02*(hi-lo)
    if mode==1:return penalty+0.5*dist+0.3*(hi-lo)+0.05*np.max(abs(dt-1))
    return penalty+dist+0.12/(max(.001,tmin))+0.04/(max(.001,margin))
if __name__=='__main__':
    out=Path(__file__).parent
    result=[]
    for mode in range(3):
        res=differential_evolution(lambda x:loss(x,mode),BOUNDS,seed=20261221+mode,popsize=12,maxiter=200,tol=1e-6,polish=True)
        x=res.x
        print(mode,res.fun,x,stats(x,*grid(121,121)),flush=True)
        result.append(x.tolist())
        (out/'raw_candidates.json').write_text(json.dumps(result,indent=2))

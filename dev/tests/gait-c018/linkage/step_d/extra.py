from optimize_D import *
# alternative tradeoff: reduce knee torque across grid too, not just max bound
bounds2=[(16,37),(16,37),(16,38),(16,38),(115,145),(20,42),(-1.57,1.57),(-1.57,1.57)]
def objective(x):
 m,a,b,g1,g2,t=evaluate(x,*g)
 _,sa,sb,*_=evaluate(x,np.array([.35]),np.array([-.52]))
 if not np.all(np.isfinite(b)):return 1e9
 with np.errstate(divide='ignore',invalid='ignore'):
  r=abs(a/b); sr=abs(sa[0]/sb[0]); k=abs(1/b)
 if not np.all(np.isfinite(r)):return 1e10
 v=np.array([max(0,.60-b.min()),max(0,b.max()-1.43),max(0,1.08-sb[0]),max(0,2.3-min(g1.min(),g2.min()))/4,max(0,.15-np.min(abs(t))),max(0,sr-.76),max(0,r.max()-.82)])
 penalty=2e4*np.dot(v,v)+200*np.sum(v)
 return penalty+3*np.sqrt(np.mean(r*r))+2*r.max()+1.5*sr+.7*np.sqrt(np.mean(k*k))+.3*k.max()+2*np.mean(((x[:6]-ORIG)/ORIG)**2)+.025*np.sum(x[6:]**2)
x0=np.array(json.load(open('candidates.json'))['D2'])
res=differential_evolution(objective,bounds2,x0=x0,seed=20261225,popsize=14,maxiter=230,tol=1e-6,polish=True)
x=np.round(res.x,5);print(res.fun,x,flush=True)
Path('extra_candidates.json').write_text(json.dumps({'D4':x.tolist()},indent=2))

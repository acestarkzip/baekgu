from optimize_D import *
from scipy.optimize import minimize
x0=np.array(json.load(open('candidates.json'))['D3'])
g2=grid(25,25)
rng=np.random.default_rng(20261222)
ds=np.column_stack((rng.uniform(-.1,.1,(200,6)),rng.uniform(-np.deg2rad(.5),np.deg2rad(.5),(200,2))))
def v(x):
 _,a,b,g1,g2,t=evaluate(x,*g)
 _,aa,bb,*_=evaluate(x,np.array([.35]),np.array([-.52]))
 r=abs(a/b)
 return np.array([b.min()-.36,1.55-b.max(),bb[0]-1.005,min(g1.min(),g2.min())-1.,np.min(abs(t))-.09,.80-abs(aa[0]/bb[0]),.85-r.max()])
def rank(x):
 return np.array([v(x+d).min() for d in ds])
# iterate constraint generation: optimize nominal and worst perturbations
xx=x0.copy();chosen=[np.zeros(8)]
for i in range(3):
 ids=np.argsort(rank(xx))[:6];chosen.extend(ds[ids])
 def cons(x):return np.concatenate([v(x+d) for d in chosen])
 def objective(x):
  _,a,b,*_=evaluate(x,*g);r=abs(a/b)
  return 1.3*np.mean(((x[:6]-ORIG)/ORIG)**2)+np.sqrt(np.mean(r*r))+.6*r.max()+.2*np.sqrt(np.mean((1/b)**2))
 res=minimize(objective,xx,bounds=bounds,constraints=[{'type':'ineq','fun':cons}],method='SLSQP',options={'maxiter':80,'ftol':1e-8})
 xx=res.x
 print(i,res.success,np.min(cons(xx)),np.min(rank(xx)),xx,flush=True)
Path('robust_extra.json').write_text(json.dumps({'D5':np.round(xx,5).tolist()},indent=2))

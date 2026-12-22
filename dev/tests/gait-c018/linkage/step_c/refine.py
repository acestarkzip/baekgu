from optimize_linkage import *
from scipy.optimize import minimize
g=grid(41,41)
def constraints(x):
 m,dt,dk,g1,g2,tr=evaluate(x,*g)
 _,_,sk,*_=evaluate(x,np.array([.35]),np.array([-.52]))
 return np.array([dk.min()-.36,1.54-dk.max(),sk[0]-1.025,g1.min()-.5,g2.min()-.5,np.min(abs(tr))-.045])
b=[(8,85),(8,100),(8,100),(8,85),(85,175),(10,100)]
seed=np.array(json.loads(Path('broad_0.json').read_text()))
for label,objective in [('min_change',lambda x:np.mean(((x-ORIG)/ORIG)**2)),('min_crank',lambda x:np.max(x[:4])+.01*np.sum(x[:4])),('margin',lambda x: loss(x,2))]:
 res=minimize(objective,seed,bounds=b,constraints=[{'type':'ineq','fun':constraints}],method='SLSQP',options={'maxiter':250,'ftol':1e-10})
 x=np.round(res.x,2)
 print(label,res.success,res.message,x,stats(x,*grid(241,241)),flush=True)
 Path('refine_'+label+'.json').write_text(json.dumps(x.tolist()))

from optimize_linkage import *
from scipy.optimize import minimize
g=grid(41,41)
def constraints(x):
 m,dt,dk,g1,g2,tr=evaluate(x,*g)
 _,_,sk,*_=evaluate(x,np.array([.35]),np.array([-.52]))
 return np.array([dk.min()-.40,1.49-dk.max(),sk[0]-1.06,g1.min()-1.2,g2.min()-1.2,np.min(abs(tr))-.065])
b=[(8,85),(8,100),(8,100),(8,85),(85,175),(10,100)]
seed=np.array(json.loads(Path('broad_1.json').read_text()))
res=minimize(lambda x:np.mean(((x-ORIG)/ORIG)**2),seed,bounds=b,constraints=[{'type':'ineq','fun':constraints}],method='SLSQP',options={'maxiter':350,'ftol':1e-10})
x=np.round(res.x,2)
print(res.success,res.message,x,stats(x,*grid(241,241)),flush=True)
Path('robust_candidate.json').write_text(json.dumps(x.tolist()))

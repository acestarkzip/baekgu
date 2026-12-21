from optimize_linkage import *
from scipy.optimize import differential_evolution
import json
for i,bounds in enumerate([
[(8,55),(8,65),(8,65),(8,55),(85,175),(10,75)],
[(5,85),(5,100),(5,100),(5,85),(50,215),(8,130)]
]):
 res=differential_evolution(lambda x:loss(x,0),bounds,seed=631+i,popsize=16,maxiter=350,tol=1e-6,polish=True)
 print(i,res.fun,res.x,stats(res.x,*grid(121,121)),flush=True)
 open(f'broad_{i}.json','w').write(json.dumps(res.x.tolist()))

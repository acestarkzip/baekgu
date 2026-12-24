from optimize_linkage import *
# Exploratory only: phase changes are outside the length-only request.
def objective(x):
 return loss(x,0)+.15*np.sum(x[6:]**2)
bounds=BOUNDS+[(-1.57,1.57),(-1.57,1.57)]
res=differential_evolution(objective,bounds,seed=6127,popsize=14,maxiter=300,tol=1e-6,polish=True)
print(res.fun,res.x,stats(res.x,*grid(241,241)),flush=True)
Path('phase_candidate.json').write_text(json.dumps(res.x.tolist()))

from model import *
from scipy.optimize import differential_evolution
X1=np.array(json.load(open('baseline_X1.json')))
bounds=[(16,34),(16,34),(16,34),(16,34),(115,145),(20,40),(-1.57,1.57),(-1.57,1.57)]
g=grid(25,25)
def obj(x,mode):
 m,a,b,g1,g2,t=evaluate(x,*g)
 _,sa,sb,*_=evaluate(x,np.array([.35]),np.array([-.52]))
 if not np.all(np.isfinite(b)):return 1e10
 with np.errstate(divide='ignore',invalid='ignore'):
  r=abs(a/b); sr=abs(sa[0]/sb[0])
 if not np.all(np.isfinite(r)):return 1e10
 # enforce real closure + margin, positive transmission, and conservative drive limits
 v=np.array([max(0,.45-b.min()),max(0,b.max()-1.45),max(0,1.05-sb[0]),max(0,2.0-min(g1.min(),g2.min()))/4,max(0,.13-np.min(abs(t))),max(0,sr-.78),max(0,r.max()-.98)])
 penalty=2e4*np.dot(v,v)+200*np.sum(v)
 dist=np.mean(((x[:6]-ORIG)/ORIG)**2)
 phase=.025*np.sum(x[6:]**2)
 rms=np.sqrt(np.mean(r*r))
 if mode==0:return penalty+1.2*rms+0.8*r.max()+.5*sr+3*dist+phase
 if mode==1:return penalty+2*rms+2*r.max()+sr+.5*dist+phase
 return penalty+0.7*rms+.5*r.max()+.7*sr+8*dist+phase
if __name__=='__main__':
 out={}
 for mode in range(3):
  res=differential_evolution(lambda x:obj(x,mode),bounds,seed=20261222+mode,x0=X1,popsize=11,maxiter=170,tol=1e-6,polish=True)
  x=np.round(res.x,5)
  print(mode,res.fun,x,flush=True)
  out[f'D{mode+1}']=x.tolist()
  Path('candidates.json').write_text(json.dumps(out,indent=2))

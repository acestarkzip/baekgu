# ruff: noqa: F401,F403,F405,F811
"""4) Crank section stress at 2.94 N·m stall, incl. link-plane offset (homogeneous beam, no holes concentration/fatigue)."""
from design import *
tau=2940.;lo,rib=crank_polys();u=(C-S)/np.linalg.norm(C-S);n=np.array([-u[1],u[0]])
def rot2(v,a):return rotp(v,a)
a0=ANG(C-S)
secs=[]
for s in np.arange(9,30,1.):
    pts=[]
    h=.1
    ys=np.arange(-20,20,h)+h/2
    from shapely import contains_xy
    q=S+u*s+ys[:,None]*n
    il=contains_xy(lo,q[:,0],q[:,1]);ir=contains_xy(rib,q[:,0],q[:,1])
    # subtract M3 holes / relief
    for p in pcd4(S,math.degrees(a0)):
        d=np.hypot(*(q-p).T);il&=d>1.7;ir&=d>3.2
    xs=np.arange(CR0,RIB1,h)+h/2
    m=np.where(xs[:,None]<CR1,il[None],ir[None])
    A_=m.sum()*h*h;X_,Y_=np.meshgrid(xs,ys,indexing='ij');xc=(X_*m).sum()*h*h/A_;yc=(Y_*m).sum()*h*h/A_
    Ix=((X_-xc)**2*m).sum()*h*h;Iy=((Y_-yc)**2*m).sum()*h*h;Ixy=((X_-xc)*(Y_-yc)*m).sum()*h*h
    secs.append((s,A_,xc,yc,Ix,Iy,Ixy,X_[m]-xc,Y_[m]-yc))
best=(0,)
for t in np.arange(-.05,.701,.05):
  for k in np.arange(-1.2,-.299,.05):
    q=pose(t,k);d=(q['B']-q['C']);d/=np.linalg.norm(d);c=q['C']-S;arm=abs(c[0]*d[1]-c[1]*d[0]);F=tau/arm
    cu=c/np.linalg.norm(c);cn=np.array([-cu[1],cu[0]]);Fa,Ft=F*d@cu,F*d@cn
    for s,A_,xc,yc,Ix,Iy,Ixy,xx,yy in secs:
        ex=70.9-xc;L=33.99-s
        My=Ft*L-Fa*(-yc)*-1  # in-plane moment
        My=Ft*L+Fa*yc*-1
        Mx=Fa*ex; Tq=abs(Ft*ex)
        # sigma = N/A + a*x+b*y with int sigma*x=Mx, sigma*y=My
        a,b=np.linalg.solve([[Ix,Ixy],[Ixy,Iy]],[Mx,My]);sg=Fa/A_+a*xx+b*yy
        J=min(4*Ix*Iy/(Ix+Iy),A_**4/(40*(Ix+Iy)));tau_=Tq*(2*A_/np.sqrt(A_)*.5)/J if 0 else Tq*np.sqrt(A_/math.pi)/J+1.5*abs(Ft)/A_
        vm=np.sqrt(np.abs(sg).max()**2+3*tau_**2)
        if vm>best[0]: best=(vm,s,t,k,F,arm,np.abs(sg).max(),tau_,A_,xc)
print('crank worst vM %.1f MPa @s=%.0f th %.2f kn %.2f F=%.0fN arm %.1f sig %.1f tau %.1f A %.0f xc %.1f'%best)

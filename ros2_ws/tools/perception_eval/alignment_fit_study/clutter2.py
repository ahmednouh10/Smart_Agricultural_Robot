import os,sys,pickle,numpy as np,time
from scipy.optimize import least_squares
sys.path.insert(0,os.environ["J"]+"/step6"); from optionb_old import refit_local as old
from greenhouse_perception.optionb_core import refit_local as new1,_basis
from greenhouse_a5_bringup.cam_gateway_core import nearest_point_on_axis as npa
def fit(cloud,p0,d0,lo=.012,hi=.075,tube=.006,min_pts=60,span=.025,n_max=600,stages=(("soft_l1",.25,0),("cauchy",.15,.6)),rb=(.0015,.0035),starts=4,pick="cost"):
    P=np.asarray(cloud,float); d0=d0/np.linalg.norm(d0); rel=P-p0; t=rel@d0; Q=P[(t>=lo)&(t<=hi)&(np.linalg.norm(rel-np.outer(t,d0),axis=1)<=tube)]
    if len(Q)<min_pts: return None
    o=p0+.5*(lo+hi)*d0; u,v=_basis(d0); F=(Q if len(Q)<=n_max else Q[np.linspace(0,len(Q)-1,n_max).astype(int)])-o; med=np.median(F,0)
    def f(x,W): s=W@d0; return (np.hypot(W@u-x[0]-x[2]*s,W@v-x[1]-x[3]*s)-x[4])*1e3
    B=([-.02,-.02,-.5,-.5,rb[0]],[.02,.02,.5,.5,rb[1]]); best=None; bs=None
    for w in np.linspace(0,2*np.pi,starts,endpoint=False):
        x=np.array([med@u+.002*np.cos(w),med@v+.002*np.sin(w),0,0,.5*(rb[0]+rb[1])])
        for loss,sc,cut in stages:
            z=least_squares(f,x,args=(F,),loss=loss,f_scale=sc,x_scale=[1e-3,1e-3,.02,.02,1e-3],bounds=B,max_nfev=60); x=z.x
        e=f(x,F); sco=z.cost if pick=="cost" else -(np.abs(e)<.35).sum()
        if bs is None or sco<bs-1e-9: bs,best=sco,x
    x=best; W=Q-o; e=f(x,W); k=np.abs(e)<.8
    if k.sum()<min_pts or np.ptp((W@d0)[k])<span: return None
    d=d0+x[2]*u+x[3]*v; return dict(p0=o+x[0]*u+x[1]*v,d=d/np.linalg.norm(d),r=float(x[4]),n=int(k.sum()),rms=1e-3*float(np.sqrt(np.mean(e[k]**2))))

def guarded(P,p0,d0,r0,dr=.0003,shrink=.0012,free_max=None):
    """two-stage robust fit with the thickness known from the close-up; then a refit on points near the found surface; refuses when many points lie just outside it"""
    P=np.asarray(P,float); a=fit(P,p0,d0,stages=(("soft_l1",.25,0),("cauchy",.15,0)),rb=(max(.0012,r0-dr),r0+dr),starts=4)
    if a is None: return None
    d=a["d"]; rel=P-a["p0"]; t=(P-p0)@d; h=np.linalg.norm(rel-np.outer(rel@d,d),axis=1); z=(t>.012)&(t<.075)
    near=z&(np.abs(h-a["r"])<=shrink); b=fit(P[near],p0,d0,stages=(("soft_l1",.2,0),),rb=(max(.0012,r0-dr),r0+dr),starts=4)
    if b is None: return None
    d=b["d"]; rel=P-b["p0"]; h=np.linalg.norm(rel-np.outer(rel@d,d),axis=1); on=z&(np.abs(h-b["r"])<.0007); out=z&(h<.006)&~on
    b["free"]=out.sum()/max(1,(on|out).sum()); e=1e3*(h[on]-b["r"]); b["rms"]=1e-3*float(np.sqrt(np.mean(e**2)))
    return None if free_max is not None and b["free"]>free_max else b
R0={}
def r0_of(c):
    k=(c["run"],c["leaf"])
    if k not in R0: f=old(c["P"],c["junction"],c["dir"]); R0[k]=f["r"] if f else .0022
    return R0[k]
V={"old":lambda c:old(c["P"],c["junction"],c["dir"]),"known thickness":lambda c:guarded(c["P"],c["junction"],c["dir"],r0_of(c)),"+ max 20% unexplained":lambda c:guarded(c["P"],c["junction"],c["dir"],r0_of(c),free_max=.20),"+ max 10% unexplained":lambda c:guarded(c["P"],c["junction"],c["dir"],r0_of(c),free_max=.10)}
S=[]
for r in("cam_smoke10","cam_diag2"): S+=pickle.load(open(os.environ["J"]+f"/step6/clouds_{r}.pkl","rb"))
off=lambda c:1e3*np.linalg.norm((c["cut"]-c["b"])-((c["cut"]-c["b"])@c["d"])*c["d"]); S=[c for c in S if off(c)<20]; dev=[c for c in S if c["tgt"][1]in"12"][::4]; hold=[c for c in S if c["tgt"][1]=="3"][::4]
def leafy(c,rng,share):                                                    # a flat leaflet patch 3-6 mm beside the stalk over 25 mm of its length
    P=c["P"].astype(float); d=c["d"]; t=(P-c["junction"])@d; n=int(share*((t>.012)&(t<.075)&(np.linalg.norm(P-c["b"]-np.outer((P-c["b"])@d,d),axis=1)<.004)).sum())
    u=np.cross(d,rng.normal(size=3)); u/=np.linalg.norm(u); w=np.cross(d,u); t0=rng.uniform(.015,.050); base=c["b"]+((c["junction"]-c["b"])@d)*d
    return dict(c,P=np.vstack([P,base+np.outer(rng.uniform(t0,t0+.025,n),d)+np.outer(rng.uniform(.003,.006,n),u)+np.outer(rng.uniform(-.002,.002,n)*.3,w)]))
def noisy(c,rng,s): P=c["P"].astype(float); r=P-c["cam"][:3,3]; return dict(c,P=P+r/np.linalg.norm(r,axis=1,keepdims=True)*rng.normal(0,s,(len(P),1)))
for c in S: r0_of(c)
def run(T,title):
    fr=[g["free"] for g in (guarded(c["P"],c["junction"],c["dir"],r0_of(c)) for c in T) if g]; print("unexplained share median %.2f p95 %.2f"%(np.median(fr),np.percentile(fr,95)))
    print(title,len(T))
    for nm,f in V.items():
        t=time.time(); L=[f(c) for c in T]; dt=(time.time()-t)/len(T); a=[]
        for c,l in zip(T,L):
            if l is None or not .003<=2*l["r"]<=.007 or l["rms"]>.00035 or abs(l["d"]@c["dir"])<np.cos(np.radians(10)): continue
            q=npa(l["p0"],l["d"],c["cut"])-c["b"]; a.append(1e3*np.linalg.norm(q-(q@c["d"])*c["d"]))
        a=np.array(a or [99]); print("  %-24s accepted %3.0f%%  error median %.2f p95 %.2f max %.2f  above 1.2 mm: %4.1f%%  %3.0f ms"%(nm,100*len(a)/len(T) if a[0]!=99 else 0,np.median(a),np.percentile(a,95),a.max(),100*(a>1.2).sum()/len(T),1e3*dt),flush=True)
R=np.random.default_rng
run(dev,"clean, stops 1+2"); g=R(1); run([leafy(c,g,.15) for c in dev],"leaflet beside the stalk, 15% extra points"); g=R(2); run([leafy(c,g,.4) for c in dev],"leaflet, 40% extra points"); g=R(3); run([noisy(leafy(c,g,.15),g,.0003) for c in dev],"15% leaflet + 0.3 mm noise")
if len(sys.argv)>1: run(hold,"HELD OUT stop 3, clean"); g=R(5); run([leafy(c,g,.4) for c in hold],"HELD OUT stop 3, 40% leaflet")

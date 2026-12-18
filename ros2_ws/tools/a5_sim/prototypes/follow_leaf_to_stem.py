import sys,os,json,pickle,re,time,numpy as np
WS="/home/ahmednouh/Assem6_urdf/.claude/worktrees/a5-integration/ros2_ws"; sys.path[:0]=[WS+"/src/greenhouse_perception",WS+"/src/greenhouse_a5_bringup",WS+"/src/greenhouse_arm_commander",WS+"/src/greenhouse_base_executive"]
from scipy.spatial import cKDTree; from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import dijkstra
from greenhouse_perception.petiole_finder import steady_stem
from greenhouse_perception.optionb_core import box_depth
from greenhouse_a5_bringup import cam_gateway_core as C
VS=0.003; JUMP=0.012
def vox(P,vs=VS):
    k=np.floor(P/vs).astype(np.int64); _,inv,n=np.unique(k,axis=0,return_inverse=True,return_counts=True); inv=inv.ravel(); return np.c_[[np.bincount(inv,P[:,i]) for i in range(3)]].T/n[:,None],n
def follow(P,stem_xy,kp,stem_fit=None):
    """P: cloud near the stem, kp: leaflet base (3D). Returns joint, direction, path, cost or None"""
    P=P[np.linalg.norm(P-kp,axis=1)<0.30]
    if len(P)<200: return None
    V,n=vox(P); V=V[n>=2]; t=cKDTree(V)
    if len(V)<60: return None
    st=steady_stem(P,stem_xy,float(kp[2])); ax=lambda z: np.array([st["xy_at"](q) for q in np.atleast_1d(z)],float).reshape(-1,2)
    rs=np.hypot(*(V[:,:2]-ax(V[:,2])).T); r=float(st["r"]); shell=rs<r+0.003
    nb=t.query_ball_point(V,0.008); lin=np.ones(len(V))
    for i,q in enumerate(nb):
        if len(q)>=4:
            w=np.linalg.svd(V[q]-V[q].mean(0),compute_uv=False)**2; lin[i]=w[1]/w[0]      # 0 = line, 1 = sheet
    pr=t.query_pairs(JUMP,output_type="ndarray"); L=np.linalg.norm(V[pr[:,0]]-V[pr[:,1]],axis=1)
    w=L*(1+3*0.5*(lin[pr[:,0]]+lin[pr[:,1]]))*np.where(L>1.9*VS,1+3*(L-1.9*VS)/JUMP+1.0,1.0)
    inside=shell[pr[:,0]]&shell[pr[:,1]]; w[inside]=1e3                                      # never along the stem
    G=coo_matrix((w,(pr[:,0],pr[:,1])),shape=(len(V),len(V))).tocsr()
    d0,i0=t.query(kp,k=1)
    if d0>0.02: return None
    D,pre=dijkstra(G,directed=False,indices=int(i0),return_predecessors=True)
    S=np.flatnonzero(shell&np.isfinite(D)&(np.abs(V[:,2]-kp[2])<0.20))
    if not len(S): return None
    j=int(S[np.argmin(D[S])]); cost=float(D[j]); path=[j]
    while path[-1]!=i0: path.append(int(pre[path[-1]]))
    Q=V[path]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(Q,axis=0),axis=1))]; m=(s>0.002)&(s<0.028)
    if cost>900 or m.sum()<2: return None
    z=float(Q[0][2]); J=np.r_[ax(z)[0],z]; X=Q[m]; d=X.mean(0)-J; d/=np.linalg.norm(d)
    return dict(J=J,d=d,path=Q,cost=cost,length=float(s[-1]),straight=float(np.linalg.norm(Q[-1]-Q[0])),r=r)
if __name__=="__main__":
    intr,recs=pickle.load(open(os.path.dirname(os.path.abspath(__file__))+"/dets.pkl","rb")); run=sys.argv[1]; R=os.path.expanduser(f"~/.ros/a5_runs/{run}/")
    man=json.load(open(R+"model/robot_mission.aisle.json")); T={t["id"]:t for a in man["areas"] for s in a["sides"].values() for t in s}
    cloud={}; rows=[]; times=[]
    for o in sorted([o for o in recs if o["run"]==run],key=lambda o:int(re.search(r"_(\d+)\.npz",o["file"])[1])):
        z=np.load(o["file"]); stems=z["stems"].reshape(-1,2); 
        if not len(stems): continue
        key=tuple(np.round(stems[0],2)); side=os.path.basename(o["file"]).split("_")[1]
        dep=z["depth_mm"]/1000.0; dep=np.where(dep>0,dep,np.nan); P=C.cloud_from_depth(dep,intr,z["cam"],1,0.5)
        near=np.min([np.hypot(*(P[:,:2]-s).T) for s in stems],axis=0)<0.22; cloud[key]=np.vstack([cloud.get(key,np.zeros((0,3))),P[near]])
        for c in o["cands"]:
            if not c["not_healthy"]: continue
            D=[d for i,d in enumerate([d for d in o["dets"] if d.score>=0]) if list(d.box) in c["boxes"]]; best=None; t0=time.time()
            for d in D[:3]:
                u,v=d.kpt; iu,iv=int(round(u)),int(round(v)); w=dep[max(0,iv-3):iv+4,max(0,iu-3):iu+4]; zz=np.nanpercentile(w,30) if np.isfinite(w).any() else box_depth(dep,d.box)
                if zz is None or not np.isfinite(zz): continue
                kp=z["cam"][:3,:3]@np.array([(u-intr.cx)*zz/intr.fx,(v-intr.cy)*zz/intr.fy,zz])+z["cam"][:3,3]; hint=min(stems,key=lambda s:np.hypot(*(s-kp[:2])))
                if np.hypot(*(hint-kp[:2]))>0.22: continue
                f=follow(cloud[key],hint,kp)
                if f and (best is None or f["cost"]<best["cost"]): best=f
            times.append(time.time()-t0); e=None
            if best is not None and c["truth"]:
                t=T[c["truth"]]; e=(1e3*np.linalg.norm(best["J"]-np.array(t["petiole_base_world"])),np.degrees(np.arccos(np.clip(best["d"]@np.array(t["petiole_dir_world"]),-1,1))))
            rows.append((c["truth"],best,e)); print(os.path.basename(o["file"])[:26],c["truth"],"none" if best is None else f"cost {best['cost']:.3f} len {1e3*best['length']:.0f}/{1e3*best['straight']:.0f} J {np.round(best['J'],3)}", "" if e is None else f"joint off {e[0]:.0f} mm, dir {e[1]:.0f} deg")
    tg=[r for r in rows if r[0]]; ok=[r for r in tg if r[2] and r[2][0]<=20 and r[2][1]<=35]; print(run,"answers",sum(r[1] is not None for r in tg),"of",len(tg),"good",len(ok),"leaves with a good one",sorted({r[0] for r in ok}),"of",sorted({r[0] for r in tg}),"| non-targets answered",sum(r[1] is not None for r in rows if not r[0]),"| s per cand",round(np.median(times),2),round(max(times),2))

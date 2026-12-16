import os,glob,pickle,numpy as np,collections
from greenhouse_a5_bringup import cam_gateway_core as C
res=collections.defaultdict(list)
for run in("cam_smoke10","cam_diag2"):
    S=pickle.load(open(os.environ["J"]+f"/step6/clouds_{run}.pkl","rb")); ref={}
    for f in glob.glob(os.path.expanduser(f"~/.ros/a5_runs/{run}/refine_*")):
        z=np.load(f); leaf=os.path.basename(f)[7:].rsplit("_",2)[0]
        if not z["ok"]: continue
        tr=C.Track(leaf,"left" if "left" in leaf else "right",z["cut"],z["junction"],z["dir"],z["stem_xy"]); r,_,_=C.refine_cut(z["cloud"].astype(float),tr,z["cam"][:3,3],C.CamConfig())
        if r: ref.setdefault(leaf,[]).append(r)
    for c in S:
        r=min(ref[c["leaf"]],key=lambda r:np.linalg.norm(r["cut"]-c["cut"])); o=r["cut"]-c["b"]
        if np.linalg.norm(o-(o@c["d"])*c["d"])>.02: continue
        p=C.measure_cut(c["P"].astype(float),r); e=None
        if p is not None: v=p-c["b"]; e=1e3*np.linalg.norm(v-(v@c["d"])*c["d"])
        res["stops 1+2" if c["tgt"][1]in"12" else "stop 3"].append(e); res[run+" "+c["leaf"]+" thickness %.2f mm"%(2e3*r["r"])].append(e)
for k,E in res.items():
    a=np.array([e for e in E if e is not None]); print("%-42s accepted %3d of %3d | true error median %.2f p95 %.2f max %.2f"%(k,len(a),len(E),*( (np.median(a),np.percentile(a,95),a.max()) if len(a) else (9,9,9))))

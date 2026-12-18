import sys,os,glob,json,pickle,collections,numpy as np
WS="/home/ahmednouh/Assem6_urdf/.claude/worktrees/a5-integration/ros2_ws"; sys.path[:0]=[WS+"/src/greenhouse_perception",WS+"/src/greenhouse_a5_bringup"]
import importlib
for m in ("detector_core",):
    try: LD=importlib.import_module("greenhouse_perception."+m).LeafletDetector; break
    except ImportError as e: raise
from greenhouse_perception.camera_model import Intrinsics
from greenhouse_perception.optionb_core import leaf_candidates
H,W=360,640; f=H/2/np.tan(np.radians(58)/2); intr=Intrinsics(fx=f,fy=f,cx=W/2-0.5,cy=H/2-0.5,width=W,height=H) if "width" in Intrinsics.__dataclass_fields__ else Intrinsics(f,f,W/2-0.5,H/2-0.5)
det=LD(os.path.expanduser("~/Assem6_urdf/models/best.pt"),threads=2,device=0); out=[]
for run in ("real_c1","real_b2"):
    R=os.path.expanduser(f"~/.ros/a5_runs/{run}/"); man=json.load(open(R+"model/robot_mission.aisle.json")); T={t["id"]:t for a in man["areas"] for s in a["sides"].values() for t in s}
    LB=[(i,np.array(l["base_design_world"])) for i,t in T.items() for l in t["leaflets"]]; hit=collections.Counter(); nh=other=0
    for fn in sorted(glob.glob(R+"scan_*.npz")):
        if "_wide_" in fn: continue
        z=np.load(fn); D=det.detect(z["rgb"]); dep=z["depth_mm"]/1000.0; dep=np.where(dep>0,dep,np.nan); c=leaf_candidates(D,dep,intr,z["cam"]); rec=[]
        for k in c:
            j=int(np.argmin([np.linalg.norm(b-k["centre"]) for _,b in LB])); d=float(np.linalg.norm(LB[j][1]-k["centre"])); tid=LB[j][0] if d<0.06 else None
            rec.append(dict(k,truth=tid,dist=d))
            if k["not_healthy"]: nh+=1; hit[tid]+=1
        out.append(dict(run=run,file=fn,dets=D,cands=rec))
    print(run,"scans",sum(o["run"]==run for o in out),"sick candidates",nh,"of a target leaf",nh-hit[None],"other",hit[None]); print("  targets seen:",len([h for h in hit if h]),"of 12",dict(hit))
pickle.dump((intr,out),open(os.path.dirname(os.path.abspath(__file__))+"/dets.pkl","wb")); d=out[5]["dets"]; print(d[0] if d else None)

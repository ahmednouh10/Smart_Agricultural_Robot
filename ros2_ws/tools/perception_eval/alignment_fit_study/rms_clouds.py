# does a larger cylinder residual mean a wrong stalk position? true error of the alignment measurement against the residual, all leaves of one run
import sys,os,json,glob,numpy as np,warnings; warnings.filterwarnings("ignore")
from cam_gateway_offline import *
from greenhouse_perception.optionb_core import refit_local,PETIOLE_D
from greenhouse_perception.petiole_finder import steady_stem
run=sys.argv[1]; R=os.path.expanduser(f"~/.ros/a5_runs/{run}/"); E=[]
for l in open(R+"events.jsonl"):
    try: E.append(json.loads(l))
    except ValueError: pass
kin,fk=C.make_camera_fk(open(R+"model/robot_mission.urdf").read()); mir=MirrorModel(R+"model/robot_mission.xml","d405_color"); intr=Intrinsics.from_fovy(*mir.size,fovy_deg=float(mir.model.cam_fovy[mir.cam_id]))
man=json.load(open(R+"model/robot_mission.aisle.json")); Tt=[t for a in man["areas"] for s in a["sides"] for t in a["sides"][s]]; cut=[json.loads(l) for l in open(R+"leaf_cut.events.jsonl")]
JS=[e for e in E if e["src"]=="js"]; GT=[e for e in E if e["src"]=="gt"]; rng=np.random.default_rng(0); a=mir._free["base_link"]; out=[]; SAVE=[]
def rot(q): w,x,y,z=q; return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def cam(q,st): return T_odom_cam(fk,kin,q,st)
for f in sorted(glob.glob(R+"refine_*"),key=lambda f:int(f.split("_")[-1][:-4])):
    z=np.load(f); leaf=os.path.basename(f)[7:].rsplit("_",2)[0]; tref=int(f.split("_")[-1][:-4])/1e3
    if not bool(z["ok"]): continue
    tr=C.Track(leaf,"left" if "left" in leaf else "right",z["cut"],z["junction"],z["dir"],z["stem_xy"]); r,why,_=C.refine_cut(z["cloud"].astype(float),tr,z["cam"][:3,3],C.CamConfig())
    if r is None: print("no refine",leaf,why); continue
    s=[e["t_sim"] for e in E if e.get("event")=="align_start" and e["t_sim"]>tref]; e_=[e["t_sim"] for e in E if e.get("event")=="align_end" and e["t_sim"]>tref]
    if not s or not e_: continue
    t1=min(e_)
    if t1-tref>35: continue
    g=min(GT,key=lambda e:abs(e["t_sim"]-t1))
    for t in Tt:
        if any(c["leaf"]==t["id"] and c["t"]<t1 for c in cut): mir.set_free(t["leaf_body"],[0,0,-5.0],[1.0,0,0,0])
    mir.data.qpos[a:a+7]=[g["x"],g["y"],g["z"],*g["q"]]; st=[e for e in E if e.get("kind")=="station" and e["t_sim"]<t1][-1]["xy"]; q0=np.array(min(JS,key=lambda e:abs(e["t_sim"]-t1+.1))["q"][:4]); To=cam(q0,st)
    Wb=np.eye(4); Wb[:3,:3]=rot(g["q"]); Wb[:3,3]=[g["x"],g["y"],g["z"]]
    Rk=kin.fk(q0)[0]                                                       # tool point in base_link, used only to find the target
    tw=Wb[:3,:3]@Rk+Wb[:3,3]; tgt=min([t for t in Tt],key=lambda t:np.linalg.norm(np.array(t["petiole_base_world"])+.045*np.array(t["petiole_dir_world"])-tw))
    mir.set_joints(ARM_JOINTS,q0); mir.update(); Cw=np.eye(4); R_,t_=mir.camera_pose(); Cw[:3,:3]=np.array(R_).reshape(3,3); Cw[:3,3]=t_; M=Cw@np.linalg.inv(To)          # odom of the cloud -> true world
    b=np.array(tgt["petiole_base_world"]); d=np.array(tgt["petiole_dir_world"])
    for n in range(40):
        q=q0+(0 if n<8 else 1)*np.array([rng.normal(0,.002),*rng.normal(0,np.radians(.8),2),rng.normal(0,np.radians(1.5))]); mir.set_joints(ARM_JOINTS,q); mir.update()
        cl=C.cloud_from_depth(depth_from_mm16(depth_to_mm16(mir.render_depth(),DEPTH_RANGE_M)),intr,cam(q,st),1,C.CamConfig().max_range)
        V_=(M[:3,:3].T@(b-M[:3,3])); D_=M[:3,:3].T@d; keep=np.linalg.norm(cl-r["cut"],axis=1)<.075
        SAVE.append(dict(run=run,leaf=leaf,tgt=tgt["id"],n=n,P=cl[keep].astype(np.float32),cut=r["cut"],dir=r["dir"],junction=r["junction"],b=V_,d=D_,cam=cam(q,st)))
        for kind,off in (("right",0.),("wrong",rng.choice([.004,.006,.008]))):
            u=np.cross(r["dir"],rng.normal(size=3)); u/=np.linalg.norm(u); ref=dict(r,junction=r["junction"]+off*u,cut=r["cut"]+off*u)
            loc=refit_local(cl,ref["junction"],ref["dir"])
            if loc is None: out.append((leaf,tgt["id"],kind,n,9,0,0,0,9)); continue
            p=C.nearest_point_on_axis(loc["p0"],loc["d"],ref["cut"]); v=(M@np.r_[p,1])[:3]-b; err=np.linalg.norm(v-(v@d)*d)
            out.append((leaf,tgt["id"],kind,n,1e3*loc["rms"],2e3*loc["r"],np.degrees(np.arccos(min(1,abs(loc["d"]@ref["dir"])))),loc["n"],1e3*err))
    k=[o for o in out if o[0]==leaf and o[2]=="right"]; print(run,leaf,tgt["id"],"residual %.2f-%.2f"%(min(o[4] for o in k),max(o[4] for o in k)),"true error median %.2f max %.2f mm"%(np.median([o[8] for o in k]),max(o[8] for o in k)),flush=True)
import pickle; pickle.dump(SAVE,open(os.environ["J"]+f"/step6/clouds_{run}.pkl","wb"))
json.dump(out,open(f"{J}/step6/rms_{run}.json" if (J:=os.environ["J"]) else "","w"),default=float)

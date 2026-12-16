# replay of the alignment measurements of one leaf: true arm + base pose of the run, rendered depth, measure_cut as the gateway calls it
import sys,os,json,glob,collections,time,numpy as np,warnings; warnings.filterwarnings("ignore")
from cam_gateway_offline import *
from greenhouse_perception.optionb_core import refit_local,PETIOLE_D
run,leaf=sys.argv[1],sys.argv[2]; R=os.path.expanduser(f"~/.ros/a5_runs/{run}/"); E=[]
for l in open(R+"events.jsonl"):
    try: E.append(json.loads(l))
    except ValueError: pass
kin,fk=C.make_camera_fk(open(R+"model/robot_mission.urdf").read()); mir=MirrorModel(R+"model/robot_mission.xml","d405_color"); intr=Intrinsics.from_fovy(*mir.size,fovy_deg=float(mir.model.cam_fovy[mir.cam_id]))
z=np.load(sorted(glob.glob(R+f"refine_{leaf}_0_*.npz"))[0]); tr=C.Track(leaf,"left" if "left" in leaf else "right",z["cut"],z["junction"],z["dir"],z["stem_xy"])
r,why,note=C.refine_cut(z["cloud"].astype(float),tr,z["cam"][:3,3],C.CamConfig()); tref=float(glob.glob(R+f"refine_{leaf}_0_*.npz")[0].split("_")[-1][:-4])/1e3
t0=min(e["t_sim"] for e in E if e.get("event")=="align_start" and e["t_sim"]>tref); t1=min(e["t_sim"] for e in E if e.get("event")=="align_end" and e["t_sim"]>t0)
js=[e for e in E if e["src"]=="js" and t0+.5<e["t_sim"]<t1]; gt=[e for e in E if e["src"]=="gt"]; g=min(gt,key=lambda e:abs(e["t_sim"]-t0))
man=json.load(open(R+"model/robot_mission.aisle.json")); cut=[json.loads(l)for l in open(R+"leaf_cut.events.jsonl")]
for a in man["areas"]:
    for s in a["sides"]:
        for t in a["sides"][s]:
            if any(c["leaf"]==t["id"] and c["t"]<t0 for c in cut): mir.set_free(t["leaf_body"],[0,0,-5.0],[1.0,0,0,0])
a=mir._free["base_link"]; mir.data.qpos[a:a+7]=[g["x"],g["y"],g["z"],*g["q"]]
st=[e for e in E if e.get("kind")=="station" and e["t_sim"]<t0][-1]["xy"]       # odometry position of the stop: the frame of the saved clouds
M=[]; rng=np.random.default_rng(1); zax=np.array([0,0,1.0])
for n in range(60):
    e=js[int(rng.integers(len(js)))]; mir.set_joints(ARM_JOINTS,e["q"][:4]); mir.update(); d=depth_from_mm16(depth_to_mm16(mir.render_depth(),DEPTH_RANGE_M)); Tc=T_odom_cam(fk,kin,e["q"][:4],st).copy()
    if n>=20: Tc[:3,3]+=rng.normal(0,0.0003,3)                  # last 40: 0.3 mm pose jitter
    cl=C.cloud_from_depth(d,intr,Tc,1,C.CamConfig().max_range); w=time.perf_counter(); loc=refit_local(cl,r["junction"],r["dir"]); dt=time.perf_counter()-w
    if loc is None: M.append((n,9,0,0,0,dt,0)); continue
    p=C.measure_cut(cl,r); M.append((n,1e3*loc["rms"],2e3*loc["r"],np.degrees(np.arccos(min(1,abs(loc["d"]@r["dir"])))),loc["n"],dt,p is not None))
M=np.array(M)
for nm,m in (("exact",M[:20]),("0.3 mm jitter",M[20:])): print(run,leaf,nm,"accepted %d/%d"%(m[:,6].sum(),len(m)),"| rms mm %.3f-%.3f (limit 0.350)"%(m[:,1].min(),m[:,1].max()),"| diameter %.2f-%.2f (3-7)"%(m[:,2].min(),m[:,2].max()),"| angle %.1f-%.1f (max 10)"%(m[:,3].min(),m[:,3].max()),"| points %d"%np.median(m[:,4]),"cloud",len(cl),"| fit s %.2f-%.2f"%(m[:,5].min(),m[:,5].max()))

import sys, time, json, numpy as np, mujoco; sys.path.insert(0, "tools/tomato_aisle"); import soft_leaf_test as T
m, d = T.load(sys.argv[1]); man = json.load(open(sys.argv[1][:-4] + ".aisle.json")); d.qpos[m.joint("base_free").qposadr[0]] += man["areas"][0]["stop_pose"]["x"]; mujoco.mj_forward(m, d); A = T.Arm(m, d)
w = []; t0 = [time.perf_counter(), d.time]
def hook():
    if int(d.time * 1000) % 500 == 0: w.append((round((d.time - t0[1]) / (time.perf_counter() - t0[0]), 2), d.ntree_awake, d.ncon)); t0[0], t0[1] = time.perf_counter(), d.time
for goal in ([0.25, 0.9, 0.5, 0.6], [0.25, 1.4, 0.2, 0.6], [0.10, 1.4, 0.2, 0.6], [0.25, 0.0, 0.0, 0.3]): A.to(np.array(goal), 3.0, hook)
r = [x[0] for x in w[1:]]; print("physics-only real-time factor per 0.5 s while sweeping: min", min(r), "median", float(np.median(r)), "| awake bodies max", max(x[1] for x in w), "contacts max", max(x[2] for x in w))

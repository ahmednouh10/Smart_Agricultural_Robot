#!/usr/bin/env python3
"""Blade armature + stop stiffness check (config/mujoco_model.yaml shear:, approved 2026-11-22). Venv ~/venvs/mujoco4:
  python tools/mujoco_mission/blade_armature_check.py <model generated with --shear effort>
BEFORE = same model with the blade armature 0 and MuJoCo's default solreflimit/solimplimit; AFTER = as generated.
Blade armature / limit-stiffness selection: approved blade_controller law emulated at 1 kHz (p1 i10 d0.01 i_clamp
1.566, |u| <= 1.566) on the generated --shear effort model (approved mimic solref/solimp). Petiole stand-in: the blade
lower limit is raised to 0.05 rad for 2 s (both jaws), then restored (the cut)."""
import sys, mujoco, numpy as np
path = sys.argv[1]; P, I, D, IC, UMAX = 1.0, 10.0, 0.01, 1.566, 1.566
def run(arm, lim, mode):
    m = mujoco.MjModel.from_xml_path(path); d = mujoco.MjData(m)
    jl, jr = m.joint("left_blade_joint"), m.joint("right_blade_joint")
    for j in (jl, jr):
        if arm is not None: m.dof_armature[j.dofadr[0]] = arm
        if lim: m.jnt_solref[j.id] = lim[0]; m.jnt_solimp[j.id][:3] = lim[1]
    mujoco.mj_resetDataKeyframe(m, d, m.key("stow").id)
    a = m.actuator("right_blade_joint").id; qa, qb = jr.qposadr[0], jl.qposadr[0]; va = jr.dofadr[0]
    start, goal = (0.1745, 0.0) if mode != "open" else (0.0, 0.1745)
    d.qpos[qa] = d.qpos[qb] = start; mujoco.mj_forward(m, d)
    integ = 0.0; out = []; T = 2.0 if mode == "cut" else 0.0
    if mode == "cut":
        for j in (jl, jr): m.jnt_range[j.id][0] = 0.05
    for k in range(4000):
        t = k * m.opt.timestep
        if mode == "cut" and abs(t - T) < 1e-9:
            for j in (jl, jr): m.jnt_range[j.id][0] = 0.0
        e = goal - d.qpos[qa]; integ += e * m.opt.timestep
        u = float(np.clip(P * e + np.clip(I * integ, -IC, IC) - D * d.qvel[va], -UMAX, UMAX))
        d.ctrl[:] = 0; d.ctrl[a] = u
        mujoco.mj_step(m, d); out.append((t, d.qpos[qa], d.qpos[qb], d.qvel[va], u))
    o = np.array(out)
    if mode == "close":
        i = int(np.argmax(o[:, 1] <= 0.0035)); 
        return f"close: t98={o[i,0]:.3f}s vmax={np.abs(o[:,3]).max():.2f} past0 {-o[:,1].min():.4f}/{-o[:,2].min():.4f} viol {np.abs(o[:,1]-o[:,2]).max():.4f}"
    if mode == "open":
        return f"open: past stop {o[:,1].max()-0.1745:.4f}/{o[:,2].max()-0.1745:.4f}"
    b = o[(o[:, 0] > 1.5) & (o[:, 0] < T)]; r = o[o[:, 0] >= T]
    return f"cut: blocked u={b[-1,4]:.2f} q={b[-1,1]:.4f}/{b[-1,2]:.4f}; past0 after release {-r[:,1].min():.4f}/{-r[:,2].min():.4f} vmax {np.abs(r[:,3]).max():.2f}"
for name, arm, lim in (("BEFORE (armature 0, default stops)", 0.0, ((0.02, 1), (0.9, 0.95, 0.001))), ("AFTER (as generated)", None, None)):
    print(name, "|", run(arm, lim, "close"), "|", run(arm, lim, "open"), "|", run(arm, lim, "cut"), flush=True)

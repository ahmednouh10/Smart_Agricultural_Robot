"""MuJoCo feature smoke test for MUJOCO_BASE_PLAN.md (F3, F7): rolling friction (condim 6), general actuator on a fixed tendon (open differential), sensors, rendering. No window is opened. Run with the Track B Python: ~/venvs/mujoco4/bin/python mujoco_smoke_test.py"""
import os, sys, math, numpy as np, mujoco
print("mujoco", mujoco.__version__, "| numpy", np.__version__, "| python", sys.version.split()[0])
# 1) rolling friction (condim 6): a wheel rolling on a plane must decelerate at ~ g * mu_roll / r ... compare roll on/off
XML = """<mujoco><option timestep="0.001" cone="elliptic"/>
<worldbody><geom name="floor" type="plane" size="5 5 .1" condim="6" friction="1 0.005 {roll}"/>
<body name="wheel" pos="0 0 0.103"><freejoint/><geom type="cylinder" size="0.103 0.02" euler="90 0 0" mass="5" condim="6" friction="1 0.005 {roll}"/></body>
</worldbody></mujoco>"""
def coast(roll):
    m = mujoco.MjModel.from_xml_string(XML.format(roll=roll)); d = mujoco.MjData(m)
    d.qvel[0] = 0.5; d.qvel[4] = 0.5 / 0.103             # rolling without slip along x
    mujoco.mj_forward(m, d); v0 = d.qvel[0]
    for _ in range(500): mujoco.mj_step(m, d)
    return (v0 - d.qvel[0]) / 0.5                          # mean deceleration over 0.5 s
a_on, a_off = coast(0.0103), coast(0.0)
print(f"rolling friction: decel with mu_roll 0.0103 m = {a_on:.3f} m/s2, with 0 = {a_off:.4f} m/s2")
# 2) general actuator with a velocity bias (DC-motor line) on a fixed tendon (open differential)
XML2 = """<mujoco><option timestep="0.001"/><worldbody>
<body><joint name="l" type="hinge" axis="0 1 0"/><geom type="cylinder" size=".1 .02" mass="1"/></body>
<body pos="1 0 0"><joint name="r" type="hinge" axis="0 1 0"/><geom type="cylinder" size=".1 .02" mass="1"/></body></worldbody>
<tendon><fixed name="diff"><joint joint="l" coef="0.5"/><joint joint="r" coef="0.5"/></fixed></tendon>
<actuator><general tendon="diff" gear="120" ctrlrange="-1 1" gainprm="0.2644" biasprm="0 0 -0.000505"/></actuator></mujoco>"""
m = mujoco.MjModel.from_xml_string(XML2); d = mujoco.MjData(m); d.ctrl[0] = 1.0
mujoco.mj_forward(m, d); f0 = d.actuator_force[0]; tl, tr = d.qfrc_actuator[0], d.qfrc_actuator[1]
print(f"tendon actuator: stall force {f0:.4f} (expect 0.2644), wheel torques L/R {tl:.3f}/{tr:.3f} (ratio {tl/tr:.3f})")
# 3) sensors exist
XML3 = XML.format(roll=0.0103).replace("</worldbody>", "</worldbody><sensor><framelinvel objtype=\"body\" objname=\"wheel\"/></sensor>").replace('<freejoint/>', '<freejoint/><site name="s"/>')
XML3 = XML3.replace("</sensor>", "<force site=\"s\"/><torque site=\"s\"/></sensor>")
m = mujoco.MjModel.from_xml_string(XML3); print("sensors compiled:", m.nsensor)
# 4) offscreen rendering backends
for gl in ("egl", "osmesa", "glfw"):
    r = os.system(f"MUJOCO_GL={gl} {sys.executable} -c \"import mujoco;m=mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom type=\\'sphere\\' size=\\'.1\\'/></worldbody></mujoco>');r=mujoco.Renderer(m,64,64);d=mujoco.MjData(m);r.update_scene(d);print('{gl} render ok', r.render().shape)\" 2>/dev/null | tail -1")
try:
    import glfw; print("glfw python module present (interactive viewer: python -m mujoco.viewer)")
except Exception as e: print("glfw module MISSING:", e)

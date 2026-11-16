#!/usr/bin/env python3
"""Cut infected leaves with the shear in the greenhouse world (needs a display for the still images).

    python3 tools/leaf_cut_test.py [n_leaves]        # default 3

For each chosen leaf: drive beside it, tilt the shear 60 deg nose-down over the leaf stalk (jaws open), lower the jaws
around the stalk, close the shear. (The jaws close in the wrist's x-y plane, so a stalk is cut only if it crosses that
plane: the wrist must be pitched down for the nearly horizontal leaf stalks. At 90 deg the shear would reach only
0.41 m from the aisle centre, 9 cm short of the stems; at 60 deg it reaches 0.48 m.) The LeafCutPlugin breaks the stalk joint when both jaws press with the cut
force; the leaf then falls. A leaf is counted as cut when /leaf_cut reports it and its model has dropped.
Also prints how many of the infected leaves are cuttable at all from the aisles (reach and stalk direction).
Output: sim_results/leaf_cut/ (results.json, stills)
"""
import glob, json, math, os, shutil, subprocess, sys, time
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as V
import check_reach as R

OUT = os.path.join(V.WS, "sim_results", "leaf_cut"); os.makedirs(OUT, exist_ok=True); V.OUT = OUT
P = json.load(open(R.PARAMS))
INFO = json.load(open(os.path.join(os.path.dirname(R.PARAMS), "meshes", "crop_info.json")))
JAW = np.array([0.152, -0.0583, 0.0, 1.0])     # point between the open jaws, 36 mm ahead of the pivots (wrist_link frame)
PITCH = math.radians(60)                       # wrist pitch, nose down
PRE = 0.045                                    # start this far above the stalk
MAX_ANGLE = math.radians(40)                   # stalk direction within this angle of "towards the aisle"
SHOTS = "/tmp/gh_shots"


def base_tf(x, y=0.0, yaw=0.0, z=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return R.tf([x, y, z], np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]))


def jaw_world(rb, Tb, lift, q1, q2):
    W = Tb @ rb.pose("wrist_link", {"lift_joint": lift, "shoulder_joint": q1, "elbow_joint": q2, "wrist_pitch_joint": PITCH})
    return (W @ JAW)[:3], W[:3, 2]             # jaw point, normal of the jaw plane


def cut_point(lf, s=None):
    """Point on the stalk, s metres from the stem (default: 60 % of the stalk collision length)."""
    s = lf["stalk_from"] + 0.6 * (lf["stalk_to"] - lf["stalk_from"]) if s is None else s
    th, az = lf["stalk_angle"], lf["az"]; b = np.array(lf["petiole_base"])
    return b + s / math.cos(th) * np.array([math.cos(az) * math.cos(th), math.sin(az) * math.cos(th), math.sin(th)])


def solve(rb, lf, aisle_y=0.0):
    """Robot x and arm joints that put the open jaws around the stalk, jaw plane across the stalk. None if out of reach."""
    lim = rb.limits; tgt = cut_point(lf) - np.array([0, aisle_y, 0]); d = np.array([math.cos(lf["az"]), math.sin(lf["az"]), 0.0])
    side = 1.0 if tgt[1] > 0 else -1.0
    def res(u):
        p, n = jaw_world(rb, base_tf(u[0]), u[1], u[2], u[3])
        nh = math.hypot(n[0], n[1])                                   # jaw-plane normal, horizontal part, along the stalk
        return [*(p - tgt), 0.05 * (n[0] * d[1] - n[1] * d[0]) / nh]
    lo = [-0.5, lim["lift_joint"][0] + 0.03, lim["shoulder_joint"][0], lim["elbow_joint"][0]]   # 3 cm lift margin for alignment
    hi = [P["row_x_start"] + P["row_length"], lim["lift_joint"][1] - PRE, lim["shoulder_joint"][1], lim["elbow_joint"][1]]
    best = None
    for q1, q2 in ((side * 1.2, side * 0.3), (side * 1.4, -side * 0.4), (side * 0.9, side * 0.8)):
        r = least_squares(res, [tgt[0] - 0.15, 0.2, q1, q2], bounds=(lo, hi))
        err = float(np.linalg.norm(r.fun[:3])); ang = abs(math.asin(max(-1, min(1, r.fun[3] / 0.05))))
        if err < 5e-4 and ang < math.radians(25) and (best is None or ang < best[1]): best = (r.x, ang)
    return best


def candidates(rb):
    """Infected leaves the shear can cut from an aisle: stalk pointing towards the aisle and the cut point within reach."""
    out = []
    for lf in INFO["infected_leaves"]:
        y = lf["petiole_base"][1]
        for ya in P["aisle_centres"]:
            if abs(abs(y - ya) - (P["aisle_width"] / 2 + P["line_from_edge"])) > 0.05: continue      # not a line beside this aisle
            to_aisle = math.atan2(ya - y, 0.0); dev = abs((lf["az"] - to_aisle + math.pi) % (2 * math.pi) - math.pi)
            sol = solve(rb, lf, ya) if dev <= MAX_ANGLE else None
            out.append(dict(leaf=lf, aisle=ya, towards_aisle=dev <= MAX_ANGLE, sol=sol))
    return out


def gz_pose(name):
    o = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True).stdout.split()
    return [float(v) for v in o[:6]] if len(o) >= 6 else None


def main():
    n_cut = int(sys.argv[1]) if len(sys.argv) > 1 else 3
    rb = R.Robot(R.load_urdf()); cands = candidates(rb)
    beside = len(cands); toward = sum(c["towards_aisle"] for c in cands); ok = [c for c in cands if c["sol"] is not None]
    summary = dict(infected_leaves=len(INFO["infected_leaves"]), on_lines_beside_an_aisle=beside,
                   stalk_towards_aisle_within_40deg=toward, cuttable_reach_and_direction=len(ok))
    print(json.dumps(summary))
    if not ok: sys.exit("no cuttable leaf")
    results = []
    for aisle in sorted({c["aisle"] for c in ok}, reverse=True):         # one simulation per aisle, leaves in driving order
        todo = sorted([c for c in ok if c["aisle"] == aisle], key=lambda c: c["sol"][0][0])[:max(0, n_cut - len(results))]
        if todo: results += run_aisle(rb, aisle, todo)
    summary["tested"] = len(results); summary["cut"] = sum(r["cut"] for r in results); summary["leaves"] = results
    json.dump(summary, open(os.path.join(OUT, "results.json"), "w"), indent=1)
    print(f"cut {summary['cut']} of {summary['tested']} tested leaves")


def run_aisle(rb, aisle, todo):

    import rclpy
    from rclpy.action import ActionClient
    from control_msgs.action import GripperCommand
    from std_msgs.msg import String
    shutil.rmtree(SHOTS, ignore_errors=True); lim = rb.limits
    world = os.path.join(V.WS, "src", "greenhouse_robot_bringup", "worlds", "greenhouse_camera.world")
    p = V.start_sim(0.0, 0.5, extra=[f"world:={world}", f"spawn_y:={aisle}"]); Pr = V.Probe()
    cuts = []; Pr.n.create_subscription(String, "/leaf_cut", lambda m: cuts.append(m.data), 10)
    grip = ActionClient(Pr.n, GripperCommand, "/blade_controller/gripper_cmd"); grip.wait_for_server(timeout_sec=20)

    def shear(pos, wait):
        g = GripperCommand.Goal(); g.command.position = float(pos); g.command.max_effort = 1.566   # FT5835M per blade (motors.yaml)
        grip.send_goal_async(g); Pr.spin(wait, v=0.0)

    def shot(tag, at):
        """Move two still cameras to the leaf and save their latest frames."""
        x, y, z = at; s = 1.0 if y > aisle else -1.0
        subprocess.run(["gz", "model", "-m", "cam_side", "-x", f"{x + 0.45}", "-y", f"{y - s * 0.30}", "-z", f"{z + 0.10}",
                        "-R", "0", "-P", "0.15", "-Y", f"{math.atan2(s * 0.30, -0.45)}"])
        subprocess.run(["gz", "model", "-m", "cam_top", "-x", f"{x}", "-y", f"{y - s * 0.12}", "-z", f"{z + 0.55}", "-R", "0", "-P", "1.5707", "-Y", "0"])
        Pr.spin(2.6, v=0.0)
        for cam in ("side", "top"):
            files = sorted(glob.glob(os.path.join(SHOTS, cam, "*.jpg")), key=os.path.getmtime)
            if files: shutil.copy(files[-1], os.path.join(OUT, f"{tag}_{cam}.jpg"))

    results = []
    try:
        Pr.spin(3.0, v=0.0); shear(0.1745, 1.5)
        Pr.arm_goal([(4.0, [0.0, 0, 0, PITCH], None)])
        lift_now = 0.0
        for k, c in enumerate(todo):
            lf = c["leaf"]; u = c["sol"][0]; tgt = cut_point(lf); name = lf["name"]
            end = time.time() + 90                                                  # drive beside the leaf
            while time.time() < end and Pr.gt[-1][1].pose.pose.position.x < u[0] - 0.05: Pr.spin(0.05, v=0.2)
            Pr.spin(2.0, v=0.0)
            m = Pr.gt[-1][1].pose.pose; yaw = math.atan2(2 * m.orientation.w * m.orientation.z, 1 - 2 * m.orientation.z ** 2)
            Tb = base_tf(m.position.x, m.position.y, yaw, m.position.z)
            lim = rb.limits                                                         # arm joints for the real base pose
            r = least_squares(lambda q: jaw_world(rb, Tb, *q)[0] - tgt, u[1:], bounds=([lim["lift_joint"][0], -1.57, -2.5], [lim["lift_joint"][1] - PRE, 1.57, 2.5]))
            lift, q1, q2 = r.x; reach_err = float(np.linalg.norm(r.fun))
            z0 = gz_pose(name)
            t_lift = max(2.0, abs(lift + PRE - lift_now) / 0.035)
            Pr.arm_goal([(t_lift, [lift + PRE, 0, 0, PITCH], None)])               # lift first, arm still along the aisle
            Pr.arm_goal([(4.0, [lift + PRE, q1, q2, PITCH], None)])                # swing over the stalk, jaws open
            shot(f"{name}_1_above", tgt)
            Pr.arm_goal([(2.5, [lift, q1, q2, PITCH], None)]); Pr.spin(1.0, v=0.0) # lower the jaws around the stalk
            # fine alignment (on the robot: from the eye-in-hand camera): measure where the jaws really are, shift the
            # command by the error, repeat. The effort controllers stop within their goal tolerance (0.03 rad = 15 mm here).
            cmd = np.array([lift, q1, q2]); align = []
            for it in range(6):
                msg = Pr.js[-1][1]; q = dict(zip(msg.name, msg.position))
                jaw = (Tb @ rb.pose("wrist_link", q) @ JAW)[:3]; err = jaw - tgt; align.append(round(float(np.linalg.norm(err)) * 1000, 1))
                if np.linalg.norm(err) < 0.002: break
                aim = jaw_world(rb, Tb, *cmd)[0] - err                                  # where the command must point
                r2 = least_squares(lambda u: jaw_world(rb, Tb, *u)[0] - aim, cmd,
                                   bounds=([lim["lift_joint"][0], -1.57, -2.5], [lim["lift_joint"][1], 1.57, 2.5]))
                cmd = r2.x; Pr.arm_goal([(1.5, [*cmd, PITCH], None)]); Pr.spin(1.0, v=0.0)
            shot(f"{name}_2_around", tgt)
            shear(0.0, 3.0)                                                        # close: squeeze the stalk
            Pr.spin(1.0, v=0.0); shot(f"{name}_3_closed", tgt)
            shear(0.1745, 1.5)
            Pr.arm_goal([(2.5, [lift + PRE, q1, q2, PITCH], None)])                # lift the shear away from the plant
            z1 = gz_pose(name)                                                     # leaf: fell, or carried in the jaws?
            Pr.arm_goal([(3.0, [lift + PRE, q1, q2, 0.0], None)]); shear(0.1745, 2.0)   # level the shear: release
            z2 = gz_pose(name); shot(f"{name}_4_released", tgt)
            Pr.arm_goal([(4.0, [lift + PRE, 0, 0, PITCH], None)]); lift_now = lift + PRE
            moved = float(np.linalg.norm(np.array(z1[:3]) - np.array(z0[:3]))) if z0 and z1 else None
            dropped = (z0[2] - z2[2]) if z0 and z2 else None
            cut_msg = next((m for m in cuts if m.split()[0] == name), None)
            fate = ("fell" if dropped is not None and dropped > 0.05 else "held in the jaws" if moved and moved > 0.03 else "not moved")
            results.append(dict(leaf=name, aisle_y=aisle, aisle_side="left" if tgt[1] > aisle else "right", cut_point=[round(float(v), 3) for v in tgt],
                                distance_from_stem_mm=round(float(np.linalg.norm(tgt - np.array(lf["petiole_base"]))) * 1000),
                                jaw_position_error_mm=[round(float(v) * 1000, 1) for v in (jaw - tgt)],
                                ik_error_mm=round(reach_err * 1000, 2), alignment_error_mm=align, cut_message=cut_msg,
                                leaf_moved_from_plant_m=round(moved, 3) if moved is not None else None,
                                leaf_height_drop_after_release_m=round(dropped, 3) if dropped is not None else None, leaf_fate=fate,
                                cut=bool(cut_msg and name in cut_msg and moved is not None and moved > 0.03)))
            print(json.dumps(results[-1]), flush=True)
    finally:
        Pr.close(); V.stop_sim(p)
    return results


if __name__ == "__main__":
    main()

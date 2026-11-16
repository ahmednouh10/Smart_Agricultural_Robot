#!/usr/bin/env python3
"""Test the robot in the greenhouse world and save still images (needs a display: DISPLAY / XAUTHORITY set).

    python3 tools/greenhouse_shots.py

Runs worlds/greenhouse_camera.world headless (the cameras render in gzserver), then:
  1. checks the robot rests stably on the soil,
  2. drives to station 2, raises the lift to its top, reaches left and right; the cutting point (tcp) position in the
     world is computed from the measured joint angles and the ground-truth base pose and compared with the plant line
     and the plant top,
  3. drives to the end of the aisle with no steering correction and reports the lateral drift.
Output: sim_results/greenhouse/*.jpg and results.json
"""
import glob, json, math, os, shutil, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as V
import check_reach as R

OUT = os.path.join(V.WS, "sim_results", "greenhouse"); os.makedirs(OUT, exist_ok=True)
V.OUT = OUT
P = json.load(open(R.PARAMS))
SHOTS = "/tmp/gh_shots"


def base_pose(P_):
    m = P_.gt[-1][1].pose.pose; q = m.orientation
    Rm = np.array([[1 - 2 * (q.y ** 2 + q.z ** 2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                   [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x ** 2 + q.z ** 2), 2 * (q.y * q.z - q.x * q.w)],
                   [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x ** 2 + q.y ** 2)]])
    return R.tf([m.position.x, m.position.y, m.position.z], Rm)


def tcp_world(P_, rb):
    msg = P_.js[-1][1]; q = dict(zip(msg.name, msg.position))
    return (base_pose(P_) @ rb.pose("tcp", q))[:3, 3]


def grab(tag):
    time.sleep(0.2)
    for cam in ("overview", "aisle", "side", "top"):
        files = sorted(glob.glob(os.path.join(SHOTS, cam, "*.jpg")), key=os.path.getmtime)
        if files: shutil.copy(files[-1], os.path.join(OUT, f"{tag}_{cam}.jpg"))


def main():
    shutil.rmtree(SHOTS, ignore_errors=True)
    rb = R.Robot(R.load_urdf()); res = {}
    world = os.path.join(V.WS, "src", "greenhouse_robot_bringup", "worlds", "greenhouse_camera.world")
    p = V.start_sim(0.0, 0.5, extra=[f"world:={world}"]); Pr = V.Probe()
    try:
        Pr.spin(4.0, v=0.0)
        m = Pr.gt[-1][1].pose.pose
        res["rest"] = dict(z_mm=round(m.position.z * 1000, 2), y_mm=round(m.position.y * 1000, 2))
        xs = P["row_x_start"] + 0.25 - 0.144 + 4 * P["plant_spacing"]
        end = time.time() + 60
        while time.time() < end and Pr.gt[-1][1].pose.pose.position.x < xs - 0.012: Pr.spin(0.1, v=0.2)
        Pr.spin(1.5, v=0.0)
        Pr.arm_goal([(11.0, [0.42, 0, 0, 0], None)]); grab("lift_up")
        y_line = P["aisle_width"] / 2 + P["line_from_edge"]; z_top = P["bed_height"] + P["plant_height_max"]
        for side, q1 in (("left", 1.5708), ("right", -1.5708)):
            Pr.arm_goal([(4.0, [0.42, q1, 0, 0], None)]); Pr.spin(2.5, v=0.0)
            t = tcp_world(Pr, rb); grab(f"reach_{side}")
            res[f"reach_{side}"] = dict(tcp_world=[round(float(c), 3) for c in t], lateral_from_aisle_centre=round(abs(float(t[1])), 3),
                                        plant_line=y_line, margin_line_mm=round((abs(float(t[1])) - y_line) * 1000),
                                        tcp_height=round(float(t[2]), 3), plant_top=z_top, margin_top_mm=round((float(t[2]) - z_top) * 1000))
        Pr.arm_goal([(4.0, [0.42, 0, 0, 0], None)])
        x_end = P["row_x_start"] + P["row_length"] - 1.0; end = time.time() + 120
        while time.time() < end and Pr.gt[-1][1].pose.pose.position.x < x_end: Pr.spin(0.1, v=0.2)
        Pr.spin(1.5, v=0.0); m = Pr.gt[-1][1].pose.pose
        tg, xg, vg = Pr.ground()
        yaw = math.degrees(math.atan2(2 * (m.orientation.w * m.orientation.z), 1 - 2 * m.orientation.z ** 2))
        res["aisle_drive"] = dict(x_end=round(m.position.x, 2), lateral_drift_mm=round(m.position.y * 1000, 1), yaw_deg=round(yaw, 2),
                                  clearance_mm=round((P["aisle_width"] / 2 - P["robot_half_width"]) * 1000),
                                  cruise_speed=round(float(np.median(vg[vg > 0.1])), 3))
        grab("row_end")
    finally:
        Pr.close(); V.stop_sim(p)
    json.dump(res, open(os.path.join(OUT, "results.json"), "w"), indent=1)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()

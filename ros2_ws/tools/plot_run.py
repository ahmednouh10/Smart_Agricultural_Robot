#!/usr/bin/env python3
"""Plot a driving run from a rosbag2 bag (recorded with sim.launch.py mode:=effort).

Usage:  python3 tools/plot_run.py <bag_dir> [out_dir] [cutoff_hz]
Needs:  /ground_truth (nav_msgs/Odometry), /joint_states (with effort), /ft/<wheel>_wheel_joint (WrenchStamped).
Output: <out_dir>/run_motion.png   displacement and speed (ground truth)
        <out_dir>/run_wheels.png   per wheel: normal force, wheel torque, wheel angular speed
        a summary table (mean while cruising, peak over the run) printed as markdown.
Signals are low-pass filtered with a 2nd-order Butterworth filter (zero phase), as in the reference paper.
"""
import os
import sys

import matplotlib
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.signal import butter, filtfilt

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

WHEELS = ["rear_left", "rear_right", "front_left", "front_right"]
WHEEL_MASS = {"rear": 1.560, "front": 1.439}   # kg, from the URDF (wheel link below the FT joint)
G = 9.81


def read_bag(path):
    """Return {topic: [(t_sim, msg), ...]} using the message header stamps (simulation time)."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = {}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if hasattr(msg, "header"):
            data.setdefault(topic, []).append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg))
    return data


def lowpass(x, fs, fc):
    b, a = butter(2, fc / (fs / 2))
    return filtfilt(b, a, x) if len(x) > 12 else x


def main():
    bag = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(bag))
    fc = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
    d = read_bag(bag)

    # ground truth: displacement along the path and speed
    gt = d["/ground_truth"]
    t0 = gt[0][0]
    tg = np.array([t for t, _ in gt]) - t0
    xy = np.array([[m.pose.pose.position.x, m.pose.pose.position.y] for _, m in gt])
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
    fs_g = 1 / np.median(np.diff(tg))
    speed = lowpass(np.array([np.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y) for _, m in gt]), fs_g, fc)
    cruise = speed > 0.9 * np.percentile(speed, 95)          # steady-speed window

    # joint states: wheel angle, angular speed, torque
    js = d["/joint_states"]
    tj = np.array([t for t, _ in js]) - t0
    names = js[0][1].name
    col = lambda j, f: np.array([getattr(m, f)[names.index(j)] for _, m in js])
    fs_j = 1 / np.median(np.diff(tj))

    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    ax[0].plot(tg, dist); ax[0].set_ylabel("displacement [m]")
    ax[1].plot(tg, speed); ax[1].set_ylabel("speed [m/s]"); ax[1].set_xlabel("time [s]")
    for a in ax: a.grid(lw=0.3)
    ax[0].set_title("Ground truth (gazebo_ros_p3d)")
    plt.tight_layout(); plt.savefig(os.path.join(out, "run_motion.png"), dpi=90); plt.close()

    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    rows = []
    in_cruise = lambda t: np.interp(t, tg, cruise.astype(float)) > 0.5
    for w in WHEELS:
        j = f"{w}_wheel_joint"
        ft = d[f"/ft/{j}"]
        tf = np.array([t for t, _ in ft]) - t0
        F = np.array([[m.wrench.force.x, m.wrench.force.z] for _, m in ft])
        q = np.interp(tf, tj, col(j, "position"))
        # FT gives the force of the wheel on its parent, in the (spinning) wheel frame: rotate about y to the parent
        fz_parent = -np.sin(q) * F[:, 0] + np.cos(q) * F[:, 1]
        normal = lowpass(WHEEL_MASS[w.split("_")[0]] * G + fz_parent, 1 / np.median(np.diff(tf)), fc)
        torque = lowpass(col(j, "effort"), fs_j, fc)
        omega = lowpass(col(j, "velocity"), fs_j, fc)
        ax[0].plot(tf, normal, label=w); ax[1].plot(tj, torque, label=w); ax[2].plot(tj, omega, label=w)
        cn, cj = in_cruise(tf), in_cruise(tj)
        rows.append((w, normal[cn].mean(), normal.max(), torque[cj].mean(), np.abs(torque).max(),
                     omega[cj].mean(), np.abs(omega).max()))
    ax[0].set_ylabel("normal force [N]"); ax[1].set_ylabel("wheel torque [N m]")
    ax[2].set_ylabel("wheel speed [rad/s]"); ax[2].set_xlabel("time [s]")
    for a in ax: a.grid(lw=0.3); a.legend(fontsize=8, ncol=4)
    ax[0].set_title(f"Wheels (2nd-order low-pass {fc} Hz)")
    plt.tight_layout(); plt.savefig(os.path.join(out, "run_wheels.png"), dpi=90); plt.close()

    print(f"distance {dist[-1]:.3f} m in {tg[-1]:.1f} s; cruise speed mean {speed[cruise].mean():.3f} m/s, peak {speed.max():.3f} m/s")
    print("| wheel | normal force mean / peak [N] | torque mean / peak [N m] | speed mean / peak [rad/s] |")
    print("|---|---|---|---|")
    for w, nm, npk, tm, tpk, om, opk in rows:
        print(f"| {w} | {nm:.1f} / {npk:.1f} | {tm:.2f} / {tpk:.2f} | {om:.2f} / {opk:.2f} |")
    print(f"plots: {os.path.join(out, 'run_motion.png')}, {os.path.join(out, 'run_wheels.png')}")


if __name__ == "__main__":
    main()

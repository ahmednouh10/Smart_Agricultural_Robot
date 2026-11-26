"""Shared helpers of the deployable-sim tools (rig, campaign runner, demo): the fixed campaign domain and the optional flow_monitor window.

  CAMPAIGN_DOMAIN = 80: every campaign run uses this ROS_DOMAIN_ID, printed at each run start, so
  `ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor` in a second terminal always sees the run.
"""
import os
import subprocess
import sys
import time

CAMPAIGN_DOMAIN = 80


def set_campaign_domain():
    """Pin ROS_DOMAIN_ID=80 for this process and its children; print it (call at the start of every run, before rclpy.init)."""
    os.environ["ROS_DOMAIN_ID"] = str(CAMPAIGN_DOMAIN)
    print(f"[run] ROS_DOMAIN_ID={CAMPAIGN_DOMAIN} (fixed for all campaign runs; monitor: ROS_DOMAIN_ID={CAMPAIGN_DOMAIN} ros2 run greenhouse_esp32_sim flow_monitor)",
          flush=True)


def monitor_exe():
    import shutil
    from ament_index_python.packages import get_package_prefix
    return os.path.join(get_package_prefix("greenhouse_esp32_sim"), "lib", "greenhouse_esp32_sim", "flow_monitor")


def open_monitor(png=None, png_after=3.0):
    """Start the flow_monitor window (niced, system python) if DISPLAY is set; returns the Popen or None. With png: one headless frame instead."""
    if not png and not os.environ.get("DISPLAY"):
        print("[run] --monitor: DISPLAY is not set, no window", flush=True)
        return None
    cmd = ["nice", "-n", "10", "/usr/bin/python3", monitor_exe()] + (["--png", png, "--png-after", str(png_after)] if png else [])
    return subprocess.Popen(cmd)


def thermal_temp():
    """Host CPU temperature [C] (hwmon k10temp/coretemp first; thermal_zone0 on this laptop is the WiFi chip)."""
    import glob
    best = None
    for h in glob.glob("/sys/class/hwmon/hwmon*"):
        try:
            if open(h + "/name").read().strip() in ("k10temp", "coretemp", "zenpower", "cpu_thermal"):
                for f in glob.glob(h + "/temp*_input"):
                    v = int(open(f).read()) / 1000.0
                    best = v if best is None else max(best, v)
        except (OSError, ValueError):
            pass
    return best

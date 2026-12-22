"""Draw the Pi -> ESP32 COMMAND frame layout (IEEE 754 figure).

Source of every field and size: ros2_ws/src/greenhouse_robot_hardware/include/greenhouse_robot_hardware/protocol.hpp
lines 5-6 (wire format), 78 (MsgType), 104-112 (CommandMsg), 146-150 (put_body order) and hw_config.hpp:39 (7 axes).
Usage: python3 make_packet_fig.py <output.pdf>
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

N_AXES = 7                      # hw_config.hpp:39 kNumAxes
AXIS_BYTES = 4 + 4 + 1          # ref f32, ref_dot f32, cmd u8
HEADER = [("type\nu8 = 0x02", 1, "hdr"), ("seq\nu16", 2, "hdr")]
BODY = [("host_time_us\nu64", 8, "int"), ("t_exec_us\nu64", 8, "int"), ("mode\nu8", 1, "int"), ("outputs\nu8", 1, "int")]
AXES = [(f"axis[{i}]", AXIS_BYTES, "axis") for i in range(N_AXES)]
TAIL = [("crc16\nu16", 2, "crc")]
COLORS = {"hdr": "#d9d9d9", "int": "#f3f3f3", "axis": "#cfe2f7", "crc": "#f7d9c4", "f32": "#9cc3ee", "u8": "#f3f3f3"}

fields = HEADER + BODY + AXES + TAIL
total = sum(b for _, b, _ in fields)
assert total == 86, total       # 1 + 2 + (8 + 8 + 1 + 1 + 7 * 9) + 2

fig, ax = plt.subplots(figsize=(11, 4.2))
ax.set_xlim(0, 100); ax.set_ylim(0, 47); ax.axis("off")

# row 1: whole packet, widths not to scale (axes compressed)
widths = {"hdr": 5.2, "int": 7.6, "axis": 6.4, "crc": 6.0}
x = 1.0
y1 = 27
for name, nbytes, kind in fields:
    w = widths[kind]
    ax.add_patch(FancyBboxPatch((x, y1), w - 0.3, 9, boxstyle="round,pad=0.02,rounding_size=0.6",
                                fc=COLORS[kind], ec="#555555", lw=0.8))
    ax.text(x + (w - 0.3) / 2, y1 + 5.4, name, ha="center", va="center", fontsize=7.2)
    ax.text(x + (w - 0.3) / 2, y1 + 1.4, f"{nbytes} B", ha="center", va="center", fontsize=6.5, color="#444444")
    if name == "axis[1]":
        ax_x1 = x
    x += w
ax.text(1.0, y1 + 16.5, f"COMMAND packet, Pi -> ESP32 ({total} bytes, little-endian), sent 100 times per second",
        fontsize=10, weight="bold", va="center")
ax.annotate("", xy=(x - widths["crc"] - 0.3, y1 + 10.3), xytext=(1.0, y1 + 10.3),
            arrowprops=dict(arrowstyle="<->", color="#a0522d", lw=1))
ax.text((x - widths["crc"]) / 2, y1 + 11.2, "CRC-16/CCITT-FALSE (poly 0x1021) covers type .. payload",
        fontsize=7.5, color="#a0522d", ha="center", va="bottom")

# row 2: one axis set-point, zoomed
y2 = 6
zx = 20
parts = [("ref\nfloat32", 4, "f32"), ("ref_dot\nfloat32", 4, "f32"), ("cmd\nu8", 1, "u8")]
scale = 4.2
for name, nbytes, kind in parts:
    w = nbytes * scale
    ax.add_patch(FancyBboxPatch((zx, y2), w - 0.4, 9, boxstyle="round,pad=0.02,rounding_size=0.6",
                                fc=COLORS[kind], ec="#2f6fb5" if kind == "f32" else "#555555", lw=1.2 if kind == "f32" else 0.8))
    ax.text(zx + (w - 0.4) / 2, y2 + 5.2, name, ha="center", va="center", fontsize=8)
    ax.text(zx + (w - 0.4) / 2, y2 + 1.4, f"{nbytes} B", ha="center", va="center", fontsize=7, color="#444444")
    zx += w
ax.plot([ax_x1, 20], [y1, y2 + 9], color="#999999", lw=0.8, ls="--")
ax.plot([ax_x1 + widths["axis"] - 0.3, zx - 0.4], [y1, y2 + 9], color="#999999", lw=0.8, ls="--")
ax.text(zx + 2, y2 + 6.5, "IEEE 754 binary32 (sign 1 | exponent 8 | fraction 23 bits)\n"
        "same bits on the Pi (C++) and the ESP32 firmware:\n"
        "both compile one shared encoder/decoder (protocol.hpp)", fontsize=8.2, va="center", color="#1d4f8a")
ax.text(1.0, 1.5, "On the wire: COBS(packet) followed by one 0x00 delimiter byte, so a frame boundary is never ambiguous. "
        "A frame with a bad CRC or a broken COBS block is dropped, never executed.", fontsize=7.8, color="#333333")

fig.savefig(sys.argv[1], bbox_inches="tight")

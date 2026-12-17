#!/usr/bin/env python3
"""Render the BT half of a run video: the live BT monitor's view (tools/a5_sim/bt_live_view.py: tree list, status colours, "running:"
path, follow the deepest RUNNING node, result log), replayed from the run's bt_tree.xml + bt_events.jsonl on the simulation clock (t_ros),
so it lines up with the robot render of the same run. No screen capture.

  python3 tools/a5_sim/render_bt.py <run_dir> --t0 67.8 --t1 600 --fps 30 --out bt.mp4"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bt_live_view as V  # noqa: E402  (same tree parser and colours as the live window)
from video_io import Mp4Writer  # noqa: E402

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
ROW_H, INDENT = 21, 11
COLS = [("node", 545), ("type", 150), ("status", 85), ("last result", 95), ("changed [s]", 80)]


class TreeState:
    def __init__(self, nodes):
        self.nodes = [n for n in nodes if n["uid"] is not None]
        self.parent = {n["uid"]: n["parent"] for n in self.nodes}
        self.depth = {n["uid"]: n["depth"] for n in self.nodes}
        self.children = {}
        for n in self.nodes:
            self.children.setdefault(n["parent"], []).append(n["uid"])
        self.open = {n["uid"]: n["depth"] < 3 for n in self.nodes}       # live window: open=depth < 3 at start
        self.label = {n["uid"]: (n["name"] if n["name"] == n["id"].split(":")[-1] else "%s  (%s)" % (n["name"], n["id"].split(":")[-1]))
                      for n in self.nodes}
        self.typ = {n["uid"]: n["id"] for n in self.nodes}
        self.status, self.last, self.changed = {}, {}, {}
        self.log, self.n_ev, self.t0, self.top = [], 0, None, 0
        self.guard_n, self.guard_last = 0, None
        # pinned rows: the guard structure (ancestors of the first SystemHealthy, the guard itself, and the siblings along that path:
        # the Mission subtree next to the guard, the SafeStop subtree next to GuardedMission)
        guard = next((n["uid"] for n in self.nodes if n["id"] == V.GUARD_ID), None)
        pin = set()
        u = guard
        while u is not None:
            pin.add(u)
            for sib in self.children.get(self.parent[u], []):
                if self.parent[u] is not None:
                    pin.add(sib)
            u = self.parent[u]
        self.pinned = [n["uid"] for n in self.nodes if n["uid"] in pin]

    def apply(self, e, t_rel):
        uid, st = e.get("uid"), e.get("status", "")
        if uid not in self.parent:
            return
        self.n_ev += 1
        if st in ("SUCCESS", "FAILURE"):
            self.last[uid] = st
        self.status[uid] = st
        self.changed[uid] = t_rel
        typ = self.typ[uid]
        if typ == V.GUARD_ID and st in ("SUCCESS", "FAILURE"):
            self.guard_n += 1
            self.guard_last = (st, t_rel)
        if V.loggable(typ, st):
            self.log.append("%8.2f  %s %s" % (t_rel, self.label[uid], st))

    def deepest_running(self):
        run = [u for u, s in self.status.items() if s == "RUNNING"]
        return max(run, key=lambda u: self.depth[u]) if run else None

    def follow(self):
        d = self.deepest_running()
        if d is None:
            return None
        u = self.parent[d]
        while u is not None:
            self.open[u] = True
            u = self.parent[u]
        return d

    def visible(self):
        out = []

        def walk(u):
            out.append(u)
            if self.open.get(u, False):
                for c in self.children.get(u, []):
                    walk(c)
        for r in self.children.get(None, []):
            walk(r)
        return out


def tag_colour(s, u):
    st = s.status.get(u, "IDLE")
    tag = st if st != "IDLE" else {"SUCCESS": "IDLE_S", "FAILURE": "IDLE_F"}.get(s.last.get(u), "IDLE")
    return V.COLOURS.get(tag, "#ffffff")


def row(g, s, u, y, w, f):
    g.rectangle([4, y, w - 5, y + ROW_H - 1], fill=tag_colour(s, u))
    ind = 18 + INDENT * s.depth[u]
    if s.children.get(u):
        g.text((ind - 12, y + 3), "v" if s.open.get(u) else ">", font=f, fill="#555555")
    vals = [s.label[u], s.typ[u], s.status.get(u, "IDLE"), s.last.get(u, ""), "%.2f" % s.changed[u] if u in s.changed else ""]
    x = 4
    for (name, cw), v in zip(COLS, vals):
        tx = x + (ind if name == "node" else 6)
        while v and g.textlength(v, font=f) > cw - (tx - x) - 4:
            v = v[:-1]
        g.text((tx, y + 3), v, font=f, fill="#000000")
        x += cw


def draw(s, run_name, w, h, fonts):
    f, fb, fm = fonts
    img = Image.new("RGB", (w, h), "#f0f0f0")
    g = ImageDraw.Draw(img)
    g.text((8, 6), "%s  |  %d nodes  |  events: %d" % (run_name, len(s.parent), s.n_ev), font=fb, fill="#000000")
    d = s.deepest_running()
    path = ""
    if d is not None:
        chain, u = [], d
        while u is not None:
            chain.append(s.label[u].split("  (")[0])
            u = s.parent[u]
        path = "running: " + " > ".join(reversed(chain))
    while path and g.textlength(path, font=f) > w - 16:
        path = "running: ... " + path[len("running: ... ") + 8:] if path.startswith("running: ...") else "running: ... " + path[9:]
    g.text((8, 30), path, font=f, fill="#444444")
    if s.guard_last is not None:
        ok = s.guard_last[0] == "SUCCESS"
        g.text((8, 50), "guard (GuardedMission > %s, re-checked every tick): %s  |  checks: %d  |  last at %.2f s"
               % (V.GUARD_ID, s.guard_last[0], s.guard_n, s.guard_last[1]), font=f, fill="#1d6b2f" if ok else "#b00020")
    y0, log_h = 74, 10 * 17 + 10
    x = 4
    for name, cw in COLS:                                      # column headings
        g.rectangle([x, y0, x + cw - 1, y0 + ROW_H], fill="#e4e4e4", outline="#c8c8c8")
        g.text((x + 6, y0 + 3), name, font=f, fill="#000000")
        x += cw
    # pinned guard rows, then a separator, then the scrolling tree (without the pinned rows)
    pin_top = y0 + ROW_H + 1
    for k, u in enumerate(s.pinned):
        row(g, s, u, pin_top + k * ROW_H, w, f)
    sep = pin_top + len(s.pinned) * ROW_H + 2
    g.line([4, sep, w - 5, sep], fill="#555555", width=2)
    list_top, list_bot = sep + 4, h - log_h - 4
    n_rows = (list_bot - list_top) // ROW_H
    vis = [u for u in s.visible() if u not in set(s.pinned)]
    if d is not None and d in vis:                             # Treeview.see(): scroll only as far as needed
        i = vis.index(d)
        if i < s.top:
            s.top = i
        elif i >= s.top + n_rows:
            s.top = i - n_rows + 1
    s.top = max(0, min(s.top, max(0, len(vis) - n_rows)))
    g.rectangle([4, list_top, w - 5, list_bot], fill="#ffffff")
    for k, u in enumerate(vis[s.top:s.top + n_rows]):
        row(g, s, u, list_top + k * ROW_H, w, f)
    g.rectangle([4, h - log_h, w - 5, h - 5], fill="#ffffff", outline="#c8c8c8")
    for k, line in enumerate(s.log[-10:]):
        g.text((10, h - log_h + 5 + k * 17), line, font=fm, fill="#000000")
    return np.asarray(img)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--t0", type=float, required=True)
    ap.add_argument("--t1", type=float, required=True)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--out", default="bt.mp4")
    ap.add_argument("--still", type=float, default=None, help="write one PNG at this sim time instead of a video")
    a = ap.parse_args()
    nodes = V.parse_tree(open(os.path.join(a.run_dir, "bt_tree.xml")).read())
    evs = [json.loads(l) for l in open(os.path.join(a.run_dir, "bt_events.jsonl")) if l.strip()]
    s = TreeState(nodes)
    fonts = (ImageFont.truetype(FONT, 13), ImageFont.truetype(FONT_B, 14), ImageFont.truetype(MONO, 12))
    run_name = os.path.basename(a.run_dir.rstrip("/"))
    t_first = evs[0]["t_ros"] if evs else 0.0
    k_ev = 0

    def advance(t):
        nonlocal k_ev
        while k_ev < len(evs) and evs[k_ev]["t_ros"] <= t:
            s.apply(evs[k_ev], evs[k_ev]["t_ros"] - t_first)
            k_ev += 1
        s.follow()

    if a.still is not None:
        advance(a.still)
        Image.fromarray(draw(s, run_name, a.width, a.height, fonts)).save(a.out)
        print("wrote", a.out)
        return
    wr = Mp4Writer(a.out, a.width, a.height, a.fps)
    n = int(round((a.t1 - a.t0) * a.fps))
    for k in range(n + 1):
        advance(a.t0 + k / a.fps)
        wr.write(draw(s, run_name, a.width, a.height, fonts))
    print(f"rendered {wr.close()} BT frames -> {a.out}")


if __name__ == "__main__":
    main()

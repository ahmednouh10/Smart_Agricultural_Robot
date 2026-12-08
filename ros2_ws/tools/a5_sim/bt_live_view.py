#!/usr/bin/env python3
"""Live behaviour-tree monitor for the A5 BT executor (free replacement for Groot2's monitor: the free edition shows at most 20 nodes,
the A5 tree has ~180). No ROS needed: it follows two files the executor writes into its event_log_dir (the run dir of a5_sim.launch.py):
  bt_tree.xml       the instantiated tree, every node with its _uid (BT::WriteTreeToXML), subtrees expanded in place
  bt_events.jsonl   one line per status change: uid, id, name, prev, status (flushed line by line)

  python3 tools/a5_sim/bt_live_view.py                 # newest run in ~/.ros/a5_runs (waits for it)
  python3 tools/a5_sim/bt_live_view.py <run_dir>
  python3 tools/a5_sim/bt_live_view.py <run_dir> --replay 5   # replay a finished run at 5x

Colours: yellow RUNNING, green SUCCESS, red FAILURE; grey = IDLE (a faded green/red keeps the node's last result).
'Follow' keeps the deepest RUNNING node in view (like Groot2's monitor)."""
import argparse
import glob
import json
import os
import sys
import time
import tkinter as tk
import xml.etree.ElementTree as ET
from tkinter import ttk

CONTROL_IDS = {"Sequence", "Fallback", "ReactiveSequence", "ReactiveFallback", "Parallel", "ParallelAll", "SequenceWithMemory",
               "IfThenElse", "WhileDoElse", "Switch2", "Switch3", "Switch4", "Switch5", "Switch6"}
COLOURS = {"RUNNING": "#ffd84d", "SUCCESS": "#7fd67f", "FAILURE": "#ff7b7b", "IDLE": "#ffffff",
           "IDLE_S": "#e3f5e3", "IDLE_F": "#fbe1e1", "SKIPPED": "#d9d9d9"}


# ---------------------------------------------------------------------------------------------------------------- pure helpers (tested)
def parse_tree(xml_text):
    """-> list of nodes in pre-order: dict(uid, parent, depth, id, name, attrs). SubTree nodes get the nodes of their instance as children."""
    root = ET.fromstring(xml_text)
    trees = {bt.get("_fullpath", ""): bt for bt in root.findall("BehaviorTree")}
    main = root.get("main_tree_to_execute")
    top = next((bt for bt in root.findall("BehaviorTree") if bt.get("_fullpath", "") == ""), None)
    if top is None:
        top = trees.get(main) or root.find("BehaviorTree")
    out = []

    def walk(el, parent, depth):
        uid = int(el.get("_uid")) if el.get("_uid") is not None else None
        attrs = {k: v for k, v in el.attrib.items() if not k.startswith("_") and k not in ("name", "ID")}
        name = el.get("name") or el.get("ID") or el.tag
        out.append(dict(uid=uid, parent=parent, depth=depth, id=el.tag if el.tag != "SubTree" else "SubTree:" + el.get("ID", ""),
                        name=name, attrs=attrs))
        if el.tag == "SubTree":
            inst = trees.get(el.get("_fullpath", ""))
            kids = list(inst) if inst is not None else []
        else:
            kids = list(el)
        for k in kids:
            walk(k, uid, depth + 1)

    for k in list(top):
        walk(k, None, 0)
    return out


# the guard of the GuardedMission ReactiveSequence: re-checked on every tick (50 Hz) and logged every time (student 2026-12-08:
# the guarded mission must be visible in the log); its running count and last result are also shown on the "guard" line
GUARD_ID = "SystemHealthy"


def loggable(typ, st):
    """A status change that goes into the result log: every FAILURE; every SUCCESS of action / condition nodes (incl. the guard)."""
    if st == "FAILURE":
        return True
    return st == "SUCCESS" and not typ.startswith("SubTree") and typ not in CONTROL_IDS


def read_new_events(f):
    """Complete JSON lines appended since the last call (a partial last line is left for the next call)."""
    evs = []
    while True:
        pos = f.tell()
        line = f.readline()
        if not line:
            break
        if not line.endswith("\n"):
            f.seek(pos)
            break
        try:
            evs.append(json.loads(line))
        except ValueError:
            pass
    return evs


def newest_run(base):
    runs = [d for d in glob.glob(os.path.join(base, "*")) if os.path.isfile(os.path.join(d, "bt_tree.xml"))]
    return max(runs, key=lambda d: os.path.getmtime(os.path.join(d, "bt_tree.xml"))) if runs else None


# ---------------------------------------------------------------------------------------------------------------- window
class Viewer:
    def __init__(self, run_dir, replay=0.0):
        self.run_dir, self.replay = run_dir, replay
        self.tk = tk.Tk()
        self.tk.title("A5 BT live monitor - %s" % os.path.basename(run_dir.rstrip("/")))
        self.tk.geometry("1100x900")
        top = ttk.Frame(self.tk)
        top.pack(fill="x")
        self.info = ttk.Label(top, text="waiting for bt_tree.xml ...", font=("TkDefaultFont", 10, "bold"))
        self.info.pack(side="left", padx=6, pady=4)
        self.follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="Follow running node", variable=self.follow).pack(side="right", padx=6)
        ttk.Button(top, text="Collapse idle", command=self.collapse_idle).pack(side="right")
        self.path = ttk.Label(self.tk, text="", foreground="#444")
        self.path.pack(fill="x", padx=6)
        self.guard = ttk.Label(self.tk, text="guard: waiting", foreground="#1d6b2f")
        self.guard.pack(fill="x", padx=6)
        self.guard_n, self.guard_last = 0, None
        frame = ttk.Frame(self.tk)
        frame.pack(fill="both", expand=True)
        self.tv = ttk.Treeview(frame, columns=("type", "status", "last", "t"), show="tree headings")
        for c, w, txt in (("#0", 470, "node"), ("type", 230, "type"), ("status", 90, "status"), ("last", 90, "last result"), ("t", 90, "changed [s]")):
            self.tv.column(c, width=w, stretch=(c == "#0"))
            self.tv.heading(c, text=txt)
        sb = ttk.Scrollbar(frame, orient="vertical", command=self.tv.yview)
        self.tv.configure(yscrollcommand=sb.set)
        self.tv.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        for k, c in COLOURS.items():
            self.tv.tag_configure(k, background=c)
        self.log = tk.Text(self.tk, height=8, font=("TkFixedFont", 9))
        self.log.pack(fill="x")
        self.items, self.status, self.last, self.parent = {}, {}, {}, {}
        self.f, self.n_ev, self.t0 = None, 0, None
        self.queue, self.replay_t0 = [], None
        self.tk.after(200, self.load)

    def load(self):
        p = os.path.join(self.run_dir, "bt_tree.xml")
        if not os.path.isfile(p):
            self.tk.after(1000, self.load)
            return
        nodes = parse_tree(open(p).read())
        iid_of = {}
        for n in nodes:
            parent_iid = iid_of.get(n["parent"], "")
            label = n["name"] if n["name"] == n["id"].split(":")[-1] else "%s  (%s)" % (n["name"], n["id"].split(":")[-1])
            iid = self.tv.insert(parent_iid, "end", text=label, values=(n["id"], "IDLE", "", ""), open=n["depth"] < 3, tags=("IDLE",))
            if n["uid"] is not None:
                iid_of[n["uid"]] = iid
                self.items[n["uid"]] = iid
                self.parent[n["uid"]] = n["parent"]
        self.info.config(text="%s  |  %d nodes  |  events: 0" % (os.path.basename(self.run_dir.rstrip("/")), len(self.items)))
        self.tk.after(100, self.poll)

    def poll(self):
        p = os.path.join(self.run_dir, "bt_events.jsonl")
        if self.f is None and os.path.isfile(p):
            self.f = open(p)
        if self.f is not None:
            evs = read_new_events(self.f)
            if self.replay > 0:
                self.queue += evs
                evs = self.release_replay()
            for e in evs:
                self.apply(e)
            if evs:
                self.refresh_header()
        self.tk.after(100, self.poll)

    def release_replay(self):
        if not self.queue:
            return []
        now = time.monotonic()
        if self.replay_t0 is None:
            self.replay_t0 = (now, self.queue[0]["t_bt_ms"])
        horizon = self.replay_t0[1] + (now - self.replay_t0[0]) * 1000.0 * self.replay
        out = []
        while self.queue and self.queue[0]["t_bt_ms"] <= horizon:
            out.append(self.queue.pop(0))
        return out

    def apply(self, e):
        uid, st = e.get("uid"), e.get("status", "")
        iid = self.items.get(uid)
        if iid is None:
            return
        self.n_ev += 1
        if self.t0 is None:
            self.t0 = e.get("t_bt_ms", 0)
        t = (e.get("t_bt_ms", 0) - self.t0) / 1000.0
        if st in ("SUCCESS", "FAILURE"):
            self.last[uid] = st
        self.status[uid] = st
        tag = st if st != "IDLE" else {"SUCCESS": "IDLE_S", "FAILURE": "IDLE_F"}.get(self.last.get(uid), "IDLE")
        typ = self.tv.set(iid, "type")
        self.tv.item(iid, values=(typ, st, self.last.get(uid, ""), "%.2f" % t), tags=(tag,))
        if typ == GUARD_ID and st in ("SUCCESS", "FAILURE"):
            self.guard_n += 1
            self.guard_last = (st, t)
        if loggable(typ, st):
            leaf = "%s %s" % (self.tv.item(iid, "text"), st)
            self.log.insert("end", "%8.2f  %s\n" % (t, leaf))
            self.log.see("end")

    def refresh_header(self):
        running = [u for u, s in self.status.items() if s == "RUNNING"]
        deepest = max(running, key=lambda u: self.depth(u)) if running else None
        self.info.config(text="%s  |  %d nodes  |  events: %d" % (os.path.basename(self.run_dir.rstrip("/")), len(self.items), self.n_ev))
        if self.guard_last is not None:
            self.guard.config(text="guard (GuardedMission > %s, re-checked every tick): %s  |  checks: %d  |  last at %.2f s"
                              % (GUARD_ID, self.guard_last[0], self.guard_n, self.guard_last[1]),
                              foreground="#1d6b2f" if self.guard_last[0] == "SUCCESS" else "#b00020")
        if deepest is not None:
            chain, u = [], deepest
            while u is not None:
                chain.append(self.tv.item(self.items[u], "text").split("  (")[0])
                u = self.parent.get(u)
            self.path.config(text="running: " + " > ".join(reversed(chain)))
            if self.follow.get():
                self.tv.see(self.items[deepest])
                u = self.parent.get(deepest)
                while u is not None:
                    self.tv.item(self.items[u], open=True)
                    u = self.parent.get(u)

    def depth(self, u):
        d = 0
        while self.parent.get(u) is not None:
            u, d = self.parent[u], d + 1
        return d

    def collapse_idle(self):
        for u, iid in self.items.items():
            if self.status.get(u) != "RUNNING" and self.tv.get_children(iid):
                self.tv.item(iid, open=False)

    def run(self):
        self.tk.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", nargs="?", default="")
    ap.add_argument("--base", default=os.path.expanduser("~/.ros/a5_runs"))
    ap.add_argument("--replay", type=float, default=0.0, help="replay speed factor for a finished run (0 = live)")
    a = ap.parse_args()
    run = a.run_dir
    while not run:
        run = newest_run(a.base)
        if not run:
            print("waiting for a run with bt_tree.xml in %s ..." % a.base, flush=True)
            time.sleep(2)
    print("monitoring", run, flush=True)
    Viewer(run, a.replay).run()


if __name__ == "__main__":
    sys.exit(main())

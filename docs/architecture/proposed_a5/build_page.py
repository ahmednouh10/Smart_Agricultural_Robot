#!/usr/bin/env python3
"""Build index.html (the architecture page) from the .mmd sources in this folder and d405_geometry.py (no hand-typed numbers).
Run: python3 build_page.py  ->  index.html next to this file."""
import html
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

DIAGRAMS = [  # (file, anchor, heading that states the point, caption)
    ("01_system_architecture.mmd", "architecture", "Five layers, from the operator down to the motors",
     "The deployed robot. An AI computer with an NVIDIA GPU sees the leaves, a Raspberry Pi 4 decides and plans, "
     "two ESP32 microcontrollers (arm and base) turn plans into motor pulses, and a hard-wired emergency stop sits underneath it all."),
    ("02_mission_flow.mmd", "mission", "Park, map, then trim band by band from the top down",
     "One row as the robot works it. The base stays still while the arm works an area; the safety check runs on every step."),
    ("03_behavior_tree.mmd", "tree", "A behaviour tree makes every decision",
     "The mission manager's decision tree. Children run left to right; if the safety check fails at any moment, the whole mission branch stops and the safe-stop branch takes over."),
    ("04_leaf_pipeline.mmd", "pipeline", "Look closely, align once, then cut without the camera",
     "One leaf from detection to drop. Pink = perception, amber = arm motion, violet = decisions, green = real-time control."),
    ("05_cut_sequence.mmd", "sequence", "One cut, message by message",
     "Who talks to whom during one cut, from the mission manager down to the microcontroller's 10 ms command stream."),
    ("06_arm_ownership.mmd", "ownership", "The arm obeys exactly one commander at a time",
     "Planned moves and fine alignment never overlap, and the way back after a safe stop."),
    ("07_octomap.mmd", "octomap", "The robot builds its own 3D obstacle map",
     "Depth images from the wrist camera become a map of small cubes. Every planned move is checked against it; only the shear may touch the plant, and only during the cut stroke."),
    ("08_safestop.mmd", "safestop", "Safe stop halts the arm first and never starts a motion",
     "What happens when anything goes wrong. The emergency stop button and the microcontroller watchdog work even if the software fails."),
    ("09_base_drive.mmd", "base", "One controller, one drive motor, one steering screw",
     "Driving between areas: car-like steering commands are turned into one drive speed and one steering-screw position."),
]

DECISIONS = [
    ("Computing", "The AI runs on a computer with an NVIDIA GPU; the Raspberry Pi 4 runs control; two ESP32s run the motors, one for the arm and one for the base."),
    ("Base while cutting", "The base is parked and the wheels are locked while the arm works an area."),
    ("Cutting order", "Bands of 5 cm, from the top down, one side at a time."),
    ("Time per leaf", "Motors alone: under 4 s. With the camera: a median of at most 30 s per cut leaf and no leaf over 60 s. This grades the robot, it does not stop a cut. A failed cut is skipped and retried once."),
    ("Accuracy", "Fine alignment must hold within 1.2 mm for 4 frames in a row before the cut."),
    ("Driving", "The robot drives to the next area only after the operator confirms; if driving fails, the operator takes over."),
    ("Sprayer", "Reserved in the design, switched off until the sprayer hardware exists."),
]

NOTES = [
    ("Stopping never moves the arm", "When a step is interrupted, the interrupt only cancels commands. Backing off is a separate, explicit step, "
     "and it is skipped when the system is not healthy, because the motors may have no power."),
    ("The camera cannot watch the last few centimetres", "The cut point is never closer than {tcp_ahead} mm to the camera, even at contact. "
     "So the robot aligns at the pre-cut point (shear 30 mm away, camera depth {d30} mm), where the view is good."),
    ("The image edge is the real limit", "In the last 10 mm the cut point drops to image row {r0} of 360, beside the shear tips at row {rtip}. "
     "That is why the final 30 mm stroke runs on the measured position, not on live video."),
    ("The robot must not see itself as an obstacle", "Parts of the shear are visible to the camera. A self filter removes the robot's own shape "
     "from the map with a 1 cm margin; without that margin, part of the blade would appear as an obstacle."),
    ("Leaves closer than 7 cm are invisible to depth", "Missing depth never erases the map. The map built from earlier, farther views is what protects the wrist up close."),
    ("Safe stop order", "The arm is halted first because it is the only part moving inside the plants."),
]


def plain(label):
    """Generated geometry labels in plain words."""
    m = re.match(r"cut point, TCP standoff (\d+) mm", label)
    if m: return "cut point, shear at contact" if m.group(1) == "0" else f"cut point, shear {m.group(1)} mm away"
    return label.replace("blade", "shear")


def main():
    geo = json.loads(subprocess.check_output([sys.executable, os.path.join(HERE, "d405_geometry.py"), "--json"]))
    rows = {r["label"]: r for r in geo["rows"]}
    fmt = dict(tcp_ahead=geo["tcp_ahead_mm"], d30=rows["cut point, TCP standoff 30 mm"]["depth_mm"],
               r0=rows["cut point, TCP standoff 0 mm"]["row"], rtip=rows["blade tips (estimate)"]["row"])
    e = html.escape
    short = dict(architecture="1 Layers", mission="2 Mission", tree="3 Decision tree", pipeline="4 One leaf", sequence="5 One cut",
                 ownership="6 Arm commander", octomap="7 Obstacle map", safestop="8 Safe stop", base="9 Driving")
    nav = "".join(f'<a href="#{a}">{e(short[a])}</a>' for _, a, _, _ in DIAGRAMS)
    nav += '<a href="#decisions">Design choices</a><a href="#camera">Camera geometry</a><a href="#notes">Engineering notes</a>'
    figs = []
    for i, (f, a, h, cap) in enumerate(DIAGRAMS, 1):
        src = open(os.path.join(HERE, f)).read(); big = a == "architecture"
        figs.append(f'''<section class="band dia" id="{a}"><div class="wrap">
<p class="num">Diagram {i} of {len(DIAGRAMS)} · <code>{e(f)}</code></p><h2>{e(h)}</h2><p class="cap">{e(cap)}</p>
<div class="bar"><button type="button" data-act="fit">{"Fit to width" if big else "Actual size"}</button><button type="button" data-act="code">Show Mermaid code</button><button type="button" data-act="copy">Copy code</button></div>
<div class="view{" actual" if big else ""}"><pre class="mermaid" id="m{i}">{e(src)}</pre></div>
<pre class="src" hidden><code>{e(src)}</code></pre></div></section>''')
    dec = "".join(f"<tr><td>{e(k)}</td><td>{e(v)}</td></tr>" for k, v in DECISIONS)
    cam = "".join(f"<tr><td>{e(plain(r['label']))}</td><td class=n>{r['depth_mm']:.1f}</td><td class=n>{r['angle_deg']:.1f}</td><td class=n>{r['row']:.1f}</td>"
                  f"<td>{'yes' if r['in_fov'] else 'no'}</td></tr>" for r in geo["rows"])
    notes = "".join(f"<li><b>{e(k)}.</b> {e(v.format(**fmt))}</li>" for k, v in NOTES)
    page = TEMPLATE.replace("%NAV%", nav).replace("%FIGS%", "\n".join(figs)).replace("%DEC%", dec).replace("%CAM%", cam).replace("%NOTES%", notes) \
        .replace("%AHEAD%", str(geo["tcp_ahead_mm"])).replace("%BELOW%", str(geo["tcp_below_mm"])) \
        .replace("%SRC%", e(geo["source"])).replace("%N%", str(len(DIAGRAMS)))
    open(os.path.join(HERE, "index.html"), "w").write(page)
    print("wrote", os.path.join(HERE, "index.html"))


TEMPLATE = r'''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Greenhouse Leaf-Trimming Robot: System Architecture</title>
<link rel="preconnect" href="https://fonts.googleapis.com"><link href="https://fonts.googleapis.com/css2?family=Figtree:wght@400;600;800&display=swap" rel="stylesheet">
<style>
/* VOICE: engineering review, plain and exact; the diagrams are the content.
   IDEA: a metro map of the robot: lines of data running between stations (nodes).
   PICTURE: the rendered architecture diagram itself, first thing under the title.
   COLOUR and TYPE: white / night ground, metro line colours as section markers; Figtree 800 + Figtree.
   LAYOUT: title, legend, sticky link row, one full-width band per diagram, then tables and notes. */
:root{color-scheme:light dark;--bg:light-dark(#ffffff,#0e1116);--ink:light-dark(#14171c,#e8eaee);--mute:light-dark(#555c66,#a4abb6);--line:light-dark(#e3e6ea,#262b33);
--panel:light-dark(#f6f7f9,#151a21);--red:#e6261f;--blue:#0a5cff;--amber:#ffb400;--green:#00a05a}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Figtree,system-ui,sans-serif;overflow-x:clip}
.band{padding:clamp(28px,4vw,56px) max(5vw,16px);border-top:1px solid var(--line)}
.wrap{max-width:1240px;margin:0 auto}
h1{font-weight:800;font-size:clamp(32px,5vw,50px);line-height:1.05;margin:0 0 12px;text-wrap:balance}
h2{font-weight:800;font-size:clamp(22px,3vw,30px);line-height:1.15;margin:4px 0 8px;text-wrap:balance}
.lede{max-width:70ch;font-size:17px;margin:0 0 18px}
.num{margin:0;color:var(--mute);font-size:14px}
.cap{max-width:80ch;margin:0 0 14px;color:var(--mute)}
.metro{height:6px;border-radius:3px;background:linear-gradient(90deg,var(--red) 0 25%,var(--blue) 25% 50%,var(--amber) 50% 75%,var(--green) 75%);margin:0 0 22px;max-width:420px}
.legend{display:flex;flex-wrap:wrap;gap:8px 18px;font-size:14px;margin:0 0 6px}
.legend span{display:inline-flex;align-items:center;gap:8px}
.sw{width:22px;height:14px;border-radius:3px;border:2px solid}
.c-op{background:#f4f4f4;border-color:#888}.c-pe{background:#fde9f1;border-color:#c0507f}.c-br{background:#ece9fb;border-color:#5b4bb7}.c-mo{background:#fff3d1;border-color:#b7791f}.c-rt{background:#e6f2ec;border-color:#1d6b61}.c-mc{background:#e3ebfb;border-color:#3d62b5}.c-hw{background:#eceff5;border-color:#55657f}.c-sa{background:#ffe0e0;border-color:#c0392b}.c-fu{background:#f6f6f6;border-color:#888;border-style:dashed}
nav.scroll{display:flex;gap:6px;overflow-x:auto;padding:10px max(5vw,16px);border-top:1px solid var(--line);background:var(--bg)}
nav.scroll a{flex:none;color:var(--ink);text-decoration:none;font-size:14px;padding:8px 12px;border:1px solid var(--line);border-radius:999px;min-height:40px;display:inline-flex;align-items:center}
nav.scroll a:hover,nav.scroll a:focus-visible{border-color:var(--blue);outline:none}
@media(min-width:900px){nav.scroll{position:sticky;top:0;z-index:5}}
.bar{display:flex;flex-wrap:wrap;gap:8px;margin:0 0 10px}
button{font:600 14px Figtree,system-ui,sans-serif;min-height:44px;padding:0 14px;border-radius:8px;border:1px solid var(--line);background:var(--panel);color:var(--ink);cursor:pointer}
button:focus-visible{outline:3px solid var(--blue);outline-offset:2px}
.view{background:#ffffff;border:1px solid var(--line);border-radius:12px;padding:14px;overflow:auto;max-height:88vh}
.view pre.mermaid{margin:0;display:flex;justify-content:center;color:transparent}
.view.actual svg{max-width:none!important}
.view svg{height:auto}
.err{color:#c0392b;font:14px/1.4 ui-monospace,monospace;white-space:pre-wrap}
pre.src{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px;overflow-x:auto;font:13px/1.45 ui-monospace,SFMono-Regular,Menlo,monospace;margin:10px 0 0}
table{border-collapse:collapse;width:100%;font-size:15px}
th,td{text-align:left;padding:9px 10px;border-bottom:1px solid var(--line);vertical-align:top}
th{font-weight:600;color:var(--mute)}td.n{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
td:first-child{font-weight:600;white-space:nowrap}
ul.notes{padding-left:1.1em;max-width:80ch}ul.notes li{margin:0 0 10px}
code{overflow-wrap:anywhere;font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.92em}
.cmd{display:flex;gap:8px;align-items:stretch;flex-wrap:wrap}.cmd pre{flex:1 1 420px;margin:0;background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px;overflow-x:auto;font:14px/1.4 ui-monospace,monospace}
.scroll{overflow-x:auto}
@media(max-width:600px){table{font-size:13px}.stack thead{display:none}.stack tr{display:grid;padding-block:10px}.stack td{display:flow-root;border:0;padding:3px 0;padding-inline-start:8em;text-align:start;white-space:normal}.stack td::before{content:attr(data-l);float:inline-start;width:7.5em;margin-inline-start:-8em;white-space:normal;color:var(--mute);font-weight:400}.stack td:empty{display:none}}
</style><script>new MutationObserver(()=>{for(const c of document.querySelectorAll('.stack td:not([data-l])')){let i=0,p=c;while(p=p.previousElementSibling)i+=p.colSpan;c.dataset.l=c.closest('table').rows[0].cells[i]?.textContent||''}}).observe(document,{childList:true,subtree:true})</script></head><body>
<header class="band" style="border-top:0"><div class="wrap">
<div class="metro"></div>
<h1>Greenhouse leaf-trimming robot: how the system works</h1>
<p class="lede">%N% diagrams of the robot as deployed in the greenhouse: the hardware layers, the mission, the decision tree, one leaf and one cut in detail, the obstacle map, the safe stop and the driving. Each diagram can be zoomed and its source code copied.</p>
<div class="legend"><span><i class="sw c-op"></i>operator</span><span><i class="sw c-pe"></i>perception</span><span><i class="sw c-br"></i>decisions</span><span><i class="sw c-mo"></i>arm motion</span><span><i class="sw c-rt"></i>real-time control</span><span><i class="sw c-mc"></i>microcontroller</span><span><i class="sw c-hw"></i>motors and sensors</span><span><i class="sw c-sa"></i>safety</span><span><i class="sw c-fu"></i>future extension</span></div>
</div></header>
<nav class="scroll" aria-label="Sections">%NAV%</nav>
%FIGS%
<section class="band" id="decisions"><div class="wrap"><h2>Key design choices</h2>
<p class="cap">The rules the diagrams follow.</p>
<table class="stack"><thead><tr><th>Topic</th><th>Choice</th></tr></thead><tbody>%DEC%</tbody></table></div></section>
<section class="band" id="camera"><div class="wrap"><h2>Why the camera aligns from 30 mm away</h2>
<p class="cap">Generated from the robot's geometry model by <code>d405_geometry.py</code>: the shear tip sits %AHEAD% mm ahead of the wrist camera and %BELOW% mm below its axis. Image 640×360, vertical field of view 58°, depth valid from 70 mm.</p>
<div class="scroll"><table><thead><tr><th>Point</th><th style="text-align:right">Depth mm</th><th style="text-align:right">Angle below axis °</th><th style="text-align:right">Image row</th><th>In view</th></tr></thead><tbody>%CAM%</tbody></table></div></div></section>
<section class="band" id="notes"><div class="wrap"><h2>Engineering notes</h2><ul class="notes">%NOTES%</ul></div></section>
<script src="https://cdn.jsdelivr.net/npm/mermaid@11.4.1/dist/mermaid.min.js"></script>
<script>
{
  const srcs = {};
  document.querySelectorAll('pre.mermaid').forEach(p => { srcs[p.id] = p.textContent; });
  const dark = () => { const t = document.documentElement.dataset.theme; return t ? t === 'dark' : matchMedia('(prefers-color-scheme: dark)').matches; };
  async function renderAll() {
    if (!window.mermaid) { document.querySelectorAll('pre.mermaid').forEach(p => { p.style.color = 'inherit'; }); return; }
    mermaid.initialize({ startOnLoad: false, securityLevel: 'strict', theme: 'default', fontFamily: 'Figtree, system-ui, sans-serif',
      flowchart: { htmlLabels: true, curve: 'basis', useMaxWidth: true }, sequence: { useMaxWidth: true }, state: { useMaxWidth: true } });
    for (const [id, src] of Object.entries(srcs)) {
      const el = document.getElementById(id);
      try { const { svg } = await mermaid.render('svg_' + id, src); el.innerHTML = svg; el.style.color = 'inherit'; }
      catch (err) { el.textContent = ''; const d = document.createElement('div'); d.className = 'err'; d.textContent = 'Render error: ' + String(err && err.message || err); el.appendChild(d); el.style.color = 'inherit'; }
    }
  }
  document.querySelectorAll('section.dia').forEach(sec => {
    const view = sec.querySelector('.view'), code = sec.querySelector('pre.src');
    sec.querySelector('.bar').addEventListener('click', async ev => {
      const b = ev.target.closest('button'); if (!b) return;
      if (b.dataset.act === 'fit') { const on = view.classList.toggle('actual'); b.textContent = on ? 'Fit to width' : 'Actual size'; }
      if (b.dataset.act === 'code') { code.hidden = !code.hidden; b.textContent = code.hidden ? 'Show Mermaid code' : 'Hide Mermaid code'; }
      if (b.dataset.act === 'copy') { try { await navigator.clipboard.writeText(code.textContent); b.textContent = 'Copied'; } catch (e) { code.hidden = false; b.textContent = 'Select the code below'; } setTimeout(() => { b.textContent = 'Copy code'; }, 1600); }
    });
  });
  renderAll();
}
</script>
</body></html>
'''

if __name__ == "__main__":
    main()

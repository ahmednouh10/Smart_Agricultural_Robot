#!/usr/bin/env python3
"""Build index.html (the published review page) from the .mmd sources in this folder and d405_geometry.py (no hand-typed numbers).
Run: python3 build_page.py  ->  index.html next to this file."""
import html
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

DIAGRAMS = [  # (file, anchor, heading that states the point, caption)
    ("01_system_architecture.mmd", "architecture", "One executive on the Pi drives every arm, blade and base command",
     "Proposed system architecture: perception on the NVIDIA laptop (D4), BehaviorTree.CPP v4 on the Pi 4, stock MoveIt OctoMap and MoveIt Servo "
     "inside the existing move_group / arm_controller chain, twist_mux in front of the Ackermann controller, ESP32 firmware unchanged."),
    ("02_mission_flow.mmd", "mission", "A station is parked, mapped fresh, then trimmed band by band",
     "System flow for one aisle as the tree executes it. SystemHealthy is re-checked on every tick; any failure jumps to SafeStop."),
    ("03_behavior_tree.mmd", "tree", "The Groot2 tree, kept, with five safety and A5 additions",
     "BehaviorTree.CPP v4 structure. Added: ClearOctomap per Station, RecoverRetract before BlacklistTarget, ScopedAllowOctomap around the 30 mm stroke, "
     "HomeArmIfNeeded on needs_homing, HaltArmTrajectory that also stops Servo. Sprayer nodes stay as disabled stubs."),
    ("04_leaf_pipeline.mmd", "pipeline", "Align once at the pre-cut pose, then cut without the camera",
     "A5 leaf pipeline. Each box names the node, controller or plugin that does the work: pink = perception, amber = MoveIt, violet = BT / Servo, green = ros2_control."),
    ("05_cut_sequence.mmd", "sequence", "Servo and planned motion hand the arm over explicitly",
     "One CutLeaf, message by message, from the BT action down to the ESP32 30 ms execution queue."),
    ("06_arm_ownership.mmd", "ownership", "arm_controller has exactly one commander at a time",
     "Mutual exclusion between MoveGroup / M3d-cal goals and MoveIt Servo, and the way back from SafeStop."),
    ("07_octomap.mmd", "octomap", "The collision world comes from the wrist D405 through stock MoveIt",
     "No custom mapping code: DepthImageOctomapUpdater with the robot self filter, cleared at every Station; the target petiole is allowed only for the shear links during the stroke."),
    ("08_safestop.mmd", "safestop", "SafeStop halts the arm first and never starts a motion",
     "What happens when SystemHealthy fails. The hard-wired E-stop acts independently of software."),
    ("09_base_drive.mmd", "base", "One Ackermann controller, one drive motor, one steering nut",
     "Driving between stations and the mapping inside GreenhouseRobotSystem (read from greenhouse_robot_system.cpp)."),
]

DECISIONS = [
    ("Q1 Sprayer", "Keep TargetedSpray, CloseAllValves and the tank check as disabled stubs (spray_enabled false); pump + 4 valves stay future hardware."),
    ("Q2 Driving", "DriveSegment by row_drive after WaitForOperatorAck, HandBackToOperator as fallback; twist_mux priority hold lock, then teleop, then row_drive."),
    ("Q3 Look pose", "Tilted low look pose with wrist pitch and band grouping; Servo alignment at the pre-cut pose (TCP 30 mm, camera depth about 150 mm)."),
    ("Q4 Time rule", "Dated RULES amendment: 4 s stays as the motor-only sub-gate, the camera-included leaf is gated at 10 s, hard maximum 15 s."),
    ("D4 Compute", "Perception on the laptop with the NVIDIA RTX 3050 everywhere; Jetson and Pi 4 perception references removed."),
]

NOTES = [
    ("onHalted must not move the arm", "BehaviorTree.CPP calls halt() synchronously, and the same halt arrives from SafeStop when motor power may be off. "
     "So onHalted only calls stop_servo and cancels goals. The retract after a 30 s timeout is an explicit RecoverRetract node before BlacklistTarget, skipped when SystemHealthy failed."),
    ("80 to 120 mm cannot be a camera distance", "The cut point is never closer than {tcp_ahead} mm to the camera, even at contact. Servo therefore aligns at the pre-cut pose "
     "(TCP 30 mm, camera depth {d30} mm); the 70 mm depth floor is never reached on the final stroke."),
    ("The image edge binds before the depth floor", "In the last 10 mm the cut point drops to image row {r0} of 360, beside the jaw tips at row {rtip}. Visual feedback there is unreliable, "
     "which is why the 30 mm stroke runs without the camera."),
    ("Self filter uses collision shapes", "The blade collision geometry is an 8 mm strip along the closing face; the rest of the visible blade could be stamped into the octomap. "
     "Needs padding_offset or a filter-only shape (geometry only, no new hardware). To verify in Phase 1."),
    ("Leaves inside 70 mm of the lens are invisible", "near_clipping_plane_distance 0.07 m; invalid depth must never clear voxels. The map built from earlier, farther views is what protects the wrist."),
    ("Humble Servo details", "Drift dimensions are set through the change_drift_dimensions service, not a parameter. In the TCP frame drift rx and rz keep x, y, z and pitch, "
     "the four task dimensions this P-R-R-R arm controls."),
    ("SafeStop order", "Groot2 runs CloseAllValves first; the proposal halts the arm first because it is the only part moving inside the canopy."),
    ("BT ROS wrappers", "behaviortree_cpp v4 is in Humble apt; the behaviortree_ros2 action and service wrappers are not and need a source build in the workspace."),
]

INSTALL = ("sudo apt update && sudo apt install -y ros-humble-behaviortree-cpp ros-humble-moveit-ros-perception "
           "ros-humble-moveit-servo ros-humble-twist-mux")


def main():
    geo = json.loads(subprocess.check_output([sys.executable, os.path.join(HERE, "d405_geometry.py"), "--json"]))
    rows = {r["label"]: r for r in geo["rows"]}
    fmt = dict(tcp_ahead=geo["tcp_ahead_mm"], d30=rows["cut point, TCP standoff 30 mm"]["depth_mm"],
               r0=rows["cut point, TCP standoff 0 mm"]["row"], rtip=rows["blade tips (estimate)"]["row"])
    e = html.escape
    short = dict(architecture="1 Architecture", mission="2 Mission flow", tree="3 Behavior tree", pipeline="4 Leaf pipeline", sequence="5 Cut sequence",
                 ownership="6 Arm ownership", octomap="7 OctoMap", safestop="8 SafeStop", base="9 Base drive")
    nav = "".join(f'<a href="#{a}">{e(short[a])}</a>' for _, a, _, _ in DIAGRAMS)
    nav += '<a href="#decisions">Assumed decisions</a><a href="#camera">Camera check</a><a href="#notes">Review notes</a><a href="#install">Install</a>'
    figs = []
    for i, (f, a, h, cap) in enumerate(DIAGRAMS, 1):
        src = open(os.path.join(HERE, f)).read(); big = a == "architecture"
        figs.append(f'''<section class="band dia" id="{a}"><div class="wrap">
<p class="num">Diagram {i} of {len(DIAGRAMS)} · <code>{e(f)}</code></p><h2>{e(h)}</h2><p class="cap">{e(cap)}</p>
<div class="bar"><button type="button" data-act="fit">{"Fit to width" if big else "Actual size"}</button><button type="button" data-act="code">Show Mermaid code</button><button type="button" data-act="copy">Copy code</button></div>
<div class="view{" actual" if big else ""}"><pre class="mermaid" id="m{i}">{e(src)}</pre></div>
<pre class="src" hidden><code>{e(src)}</code></pre></div></section>''')
    dec = "".join(f"<tr><td>{e(k)}</td><td>{e(v)}</td></tr>" for k, v in DECISIONS)
    cam = "".join(f"<tr><td>{e(r['label'])}</td><td class=n>{r['depth_mm']:.1f}</td><td class=n>{r['angle_deg']:.1f}</td><td class=n>{r['row']:.1f}</td>"
                  f"<td>{'yes' if r['in_fov'] else 'no'}</td></tr>" for r in geo["rows"])
    notes = "".join(f"<li><b>{e(k)}.</b> {e(v.format(**fmt))}</li>" for k, v in NOTES)
    page = TEMPLATE.replace("%NAV%", nav).replace("%FIGS%", "\n".join(figs)).replace("%DEC%", dec).replace("%CAM%", cam).replace("%NOTES%", notes) \
        .replace("%INSTALL%", e(INSTALL)).replace("%AHEAD%", str(geo["tcp_ahead_mm"])).replace("%BELOW%", str(geo["tcp_below_mm"])) \
        .replace("%SRC%", e(geo["source"])).replace("%N%", str(len(DIAGRAMS)))
    open(os.path.join(HERE, "index.html"), "w").write(page)
    print("wrote", os.path.join(HERE, "index.html"))


TEMPLATE = r'''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>A5 Proposed Architecture</title>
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
.ex{background:#e6f2ec;border-color:#1d6b61}.nw{background:#fff3d1;border-color:#b7791f;border-style:dashed}.pd{background:#fde6e4;border-color:#c0392b;border-style:dotted}.hwk{background:#eceff5;border-color:#55657f}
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
<h1>A5 proposed architecture: BehaviorTree, MoveIt OctoMap and Servo on the existing robot</h1>
<p class="lede">%N% Mermaid diagrams for review before any code changes: the ROS 2 system, the mission flow, the behavior tree, the leaf pipeline, the arm hand-over, the collision map, SafeStop and the base. Every diagram was checked to render with mermaid-cli. Sources live in <code>docs/architecture/proposed_a5/</code> on branch <code>a5-integration</code>; choices that wait for a student decision are drawn dotted red.</p>
<div class="legend"><span><i class="sw ex"></i>exists today</span><span><i class="sw nw"></i>new: stock package or new code</span><span><i class="sw pd"></i>waits for a decision</span><span><i class="sw hwk"></i>hardware</span></div>
</div></header>
<nav class="scroll" aria-label="Sections">%NAV%</nav>
%FIGS%
<section class="band" id="decisions"><div class="wrap"><h2>The diagrams assume these defaults until you decide</h2>
<p class="cap">Each default is the recommendation from the review; a different answer changes only the red dotted boxes.</p>
<table class="stack"><thead><tr><th>Question</th><th>Default drawn</th></tr></thead><tbody>%DEC%</tbody></table></div></section>
<section class="band" id="camera"><div class="wrap"><h2>The 70 mm depth floor is never reached; the image edge is the limit</h2>
<p class="cap">Generated by <code>d405_geometry.py</code> from <code>%SRC%</code>: the TCP sits %AHEAD% mm ahead of the D405 and %BELOW% mm below its axis. Image 640×360, vertical field of view 58°.</p>
<div class="scroll"><table><thead><tr><th>Point</th><th style="text-align:right">Depth mm</th><th style="text-align:right">Angle below axis °</th><th style="text-align:right">Image row</th><th>In view</th></tr></thead><tbody>%CAM%</tbody></table></div></div></section>
<section class="band" id="notes"><div class="wrap"><h2>Review notes that shaped the diagrams</h2><ul class="notes">%NOTES%</ul></div></section>
<section class="band" id="install"><div class="wrap"><h2>Packages to install before Phase 1 code</h2>
<p class="cap">MoveIt packages match the installed MoveIt 2.5.10. Run it in Claude Code with a leading <code>!</code> so the output is visible.</p>
<div class="cmd"><pre id="inst">%INSTALL%</pre><button type="button" id="copyInst">Copy command</button></div></div></section>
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
  const ci = document.getElementById('copyInst');
  ci.addEventListener('click', async () => { try { await navigator.clipboard.writeText(document.getElementById('inst').textContent); ci.textContent = 'Copied'; } catch (e) { ci.textContent = 'Select it'; } setTimeout(() => { ci.textContent = 'Copy command'; }, 1600); });
  renderAll();
}
</script>
</body></html>
'''

if __name__ == "__main__":
    main()

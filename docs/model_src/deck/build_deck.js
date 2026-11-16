// Arm-motion findings deck. Every number comes from deck_data.json (extract.py reads the result files).
const pptxgen = require("pptxgenjs");
const { applyTheme } = require("/home/ahmednouh/.claude/skills/synced/3ace2779-2f31-4427-bbd1-30917d683928_7c0da8f4-7281-430e-89e8-89a1216e1566/pptx/scripts/apply_theme.js");
const D = JSON.parse(require("fs").readFileSync(__dirname + "/deck_data.json", "utf8").replace(/\bNaN\b/g, "null"));
const SR = "/home/ahmednouh/Assem6_urdf/ros2_ws/sim_results";
const OUT = "/home/ahmednouh/Assem6_urdf/docs/Arm_Motion_Findings.pptx";

const THEME = {
  name: "Greenhouse Arm", headFontFace: "Cambria", bodyFontFace: "Calibri",
  colors: { dk1: "1B2A22", lt1: "FFFFFF", dk2: "17402F", lt2: "EDF3EF", accent1: "2E7D4F", accent2: "D08A0B", accent3: "2B6CB0",
            accent4: "C2413B", accent5: "7DB896", accent6: "6E7F77", hlink: "2B6CB0", folHlink: "6E7F77" } };
const HX = THEME.colors;
const pres = new pptxgen(); pres.layout = "LAYOUT_WIDE";
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.title = "Arm motion findings"; pres.author = "Graduation project";
const C = pres.SchemeColor;
const FAM = { an: C.accent3, mv: C.accent2, hy: C.accent1, dls: C.accent1, bad: C.accent4 };
const FAMHX = { an: HX.accent3, mv: HX.accent2, hy: HX.accent1, bad: HX.accent4, grey: HX.accent6 };

// ---------- helpers
const f = (x, d = 2) => (x === null || x === undefined || Number.isNaN(x)) ? "–" : Number(x).toFixed(d);
const pct = (k, n) => `${k}/${n}`;
const M = D.M, NT = D.n_targets, CRIT = D.crit_ids;
const sci = (x) => { const e = Math.floor(Math.log10(Math.abs(x))); return `${(x / 10 ** e).toFixed(1)}×10${String(e).replace("-", "⁻").replace(/\d/g, c => "⁰¹²³⁴⁵⁶⁷⁸⁹"[c])}`; };
const T = D.sing.targets, TI = Object.fromEntries(T.map(t => [t.i, t]));
const radii = D.sing.radii["+0"], a = D.sing.structure.a;
const minmax = (arr, d = 2) => `${f(Math.min(...arr), d)}–${f(Math.max(...arr), d)}`;
const GZALL = CRIT.flatMap(i => [D.gz.M1, D.gz.M3d, D.gz.M3dcal].map(g => g[String(i)]).filter(Boolean).map(x => x.line_dev_max_mm));
const LAG = `${f(Math.min(...GZALL), 0)}–${f(Math.max(...GZALL), 0)} mm`;
const FFK = Object.keys(D.ff).sort((x, y) => parseFloat(x) - parseFloat(y));
const FFG = ["3"].concat(CRIT.map(String)).map(i => D.ff[FFK[0]][i].line_dev_max_mm - D.ff[FFK[1]][i].line_dev_max_mm);
const LOAD0 = Math.max(...Object.values(D.ff[FFK[0]]).map(x => x.elbow_load_max_pct));
const VAPP = D.dls_demo.v;

// ---------- layouts
const FOOT = "Greenhouse leaf-pruning robot · arm motion findings";
pres.defineSlideMaster({ title: "TITLE", background: { color: C.text2 }, objects: [
  { placeholder: { options: { name: "title", type: "title", x: 0.8, y: 2.0, w: 11.7, h: 1.6, fontSize: 44, bold: true, color: C.background1, valign: "bottom" }, text: "" } },
  { placeholder: { options: { name: "body", type: "body", x: 0.8, y: 3.8, w: 11.7, h: 1.4, fontSize: 20, color: C.accent5, valign: "top" }, text: "" } } ] });
pres.defineSlideMaster({ title: "SECTION", background: { color: C.text2 }, objects: [
  { placeholder: { options: { name: "title", type: "title", x: 0.8, y: 2.6, w: 11.7, h: 1.2, fontSize: 40, bold: true, color: C.background1, valign: "bottom" }, text: "" } },
  { placeholder: { options: { name: "body", type: "body", x: 0.8, y: 3.95, w: 11.7, h: 1.2, fontSize: 18, color: C.accent5, valign: "top" }, text: "" } } ],
  slideNumber: { x: 12.35, y: 6.95, w: 0.6, h: 0.3, fontSize: 10, color: C.accent5 } });
pres.defineSlideMaster({ title: "CONTENT", background: { color: C.background1 }, objects: [
  { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.3, w: 12.1, h: 0.8, fontSize: 26, bold: true, color: C.text2, valign: "middle", align: "left", margin: 0 }, text: "" } },
  { text: { text: FOOT, options: { x: 0.6, y: 7.0, w: 9, h: 0.3, fontSize: 10, color: C.accent6, margin: 0 } } } ],
  slideNumber: { x: 12.35, y: 6.95, w: 0.6, h: 0.3, fontSize: 10, color: C.accent6 } });

let section = "";
const sec = (t) => { section = t; pres.addSection({ title: t }); };
const content = (title, notes) => { const s = pres.addSlide({ masterName: "CONTENT", sectionTitle: section }); s.addText(title, { placeholder: "title" }); if (notes) s.addNotes(notes); return s; };
const divider = (title, sub, notes) => { const s = pres.addSlide({ masterName: "SECTION", sectionTitle: section }); s.addText(title, { placeholder: "title" }); s.addText(sub, { placeholder: "body" }); if (notes) s.addNotes(notes); return s; };
let nObj = 0; const nm = (p) => `${p}_${++nObj}`;
const txt = (s, text, o) => s.addText(text, Object.assign({ isTextBox: true, fontSize: 14, color: C.text1, valign: "top", align: "left", margin: 0.05, objectName: nm("text") }, o));
const box = (s, x, y, w, h, fill, o = {}) => s.addShape(pres.shapes.ROUNDED_RECTANGLE, Object.assign({ x, y, w, h, fill: { color: fill }, line: { color: fill, width: 0 }, rectRadius: 0.08, objectName: nm("box") }, o));
const chip = (s, label, x, y, color, w = 0.9) => s.addText(label, { isTextBox: true, shape: pres.shapes.ROUNDED_RECTANGLE, rectRadius: 0.12, x, y, w, h: 0.4, fill: { color }, color: C.background1, fontSize: 14, bold: true, align: "center", valign: "middle", margin: 0, objectName: nm("chip") });
const bl = (items, size = 14) => items.map((it, k) => {
  const runs = Array.isArray(it) ? it : [{ text: it }];
  return runs.map((r, j) => ({ text: r.text, options: Object.assign({ fontSize: size, bullet: { indent: 15 }, breakLine: j === runs.length - 1 && k < items.length - 1, paraSpaceAfter: 5 }, r.o || {}) }));
}).flat();
const B = (t) => ({ text: t, o: { bold: true } });
// card: tinted rounded box + bold header + bullet list
const card = (s, x, y, w, h, head, items, color = C.text2, size = 14) => {
  box(s, x, y, w, h, C.background2);
  txt(s, head, { x: x + 0.2, y: y + 0.12, w: w - 0.4, h: 0.4, fontSize: 16, bold: true, color });
  txt(s, bl(items, size), { x: x + 0.2, y: y + 0.55, w: w - 0.4, h: h - 0.65 });
};
const stat = (s, x, y, w, big, label, color = C.text2, size = 36) => {
  txt(s, big, { x, y, w, h: 0.75, fontSize: size, bold: true, color, fontFace: "+mj-lt", margin: 0 });
  txt(s, label, { x, y: y + 0.75, w, h: 0.55, fontSize: 12, color: C.accent6, margin: 0 });
};
const formula = (s, x, y, w, h, lines, size = 18) => {
  box(s, x, y, w, h, C.background2);
  txt(s, lines.map((l, k) => ({ text: l, options: { breakLine: k < lines.length - 1, fontSize: size, paraSpaceAfter: 6 } })), { x: x + 0.25, y: y + 0.12, w: w - 0.5, h: h - 0.24, fontFace: "+mj-lt", color: C.text1, valign: "middle" });
};
const img = (s, file, x, y, w, pxW, pxH, alt) => s.addImage({ path: file, x, y, w, h: w * pxH / pxW, altText: alt, objectName: nm("img") });
const caption = (s, t, x, y, w) => txt(s, t, { x, y, w, h: 0.35, fontSize: 11, color: C.accent6, italic: true });
const HDR = { bold: true, color: C.background1, fill: { color: C.text2 }, fontSize: 12, valign: "middle" };
const tbl = (s, rows, o) => s.addTable(rows.map((r, i) => r.map(c => {
  const cell = typeof c === "object" && c !== null && c.text !== undefined ? c : { text: String(c) };
  return { text: cell.text, options: Object.assign({ fontSize: 12, color: C.text1, valign: "middle", margin: [3, 5, 3, 5] }, i === 0 ? HDR : {}, cell.o || {}) };
})), Object.assign({ border: { type: "solid", pt: 0.5, color: "C9D6CE" }, autoPage: false, objectName: nm("table") }, o));
const chartBase = (o) => Object.assign({ catAxisLabelColor: HX.dk1, valAxisLabelColor: HX.dk1, catAxisLabelFontSize: 12, valAxisLabelFontSize: 11,
  catAxisLabelFontFace: "+mn-lt", valAxisLabelFontFace: "+mn-lt", dataLabelFontFace: "+mn-lt", legendFontFace: "+mn-lt", titleFontFace: "+mn-lt",
  valGridLine: { color: "D9E2DC", size: 0.5 }, catGridLine: { style: "none" }, dataLabelFontSize: 11, dataLabelColor: HX.dk1,
  showLegend: true, legendPos: "b", legendFontSize: 12, legendColor: HX.dk1, titleColor: HX.dk1, titleFontSize: 14 }, o);


// ---------- video slides (recorded in Gazebo by tools/comparison/record_videos.py)
const VT = D.video_targets, VLAB = { 4: "normal", 20: "near full reach", 21: "plant in the way" };
const REFUSE = { M2: "Pilz LIN cannot follow the pose orientation", M2c: "Pilz LIN orientation not exactly reachable" };
const vline = (m, k) => { const o = D.videos[m].targets[String(k)];
  let r;
  if (!o.move) r = "no collision-free path, skipped (safe)";
  else if (!o.appr) r = "approach refused: " + (REFUSE[m] || "needs more joint acceleration than allowed");
  else r = (o.move_cf ? "" : "path THROUGH the plant; ") + `cut, pitch error ${f(o.pitch_err, 1)}°, ${f(o.acc_appr, 2)}× acc. limit, Gazebo ${f(o.gz_dev, 1)} mm off the line`;
  const bad = !o.move_cf && o.move || (o.appr && (o.pitch_err > 1 || o.acc_appr > 1.01));
  return [{ text: `Target ${k} (${VLAB[k]}): `, o: { bold: true } }, { text: r, o: bad ? { color: C.accent4 } : {} }]; };
const b64 = (file) => "data:image/png;base64," + require("fs").readFileSync(file).toString("base64");
const videoSlide = (title, key, head, items, notes) => {
  const s = content(title, notes); const v = D.videos[key];
  s.addMedia({ type: "video", path: v.file, cover: b64(v.poster), x: 0.6, y: 1.3, w: 8.4, h: 8.4 * 9 / 16, objectName: nm("video") });
  caption(s, "Recorded in Gazebo (physics, effort control), replaying the method's own planned trajectories. Click to play.", 0.6, 6.1, 8.4);
  card(s, 9.3, 1.3, 3.4, 5.4, head, items, C.text2, 13);
  return s; };
const methodVideo = (m, title) => videoSlide(title, m, "What the video shows", VT.map(k => vline(m, k)),
  "Video: overview from the aisle, close-up of the cut (red = required straight line, yellow = cut point) and live plots of the planned joint acceleration, the measured deviation from the line and the pitch error. Approaches play in slow motion.");
// =====================================================================================================
sec("Introduction");
{ const s = pres.addSlide({ masterName: "TITLE", sectionTitle: section });
  s.addText("Arm motion for the leaf-pruning robot", { placeholder: "title" });
  s.addText("Analytical, MoveIt 2 and hybrid motion generation · singularity analysis · damped least squares\nFindings of the simulation study, November 2026", { placeholder: "body" });
  s.addNotes("Summary of every manipulation test: the analytical method, MoveIt-only methods, the hybrid, the singularity analysis and the remedies (base shifting, DLS), ending with one comparison table."); }

{ const s = content("The task: pre-cut pose, then a straight 30 mm cut",
  "Same 30 targets and the same scene for every method. R6 was added after the first results (labelled post-hoc in the report).");
  txt(s, bl([[B("Arm: "), { text: "4 joints: lift (prismatic), shoulder yaw, elbow yaw, wrist pitch; two-blade shear at the tool" }],
             [B("Each cut: "), { text: "a collision-free move to the pre-cut pose, then a straight 30 mm approach along the tool axis at a fixed cutting pitch θ" }],
             [B("Test set: "), { text: `${NT} cut targets on two plant rows; S1 = each target from home, S2 = sequential, S3 = 10 targets executed in Gazebo (physics, effort control)` }]], 14),
      { x: 0.6, y: 1.35, w: 5.6, h: 2.6 });
  const req = [["R1", "path and approach found, collision-free"], ["R2", "tool pitch at the cut within 1° of θ"], ["R3", "approach within 1 mm of the straight line"],
               ["R4", "Gazebo: final TCP error ≤ 2 mm, pitch ≤ 1°"], ["R5", "motors within the Stage A torque/speed rules"], ["R6", "joint velocity/acceleration within limits (post-hoc)"]];
  req.forEach(([k, t], j) => { const y = 4.1 + j * 0.45; chip(s, k, 0.6, y, j === 5 ? C.accent6 : C.text2, 0.65); txt(s, t, { x: 1.4, y: y - 0.02, w: 4.9, h: 0.42, fontSize: 14, valign: "middle" }); });
  img(s, `${SR}/comparison/figures/C2_scene.png`, 6.5, 1.5, 6.3, 1924, 860, "Test scene: two plant rows, 30 cut points and one example path");
  caption(s, "Test scene (top and side view): 30 cut points on two rows; all methods' paths for one example target.", 6.5, 4.4, 6.3);
  box(s, 6.5, 4.95, 6.3, 1.75, C.background2);
  txt(s, [{ text: "Task success ", options: { bold: true } }, { text: "= R1 ∧ R2 ∧ R3 per target; reported also including R6. A method meets the requirement with ≥ 90 % task success and all Gazebo runs meeting R4 and R5." }],
      { x: 6.7, y: 5.05, w: 5.9, h: 1.55, fontSize: 14, valign: "middle" }); }

{ const s = content("Why this arm is a special case for MoveIt",
  "The key structural fact behind every MoveIt difficulty: the heading is not a free variable.");
  formula(s, 0.6, 1.4, 6.0, 2.3, ["Controllable task: x, y, z and pitch θ  (4 values, 4 joints)", "Tool heading:  ψ = q₁ + q₂ + δ   (fixed by the position)", "Pitch:  θ = q₄   (a joint of its own)"], 16);
  txt(s, bl([[B("Consequence: "), { text: "a general 6-D pose goal is reachable only if its heading happens to equal the one the position dictates" }],
             [B("MoveIt assumes 6-D pose goals: "), { text: "numerical IK either ignores orientation (pitch drifts) or must be given the exact reachable orientation (unknown to the user)" }],
             [B("The analytic IK has no such problem: "), { text: "θ is an input, the heading falls out of the solution" }]], 14),
      { x: 0.6, y: 3.9, w: 6.0, h: 2.9 });
  card(s, 7.0, 1.4, 5.7, 5.3, "Methods tested", [
    [B("M1 Analytical: "), { text: "closed-form IK + own trajectories" }],
    [B("M2 MoveIt default: "), { text: "KDL IK, OMPL + CHOMP, Pilz LIN" }],
    [B("M2c MoveIt best: "), { text: "pick_ik with orientation, ACM for the leaf" }],
    [B("M2b.1 / M2b.2: "), { text: "IKFast / custom exact IK plugin in MoveIt" }],
    [B("M3 Hybrid: "), { text: "analytic IK goals + MoveIt planning" }],
    [B("M3d / M3d-cal: "), { text: "hybrid with a DLS approach, then calibrated damping" }]], C.text2, 16); }

{ const s = content("Planners used, in context",
  "Stage B measured each planner on the same 30 moves (joint goals from the analytic IK). Times are planning times; duration is the trajectory length in time.");
  const P = D.planners;
  const pl = [
    ["OMPL RRTConnect", "Sampling-based: grows two random trees in joint space, from start and goal, until they connect. Finds a way around obstacles quickly; the path is random and jerky.", P["OMPL RRTConnect"], C.accent3],
    ["CHOMP", "Optimisation-based: bends an initial path by gradient descent on smoothness + obstacle cost. Deterministic and smooth; accepts joint goals only. Used here to smooth OMPL's path (OMPL + CHOMP).", P["OMPL + CHOMP"], C.accent1],
    ["Pilz PTP", "Industrial point-to-point: synchronised trapezoidal joint profiles, checks collisions but does not avoid them. Deterministic; one common limit for all joints, the lift's, makes it slow.", P["Pilz PTP"], C.accent2],
    ["Pilz LIN", "Straight Cartesian line of the tool with a trapezoidal speed profile, IK at every sample. The cut approach; fails when the line needs more joint speed or acceleration than allowed.", null, C.accent4]];
  pl.forEach(([name, d, p, col], k) => {
    const x = 0.6 + k * 3.08, y = 1.4, w = 2.9, h = 4.4;
    box(s, x, y, w, h, C.background2);
    chip(s, name, x + 0.2, y + 0.2, col, 2.5);
    txt(s, d, { x: x + 0.2, y: y + 0.75, w: w - 0.4, h: 2.4, fontSize: 14 });
    const st = p ? `${p.ok}/${p.n} planned · ${f(p.t_med * 1000, 1)} ms\nmedian duration ${f(p.dur_med, 1)} s`
                 : `with KDL pitch-lock: ${D.lin["kinematics_kdl_pitchlock.yaml"].ok}/${D.lin["kinematics_kdl_pitchlock.yaml"].n} approaches\nmax line deviation ${f(D.lin["kinematics_kdl_pitchlock.yaml"].dev_max, 3)} mm`;
    txt(s, st, { x: x + 0.2, y: y + 3.25, w: w - 0.4, h: 1.0, fontSize: 13, bold: true, color: C.text2 });
  });
  txt(s, [{ text: "After planning: ", options: { bold: true } }, { text: "time-optimal time parameterisation (TOTG) turns OMPL/CHOMP paths into trajectories within the joint limits; the joint trajectory controller executes them. Stage B: OMPL alone repeats differently each run (up to " + f(P["OMPL RRTConnect"].rep, 2) + " rad); Pilz PTP is " + f(P["Pilz PTP"].dur_med / P["OMPL + CHOMP"].dur_med, 0) + "× slower than OMPL + CHOMP." }],
      { x: 0.6, y: 6.0, w: 12.1, h: 0.85, fontSize: 14 }); }

// =====================================================================================================
sec("1 Analytical method");
divider("1 · Analytical method (M1)", "Closed-form inverse kinematics and own trajectories, no MoveIt");

{ const s = content("M1: closed-form inverse kinematics", "The IK solves the arm exactly in about 36 microseconds; the cutting pitch is an input.");
  formula(s, 0.6, 1.4, 6.6, 3.9, [
    "1  Pitch:   q₄ = θ",
    "2  Lift:   q₀ = z − z₀(θ)   (height fixed by z and the pitch)",
    "3  Elbow (planar 2R, link a and pitch-dependent b(θ)):",
    "     cos q₂ = (r² − a² − b²) / (2ab)  →  two branches ±q₂",
    "4  Shoulder:   q₁ = atan2(y, x) − atan2(b sin q₂, a + b cos q₂)",
    "5  Heading follows:   ψ = q₁ + q₂ + δ"], 15);
  txt(s, bl([[B("Move: "), { text: "synchronised trapezoidal joint profiles to the pre-cut pose" }],
             [B("Approach: "), { text: "straight line sampled finely, exact IK at each sample, so the line and the pitch are exact" }]], 14), { x: 0.6, y: 5.5, w: 6.6, h: 1.3 });
  const A0 = D.a0;
  box(s, 7.6, 1.4, 5.1, 5.4, C.background2);
  txt(s, "Verification (Stage A0)", { x: 7.8, y: 1.55, w: 4.7, h: 0.4, fontSize: 16, bold: true, color: C.text2 });
  stat(s, 7.8, 2.05, 4.7, `${A0.N.toLocaleString("en")}`, "random poses: solve → forward kinematics round trip", C.accent3);
  stat(s, 7.8, 3.4, 2.3, sci(A0.roundtrip_pos_max_m) + " m", "max position error", C.accent3, 24);
  stat(s, 10.3, 3.4, 2.3, `${f(A0.solve_time_mean_us, 0)} µs`, "mean solve time", C.accent3, 24);
  txt(s, `Joints recovered in all cases (max difference ${sci(A0.joint_recovery_max)} rad); own forward kinematics equals KDL to ${sci(A0.own_fk_vs_kdl_pos_max_m)} m. Stretched-elbow singularity found at q₂ = ${f(A0.singular_elbow_q2_at_pitch0, 3)} rad (pitch 0).`,
      { x: 7.8, y: 4.85, w: 4.7, h: 1.8, fontSize: 13 }); }

{ const s = content("M1 results: exact and fast, but blind to plants and limits",
  "Task success counts R1–R3; the R6 column was added after the singularity analysis showed M1's lines ignore the joint limits.");
  const m = M.M1;
  stat(s, 0.6, 1.35, 2.8, pct(m.task, NT), "task success (R1–R3)", C.accent3);
  stat(s, 3.6, 1.35, 2.8, pct(m.task6, NT), "including joint limits (R6)", C.accent4);
  stat(s, 6.6, 1.35, 2.8, `${f(m.comp_med * 1000, 0)} ms`, "computation per target (median)", C.accent3);
  stat(s, 9.6, 1.35, 3.1, `${m.ex_R4}/${m.ex_n}`, "Gazebo executions meeting R4 + R5", C.accent3);
  card(s, 0.6, 2.85, 5.9, 3.95, "Strengths", [
    "Exact IK: pitch error 0°, approach exactly straight",
    "Both elbow branches and the singularity known explicitly",
    "Deterministic; no framework, can run on a small computer or microcontroller",
    `Every target computed in ≤ ${f(m.comp_max * 1000, 0)} ms`], C.accent1);
  card(s, 6.8, 2.85, 5.9, 3.95, "Limitations", [
    [B("No obstacle knowledge: "), { text: `target ${m.fail.map(x => x[0]).join(", ")} moves through a plant; ${m.s2_collide} of ${m.s2_n} sequential moves collide` }],
    [B("Ignores joint limits on the line: "), { text: `${m.r6_viol.length} approaches exceed them (targets ${m.r6_viol.join(", ")}), worst ${f(D.crit.M1[18].acc, 2)}× the elbow acceleration limit` }],
    "Trapezoid profiles: acceleration steps (high jerk) for open-loop steppers",
    "Obstacle avoidance would mean re-implementing a planner"], C.accent4); }
methodVideo("M1", "M1 in Gazebo: through a plant and over the limit");

// =====================================================================================================
sec("2 MoveIt methods");
divider("2 · MoveIt 2 methods (M2, M2c, M2b)", "Default configuration, best configuration, and an exact IK plugin inside MoveIt");

{ const s = content("MoveIt IK on a 4-DOF arm: position is easy, pitch is not",
  "Stage B1: 200 reachable targets with a requested pitch. Only the analytic solution and pick_ik given the exact orientation hold the pitch.");
  const ik = D.ik; const names = Object.keys(ik);
  const rows = [["IK solver", "Solved", "Median time", "Median pitch error", "Max pitch error"]].concat(names.map(n => [n, `${ik[n].ok}/${ik[n].n}`,
    ik[n].t_med < 1e-3 ? `${f(ik[n].t_med * 1e6, 0)} µs` : `${f(ik[n].t_med * 1e3, 1)} ms`, `${f(ik[n].pitch_med, 2)}°`, { text: `${f(ik[n].pitch_max, 2)}°`, o: { bold: ik[n].pitch_max > 1, color: ik[n].pitch_max > 1 ? C.accent4 : C.text1 } }]));
  tbl(s, rows, { x: 0.6, y: 1.4, w: 6.4, colW: [2.3, 0.9, 1.05, 1.1, 1.05] });
  txt(s, bl([[B("KDL: "), { text: "numerical, Newton–Raphson on a 6-D pose error; on this arm it must be position-only, so the pitch is whatever the iteration lands on" }],
             [B("KDL with pitch weight 0: "), { text: "keeps the pitch joint fixed: exact only if it already holds θ (used in the hybrid)" }],
             [B("pick_ik: "), { text: "gradient + memetic search; with orientation it needs the exact reachable heading" }]], 14), { x: 0.6, y: 4.3, w: 6.4, h: 2.5 });
  img(s, `${SR}/stage_b/B1_pitch.png`, 7.3, 1.5, 5.4, 1120, 480, "Cumulative pitch error of the IK solvers");
  caption(s, "Cumulative pitch error of each solver; dashed line = the 1° rule (R2).", 7.3, 3.9, 5.4); }

{ const s = content("M2 (MoveIt default): 0 of 30 cuts, and why",
  "Default configuration: KDL IK, OMPL + CHOMP for the move, Pilz LIN for the approach.");
  const m = M.M2; const cnt = (w) => m.fail.filter(x => x[1] === w).length;
  stat(s, 0.6, 1.35, 3.0, pct(m.task, NT), "task success", C.accent4);
  stat(s, 3.8, 1.35, 3.0, `${f(m.pitch_err_med, 1)}°`, "median pitch error of the approaches", C.accent4);
  stat(s, 7.0, 1.35, 2.8, `${f(m.comp_med, 2)} s`, "computation per target", C.accent2);
  stat(s, 10.0, 1.35, 2.7, `${m.ex_R4}/${m.ex_n}`, "Gazebo runs meeting R4", C.accent4);
  const ch = [
    ["Pitch not controlled", `${cnt("pitch")} targets`, `Position-only KDL: the approach is planned but the tool arrives up to ${f(m.pitch_err_max, 0)}° off the cutting pitch. 0 of ${m.appr_found} planned approaches meet R2.`],
    ["Approach not planned", `${cnt("approach: no plan")} targets`, `Pilz LIN with a pose goal: the line's orientations are not reachable by a 4-DOF arm (${D.M2_lin_fail} × "failed to generate valid joint trajectory from the Cartesian path").`],
    ["Move not planned", `${cnt("move: no plan")} targets`, `The numerical IK's goal configuration was invalid (${D.M2_goal_coll} × "unable to sample any valid states for goal tree"). CHOMP also rejects pose goals outright, so an IK call had to come first.`]];
  ch.forEach(([h, n, d], k) => { const x = 0.6 + k * 4.08; box(s, x, 3.0, 3.9, 3.8, C.background2);
    txt(s, h, { x: x + 0.2, y: 3.12, w: 3.5, h: 0.4, fontSize: 16, bold: true, color: C.accent4 });
    txt(s, n, { x: x + 0.2, y: 3.52, w: 3.5, h: 0.5, fontSize: 24, bold: true, color: C.text2, fontFace: "+mj-lt" });
    txt(s, d, { x: x + 0.2, y: 4.1, w: 3.5, h: 2.6, fontSize: 14 }); }); }
methodVideo("M2", "M2 in Gazebo: the tool arrives at the wrong angle");

{ const s = content("M2c (MoveIt best): collision-aware but slow",
  "Everything stays inside MoveIt: pick_ik with orientation, allowed-collision matrix for the leaf contact, Pilz LIN for the approach.");
  const m = M.M2c; const na = m.fail.filter(x => x[1] === "approach: no plan").length;
  stat(s, 0.6, 1.35, 3.0, pct(m.task, NT), "task success", C.accent2);
  stat(s, 3.8, 1.35, 3.0, `${f(m.comp_med, 0)} s`, "median computation per target", C.accent4);
  stat(s, 7.0, 1.35, 2.8, `${f(m.goal_calls_med, 0)}`, "median IK calls per goal (heading search)", C.accent2);
  stat(s, 10.0, 1.35, 2.7, `${f(m.pitch_err_max, 3)}°`, "max pitch error when planned", C.accent1);
  card(s, 0.6, 2.85, 5.9, 3.95, "What was changed and how", [
    [B("Exact orientation: "), { text: "pick_ik with orientation; the reachable heading is found by a search in 0.15° steps plus refinement" }],
    [B("Leaf contact allowed: "), { text: "the allowed-collision matrix lets the shear touch the target leaf, as in pick-and-place" }],
    [B("Result: "), { text: "pitch correct, no path through plants, but the heading search costs tens of seconds" }]], C.text2);
  card(s, 6.8, 2.85, 5.9, 3.95, "Why it still fails", [
    [B(`${na} approaches not planned: `), { text: "Pilz LIN interpolates the orientation; on a 4-DOF arm the intermediate poses leave the reachable set and pick_ik is only approximate" }],
    [B("Slow: "), { text: `median ${f(m.comp_med, 0)} s, max ${f(m.comp_max, 0)} s per target, versus ${f(M.M3.comp_med, 1)} s for the hybrid` }],
    [B("Root cause: "), { text: "MoveIt has no exact IK for this arm. Fix: give it one (M2b)" }]], C.accent4); }
methodVideo("M2c", "M2c in Gazebo: right angle, but the approach is refused");

{ const s = content("M2b: an exact IK plugin inside MoveIt",
  "M2b.1 (IKFast) could not be generated; M2b.2 (own C++ plugin) works and equals the hybrid.");
  const V = (D.ver["M2b.2"] || {}).V1 || {}; const m = M["M2b.2"];
  card(s, 0.6, 1.4, 5.9, 5.4, "M2b.1 IKFast: not obtainable", [
    "OpenRAVE IKFast, 4-DOF type TranslationZAxisAngle4D",
    "The generator produced a degenerate solver (no valid solutions), also after snapping the joint angles",
    "Regenerated with the older sympy 0.7.1: still degenerate",
    "Matches reports from other 4-DOF arm users (OpenManipulator issue)"], C.accent4);
  box(s, 6.8, 1.4, 5.9, 5.4, C.background2);
  txt(s, "M2b.2 custom analytic plugin", { x: 7.0, y: 1.52, w: 5.5, h: 0.4, fontSize: 16, bold: true, color: C.accent1 });
  txt(s, "MoveIt KinematicsBase plugin (about 200 lines of C++) wrapping the same closed-form IK as M1.", { x: 7.0, y: 1.95, w: 5.5, h: 0.7, fontSize: 14 });
  stat(s, 7.0, 2.7, 2.6, `${V.requests ? V.requests.toLocaleString("en") : "–"}`, `IK requests in verification, ${V.failed} failed`, C.accent1);
  stat(s, 9.9, 2.7, 2.6, V.pos_err_max_m ? sci(V.pos_err_max_m) + " m" : "–", "max position error", C.accent1, 24);
  stat(s, 7.0, 4.1, 2.6, pct(m.task, NT), "task success (= M3)", C.accent1);
  stat(s, 9.9, 4.1, 2.6, `${f(m.comp_med, 2)} s`, "computation per target", C.accent1);
  txt(s, `Every MoveIt tool now accepts pose goals with the cutting pitch. Remaining failures are the hybrid's: targets ${m.fail.map(x => x[0]).join(", ")}.`, { x: 7.0, y: 5.6, w: 5.5, h: 1.1, fontSize: 14 }); }
methodVideo("M2b.2", "M2b.2 in Gazebo: exact IK inside MoveIt");

{ const s = content("MoveIt-only: strengths, limits and how it failed", "Summary of section 2.");
  card(s, 0.6, 1.4, 3.9, 5.4, "Strengths", ["Obstacle-aware planning with the planning scene (and octomap from the D405)", "Standard framework: RViz, execution manager, many planners", "Allowed-collision matrix handles the leaf contact"], C.accent1, 16);
  card(s, 4.7, 1.4, 3.9, 5.4, "Limitations", ["Built around 6-D pose goals and numerical IK", `Slow: ${f(M.M2.comp_med, 1)}–${f(M.M2c.comp_med, 0)} s per target vs ${f(M.M1.comp_med * 1000, 0)} ms analytic`, "OMPL is random; CHOMP takes joint goals only; Pilz PTP is slow"], C.accent2, 16);
  card(s, 8.8, 1.4, 3.9, 5.4, "How it failed", [
    [B("M2: "), { text: "pitch drift (R2), LIN line not reachable" }],
    [B("M2c: "), { text: "approach interpolation leaves the 4-DOF reachable set" }],
    [B("M2b.1: "), { text: "IKFast degenerate" }],
    [B("Fix: "), { text: "exact IK inside MoveIt (M2b.2) or outside it (hybrid)" }]], C.accent4, 16); }

// =====================================================================================================
sec("3 Hybrid method");
divider("3 · Hybrid method (M3)", "Analytic IK decides where the arm goes; MoveIt decides how to get there safely");

{ const s = content("M3: how the hybrid works", "The pitch problem disappears because MoveIt never has to solve for the pitch.");
  const steps = [["1", "Cut point c, pitch θ", "from perception"], ["2", "Analytic IK", "exact pre-cut and cut joint goals, chosen elbow branch"],
                 ["3", "OMPL + CHOMP", "collision-free, smooth move to the joint goal"], ["4", "Pilz LIN", "straight 30 mm approach, KDL with pitch weight 0"], ["5", "TOTG → controller", "time parameterisation, execution"]];
  steps.forEach(([n, h, d], k) => { const x = 0.6 + k * 2.47; box(s, x, 1.45, 2.25, 2.0, C.background2);
    chip(s, n, x + 0.15, 1.6, k === 1 ? C.accent3 : k === 3 ? C.accent4 : C.accent1, 0.45);
    txt(s, h, { x: x + 0.7, y: 1.6, w: 1.5, h: 0.45, fontSize: 15, bold: true, color: C.text2, valign: "middle" });
    txt(s, d, { x: x + 0.15, y: 2.15, w: 1.95, h: 1.2, fontSize: 13 });
    if (k < 4) s.addShape(pres.shapes.RIGHT_TRIANGLE, { x: x + 2.27, y: 2.3, w: 0.18, h: 0.3, fill: { color: C.accent6 }, line: { color: C.accent6, width: 0 }, rotate: 0, objectName: nm("arrow") }); });
  card(s, 0.6, 3.75, 5.9, 3.05, "What it solves, and how", [
    [B("Pitch: "), { text: "goals are joint values, so θ is exact; no orientation search" }],
    [B("CHOMP: "), { text: "gets joint goals, which is what it requires" }],
    [B("Straight line: "), { text: `the pitch joint already holds θ; KDL with weight 0 on it keeps it there, line within ${f(D.lin["kinematics_kdl_pitchlock.yaml"].dev_max, 3)} mm` }]], C.accent1, 14);
  card(s, 6.8, 3.75, 5.9, 3.05, "What it keeps from MoveIt", ["Planning scene and collision checking on every path", "Smooth, repeatable moves (OMPL + CHOMP)", "RViz + Gazebo interactive setup with the same plugin"], C.text2, 14); }

{ const s = content("M3 results: 25 of 30, and where it fails", "The four approach failures are the near-stretched targets examined in section 4.");
  const m = M.M3;
  stat(s, 0.6, 1.35, 2.8, pct(m.task, NT), "task success (R1–R3 and R6)", C.accent1);
  stat(s, 3.6, 1.35, 2.8, `${f(m.pitch_err_max, 1)}°`, "pitch error", C.accent1);
  stat(s, 6.6, 1.35, 2.8, `${f(m.line_dev_max, 3)} mm`, "max line deviation", C.accent1, 30);
  stat(s, 9.6, 1.35, 3.1, `${m.ex_R4}/${m.ex_n}`, "Gazebo runs meeting R4 + R5", C.accent1);
  const ap = m.fail.filter(x => x[1] === "approach: no plan").map(x => x[0]); const mv = m.fail.filter(x => x[1] !== "approach: no plan").map(x => x[0]);
  card(s, 0.6, 2.85, 5.9, 3.95, `Approach not planned: targets ${ap.join(", ")}`, [
    "Pilz LIN refuses the straight line: near full reach it needs more elbow acceleration than the limit",
    `Exact-line demand on these targets: ${minmax(ap.map(i => TI[i].acc))}× the limit`,
    [B("Cause: "), { text: "the elbow (stretched-arm) singularity, where the radial direction, the cut direction, becomes weak" }]], C.accent4);
  card(s, 6.8, 2.85, 5.9, 3.95, `Move not planned: target ${mv.join(", ")}`, [
    `CHOMP's smoothing pulls OMPL's detour back into a plant (${D.M3_chomp_coll} × "path is not collision free")`,
    "A safe failure: no colliding path is ever returned",
    "OMPL alone is the fallback for such tight spots"], C.accent2); }
methodVideo("M3", "M3 in Gazebo: exact and safe, near-reach approach refused");

// =====================================================================================================
sec("4 Singularity analysis");
divider("4 · Singularity and manipulability", "Where the arm loses the ability to move the tool, by how much, and why the cut direction is the weak one");

{ const s = content("The math: the Jacobian splits and det J = a·b·sin φ",
  `Verified numerically on ${D.sing.structure.n} random configurations: |det J₄ − a·b·sin φ| ≤ ${sci(D.sing.structure.max_abs_det4_minus_ab_sinphi)}.`);
  formula(s, 0.6, 1.4, 6.6, 2.75, [
    "Task velocity  [ẋ, ẏ, ż, θ̇]ᵀ = J₄(q) q̇",
    "Lift → z only; pitch → θ (and the tool offset): J₄ is block-triangular",
    "Horizontal block (shoulder q₁, elbow q₂):",
    "   J₂ = [ −a s₁ − b s₁₂   −b s₁₂ ;  a c₁ + b c₁₂   b c₁₂ ]",
    "det J₄ = det J₂ = a · b(θ) · sin φ"], 15);
  formula(s, 0.6, 4.35, 6.6, 2.45, [
    "SVD:  J₂ = U Σ Vᵀ,   Σ = diag(σmax, σmin)",
    "Manipulability  w = σmax σmin = a b |sin φ|   (Yoshikawa)",
    "Condition number  κ = σmax / σmin",
    "Joint rate for tool speed v in the weak direction:  q̇ ≈ v / σmin"], 15);
  card(s, 7.5, 1.4, 5.2, 5.4, "What it means for this arm", [
    [B("Type: "), { text: "elbow (boundary) singularity, φ = angle between the two links: they become collinear" }],
    [B("Stretched: "), { text: `r = a + b = ${f(radii.r_outer, 3)} m, reachable at the workspace edge` }],
    [B("Folded: "), { text: `r = |a − b| = ${f(radii.r_inner, 3)} m, outside the elbow limits` }],
    [B("Best conditioning: "), { text: `φ = 90°, r = √(a² + b²) = ${f(radii.r_best, 3)} m (σmin = ${f(radii.sigma_best[1], 3)} m/rad)` }],
    [B("Weak direction: "), { text: "radial, exactly the direction the shear advances toward the stem" }]], C.text2, 14);
  txt(s, `a = ${f(a, 4)} m (shoulder link), b(θ = 0) = ${f(radii.b, 4)} m (elbow to tool, horizontal)`, { x: 7.5, y: 6.82, w: 4.7, h: 0.3, fontSize: 10, color: C.accent6, italic: true }); }

{ const s = content("Singularity map over the workspace", "Colour = σmin of the shoulder–elbow Jacobian, pitch 0. Ellipses show the manipulability at sample points.");
  img(s, `${SR}/singularity/S1_map.png`, 0.6, 1.3, 7.8, 1440, 1000, "Map of the smallest singular value over the horizontal workspace with cut targets");
  card(s, 8.7, 1.4, 4.0, 5.4, "How to read it", [
    "Yellow ring: well conditioned; dotted line = best conditioning (φ = 90°)",
    "Dark outer edge: the stretched singularity, σmin → 0",
    "Ellipses: tool velocity reachable with unit joint speed; thin = weak direction (radial)",
    "Triangles: the 30 cut targets; red dots: stems",
    "Targets on the outer edge are the ones the planner refused"], C.text2, 14); }

{ const s = content("Along the reach: σmin collapses near full stretch", "Critical targets are those whose exact straight approach exceeds a joint acceleration limit.");
  img(s, `${SR}/singularity/S0_radial.png`, 0.6, 1.3, 6.8, 1440, 620, "Singular values versus distance from the shoulder axis");
  caption(s, "σmax, σmin and w versus the horizontal reach r; marks = cut targets, orange = critical.", 0.6, 4.3, 6.8);
  const rows = [["Target", "Reach r", "|sin φ|", "σmin [m/rad]", "κ", "Elbow acc. demand"]].concat(CRIT.map(i => [String(i), `${f(TI[i].r, 3)} m`, f(TI[i].sin_phi, 2), f(TI[i].smin, 3), f(TI[i].cond, 1), { text: `${f(TI[i].acc, 2)}×`, o: { bold: true, color: C.accent4 } }]));
  tbl(s, rows, { x: 7.6, y: 1.4, w: 5.1, colW: [0.75, 0.95, 0.7, 0.95, 0.65, 1.1] });
  txt(s, bl([`${D.sing.n_crit} of ${NT} targets exceed the limit; all lie beyond r ≈ ${f(Math.min(...CRIT.map(i => TI[i].r)), 2)} m`,
             `The median target needs ${f(T.map(t => t.acc).sort((x, y) => x - y)[Math.floor(T.length / 2)], 2)}× the limit`,
             `No target is exactly singular; the problem is the demand of a straight line at ${f(VAPP, 1)} m/s`], 14), { x: 0.6, y: 5.0, w: 12.1, h: 1.8 }); }

// =====================================================================================================
sec("5 Remedies");
divider("5 · Remedies: base shifting and damped least squares", "Analysed, calibrated and tested in Gazebo; the base must stay still while an area is cut");

{ const s = content("Five candidate remedies", "Base shifting per target is excluded by the operating rule; the parking position per area remains a planning choice.");
  const rows = [["Remedy", "Mechanism", "Effect on the critical targets", "Verdict"],
    ["Base shifting per target", "Drive the base so the shoulder is abreast of the target: r drops toward the best ring", `Demand ${minmax(D.sing.fix.map(x => x.acc_before))}× → ${minmax(D.sing.fix.map(x => x.acc_after))}×`, { text: "Excluded: base stays parked per area", o: { color: C.accent4, bold: true } }],
    ["Local slow-down", "Scale speed/acceleration of only those approaches", `Factor needed ${minmax(D.sing.fix.map(x => x.scale))}`, "Valid fallback; slower cuts"],
    ["DLS, variable damping", "Damp the joint rate only near the singularity", `${M["M3d-cal"].task6}/${NT} within limits (M3: ${M.M3.task6})`, { text: "Preferred arm-side remedy", o: { color: C.accent1, bold: true } }],
    ["Parking per area", "Choose each area's stop so targets stay ≤ the feasible reach", `${D.sweep.best.n_ok}/${NT} from one spot`, "Planning rule"],
    ["Velocity feed-forward", "Controller term k_ff · q̇ to reduce tracking lag", `Does not remove the ${LAG} Gazebo lag`, { text: "Tested, rejected", o: { color: C.accent4 } }]];
  tbl(s, rows, { x: 0.6, y: 1.4, w: 12.1, colW: [2.4, 4.0, 3.3, 2.4], fontSize: 13 }); }

{ const s = content("Base shifting: why it works, and why it is not used", "Animation: the same target before and after moving the base along the row.");
  s.addImage({ path: `${SR}/singularity/shift_animation.gif`, x: 0.6, y: 1.35, w: 7.0, h: 7.0 * 544 / 880, altText: "Animation of the arm reaching a target before and after a base shift", objectName: nm("gif") });
  const fx = D.sing.fix;
  card(s, 7.9, 1.4, 4.8, 3.0, "The calculation", [
    `Shift Δx = ${minmax(fx.map(x => x.dx), 2)} m along the row`,
    `Reach r → ${minmax(fx.map(x => x.r_after), 3)} m (best ring ${f(radii.r_best, 3)} m)`,
    `Elbow demand ${minmax(fx.map(x => x.acc_before))}× → ${minmax(fx.map(x => x.acc_after))}×`,
    `Pilz LIN: ${D.sing.lin_before}/${D.sing.lin_n} → ${D.sing.lin_after}/${D.sing.lin_n} approaches planned`], C.text2, 14);
  card(s, 7.9, 4.6, 4.8, 2.2, "Why it is not used", [
    "Operating rule: the base stays parked until an area is finished",
    `Shift per leaf adds odometry error and time; target ${D.sing.lin_new_fail.join(", ")} hit self-collision after a shift`], C.accent4, 14);
  caption(s, "Left: stretched arm (weak radial direction). Right: base moved, elbow bent near 90°.", 0.6, 5.85, 7.0); }

{ const s = content("Damped least squares: the math", "Variable damping after Nakamura and Maciejewski; closed-loop (CLIK) form used for the approach.");
  formula(s, 0.6, 1.4, 6.5, 3.4, [
    "min ‖J q̇ − v‖² + λ² ‖q̇‖²   ⇒   q̇ = Jᵀ (J Jᵀ + λ² I)⁻¹ v",
    "Per singular direction:  gain = σ / (σ² + λ²)  ≤ 1 / (2λ)",
    "Variable damping:  λ = 0 if σmin ≥ ε,",
    "      λ² = (1 − (σmin / ε)²) · λmax²   otherwise",
    "Closed loop:  q̇ = J_DLSᵀ (v_d + K e),  e = pose error"], 15);
  const dd = D.dls_demo;
  const rows = [["Target (σmin)", "λ = 0", "λ = 0.02", "λ = 0.05"]].concat(dd.rows.map(r => [`${r.i} (${f(r.smin, 3)})`].concat(["l0.0", "l0.02", "l0.05"].map(k => ({ text: `${f(r[k].rate, 2)} rad/s · ${f(r[k].tool, 0)} mm/s`, o: { color: r[k].rate > dd.elbow_vlim ? C.accent4 : C.text1, bold: r[k].rate > dd.elbow_vlim } })))));
  tbl(s, rows, { x: 0.6, y: 5.0, w: 6.5, colW: [1.6, 1.65, 1.65, 1.6] });
  caption(s, `Joint rate and tool speed for ${f(dd.v * 1000, 0)} mm/s commanded in the weak direction; red = above the ${f(dd.elbow_vlim, 1)} rad/s elbow limit.`, 0.6, 6.35, 6.5);
  card(s, 7.4, 1.4, 5.3, 5.4, "What the damping does", [
    "Strong directions keep gain ≈ 1/σ: tracking stays exact",
    "In the weak direction the joint rate is capped; the tool lags instead of the joint over-speeding",
    [B("ε: "), { text: "where damping starts (σmin threshold)" }],
    [B("λmax: "), { text: "how strongly the weak direction is damped at the singularity" }],
    [B("K: "), { text: "feedback gain that pulls the tool back onto the line after the lag" }]], C.text2, 14); }

{ const s = content("Why DLS is preferred over base shifting", "Both act on the same cause (σmin small); only DLS respects the fixed-base rule.");
  const rows = [["Criterion", "Base shifting", "DLS (variable λ)", "Local slow-down"],
    ["Base stays parked per area", { text: "No", o: { color: C.accent4, bold: true } }, { text: "Yes", o: { color: C.accent1, bold: true } }, { text: "Yes", o: { color: C.accent1, bold: true } }],
    ["Acts only where needed", "Per target, manual choice", "Automatic: λ = 0 while σmin ≥ ε", "Per target, manual flag"],
    ["Exact away from the edge", "Yes", "Yes (λ = 0)", "Yes"],
    ["Cost", "Base motion, odometry error, time", "Short lag on near-edge approaches", "Slower near-edge cuts"],
    ["Computation", "Re-plan from a new base pose", "Milliseconds, in the approach loop", "Re-time the line"],
    ["Fixes the last cm of reach?", "Yes (moves the target inward)", `No: physical limit at ${f(VAPP, 1)} m/s`, "Yes, at lower speed"]];
  tbl(s, rows, { x: 0.6, y: 1.4, w: 12.1, colW: [3.1, 3.0, 3.0, 3.0] });
  txt(s, [{ text: "Recommendation: ", options: { bold: true } }, { text: "DLS with calibrated damping as the default approach; a local slow-down only for the few cut points beyond the feasible reach; parking positions chosen per area so that few such points occur." }],
      { x: 0.6, y: 5.6, w: 12.1, h: 1.1, fontSize: 15 }); }

{ const s = content(`Calibrating λ: ${D.cal.n} approaches, ${D.cal.n_settings} settings`, "Protocol fixed before the runs (plan §10). Calibration set separate from the 30 comparison targets.");
  const Bd = D.bands, labs = Object.keys(Bd.settings), bins = Bd.bins;
  const cats = bins.slice(0, -1).map((b, k) => `${f(b, 2)}–${f(bins[k + 1], 2)}`);
  const data = labs.map(l => ({ name: l === "selected" ? `selected (${Bd.settings[l].prm.eps}/${Bd.settings[l].prm.lmax}/${Bd.settings[l].prm.K})` : l, labels: cats, values: Bd.settings[l].bands.map(b => 100 * b.ok / b.n) }));
  s.addChart(pres.charts.LINE, data, chartBase({ x: 0.6, y: 1.35, w: 7.6, h: 5.0, chartColors: [HX.accent6, HX.accent1, HX.accent4], lineSize: 2.5, lineDataSymbolSize: 7,
    valAxisMaxVal: 100, valAxisMinVal: 0, valAxisTitle: "approaches succeeding [%]", showValAxisTitle: true, valAxisTitleFontSize: 12, valAxisTitleColor: HX.dk1,
    catAxisTitle: "reach from the shoulder axis r [m]", showCatAxisTitle: true, catAxisTitleFontSize: 12, catAxisTitleColor: HX.dk1, catAxisLabelFontSize: 10, catAxisLabelRotate: -30,
    showTitle: true, title: "Success by reach band (30 approaches per band)" }));
  const cal = D.cal;
  box(s, 8.5, 1.4, 4.2, 5.4, C.background2);
  txt(s, "Selected setting", { x: 8.7, y: 1.52, w: 3.8, h: 0.4, fontSize: 16, bold: true, color: C.text2 });
  stat(s, 8.7, 1.95, 1.9, `${cal.sel.eps}`, "ε [m/rad]", C.accent1); stat(s, 10.7, 1.95, 1.9, `${cal.sel.lmax}`, "λmax [m/rad]", C.accent1);
  stat(s, 8.7, 3.25, 1.9, `${cal.sel.K}`, "K [1/s]", C.accent1); stat(s, 10.7, 3.25, 1.9, `${f(100 * cal.sel_success, 0)} %`, `success (first M3d: ${f(100 * cal.first, 0)} %)`, C.accent1);
  const sel = Bd.settings.selected.bands; const full = sel.map((b, k) => b.ok === b.n ? k : -1).filter(k => k >= 0); const rOk = bins[Math.max(...full) + 1];
  txt(s, bl([`Grid: ε ${cal.grid.eps.join(", ")}; λmax ${cal.grid.lmax.join(", ")}; K ${cal.grid.K.join(", ")}`,
             "Pass: joint limits (R6), ≤ 1 mm off the line, converged",
             `100 % up to r ≈ ${f(rOk, 2)} m; 0 % in the last band (elbow acceleration)`, "More damping does not help: it adds path error"], 13), { x: 8.7, y: 4.65, w: 3.8, h: 2.1 }); }

{ const s = content(`DLS results: hybrid from ${M.M3.task6} to ${M["M3d-cal"].task6} of ${NT} within limits`, "Same moves as M3; only the approach changes. Planned demand on the four critical targets.");
  const ms = ["M3", "M3d", "M3d-cal"];
  s.addChart(pres.charts.BAR, [{ name: "task success R1–R3", labels: ms, values: ms.map(m => M[m].task) }, { name: "including joint limits R6", labels: ms, values: ms.map(m => M[m].task6) }],
    chartBase({ x: 0.6, y: 1.35, w: 5.2, h: 4.4, barDir: "col", barGrouping: "clustered", chartColors: [HX.accent5, HX.accent1], showValue: true, dataLabelPosition: "outEnd",
      valAxisMaxVal: NT, valAxisMinVal: 0, showTitle: true, title: `Targets succeeding (of ${NT})`, barGapWidthPct: 60 }));
  const cr = D.crit;
  const series = [["exact line (M1)", "M1"], ["M3d", "M3d"], ["M3d-cal", "M3d-cal"]].map(([n, m]) => ({ name: n, labels: CRIT.map(i => `target ${i}`), values: CRIT.map(i => cr[m][i] ? cr[m][i].acc : 0) }));
  s.addChart([{ type: pres.charts.BAR, data: series, options: { barGrouping: "clustered", chartColors: [HX.accent3, HX.accent5, HX.accent1] } },
              { type: pres.charts.LINE, data: [{ name: "limit", labels: CRIT.map(i => `target ${i}`), values: CRIT.map(() => 1) }], options: { chartColors: [HX.accent4], lineSize: 2, lineDataSymbol: "none" } }],
    chartBase({ x: 6.1, y: 1.35, w: 6.6, h: 4.4, barDir: "col", valAxisMinVal: 0, showTitle: true, title: "Peak joint acceleration / limit (M3: no plan on all four)",
      showValue: false, valAxisLabelFormatCode: "0.0" }));
  const ok = (m) => CRIT.filter(i => cr[m][i] && cr[m][i].acc <= 1.01);
  txt(s, bl([`M3d: ${CRIT.map(i => `${i}: ${f(cr.M3d[i].acc, 2)}×`).join(", ")} · M3d-cal: ${CRIT.map(i => `${i}: ${f(cr["M3d-cal"][i].acc, 2)}×`).join(", ")} · exact line: ${CRIT.map(i => `${i}: ${f(cr.M1[i].acc, 2)}×`).join(", ")}`,
             `M3d-cal plans all four within the line rule; targets ${ok("M3d-cal").join(", ")} also within the limits, ${CRIT.filter(i => !ok("M3d-cal").includes(i)).map(i => `${i} at ${f(cr["M3d-cal"][i].acc, 2)}×`).join(", ")}`,
             `Approach line deviation ≤ ${f(M["M3d-cal"].line_dev_max, 2)} mm; pitch error ≤ ${f(M["M3d-cal"].pitch_err_max, 3)}°; Gazebo ${M["M3d-cal"].ex_R4}/${M["M3d-cal"].ex_n} meet R4 + R5`], 14), { x: 0.6, y: 5.85, w: 12.1, h: 1.1 }); }
methodVideo("M3d-cal", "M3d-cal in Gazebo: the near-reach cut is now made");

{ const s = content(`Gazebo: the tool lags ${LAG} near full reach, any planner`, "Executed deviation from the straight line (physics, effort control) on the four critical targets.");
  const G = D.gz, ids = CRIT.map(String);
  const ser = [["M1 (exact line)", G.M1], ["M3d", G.M3d], ["M3d-cal", G.M3dcal]].map(([n, g]) => ({ name: n, labels: ids.map(i => `target ${i}`), values: ids.map(i => g[i] ? g[i].line_dev_max_mm : 0) }));
  s.addChart(pres.charts.BAR, ser, chartBase({ x: 0.6, y: 1.35, w: 7.4, h: 5.0, barDir: "col", barGrouping: "clustered", chartColors: [HX.accent3, HX.accent5, HX.accent1],
    showValue: true, dataLabelFormatCode: "0.0", dataLabelPosition: "outEnd", valAxisMinVal: 0, valAxisTitle: "max deviation [mm]", showValAxisTitle: true, valAxisTitleFontSize: 12, valAxisTitleColor: HX.dk1,
    showTitle: true, title: "Executed deviation on the critical targets (R3 rule: 1 mm)" }));
  txt(s, `Control target 3 (well conditioned): M1 ${f(G.M1["3"].line_dev_max_mm, 2)} mm, M3d-cal ${f(D.ff[FFK[0]]["3"].line_dev_max_mm, 2)} mm.`, { x: 0.6, y: 6.45, w: 7.4, h: 0.4, fontSize: 12, color: C.accent6, italic: true });
  const FF = D.ff, keys = Object.keys(FF).sort((x, y) => parseFloat(x) - parseFloat(y)), tg = ["3"].concat(CRIT.map(String));
  const rows = [["k_ff", "Target 3", "Targets 0/12/18/20"]].concat(keys.map(k => [k, f(FF[k]["3"].line_dev_max_mm, 2), minmax(CRIT.map(i => FF[k][String(i)].line_dev_max_mm), 2)]));
  txt(s, "Velocity feed-forward test", { x: 8.3, y: 1.4, w: 4.4, h: 0.4, fontSize: 16, bold: true, color: C.text2 });
  tbl(s, rows, { x: 8.3, y: 1.85, w: 4.4, colW: [0.9, 1.4, 2.1] });
  txt(s, bl([`Cause: controller lag at large elbow rates, not torque (elbow load ≤ ${f(LOAD0, 0)} % without feed-forward)`,
             `Feed-forward ${FFK[1]} (= joint damping) helps ${minmax(FFG, 1)} mm; larger values overdrive the joint`,
             "Needs acceleration feed-forward, which the Humble controller does not offer"], 13), { x: 8.3, y: 4.25, w: 4.4, h: 2.6 }); }

{ const s = content("Base fixed: choose the parking spot per area", "Feasible reach = largest r at which every calibrated DLS approach passes.");
  const P = D.parking;
  const rows = [["Lateral distance to the cut points", `Row covered, feasible reach (${f(P.r_feasible, 3)} m)`, `Row covered, full reach (${f(P.r_max, 3)} m)`]].concat(P.area.map(x => [`${f(x.lateral, 2)} m`, `${f(2 * x.half_feasible, 2)} m`, `${f(2 * x.half_max, 2)} m`]));
  tbl(s, rows, { x: 0.6, y: 1.4, w: 7.2, colW: [2.4, 2.4, 2.4], fontSize: 13 });
  formula(s, 0.6, 3.75, 7.2, 1.0, ["Row length per parking spot = 2 · √(r² − d²)"], 18);
  card(s, 8.1, 1.4, 4.6, 5.4, "Result on the 30 targets", [
    `The targets span ${f(P.x_span[1] - P.x_span[0], 2)} m of row at ${f(P.lateral_range[0], 2)}–${f(P.lateral_range[1], 2)} m lateral distance`,
    `Best single parking spot: ${D.sweep.best.n_ok}/${NT} approaches feasible (failed: ${D.sweep.best.failed.join(", ")})`,
    "Moving the spot forward reaches far targets but folds the forearm into the robot body on targets behind the shoulder",
    "Plan areas no longer than the tabulated length, or slow down the few end-of-area cuts"], C.text2, 14);
  txt(s, bl(["Checked with the calibrated DLS approach, joint limits, straightness and self-collision", "Plants not included in the parking sweep"], 13), { x: 0.6, y: 5.0, w: 7.2, h: 1.6 }); }

// =====================================================================================================
sec("6 Comparison");
divider("6 · Comparison and conclusions", "Every method on the same 30 targets");

const MS = ["M1", "M2", "M2c", "M2b.2", "M3", "M3d-cal"];
videoSlide("Side by side, target 4: the cutting angle", "compare_target4", "Outcome per method", MS.map(m => vline(m, 4).map((r, j) => j ? r : { text: m + ": ", o: { bold: true } })),
  "All methods' close-up views of target 4, aligned by phase. Only M2 arrives at the wrong pitch.");
videoSlide("Side by side, target 20: near full reach", "compare_target20", "Outcome per method", MS.map(m => vline(m, 20).map((r, j) => j ? r : { text: m + ": ", o: { bold: true } })),
  "Near the stretched-elbow singularity: M1 exceeds the joint limit, the MoveIt-based methods and M3 refuse, M3d-cal cuts within the limit.");
videoSlide("Side by side, target 21: a plant in the way", "compare_target21", "Outcome per method", MS.map(m => vline(m, 21).map((r, j) => j ? r : { text: m + ": ", o: { bold: true } })),
  "Only M1 executes target 21, through the plant; every collision-aware method skips it.");
{ const s = content("Comparison of every method tried", "Task success: R1–R3; R6 = within joint limits. Pitch and line columns are the worst planned approach. Computation is the median per target.");
  const rowsDef = [["M1", "Analytical", "closed form", "own trapezoid / exact line"], ["M2", "MoveIt default", "KDL (position)", "OMPL + CHOMP / Pilz LIN"],
    ["M2c", "MoveIt best", "pick_ik + orientation", "OMPL + CHOMP / Pilz LIN"], ["M2b.1", "MoveIt + IKFast", "IKFast", "–"], ["M2b.2", "MoveIt + exact plugin", "analytic plugin", "OMPL + CHOMP / Pilz LIN"],
    ["M3", "Hybrid", "analytic + KDL pitch-lock", "OMPL + CHOMP / Pilz LIN"], ["M3d", "Hybrid + DLS", "analytic", "OMPL + CHOMP / DLS"], ["M3d-cal", "Hybrid + calibrated DLS", "analytic", "OMPL + CHOMP / DLS cal."]];
  const fam = { M1: C.accent3, M2: C.accent2, M2c: C.accent2, "M2b.1": C.accent2, "M2b.2": C.accent2, M3: C.accent1, M3d: C.accent1, "M3d-cal": C.accent1 };
  const rows = [["Method", "IK", "Move / approach", "Task", "Incl. R6", "Max pitch err.", "Max line dev.", "Compute", "Gazebo R4"]].concat(rowsDef.map(([k, n, ik, pl]) => {
    const m = M[k]; const hl = k === "M3d-cal" ? { fill: { color: "DCEFE3" }, bold: true } : {};
    const c = (t, o = {}) => ({ text: t, o: Object.assign({}, hl, o) });
    if (!m) return [c(`${k} ${n}`, { color: fam[k], bold: true }), c(ik), c("not obtainable: degenerate solver"), c("–"), c("–"), c("–"), c("–"), c("–"), c("–")];
    return [c(`${k} ${n}`, { color: fam[k], bold: true }), c(ik), c(pl), c(`${m.task}/${NT}`), c(`${m.task6}/${NT}`, { color: m.task6 < m.task ? C.accent4 : undefined }),
            c(`${f(m.pitch_err_max, m.pitch_err_max > 1 ? 0 : 3)}°`, { color: m.pitch_err_max > 1 ? C.accent4 : undefined }), c(`${f(m.line_dev_max, 2)} mm`),
            c(m.comp_med < 0.1 ? `${f(m.comp_med * 1000, 0)} ms` : `${f(m.comp_med, 1)} s`), c(`${m.ex_R4}/${m.ex_n}`, { color: m.ex_R4 < m.ex_n ? C.accent4 : undefined })];
  }));
  tbl(s, rows, { x: 0.6, y: 1.35, w: 12.1, colW: [2.3, 1.6, 2.2, 0.7, 0.8, 1.05, 1.05, 1.2, 1.2], fontSize: 12 });
  txt(s, `Gazebo R4 = executed S3 targets meeting the 2 mm / 1° rule. M1's 5 R6 violations include targets that need up to ${f(D.crit.M1[18].acc, 2)}× the elbow acceleration limit.`,
      { x: 0.6, y: 6.35, w: 12.1, h: 0.5, fontSize: 12, color: C.accent6, italic: true }); }

{ const s = content("Task success by method", "Same data as the table; the gap between the bars is the joint-limit (R6) violations.");
  const ms = ["M1", "M2", "M2c", "M2b.2", "M3", "M3d", "M3d-cal"];
  s.addChart(pres.charts.BAR, [{ name: "task success R1–R3", labels: ms, values: ms.map(m => M[m].task) }, { name: "including joint limits R6", labels: ms, values: ms.map(m => M[m].task6) }],
    chartBase({ x: 0.6, y: 1.35, w: 12.1, h: 5.4, barDir: "col", barGrouping: "clustered", chartColors: [HX.accent5, HX.accent1], showValue: true, dataLabelPosition: "outEnd",
      valAxisMaxVal: NT, valAxisMinVal: 0, showTitle: true, title: `Targets succeeding (of ${NT})`, barGapWidthPct: 50 })); }

{ const s = content("Conclusions and next steps", "");
  card(s, 0.6, 1.4, 6.0, 5.4, "Conclusions", [
    "MoveIt alone cannot hold the cutting pitch of a 4-DOF arm without an exact IK; with one (M2b.2) it equals the hybrid",
    "The hybrid keeps MoveIt's collision safety and the analytic IK's exact pitch",
    "The remaining failures are the elbow singularity at full reach: the cut direction is the weak one",
    `Calibrated DLS raises the hybrid to ${M["M3d-cal"].task6}/${NT} within joint limits; the last few cm of reach are a physical limit at ${f(VAPP, 1)} m/s`,
    `Gazebo's ${LAG} lag near full reach is controller lag; velocity feed-forward does not remove it`], C.text2, 16);
  card(s, 6.9, 1.4, 5.8, 5.4, "Next steps", [
    [B("Main method: "), { text: "M3d-cal (hybrid + calibrated DLS), OMPL fallback for tight spots" }],
    [B("Area planning: "), { text: `park so that cut points stay within ≈ ${f(D.parking.r_feasible, 2)} m of the shoulder; slow down the rest` }],
    [B("Stage C: "), { text: "look-then-move: stop at pre-cut, re-detect the stalk with the D405, correct with the analytic IK, then the straight approach" }],
    [B("Hardware: "), { text: "repeat the near-reach approaches on the real steppers and compare with Gazebo" }]], C.accent1, 16); }

(async () => {
  await pres.writeFile({ fileName: OUT });
  await applyTheme(OUT, THEME);
  console.log("wrote", OUT);
})();

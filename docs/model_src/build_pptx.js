// Builds docs/Validation_Presentation.pptx: calculations and simulation validation of the greenhouse robot's mobile base.
// Usage: cd docs/model_src && node build_pptx.js
const path = require("path");
const pptxgen = require("pptxgenjs");
const { applyTheme } = require("/home/ahmednouh/.claude/skills/synced/3ace2779-2f31-4427-bbd1-30917d683928_7c0da8f4-7281-430e-89e8-89a1216e1566/pptx/scripts/apply_theme.js");

const ROOT = "/home/ahmednouh/Assem6_urdf";
const SIZES = require(path.join(ROOT, "docs/pptx_assets/sizes.json"));
const BUILD = "docs/model_src/build", SIM = "ros2_ws/sim_results", ASSET = "docs/pptx_assets";
const OUT = path.join(ROOT, "docs/Validation_Presentation.pptx");

const THEME = {
  name: "Greenhouse Robot",
  headFontFace: "Calibri", bodyFontFace: "Calibri",
  colors: { dk1: "1A1A1A", lt1: "FFFFFF", dk2: "2B3A42", lt2: "F2F2F2", accent1: "1F4E79", accent2: "8C8C8C",
            accent3: "5B6770", accent4: "C55A11", accent5: "A6A6A6", accent6: "404040", hlink: "1F4E79", folHlink: "5B6770" },
};
const GRID = "D9D9D9";

const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE";                       // 13.333 x 7.5 in
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.title = "Mobile base: calculations and simulation validation";
const C = pres.SchemeColor;
const W = 13.333, M = 0.6;

// ------------------------------------------------------------------ layouts
pres.defineSlideMaster({
  title: "TITLE", background: { color: C.background1 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: M, y: 2.4, w: W - 2 * M, h: 1.3, fontSize: 40, bold: true, color: C.text2, valign: "bottom", align: "left" }, text: "" } },
    { placeholder: { options: { name: "body", type: "body", x: M, y: 3.85, w: W - 2 * M, h: 1.2, fontSize: 20, color: C.accent3, valign: "top", align: "left" }, text: "" } },
  ],
});
pres.defineSlideMaster({
  title: "SECTION", background: { color: C.background2 },
  objects: [
    { placeholder: { options: { name: "body", type: "body", x: M, y: 2.5, w: 3, h: 0.6, fontSize: 18, color: C.accent3, align: "left" }, text: "" } },
    { placeholder: { options: { name: "title", type: "title", x: M, y: 3.1, w: W - 2 * M, h: 1.2, fontSize: 36, bold: true, color: C.text2, valign: "top", align: "left" }, text: "" } },
  ],
  slideNumber: { x: W - 1.0, y: 7.0, w: 0.5, h: 0.3, fontSize: 10, color: C.accent2 },
});
pres.defineSlideMaster({
  title: "CONTENT", background: { color: C.background1 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: M, y: 0.35, w: W - 2 * M, h: 0.75, fontSize: 30, bold: true, color: C.text2, valign: "middle", align: "left" }, text: "" } },
    { text: { text: "Greenhouse robot · mobile base validation", options: { x: M, y: 7.0, w: 6, h: 0.3, fontSize: 10, color: C.accent2, isTextBox: true } } },
  ],
  slideNumber: { x: W - 1.0, y: 7.0, w: 0.5, h: 0.3, fontSize: 10, color: C.accent2 },
});

// ------------------------------------------------------------------ helpers
const abs = (p) => path.join(ROOT, p);
function fit(slide, rel, x, y, maxW, maxH, opts = {}) {
  const [pw, ph] = SIZES[rel];
  let w = maxW, h = (maxW * ph) / pw;
  if (h > maxH) { h = maxH; w = (maxH * pw) / ph; }
  const xo = opts.align === "left" ? x : x + (maxW - w) / 2;
  slide.addImage({ path: abs(rel), x: xo, y, w, h, objectName: opts.name || path.basename(rel), altText: opts.alt || path.basename(rel) });
  return { x: xo, y, w, h };
}
function eqRow(slide, label, n, y, h = 0.42, xEq = 4.3, maxW = null) {
  slide.addText(label, { x: M, y, w: xEq - M - 0.2, h, fontSize: 15, color: C.text1, valign: "middle", margin: 0, isTextBox: true });
  const rel = `${BUILD}/eq${String(n).padStart(2, "0")}.png`;
  const [pw, ph] = SIZES[rel];
  const w = Math.min((h * pw) / ph, maxW || (W - M - xEq));
  slide.addImage({ path: abs(rel), x: xEq, y, w, h: (w * ph) / pw, objectName: `equation ${n}`, altText: `equation ${n}` });
}
function bullets(slide, items, x, y, w, h, size = 16) {
  slide.addText(items.map((t, i) => ({ text: t, options: { bullet: true, breakLine: i < items.length - 1, paraSpaceAfter: 8 } })),
    { x, y, w, h, fontSize: size, color: C.text1, valign: "top", isTextBox: true });
}
function note(slide, text, y = 6.45) {
  slide.addText(text, { x: M, y, w: W - 2 * M, h: 0.4, fontSize: 14, italic: true, color: C.accent3, margin: 0, isTextBox: true });
}
function table(slide, rows, x, y, w, colW, size = 13, boldFirstCol = false) {
  const data = rows.map((r, i) => r.map((c, j) => ({
    text: String(c),
    options: { bold: i === 0 || (boldFirstCol && j === 0), fill: { color: i === 0 ? THEME.colors.lt2 : "FFFFFF" }, color: THEME.colors.dk1 },
  })));
  slide.addTable(data, { x, y, w, colW, fontSize: size, fontFace: THEME.bodyFontFace, border: { type: "solid", pt: 0.75, color: GRID },
                         margin: 0.06, valign: "middle" });
}
function cmd(slide, lines, x, y, w, label = "Run (in ros2_ws, sourced shell):") {
  const runs = [{ text: label, options: { bold: true, color: C.accent3, breakLine: true } }];
  lines.forEach((l, i) => runs.push({ text: l, options: { fontFace: "Courier New", color: C.text1, breakLine: i < lines.length - 1 } }));
  slide.addText(runs, { x, y, w, h: 0.24 * (lines.length + 1) + 0.1, fontSize: 10, margin: 0, valign: "top", isTextBox: true,
                        objectName: "run command" });
}
function stat(slide, value, label, x, y, w) {
  slide.addText(value, { x, y, w, h: 0.8, fontSize: 36, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  slide.addText(label, { x, y: y + 0.8, w, h: 0.7, fontSize: 14, color: C.accent3, valign: "top", margin: 0, isTextBox: true });
}
let section = "";
function sectionSlide(num, title) {
  section = title;
  pres.addSection({ title });
  const s = pres.addSlide({ masterName: "SECTION", sectionTitle: title });
  s.addText(num, { placeholder: "body" });
  s.addText(title, { placeholder: "title" });
  return s;
}
function content(title) {
  const s = pres.addSlide({ masterName: "CONTENT", sectionTitle: section });
  s.addText(title, { placeholder: "title" });
  return s;
}

// ------------------------------------------------------------------ 1 title
pres.addSection({ title: "Introduction" });
let s = pres.addSlide({ masterName: "TITLE", sectionTitle: "Introduction" });
s.addText("Greenhouse Robot: Mobile Base", { placeholder: "title" });
s.addText("Calculations and simulation validation\nAckermann base · open differential · drive motor selection", { placeholder: "body" });

// ------------------------------------------------------------------ 2 flow
s = content("What was done");
const steps = [["1", "Assumptions, parameters, masses"], ["2", "Mathematical model (statics, traction, motors)"],
               ["3", "Findings and motor selection"], ["4", "Gazebo simulation (ROS 2)"], ["5", "Simulation vs math model"]];
steps.forEach(([n, t], i) => {
  const y = 1.55 + i * 0.95;
  s.addText(n, { x: M, y, w: 0.6, h: 0.6, fontSize: 28, bold: true, color: C.accent1, margin: 0, valign: "middle", isTextBox: true });
  s.addText(t, { x: M + 0.8, y, w: 7, h: 0.6, fontSize: 20, color: C.text1, margin: 0, valign: "middle", isTextBox: true });
});
fit(s, `${ASSET}/gazebo_frame.png`, 8.4, 1.6, 4.3, 3.4, { alt: "Gazebo simulation of the robot" });
s.addText("Method follows Atwa et al. (AMR-BPS), with Gazebo in place of MSC-ADAMS", { x: 8.4, y: 4.6, w: 4.3, h: 0.7, fontSize: 12, color: C.accent3, isTextBox: true });

// ------------------------------------------------------------------ section 1
sectionSlide("01", "Assumptions, parameters and masses");

s = content("Assumptions");
bullets(s, ["Straight motion: lateral forces neglected", "One contact point per wheel; identical wheels",
            "CoM on the centre line: equal left/right loads", "Coulomb friction, μ = 0.3–0.5 (agricultural soil)",
            "Rolling resistance C_rr = 0.10 (assumed)", "Tank liquid does not move (no sloshing)",
            "One drive input → open differential: equal torque to both rear wheels"], M, 1.4, 6.6, 5.0, 17);
fit(s, `${BUILD}/fbd.png`, 7.4, 1.4, 5.3, 4.8, { alt: "Free-body diagram" });

s = content("Parameters");
table(s, [["Symbol", "Parameter", "Value", "Source"],
          ["L", "Wheelbase", "390 mm", "CAD"], ["T", "Track width", "440 mm", "CAD"], ["w", "Steering pivot distance", "280 mm", "CAD"],
          ["d", "Wheel diameter", "206 mm", "CAD"], ["v", "Working speed", "0.2 m/s", "Data checklist"],
          ["a", "Start-up acceleration", "0.4 m/s²", "Assumed"], ["θ", "Max slope", "5°", "Data checklist"],
          ["δ", "Max steering angle", "20°", "Data checklist"], ["μ", "Wheel–soil friction", "0.3 – 0.5", "Reference paper"],
          ["C_rr", "Rolling resistance", "0.10", "Assumed"], ["n, η", "Motor→wheel ratio, efficiency", "5:1, 0.85", "Design"],
          ["k, c", "Tyre–soil stiffness, damping", "500 kN/m, 3 kN·s/m", "Yoo et al. 2021"],
          ["—", "Row length / time at 0.2 m/s", "24.16 m / 120.8 s", "Greenhouse"]], M, 1.35, 12.1, [1.1, 4.8, 3.2, 3.0], 13);

s = content("Masses and centre of mass");
table(s, [["Part", "Mass [kg]"], ["Chassis, drivetrain, electronics, empty tanks", "28.16"], ["Rear wheels (2)", "2 × 1.56"],
          ["Front wheels (2)", "2 × 1.44"], ["Steering knuckles (2)", "2 × 0.13"], ["Lift carriage", "0.447"],
          ["Arm link 1 / link 2", "0.219 / 0.234"], ["Wrist + shear", "0.282"], ["Total, empty", "35.6"],
          ["Liquid, 4 tanks × 3.08 L", "12.3"], ["Total, full", "47.9"]], M, 1.35, 6.6, [4.6, 2.0], 13);
table(s, [["CoM (from rear axle, ground)", "Empty", "Full"], ["X, ahead of rear axle", "167 mm", "111 mm"],
          ["H, above ground", "317 mm", "333 mm"], ["Load on driven rear axle", "57 %", "72 %"]], 7.6, 1.35, 5.1, [2.6, 1.25, 1.25], 13);
s.addText("Masses: shape × material (aluminium arm, PLA end-effector, steel sheets, aluminium C-beam), calibrated to the 35.6 kg total. To be confirmed by weighing.",
          { x: 7.6, y: 3.4, w: 5.1, h: 1.2, fontSize: 13, color: C.accent3, isTextBox: true });

// ------------------------------------------------------------------ section 2
sectionSlide("02", "Mathematical model");

s = content("Wheel loads");
eqRow(s, "Vertical equilibrium", 1, 1.6);
eqRow(s, "Axle loads (moments about the rear contact)", 2, 2.5, 0.5);
eqRow(s, "On a slope and while accelerating", 6, 3.5, 0.5);
note(s, "Climbing and accelerating move load onto the driven rear axle.", 4.6);

s = content("Traction and drive torque");
eqRow(s, "Traction limit per wheel", 3, 1.5);
eqRow(s, "Open differential, motor torque", 4, 2.3, 0.5);
eqRow(s, "Required force and axle torque", 5, 3.2);
eqRow(s, "Wheel speed, motor speed, power", 7, 4.0, 0.48);
note(s, "Valid design: T_d,req ≤ μ N_r r (no slip) and T_m within the motor rating.", 5.0);

s = content("Steering, turning and stability");
eqRow(s, "Ackermann condition", 9, 1.5, 0.45, 3.6, 6.6);
eqRow(s, "No sliding in a turn", 10, 2.4, 0.62, 3.6, 6.6);
eqRow(s, "Steering torque (standing)", 11, 3.45, 0.55, 3.6, 6.6);
eqRow(s, "Tipping limits", 12, 4.4, 0.45, 3.6, 6.6);
fit(s, `${BUILD}/ackermann.png`, 10.6, 1.3, 2.1, 4.0, { alt: "Ackermann geometry" });

s = content("Drive motor: power check");
eqRow(s, "DC motor torque–speed line, power", 14, 1.6, 0.45);
eqRow(s, "Requirement at 0.2 m/s", 15, 2.6, 0.48);
bullets(s, ["A gearbox trades speed for torque; it cannot add power", "P_req above the motor's continuous power → no gear ratio works",
            "Datasheet \"rated power\" can be electrical input (V × I), not shaft output"], M, 3.7, 12, 2.2, 16);

// ------------------------------------------------------------------ section 3
sectionSlide("03", "Findings from the model");

s = content("Key results");
stat(s, "3.6 N·m", "axle torque, flat ground, 0.2 m/s (empty)", M, 1.5, 3.7);
stat(s, "11.0 N·m", "axle torque, 5° start, full tanks (worst case)", M + 4.1, 1.5, 3.7);
stat(s, "μ ≥ 0.34", "grip needed on the 5° slope (design value)", M + 8.2, 1.5, 3.7);
stat(s, "8–21 W", "drive shaft power needed at 0.2 m/s", M, 3.7, 3.7);
stat(s, "≥ 18°", "tipping angle (worst case) vs 5° max slope", M + 4.1, 3.7, 3.7);
stat(s, "6.1 N·m", "steering torque at standstill (both wheels)", M + 8.2, 3.7, 3.7);
note(s, "Traction and motor power, not stability, limit the base.", 5.9);

s = content("Required torque vs traction capacity");
fit(s, `${BUILD}/torque.png`, M, 1.3, 8.4, 5.0, { align: "left", alt: "Required axle torque and traction limit vs mass" });
bullets(s, ["Flat ground: large margin", "5° start, empty: needs μ ≥ 0.34", "Full tanks shift load to the rear: easier climb"], 9.3, 1.6, 3.5, 3.5, 15);

s = content("Drive motor selection");
table(s, [["", "OLD: 32GP-31ZY 30 rpm", "NEW: 2 × 36GP-555 118 rpm"], ["Stall / rated torque", "12.16 / 3.34 N·m", "7.26 / 2.16 N·m"],
          ["No-load speed, ratio to wheel", "30 rpm, 1:1", "118 rpm, 5:1"], ["Continuous shaft power", "7.6 W", "18.8 W (datasheet 21.7 W)"],
          ["Maximum shaft power", "9.6 W", "22.4 W"], ["Top speed", "0.32 m/s", "0.25 m/s"]], M, 1.35, 7.4, [2.6, 2.4, 2.4], 13);
table(s, [["At 0.2 m/s", "Needed", "OLD", "NEW"], ["Flat, empty", "8.2 W", "108 %", "44 %"], ["Flat, full", "11.1 W", "146 %", "59 %"],
          ["5°, empty", "15.4 W", "202 %", "82 %"], ["5°, full", "20.7 W", "271 %", "110 %"]], 8.3, 1.35, 4.4, [1.4, 1.0, 1.0, 1.0], 13);
note(s, "Old motor: \"21 W\" is electrical input (12 V × 1.8 A); shaft output ≈ 8–10 W → rejected. New: two motors on one differential input.", 5.4);

// ------------------------------------------------------------------ section 4
sectionSlide("04", "Validation in simulation");

s = content("Simulation set-up");
bullets(s, ["ROS 2 Humble + Gazebo Classic 11 (ODE, 1 ms step)", "Robot model from SolidWorks (URDF), masses as above",
            "Torque-driven motors, limited by datasheet torque–speed lines", "Custom controller: one drive input → open differential",
            "Tyre–soil contact: k = 500 kN/m, c = 3 kN·s/m, μ, C_rr", "Sensors: wheel force/torque, true position and speed"], M, 1.4, 6.4, 3.9, 16);
fit(s, `${ASSET}/gazebo_frame.png`, 7.2, 1.4, 5.5, 4.0, { alt: "Gazebo simulation" });
cmd(s, ["cd ~/Assem6_urdf/ros2_ws && source install/setup.bash && source /usr/share/gazebo/setup.sh",
        "ros2 launch greenhouse_robot_bringup sim.launch.py drive:=new mu:=0.5 tank_fill:=1 gui:=true"], M, 5.6, 12.1,
    "Set up the shell (every command on the next slides starts from here), then start the simulation:");

s = content("Force model: math vs simulation");
table(s, [["Quantity", "Math model", "Gazebo", "Diff."], ["Axle torque, flat, empty / full", "3.60 / 4.84 N·m", "3.63 / 4.85 N·m", "+0.8 / +0.2 %"],
          ["Axle torque, 5° steady, empty / full", "6.72 / 9.04 N·m", "6.73 / 9.06 N·m", "+0.2 %"],
          ["Axle torque, 5° start, empty / full", "8.19 / 11.0 N·m", "8.61 / 11.5 N·m", "+5.2 / +4.5 %"],
          ["Rear normal force, 5° start / steady", "235 / 224 N", "236 / 224 N", "≤ 0.4 %"],
          ["Tipping back / side (full, arm out)", "17.3° / 31.4°", "17.5° / 31.5°", "+1.4 / +0.4 %"]], M, 1.35, 12.1, [4.6, 2.6, 2.6, 2.3], 14);
note(s, "Agreement 0.2–5 %. Start torque slightly higher in simulation: controller overshoot and wheel inertia.", 4.6);
cmd(s, ["python3 tools/validate.py --only=drive,slip,steer,tip     # headless, ~20 min",
        "python3 tools/validate.py --report --base-only            # tables and plots from saved data"], M, 5.4, 12.1);

s = content("Slope climb and tipping in simulation");
fit(s, `${SIM}/validation/V2_climb.png`, M, 1.2, 6.4, 5.4, { align: "left", alt: "5 degree climb: torque, speed, rear load" });
fit(s, `${SIM}/validation/V6_tipping.png`, 7.4, 1.4, 5.3, 2.4, { alt: "Tipping test" });
bullets(s, ["5° start: torque and rear load follow Eqs. 5–6", "Tipping: wheel load reaches zero at 17.5° (back) and 31.5° (side)"], 7.4, 4.1, 5.3, 1.3, 15);
cmd(s, ["python3 tools/validate.py --only=slip,tip", "python3 tools/validate.py --report --base-only"], 7.4, 5.6, 5.3);

s = content("E1: constant wheel speed for 120.8 s");
eqRow(s, "Wheel speed for 0.2 m/s", 16, 1.35, 0.45, 3.6);
table(s, [["Drive", "Tanks", "Distance (24.16 m)", "Mean speed", "Motor torque", "Wheel speed"],
          ["OLD", "empty", "24.10 m", "0.200 m/s", "127 % rated", "111 deg/s"], ["NEW", "empty", "24.10 m", "0.200 m/s", "39 % rated", "111 deg/s"],
          ["OLD", "full", "20.71 m (−14 %)", "0.171 m/s", "171 % rated", "95 deg/s"], ["NEW", "full", "24.10 m", "0.199 m/s", "53 % rated", "111 deg/s"]],
      M, 2.2, 12.1, [1.3, 1.3, 2.6, 2.1, 2.5, 2.3], 14);
note(s, "Old motor: overloaded when empty, cannot hold the speed when full. New drive finishes the row in all cases.", 4.6);
cmd(s, ["python3 tools/compare_motors.py                       # E1 + E2, both drives, headless (~35 min)",
        "ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=e1 drive:=new tank_fill:=1   # live (or drive:=old)"], M, 5.4, 12.1);

s = content("E1: full tanks, old vs new");
fit(s, `${SIM}/motor_comparison/E1_full.png`, M, 1.15, 12.1, 5.1, { alt: "E1 full tanks plots" });
cmd(s, ["python3 tools/compare_motors.py --report     # redraw from saved data"], M, 6.3, 12.1);

s = content("E2: constant torque input (rated motor torque)");
table(s, [["Drive", "μs", "Displacement", "Max speed", "Normal force", "Wheel torque", "Wheel speed"],
          ["OLD, 3.34 N·m", "0.5 / 0.4 / 0.3", "0.03 m", "0.00 m/s", "102 N", "1.42 N·m", "0.1 deg/s"],
          ["NEW, 2.16 N·m", "0.5 / 0.4 / 0.3", "27.15 m", "0.235 m/s", "102 N", "1.80 N·m", "125 deg/s"]], M, 1.35, 12.1, [2.1, 1.8, 1.9, 1.6, 1.5, 1.6, 1.6], 14);
fit(s, `${SIM}/motor_comparison/E2_mu0.5.png`, 7.6, 2.75, 5.1, 4.1, { alt: "E2 plots" });
bullets(s, ["Old: 2.84 N·m at the axle < 3.60 N·m rolling resistance → no motion", "New: accelerates to 0.235 m/s",
            "Same result for all μ: no wheel slip"], M, 3.0, 6.6, 2.1, 15);
cmd(s, ["python3 tools/compare_motors.py", "ros2 launch greenhouse_robot_bringup base_demo.launch.py", "    scenario:=e2 drive:=new        # live (or drive:=old)"], M, 5.25, 6.8);

s = content("Hill start on 5°: when friction matters");
table(s, [["After restart (full tanks)", "μ = 0.4", "μ = 0.15"], ["True speed", "0.178 m/s", "0.120 m/s"],
          ["Wheel speed × r", "0.18 m/s", "0.18 m/s"], ["Slip", "≈ 1 %", "95 % → 7 % (mean 34 %)"],
          ["Distance in 19 s", "3.41 m", "2.24 m"]], M, 1.35, 6.3, [2.5, 1.6, 2.2], 14);
bullets(s, ["Stop 4 s on the slope (x = 6.5 m), then restart uphill from rest", "μ = 0.4: wheels grip at once",
            "μ = 0.15: wheels spin, robot barely moves at first", "Model: hill start needs μ ≥ 0.28 (full tanks)"], M, 3.75, 6.3, 1.9, 15);
cmd(s, ["python3 tools/hillstart_mu.py        # μ 0.4 and 0.15, headless (~4 min)", "ros2 launch greenhouse_robot_bringup base_demo.launch.py",
        "    scenario:=hillstart drive:=new mu:=0.15 tank_fill:=1     # live"], M, 5.75, 6.4);
fit(s, `${SIM}/hillstart/hillstart_mu0.4_vs_mu0.15.png`, 7.2, 1.15, 5.5, 5.75, { alt: "Hill start: mu 0.4 vs mu 0.15" });

s = content("Where the new drive dominates");
fit(s, `${SIM}/motor_comparison/dominance.png`, M, 1.2, 12.1, 4.3, { alt: "Speed, load and power vs tank fill" });
note(s, "Old motor exceeds its rating at every load. New drive stays within rating except the 5° climb with full tanks (99 %).", 5.65);
cmd(s, ["python3 tools/compare_motors.py --report     # model lines + simulation points"], M, 6.2, 12.1);

// ------------------------------------------------------------------ section 5
sectionSlide("05", "Final validation");

s = content("Simulation videos");
const cover = (p) => "data:image/png;base64," + require("fs").readFileSync(abs(p)).toString("base64");
s.addMedia({ type: "video", path: abs(`${SIM}/motor_comparison/motor_comparison_gazebo.mp4`), x: M, y: 1.4, w: 5.9, h: 3.32,
             cover: cover(`${ASSET}/gazebo_cover.png`), objectName: "Gazebo video" });
s.addMedia({ type: "video", path: abs(`${SIM}/motor_comparison/motor_comparison_plots.mp4`), x: 6.83, y: 1.4, w: 5.9, h: 3.32,
             cover: cover(`${ASSET}/plots_cover.png`), objectName: "Plots video" });
s.addText("Gazebo: old (left) vs new (right), E1 full tanks, 4× speed", { x: M, y: 4.85, w: 5.9, h: 0.4, fontSize: 13, color: C.accent3, isTextBox: true });
s.addText("Same runs: speed, torque and distance", { x: 6.83, y: 4.85, w: 5.9, h: 0.4, fontSize: 13, color: C.accent3, isTextBox: true });
cmd(s, ["python3 tools/compare_motors.py --video      # Gazebo camera recording, old | new (needs a display)",
        "python3 tools/compare_motors.py --report     # animated plots video"], M, 5.5, 12.1);

s = content("Math model vs simulation");
table(s, [["Check", "Math model", "Simulation", "Agreement"], ["Wheel loads and axle torques", "Eqs. 2, 5, 6", "Gazebo F/T, joint torque", "0.2–5 %"],
          ["Tipping angles", "Eq. 12", "Tilted gravity", "≤ 1.4 %"], ["Speed held on 5° (old / new)", "0.113–0.199 m/s", "0.113–0.199 m/s", "0 %"],
          ["Motor load (% of rated)", "39–319 %", "39–319 %", "0 %"], ["Row 24.16 m in 120.8 s (new)", "24.16 m", "24.10 m", "−0.3 %"],
          ["Old motor fails at full load", "171 % rated", "20.71 m, 171 % rated", "confirmed"],
          ["Hill start, full tanks, low grip", "slips below μ 0.28", "μ 0.15: 34 % mean slip", "confirmed"]], M, 1.35, 12.1, [3.8, 2.7, 3.3, 2.3], 14);
note(s, "The simulation confirms the math model within a few percent and the motor choice.", 5.5);

s = content("Conclusions");
table(s, [["Function", "Choice", "Reason"], ["Drive", "2 × 36GP-555 118 rpm → open differential, 5:1", "≈ 22 W vs 8–21 W needed; holds 0.2 m/s"],
          ["Steering", "NEMA 17 17HS8401", "≈ 22 % of holding torque; no missed steps"], ["Lift", "NEMA 17 + T8 screw", "6× margin; add brake (not self-locking)"],
          ["Rejected", "32GP-31ZY 30 rpm", "≈ 8–10 W shaft power: too weak"]], M, 1.35, 12.1, [1.6, 5.0, 5.5], 14);
s.addText("Limitations", { x: M, y: 4.0, w: 6, h: 0.4, fontSize: 18, bold: true, color: C.text2, margin: 0, isTextBox: true });
bullets(s, ["Gazebo has one friction coefficient (μs used)", "C_rr = 0.10 is an input", "No motor heating or cable voltage drop"], M, 4.45, 5.8, 1.9, 14);
s.addText("Next steps", { x: 6.9, y: 4.0, w: 6, h: 0.4, fontSize: 18, bold: true, color: C.text2, margin: 0, isTextBox: true });
bullets(s, ["Weigh the robot, measure CoM", "Measure μ and C_rr on greenhouse soil", "Bench-test the drive motors"], 6.9, 4.45, 5.8, 1.9, 14);

(async () => {
  await pres.writeFile({ fileName: OUT });
  await applyTheme(OUT, THEME);
  console.log("wrote", OUT);
})();

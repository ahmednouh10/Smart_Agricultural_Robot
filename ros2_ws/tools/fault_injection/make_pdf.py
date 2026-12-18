#!/usr/bin/env python3
"""Fault test report as PDF. Measured numbers come from the result files; the story of amendments from RULES.md. usage: make_pdf.py <results.json> <moments.json> <out.pdf> (LaTeX files go to a temporary folder)"""
import json, os, subprocess, sys, tempfile, shutil
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

res, mom, out = json.load(open(sys.argv[1])), json.load(open(sys.argv[2])), os.path.abspath(sys.argv[3]); S, RUNS = res["summary"], [r for r in res["runs"]]; V = [r for r in RUNS if r["valid"]]
STOP = ["F1", "F2", "F3", "F4", "F5", "F8", "F9"]; low = lambda n: 100 * 0.05 ** (1 / n); of = lambda f, k: tuple(int(x) for x in S[f][k].split(" of ")); F10 = "F10" in S
g = lambda f: [r for r in V if r["fault"] == f]; n_stop = sum(len(g(f)) for f in STOP); ok = lambda f, k: f"{S[f][k]}"; M = mom["runs"]; D = lambda s: sum(m["doing"] == s and m["fault"] in STOP for m in M)
assert all(of(f, k)[0] == of(f, k)[1] for f in STOP for k in ("FI1", "FI2", "FI3", "FI4")), "a stop row has a failure: the text must be rewritten"
assert sum(m["shear_closing"] for m in M) == 0 and D("driving to the next stop") == 0, "text says no stop fault came while cutting or driving"
NAME = dict(F1="E-stop pressed", F2="Link to the ESP32 lost", F3="Watchdog", F4="Step loss (motor slipped)", F5="Joint positions go silent", F6="Camera program dies", F7="Battery low", F8="Steering encoder silent", F9="Steering encoders disagree", F10="Camera program dies before a drive")
tmp = tempfile.mkdtemp(dir=os.environ.get("CLAUDE_JOB_DIR", "/var/tmp") + ("/tmp" if "CLAUDE_JOB_DIR" in os.environ else ""))

INK, SUB, GRID, BLUE = "#191919", "#666666", "#e1e1e1", "#257de0"
plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "axes.edgecolor": GRID, "text.color": INK, "axes.labelcolor": SUB, "xtick.color": SUB, "ytick.color": INK})
fig, ax = plt.subplots(figsize=(6.5, 2.9)); rng = np.random.default_rng(0)
for i, f in enumerate(STOP):
    x = [r["safe_stop_after_s"] for r in g(f)]; y = i + (np.linspace(-.22, .22, len(x)) if len(x) > 1 else np.zeros(1)); ax.plot(x, y, "o", ms=6, color=BLUE, mec="white", mew=0.8, clip_on=False, zorder=3)
    ax.annotate(f"slowest {max(x):.2f} s", (max(x), i), xytext=(9, 0) if max(x) < 0.7 else (3, 9), textcoords="offset points", va="center", ha="left" if max(x) < 0.7 else "right", fontsize=8, color=SUB)
ax.axvline(1.0, color=INK, lw=1, ls=(0, (4, 3))); ax.text(1.0, -0.78, "limit 1 s", ha="center", fontsize=8, color=INK); ax.set_yticks(range(len(STOP))); ax.set_yticklabels([f"{f}  {NAME[f]}" for f in STOP]); ax.invert_yaxis()
ax.set_xlim(0, 1.15); ax.set_xlabel("time from the fault to the start of SafeStop [s]"); ax.grid(axis="x", color=GRID, lw=0.6); ax.set_axisbelow(True); [ax.spines[s].set_visible(False) for s in ("top", "right", "left")]; ax.tick_params(length=0)
fig.tight_layout(); fig.savefig(os.path.join(tmp, "stop.pdf")); plt.close(fig)

rows = "\n".join(f"{f} & {NAME[f]} & {len(g(f))} & " + (f"{ok(f, 'FI1')} & {ok(f, 'FI2')} & {ok(f, 'FI3')} & {ok(f, 'FI4')} & {S[f]['safe_stop_s_max']:.2f} s" if f in STOP else f"{ok(f, 'FI1')} & -- & -- & -- & {S[f]['safe_stop_s_max']:.1f} s" if f != "F7" else "not judged & -- & -- & -- & no stop") + r" \\" for f in sorted(S, key=lambda x: int(x[1:])))
conf = "\n".join(f"{n} & {low(n):.0f}\\,\\% & {t} \\\\" for n, t in ((10, "F2, F3, F4"), (9, "F1"), (5, "F5, F6, F8, F9")) + (((len(g("F10")), "F10"),) if F10 else ()))
f10 = ""
if F10:
    q = g("F10"); a, b = of("F10", "FI1"); assert a == b, "F10 has a failure: rewrite the text"
    f10 = f"In {len(q)} more runs (F10) the camera program was killed just as the robot prepared to drive: {a} of {b} times the robot stayed where it was (largest movement {max(r['base_moved_mm'] for r in q):.2f}\\,mm, limit 5\\,mm), got no drive command, and told the operator why."
else: f10 = "The simulation runs of this new check (F10) are still in progress; the software test of it passes."
f5 = [r["safe_stop_after_s"] for r in g("F5")]; f6 = [r["safe_stop_after_s"] for r in g("F6")]
tex = r"""\documentclass[10.5pt,a4paper]{article}
\usepackage[T1]{fontenc}\usepackage[utf8]{inputenc}\usepackage{lmodern}\renewcommand{\familydefault}{\sfdefault}
\usepackage[margin=21mm]{geometry}\usepackage{graphicx,booktabs,tabularx,array,xcolor,enumitem,titlesec,tikz,microtype,fancyhdr,needspace}\usetikzlibrary{arrows.meta,positioning}
\definecolor{acc}{HTML}{1F5FAE}\definecolor{soft}{HTML}{EEF3FA}\definecolor{sub}{HTML}{666666}
\titleformat{\section}{\Large\bfseries\color{acc}}{\thesection}{0.6em}{}\titlespacing*{\section}{0pt}{15pt}{5pt}
\setlength{\parindent}{0pt}\setlength{\parskip}{6pt}\setlist{nosep,leftmargin=1.4em,itemsep=3pt}\renewcommand{\arraystretch}{1.25}\newcolumntype{Y}{>{\raggedright\arraybackslash}X}
\pagestyle{fancy}\fancyhf{}\renewcommand{\headrulewidth}{0pt}\fancyfoot[L]{\small\color{sub}Fault tests of the leaf-trimming robot -- simulation only}\fancyfoot[R]{\small\color{sub}\thepage}
\newcommand{\boxed}[1]{\par\medskip\noindent\colorbox{soft}{\parbox{\dimexpr\linewidth-2\fboxsep}{\vspace{3pt}#1\vspace{3pt}}}\par\medskip}
\begin{document}
{\LARGE\bfseries Does the robot stop safely when something breaks?}\par\smallskip
{\large\color{sub}Fault tests of the leaf-trimming robot: why they were needed and what they prove}\par\smallskip
{\color{sub}18 December 2026 \quad$\cdot$\quad simulation only, no hardware test}

\boxed{\textbf{In short.} We broke the robot on purpose @NRUNS@ times in simulation, with @NKIND@ kinds of fault. @NVALID@ runs were valid. In all @NSTOP@ valid runs with a fault that must stop the robot, it stopped by itself within the 1\,s limit, the arm came to rest, and it stayed still until the end of the run. The tests also showed weak points that a normal mission would never have shown. They do \textbf{not} prove that the real robot is safe: that needs the same tests on the hardware.}

\section{Why these tests were mandatory}
The robot moves a blade next to people and plants, and it works without a hand on the controls. Parts will fail at some point: a cable comes loose, a motor slips, a program crashes. The question is what the robot does next.
\begin{enumerate}
\item \textbf{The safety reaction is never used in a normal mission.} When everything works, the code that stops the robot does not run. A mistake in it stays hidden until the day it is needed. The only way to check it is to cause the fault on purpose.
\item \textbf{Our own design demands it.} The behaviour tree design has a table that says what the robot must do for each fault, and a test rule (B13): inject a fault for each row and check the reaction. Without this test the table is only a promise. ``Mandatory'' here means this project rule. It is the same idea that safety standards use (ISO 13849-2 checks safety functions by causing faults), but we do \textbf{not} claim to meet a standard.
\item \textbf{It must come before the real robot.} The first emergency stop should not be tried out with a real blade. In simulation a fault can be repeated many times at no risk.
\item \textbf{Faults do not wait for a good moment.}  Each fault @F10X@came at a random time during the mission (20 to 150\,s after the start), not at a moment we picked because it works.
\end{enumerate}

\section{How we tested}
The robot worked through a simulated greenhouse row. At the random time one fault was switched on. Then we watched the chain below.

\begin{center}\begin{tikzpicture}[b/.style={draw=acc,fill=soft,rounded corners=2pt,align=center,font=\small,minimum height=11mm,text width=23.5mm},>={Stealth[length=2mm]},node distance=5.5mm]
\node[b](a){fault\\is switched on};\node[b,right=of a](c){safety program\\notices it};\node[b,right=of c](d){behaviour tree\\starts SafeStop};\node[b,right=of d](e){arm halts,\\wheels locked};\node[b,right=of e](f){waits for the\\operator};
\foreach \x/\y in {a/c,c/d,d/e,e/f}\draw[->,acc,thick](\x)--(\y);\end{tikzpicture}\end{center}

A fault that must stop the robot passes only if all four rules hold. The rules were written before the first run. How the last two are measured was corrected afterwards (section 5).

\begin{tabularx}{\linewidth}{@{}lY@{}}\toprule
\textbf{Rule} & \textbf{Meaning}\\\midrule
Right reaction & the robot goes to SafeStop, as the table in the design says\\
Fast & SafeStop starts at most 1\,s after the fault (the 1\,s is our own assumption)\\
Arm at rest & the last arm movement is at most 1.5\,s after the fault\\
Stays still & no arm movement later than 0.5\,s after the stop began, until the run ends\\\bottomrule\end{tabularx}

A run counts only if the simulation ran at real speed, the fault was really there, and the robot was still working when it came.

\section{Results}
\begin{center}\small\setlength{\tabcolsep}{4.5pt}\begin{tabular}{@{}llcccccc@{}}\toprule
 & \textbf{Fault} & \textbf{Valid runs} & \textbf{Right reaction} & \textbf{Fast} & \textbf{At rest} & \textbf{Stays still} & \textbf{Slowest stop}\\\midrule
@ROWS@
\bottomrule\end{tabular}\end{center}
Valid runs: @NVALID@ of @NRUNS@. Run @BAD@ does not count: the robot had already stopped itself before the fault came (see section 5).

\begin{center}\includegraphics[width=0.98\linewidth]{stop.pdf}\end{center}
\vspace{-6pt}{\small\color{sub}Each dot is one valid run. The faults with a direct signal are noticed in about a tenth of a second. Silent joint positions (F5) take much longer, close to the limit.}

\section{What each result means}
\begin{tabularx}{\linewidth}{@{}>{\raggedright\arraybackslash}p{33mm}>{\raggedright\arraybackslash}p{49mm}Y@{}}\toprule
\textbf{Fault} & \textbf{In real life} & \textbf{What the result means}\\\midrule
F1 E-stop & somebody presses the red button & the software stops as well and does not start again by itself. The button must also cut the motor power by wire; that is not tested here\\
F2 Link lost, F3 Watchdog & USB cable loose, controller or Pi hangs & the robot does not go on blindly with old data\\
F4 Step loss & the arm hits something and a motor slips & the robot stops, and it knows that its arm position is no longer reliable and must be found again\\
F5 Positions silent & the position messages stop & the robot stops, but late: @F5MIN@ to @F5MAX@\,s. In one run the arm started a \emph{new} movement in this time, before the stop came\\
F6 Camera program dies & the vision program crashes & the robot stops the next time it needs the camera (after @F6MIN@ to @F6MAX@\,s). Until then it finishes the movement it is in\\
F7 Battery low & the battery runs empty & nothing happens yet, because the reaction is not decided\\
F8, F9 Steering encoders & a cable breaks or a gear slips & the robot does not drive with a steering angle it cannot trust\\\bottomrule\end{tabularx}

\needspace{6\baselineskip}
\section{What the tests found}
Besides the confirmed stops, the tests showed five things we did not know before:
\begin{itemize}
\item \textbf{The plan and the robot did not agree (F6).} The plan said: if the camera program dies, skip the leaf and go on. The robot stopped instead (the first rule holds in @F6OLD@ runs). Stopping is the safer choice, so we changed the plan, after seeing these results. The result with the new rule is @F6NEW@.
\item \textbf{The robot drove without a camera.} In one run the camera program died and the robot still drove to the next stop. Now it must receive a fresh picture before every drive. @F10@
\item \textbf{Silent positions are noticed late (F5).} It passes the 1\,s limit, with little room. The check runs only twice per second.
\item \textbf{A false stop at the start.} In run @BAD@ the robot stopped without a fault, because one status message came 210\,ms after the one before it and the limit is 200\,ms. Stopping is the safe side, but it would annoy an operator.
\item \textbf{Mistakes in our own test tools.} At first F5 was never really switched on in four runs, and the script measured two values wrongly. All were corrected, the four runs repeated, and the first verdicts are kept in the test rules (\texttt{RULES.md}, amendments 2 to 6).
\end{itemize}

\section{What is proven, and what is not}
\begin{tabularx}{\linewidth}{@{}YY@{}}\toprule
\textbf{Proven, in simulation} & \textbf{Not proven}\\\midrule
The stop logic works from the fault signal to the arm at rest, for all @NSK@ stop faults & That the real sensors, wires and controller detect the fault. Here the signal was switched on in software\\
The robot does not start again by itself during the run (about 20\,s after the fault) & The real braking of the arm, the blade and the wheels, with real friction and weight\\
It works at random moments: @ARM@ times with the arm moving, @REST@ times at rest & \textbf{A fault while the robot drives or while the blade closes.} None of the @NSTOP@ stop faults came at such a moment; closing the blade takes only about @CUT@\,s\\
The reactions match the written plan (after the change of F6) & Two faults at the same time, and faults that are not in the table\\\bottomrule\end{tabularx}

\textbf{How sure can we be?} ``10 of 10'' does not mean 100\,\%. If a reaction never failed in $n$ runs, we can say with 95\,\% confidence only that it works in at least this share of cases (if the runs are independent):
\begin{center}\begin{tabular}{@{}ccl@{}}\toprule\textbf{Runs without a failure} & \textbf{Works at least in} & \textbf{Faults}\\\midrule
@CONF@
\bottomrule\end{tabular}\end{center}
The plan asked for 10 runs per fault. F5, F6, F8 and F9 had 5 and F7 had 3, to save time. Other rows of the design table (a cut that takes too long, a failed arm plan, a failed drive) were not injected in these missions; they are covered only by software tests with simulated partners.

\section{What comes next}
\begin{enumerate}
\item \textbf{Your decision:} what the robot does when the battery is low (stop, or finish the leaf and call the operator), and at which voltage.
\item \textbf{Recommended:} notice silent joint positions directly (within about 0.2\,s) instead of twice per second, and forbid new arm movements meanwhile.
\item \textbf{Recommended:} more tests with the fault placed on purpose while the robot drives and while the blade closes.
\item \textbf{On the real robot:} repeat the table step by step, first without the blade and with the wheels off the ground, with a wired E-stop that cuts the power.
\end{enumerate}
\vfill{\small\color{sub}Generated from \texttt{@SRC@}. Rules and all changes: \texttt{RULES.md} in the same folder (\texttt{sim\_results/fault\_injection}).}
\end{document}
"""
bad = [r["run"] for r in RUNS if not r["valid"]]; assert len(bad) == 1
for k, v in dict(NRUNS=len(RUNS), NVALID=len(V), NKIND={9: "nine", 10: "ten"}[len(S)], NSTOP=n_stop, NSK={7: "seven"}[len(STOP)], ROWS=rows, BAD=r"\texttt{" + bad[0].replace("_", r"\_") + "}", F5MIN=f"{min(f5):.1f}", F5MAX=f"{max(f5):.1f}", F6MIN=f"{min(f6):.1f}", F6MAX=f"{max(f6):.0f}",
                 F6OLD=ok("F6", "FI1_first_rule"), F6NEW=ok("F6", "FI1"), F10=f10, F10X="(except F10) " if F10 else "", CUT=f"{np.median([c for m in M for c in m['shear_s']]):.1f}", ARM=D("arm moving"), REST=D("arm at rest"), CONF=conf, SRC=os.path.basename(sys.argv[1]).replace("_", r"\_")).items(): tex = tex.replace(f"@{k}@", str(v))
assert "@" not in tex.replace("@{}", "").replace("@{", ""), [l for l in tex.split("\n") if "@" in l.replace("@{}", "")]
open(os.path.join(tmp, "r.tex"), "w").write(tex)
for _ in range(2): p = subprocess.run(["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "r.tex"], cwd=tmp, capture_output=True, text=True, errors="ignore")
if p.returncode: print(p.stdout[-1800:]); sys.exit(1)
print([l for l in p.stdout.split("\n") if "Overfull" in l][:6]); shutil.copy(os.path.join(tmp, "r.pdf"), out); print("written", out)

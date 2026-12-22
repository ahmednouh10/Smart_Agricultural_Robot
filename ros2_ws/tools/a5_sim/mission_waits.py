#!/usr/bin/env python3
"""Where the recorded missions waited: how long the shear took to close (compared with what was really cut), what the looks after a cut saw, how long the
fine alignment waited for the stalk. Reads ~/.ros/a5_runs/<run>/{events,leaf_cut.events}.jsonl; writes waits.json and SUMMARY.md (no number typed by hand).
usage: mission_waits.py <output folder> [runs folder]"""
import glob, json, os, re, sys
from concurrent.futures import ProcessPoolExecutor

LIMITS = (3.0, 4.0, 5.0, 6.0, 8.0)


def jl(path):
    out = []
    if os.path.exists(path):
        for l in open(path, errors="replace"):
            if l.startswith(('{"src":"bt",', '{"src":"gateway"', '{"src":"meta"', '{"t":')):
                try: out.append(json.loads(l))
                except ValueError: pass
    return out


def read_run(d):
    ev, truth = jl(os.path.join(d, "events.jsonl")), jl(os.path.join(d, "leaf_cut.events.jsonl"))
    meta = next((e.get("meta", "") for e in ev if e["src"] == "meta"), "")
    r = dict(run=os.path.basename(d), mode="camera" if "perception=camera" in meta else "ground truth", scene="real" if "scene=real" in meta else "clean",
             has_truth=os.path.exists(os.path.join(d, "leaf_cut.events.jsonl")), closes=[], looks=[], aligns=[])
    close = al = None; n_look = 0
    for e in ev:
        if e["src"] == "bt":
            t, name = e.get("t_ros", 0.0), e.get("event")
            if name == "shear_close_cmd": close, n_look = t, 0
            elif name == "jaws_through" and close is not None:
                r["closes"].append(dict(t=close, close_s=round(t - close, 3), detail=e["detail"], cut=[c["leaf"] for c in truth if close - 0.1 <= c["t"] <= t + 0.5])); close = None
            elif name == "align_start": al = dict(t=t, first_sight_s=None, pictures=0, lost=0)
            elif name == "align_end" and al is not None: al.update(wait_s=round(t - al["t"], 2), end="unseen" if e["detail"] == "unseen" else "seen"); r["aligns"].append(al); al = None
            elif name == "node_failure" and "RefineTarget" in e.get("detail", "") and r["aligns"] and abs(t - r["aligns"][-1]["t"] - r["aligns"][-1]["wait_s"]) < 0.5: r["aligns"][-1]["end"] = "failed " + e["detail"].rsplit(" ", 1)[-1]
        elif e["src"] == "gateway" and e.get("kind") == "verify" and e.get("judged") is not None:
            n_look += 1; r["looks"].append(dict(number=n_look, saw=e["judged"], detached=e["detached"], look_s=round(e["dt"], 2)))
        elif e["src"] == "gateway" and e.get("kind") == "target" and al is not None:
            if e["out"] == "no_frame": al["lost"] += 1
            else: al["pictures"] += 1
            if e["out"] == "sent" and al["first_sight_s"] is None: al["first_sight_s"] = round(e["t_sim"] - al["t"], 2)
    return r


def main():
    out = sys.argv[1]; root = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else "~/.ros/a5_runs")
    with ProcessPoolExecutor(4) as ex: runs = [r for r in ex.map(read_run, sorted(p.rstrip("/") for p in glob.glob(os.path.join(root, "*/")))) if r["closes"] or r["aligns"]]
    L = ["# Where the missions waited (made by tools/a5_sim/mission_waits.py, SIMULATION, do not edit)", "", f"{len(runs)} recorded runs with at least one cut or alignment.", "",
         "## Shear closing time against what was really cut", "", "| runs | closes | leaf cut: closes, shortest to longest s | no leaf fell: closes, shortest to longest s |", "|---|---|---|---|"]
    summary = {}
    for key in sorted({(r["mode"], r["scene"]) for r in runs}):
        c = [x for r in runs if (r["mode"], r["scene"]) == key and r["has_truth"] for x in r["closes"]]
        a, b = sorted(x["close_s"] for x in c if x["cut"]), sorted(x["close_s"] for x in c if not x["cut"])
        s = lambda v: f"{len(v)}, {v[0]:.2f} to {v[-1]:.2f}" if v else "0"
        summary["closes " + " / ".join(key)] = dict(cut=a, empty=b); L.append(f"| {' / '.join(key)} | {len(c)} | {s(a)} | {s(b)} |")
    cam = [r for r in runs if r["mode"] == "camera" and r["scene"] == "real"]
    L += ["", "## Looks after a cut (camera, realistic scene)", "", "| look | how often | saw the place (at least 30 %) | confirmed the cut | mean time s | total s |", "|---|---|---|---|---|---|"]
    for n in (1, 2):
        v = [x for r in cam for x in r["looks"] if x["number"] == n]
        if v: summary[f"look {n}"] = dict(n=len(v), saw=sum(x["saw"] >= 0.3 for x in v), detached=sum(x["detached"] for x in v), total_s=round(sum(x["look_s"] for x in v), 1)); L.append(f"| {n} | {len(v)} | {summary[f'look {n}']['saw']} | {summary[f'look {n}']['detached']} | {sum(x['look_s'] for x in v) / len(v):.1f} | {sum(x['look_s'] for x in v):.0f} |")
    al = [x for r in cam for x in r["aligns"]]; ok = [x for x in al if x["end"] == "seen"]
    L += ["", "## Fine alignment (camera, realistic scene)", "", "| end | how often | total time s |", "|---|---|---|"]
    for k in sorted({x["end"] for x in al}): L.append(f"| {k} | {sum(x['end'] == k for x in al)} | {sum(x['wait_s'] for x in al if x['end'] == k):.0f} |")
    L += ["", "What a limit on the FIRST sight of the stalk would have changed (estimate from the logs, time counted from the start of the alignment):", "", "| limit s | successful alignments that saw the stalk later than this | time saved s |", "|---|---|---|"]
    summary["align"] = dict(n=len(al), seen=len(ok), total_s=round(sum(x["wait_s"] for x in al), 1), limits={})
    for lim in LIMITS:
        late = sum(x["first_sight_s"] is None or x["first_sight_s"] > lim for x in ok); saved = sum(max(0.0, x["wait_s"] - lim) for x in al if x["first_sight_s"] is None or x["first_sight_s"] > lim)
        summary["align"]["limits"][str(lim)] = dict(late=late, saved_s=round(saved, 1)); L.append(f"| {lim:.0f} | {late} of {len(ok)} | {saved:.0f} |")
    os.makedirs(out, exist_ok=True); json.dump(dict(summary=summary, runs=runs), open(os.path.join(out, "waits.json"), "w"), indent=1); open(os.path.join(out, "SUMMARY.md"), "w").write("\n".join(L) + "\n"); print("\n".join(L))


if __name__ == "__main__":
    main()

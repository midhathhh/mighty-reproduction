#!/usr/bin/env python3
"""Reads results/*/summary.json and track.csv, writes results.csv, results.md and the figures."""
import csv, glob, json, os, re, sys
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Circle
H = os.path.dirname(os.path.abspath(__file__)); R = os.path.join(H, "results"); F = os.path.join(H, "figures"); os.makedirs(F, exist_ok=True)
if not os.path.isdir(R) and os.path.exists(H + "/results.zip"):
    import zipfile; zipfile.ZipFile(H + "/results.zip").extractall(H)
runs = {os.path.basename(os.path.dirname(f)): json.load(open(f)) for f in sorted(glob.glob(R + "/*/summary.json"))}
pick = lambda p: [runs[k] for k in sorted(runs) if re.fullmatch(p, k)]
ms = lambda v, d=1: f"{np.mean(v):.{d}f} ± {np.std(v, ddof=1):.{d}f}" if len(v) > 1 else f"{v[0]:.{d}f}"
keys = sorted({k for r in runs.values() for k in r})
with open(H + "/results.csv", "w", newline="") as f:
    w = csv.DictWriter(f, ["run"] + keys); w.writeheader(); [w.writerow({"run": k, **v}) for k, v in runs.items()]
out = []; S = pick(r"static_\d+"); g = lambda k, rs: [r[k] for r in rs]
Q1 = pick(r"realtime_\d+")
out += ["### 1. Static forest, 305 m, 569 pillars\n", "| | Quarter speed, 2 cores | Near real time, 4 cores | Paper (Table IV) |", "|---|---|---|---|"]
def r3(n, f, paper): out.append(f"| {n} | {f(S)} | {f(Q1) if Q1 else '-'} | {paper} |")
r3("Reached the goal", lambda r: f"{sum(g('reached', r))} of {len(r)}", "10 of 10"); r3("Success (goal reached, no collision)", lambda r: f"{sum(g('success', r))} of {len(r)}", "10 of 10")
r3("Travel time (s)", lambda r: ms(g("travel_time_s", r)), "79.0"); r3("Path length (m)", lambda r: ms(g("path_length_m", r)), "310.9")
r3("Optimisation time (ms)", lambda r: ms(g("t_opt_ms", r)), "10.5"); r3("Jerk integral (m/s²)", lambda r: ms(g("jerk_integral", r)), "522.2"); r3("RMS jerk (m/s³)", lambda r: ms(g("jerk_rms", r)), "9.4")
r3("Velocity / acceleration / jerk limit violations (%)", lambda r: " / ".join(f"{np.mean(g(k, r)):.2f}" for k in ("vel_viol_pct", "acc_viol_pct", "jerk_viol_pct")), "0.0 / 0.0 / 0.0")
r3("Closest gap, drone centre to pillar surface (m)", lambda r: f"{min(g('min_gap_m', r)):.2f}", "not given")
r3("Speed compared with real time", lambda r: f"{np.mean([x.get('true_rate', x['rate']) for x in r]):.2f}", "not given"); out.append("")
D, M, N = pick(r"dyn100_\d+"), pick(r"mixed_\d+"), pick(r"near_\d+")
MR, NR = pick(r"rtmixed_\d+"), pick(r"rtnear_\d+")
out += ["### 2. Moving obstacles, 105 m\n", "| | 100 moving boxes, quarter speed | 50 boxes + 130 pillars, quarter speed | same, avoidance radius 1.3 m | 50 boxes + 130 pillars, near real time | same, avoidance radius 1.3 m |", "|---|---|---|---|---|---|"]
row = lambda n, f: out.append(f"| {n} | {f(D)} | {f(M)} | {f(N) if N else '-'} | {f(MR) if MR else '-'} | {f(NR) if NR else '-'} |")
row("Success, this reproduction", lambda r: f"{sum(g('success', r))} of {len(r)}")
out.append("| Success, paper | 10 of 10 | 10 of 10 | - | 10 of 10 | - |")
row("Avoided every moving box", lambda r: f"{sum(x['min_box_m'] >= 0.1 for x in r)} of {len(r)}")
row("Flights that hit a pillar", lambda r: f"{sum(x['min_gap_m'] < 0.1 for x in r)} of {len(r)}")
row("Closest centre-to-centre distance (m)", lambda r: f"{min(g('min_centre_m', r)):.2f}")
out.append("| Same, paper (m) | 0.8 | 1.0 | - | 1.0 | - |")
row("Closest gap to a box surface (m)", lambda r: f"{min(g('min_box_m', r)):.2f}"); row("Travel time (s)", lambda r: ms(g("travel_time_s", r)))
row("Speed compared with real time", lambda r: f"{np.mean([x.get('true_rate', x['rate']) for x in r]):.2f}"); out.append("")
rng = sorted({float(m[1]) for k in runs if (m := re.fullmatch(r"range([\d.]+)_\d+", k))})
tab = []
if rng:
    out += ["### 3. My addition: how far must the drone see at 4 m/s?\n", "| Sensor range (m) | Reached goal | No collision | Success | Closest gap (m) | Travel time when reached (s) |", "|---|---|---|---|---|---|"]
    for r in rng + [20]:
        x = S if r == 20 else pick(rf"range{re.escape(f'{r:g}')}_\d+"); ok = [a["travel_time_s"] for a in x if a["reached"]]
        tab.append((r, x)); out.append(f"| {r:g} | {sum(g('reached', x))} of {len(x)} | {sum(not a['collision'] for a in x)} of {len(x)} | {sum(g('success', x))} of {len(x)} | {min(g('min_gap_m', x)):.2f} | {ms(ok) if ok else '-'} |")
    out.append("")
open(H + "/results.md", "w").write("\n".join(out)); print("\n".join(out))
# figures
sys.argv = ["x", "fig"]; C1, C2, G = "#1f5f8b", "#c8553d", "#c9ced6"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
import xml.etree.ElementTree as ET
def pillars(w):
    o = []
    for m in ET.parse(w).getroot().iter("model"):
        r = m.find(".//cylinder/radius")
        if r is None: continue
        v = lambda e: np.array([float(k) for k in e.text.split()[:2]]) if e is not None else np.zeros(2)
        o.append([*(v(m.find("pose")) + v(m.find("link/pose"))), float(r.text)])
    return np.array(o)
W = os.environ.get("WORLDS", H + "/work/src/mighty/worlds"); P = pillars(W + "/hard_forest.world")
T = {k: np.genfromtxt(f"{R}/{k}/track.csv", delimiter=",", names=True) for k in runs if re.fullmatch(r"static_\d+", k)}
fig, ax = plt.subplots(3, 1, figsize=(10, 6.2))
for i, a in enumerate(ax):
    lo = i * 102 - 1; [a.add_patch(Circle(p[:2], p[2], color=G, lw=0)) for p in P if lo - 2 < p[0] < lo + 104]
    for t in T.values(): a.plot(t["x"], t["y"], color=C1, lw=1.1, alpha=0.55)
    a.set_xlim(lo, lo + 103); a.set_ylim(-12, 12); a.set_aspect("equal"); a.set_ylabel("y (m)")
ax[0].plot(0, 0, "o", color=C2, ms=7); ax[0].annotate("start", (0, 0), (1, -4), color=C2); ax[2].plot(305, 0, "*", color=C2, ms=12); ax[2].annotate("goal", (305, 0), (301.5, 3), color=C2)
ax[2].set_xlabel("x (m)"); fig.suptitle(f"{len(T)} flights through MIT's 305 m forest, seen from above", x=0.07, ha="left", fontweight="bold"); fig.tight_layout(); fig.savefig(F + "/forest_paths.png", dpi=170); plt.close(fig)
if tab:
    fig, a = plt.subplots(figsize=(6.4, 3.8)); xs = range(len(tab))
    for i, (r, x) in enumerate(tab):
        y = g("min_gap_m", x); off = np.linspace(-.16, .16, len(y)) if len(y) > 1 else [0]
        for o, v, q in zip(off, y, x): a.plot(i + o, v, "o" if q["success"] else "X", color=C1 if q["success"] else C2, ms=7, mec="white", mew=.6)
    a.axhline(0.1, color="#555", ls="--", lw=1); a.text(len(tab) - .45, 0.075, "drone radius", ha="right", va="top", color="#555", fontsize=9)
    a.set_xticks(list(xs), [f"{r:g} m" for r, _ in tab]); a.set_xlabel("Sensor range"); a.set_ylabel("Closest gap to a pillar (m)")
    a.plot([], [], "o", color=C1, label="success"); a.plot([], [], "X", color=C2, label="collision"); a.legend(frameon=False, loc="lower right", fontsize=9)
    a.set_title("How far must the drone see at 4 m/s?", loc="left", fontweight="bold"); fig.tight_layout(); fig.savefig(F + "/sensor_range.png", dpi=170)

if "mixed_4" in runs and "near_4" in runs:
    sys.argv = ["x", "fig", "4"]; Q = pillars(W + "/dynamic_forest.world"); a4, b4 = [np.genfromtxt(f"{R}/{k}/track.csv", delimiter=",", names=True) for k in ("mixed_4", "near_4")]
    fig, a = plt.subplots(figsize=(8.4, 3.9)); [a.add_patch(Circle(p[:2], p[2], color=G, lw=0)) for p in Q]
    a.plot(a4["x"], a4["y"], color=C2, lw=2, label="paper settings: avoidance radius 3.0 m"); a.plot(b4["x"], b4["y"], color=C1, lw=2, label="avoidance radius 1.3 m")
    i = int(np.argmin(a4["gap"])); a.plot(a4["x"][i], a4["y"][i], "X", color=C2, ms=12, mec="white"); a.annotate("flies into a pillar", (a4["x"][i], a4["y"][i]), (20, 34), textcoords="offset points", color=C2)
    a.set_xlim(a4["x"][i] - 16, a4["x"][i] + 12); a.set_ylim(-7.5, 7.5); a.set_aspect("equal"); a.set_xlabel("x (m)"); a.set_ylabel("y (m)"); a.legend(frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2)
    a.set_title("Same scene (seed 4), two settings, seen from above", loc="left", fontweight="bold"); fig.tight_layout(); fig.savefig(F + "/avoidance_radius.png", dpi=170)

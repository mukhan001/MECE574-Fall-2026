# Result figures of the final report (all numbers recomputed from lab_sim over 40 seeds).
import json, os, statistics as st, numpy as np, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, lab_sim as Z
O = os.path.join(Z.D, "final_figs"); N = 40
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": .25, "figure.dpi": 160})
C = {"stat": "#C8102E", "rout": "#2F6DB5", "grey": "#8A9099", "R1": "#2F6DB5", "R2": "#2E9E5B"}
RUNS = {k: [Z.make(s, k) for s in range(N)] for k in Z.CASES}
R = json.load(open(os.path.join(Z.D, "results_final.json")))
def tat(runs, stat): return [r.done[x["id"]] for r in runs for x in r.S if x["stat"] == stat and x["id"] in r.done]
# 1) turnaround by scenario, nominal and with faults
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
for a, suf, title in ((ax[0], "", "Nominal (localization + grasp slips)"), (ax[1], "F", "With centrifuge failures (10 % per spin)")):
    data, pos, col = [], [], []
    for i, m in enumerate(("S1", "S2", "S3")):
        for j, sflag in enumerate((True, False)):
            data.append(tat(RUNS[m+suf], sflag)); pos.append(i*3+j); col.append(C["stat"] if sflag else C["rout"])
    b = a.boxplot(data, positions=pos, widths=.75, patch_artist=True, showfliers=False, medianprops=dict(color="k"))
    for p, c in zip(b["boxes"], col): p.set_facecolor(c); p.set_alpha(.75)
    for i, m in enumerate(("S1", "S2", "S3")):
        for j, k in enumerate(("stat", "routine")): a.text(i*3+j, np.percentile(data[i*2+j], 75)+10, f"mean {R[m+suf][k]:.0f}", ha="center", fontsize=7.5)
    a.set_xticks([.5, 3.5, 6.5]); a.set_xticklabels(["S1 sequential", "S2 event-driven", "S3 + STAT priority"]); a.set_title(title, fontsize=10)
ax[0].set_ylabel("Turnaround time (s)"); ax[1].legend([b["boxes"][0], b["boxes"][1]], ["STAT", "Routine"], loc="upper right")
fig.tight_layout(); fig.savefig(f"{O}/f1_turnaround.png"); plt.close()
# 2) makespan and utilization
fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
ks = ["S1", "S2", "S3", "S1F", "S2F", "S3F"]; x = np.arange(len(ks))
ax[0].bar(x, [R[k]["makespan"] for k in ks], yerr=[R[k]["makespan_sd"] for k in ks], color=[C["grey"]]*3+["#B5651D"]*3, capsize=3)
ax[0].set_xticks(x); ax[0].set_xticklabels(ks); ax[0].set_ylabel("Completion time of 24 samples (s)")
ax[1].bar(x-.2, [100*R[k]["u1"] for k in ks], .4, color=C["R1"], label="R1 preparation"); ax[1].bar(x+.2, [100*R[k]["u2"] for k in ks], .4, color=C["R2"], label="R2 distribution")
ax[1].set_xticks(x); ax[1].set_xticklabels(ks); ax[1].set_ylabel("Robot utilization (%)"); ax[1].legend(fontsize=8)
fig.tight_layout(); fig.savefig(f"{O}/f2_makespan_util.png"); plt.close()
# 3) imbalance: optimized vs loading in arrival order
opt = [i for r in RUNS["S3"] for i in r.imb]; nai = [i for r in RUNS["S3"] for i in r.naive]
fig, a = plt.subplots(figsize=(6, 3.2)); bins = np.linspace(0, 45, 46)
a.hist(nai, bins, color=C["grey"], alpha=.7, label=f"Arrival order (mean {st.mean(nai):.1f} g)"); a.hist(opt, bins, color=C["rout"], label=f"Optimized + balance tubes (mean {st.mean(opt):.2f} g)")
a.axvline(Z.IMB_LIMIT, color=C["stat"], ls="--"); a.text(Z.IMB_LIMIT+.5, a.get_ylim()[1]*.9, f"limit {Z.IMB_LIMIT:.0f} g", color=C["stat"])
a.set_xlabel("Rotor imbalance |Σ m·e| (g, at the slot radius)"); a.set_ylabel("Batches (S3, 40 runs)"); a.legend(fontsize=8)
fig.tight_layout(); fig.savefig(f"{O}/f3_imbalance.png"); plt.close()
# 4) localization: grasp position error with and without the wrist-camera correction
e0 = [e for r in RUNS["S3_nocorr"] for e in r.gerr]; e1 = [e for r in RUNS["S3"] for e in r.gerr]
fig, a = plt.subplots(figsize=(6, 3.2)); bins = np.linspace(0, 14, 57)
a.hist(e0, bins, color=C["grey"], alpha=.8, label="Overview camera only"); a.hist(e1, bins, color=C["R2"], alpha=.85, label="+ wrist camera correction")
a.axvline(Z.CAM["tol"], color=C["stat"], ls="--"); a.text(Z.CAM["tol"]+.2, a.get_ylim()[1]*.85, f"capture tolerance {Z.CAM['tol']} mm", color=C["stat"], fontsize=8)
a.set_xlabel("Gripper position error at the tube (mm)"); a.set_ylabel("Grasp attempts"); a.legend(fontsize=8)
fig.tight_layout(); fig.savefig(f"{O}/f4_localization.png"); plt.close()
# 5) timeline (Gantt) of one run with a centrifuge failure
seed = next(s for s in range(N) if RUNS["S3F"][s].moved and RUNS["S3F"][s].miss); r = RUNS["S3F"][seed]
fig, a = plt.subplots(figsize=(11, 3.6)); col = {"pick": "#2F6DB5", "place": "#2E9E5B", "miss": "#C8102E", "MoveJ": "#C9CED6"}
for s0, e, rb, act, *_ , k in r.log:
    y = 1 if rb == "R1" else 0; c = col.get(act, "#999")
    a.barh(y, e-s0, left=s0, color=c, height=.6, lw=0)
a.set_yticks([0, 1]); a.set_yticklabels(["R2", "R1"]); a.set_xlabel("Time (s)")
for t, txt in r.events: a.axvline(t, color="#B5651D", lw=.8, alpha=.7)
for t, txt in r.events[:6]: a.text(t, 1.45, txt.split(",")[0], fontsize=7, rotation=20, color="#B5651D")
for x in r.S: a.plot(x["t"], -0.55, marker="v", color=C["stat"] if x["stat"] else C["grey"], ms=4)
a.set_ylim(-.8, 2.1); a.set_xlim(0, r.now+5)
from matplotlib.patches import Patch
a.legend([Patch(color=v) for v in col.values()]+[Patch(color="#B5651D")], ["pick", "place", "missed grasp", "joint move", "event"], ncol=5, fontsize=7, loc="upper center", bbox_to_anchor=(.5, -.2), frameon=False)
a.set_title(f"S3 with faults, seed {seed}: robot activity, sample arrivals (▼, red = STAT) and fault events", fontsize=9)
fig.tight_layout(); fig.savefig(f"{O}/f5_timeline.png"); plt.close()
json.dump(dict(seed=seed, events=r.events, now=r.now), open(f"{O}/timeline_seed.json", "w"), indent=1)
print("figures in", O, "timeline seed", seed)

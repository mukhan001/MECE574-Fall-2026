# State machine diagrams of the virtual PLC (centrifuge and sample) for the report.
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
def node(a, x, y, t, c="#E8EEF6", e="#2F6DB5"):
    a.add_patch(FancyBboxPatch((x-.62, y-.26), 1.24, .52, boxstyle="round,pad=0.02,rounding_size=0.12", fc=c, ec=e, lw=1.4)); a.text(x, y, t, ha="center", va="center", fontsize=9, weight="bold")
def arr(a, p, q, t="", rad=0, dy=.12, c="#333"):
    a.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=11, connectionstyle=f"arc3,rad={rad}", color=c, lw=1.1))
    if t: a.text((p[0]+q[0])/2, (p[1]+q[1])/2+dy, t, ha="center", fontsize=7.2, color=c)
fig, ax = plt.subplots(1, 2, figsize=(11.5, 4.2), gridspec_kw=dict(width_ratios=[1.25, 1]))
a = ax[0]; a.set_xlim(-.9, 7.4); a.set_ylim(-1.95, 2.1); a.axis("off"); a.set_title("Centrifuge state machine", fontsize=10)
P = dict(LOAD=(0, 1), BATCH=(2.2, 1), SPIN=(4.4, 1), UNLOAD=(6.6, 1), FAULT=(2.2, -1.2), XFER=(4.4, -1.2), REPAIR=(0, -1.2))
for k, (x, y) in P.items(): node(a, x, y, k, *(("#FBE9EA", "#C8102E") if k in ("FAULT", "REPAIR") else ()))
arr(a, (.62, 1), (1.58, 1), "batch\nplanned", dy=-.42); arr(a, (2.82, 1), (3.78, 1), "rotor\nfull", dy=-.42); arr(a, (5.02, 1), (5.98, 1), "spin\ndone", dy=-.42)
arr(a, (6.6, 1.26), (0, 1.26), "", rad=.25); a.text(3.3, 1.98, "rotor empty", ha="center", fontsize=7.2); arr(a, (2.2, .74), (2.2, -.94), "", dy=0); a.text(2.28, -.15, "failure\nat start", fontsize=7.2); a.text(2.3, -.1, "", fontsize=7)
arr(a, (2.82, -1.2), (3.78, -1.2), "other rotor\nfree", dy=-.55); arr(a, (4.4, -.94), (4.4, .74), "", c="#2E9E5B"); a.text(4.5, -.15, "other rotor\nspins batch", fontsize=7.2, color="#2E9E5B")
arr(a, (1.58, -1.2), (.62, -1.2), "emptied", dy=-.42); arr(a, (0, -.94), (0, .74), "", dy=0); a.text(-.85, -.2, "repair\n300 s", fontsize=7.2)
b = ax[1]; b.set_xlim(-.9, 5.6); b.set_ylim(-1.9, 1.9); b.axis("off"); b.set_title("Sample state machine", fontsize=10)
Q = dict(ARRIVED=(0, 1), LOCATED=(2.3, 1), SCANNED=(4.6, 1), BUFFER=(4.6, -.2), ROTOR=(2.3, -.2), DELIVERED=(0, -.2), EXCEPTION=(2.3, -1.4))
for k, (x, y) in Q.items(): node(b, x, y, k, *(("#FBE9EA", "#C8102E") if k == "EXCEPTION" else ("#E9F6EE", "#2E9E5B") if k == "DELIVERED" else ()))
arr(b, (.62, 1), (1.68, 1), "camera\npose", dy=-.42); arr(b, (2.92, 1), (3.98, 1), "grasp ok\n+ scan", dy=-.42); arr(b, (4.6, .74), (4.6, .06), "", dy=0); b.text(4.68, .4, "ID + volume ok", fontsize=7.2)
arr(b, (3.98, -.2), (2.92, -.2), "batch\nslot", dy=-.42); arr(b, (1.68, -.2), (.62, -.2), "spin +\nunload", dy=-.42)
arr(b, (2.3, .74), (2.3, -1.14), "", rad=-.0, c="#C8102E"); b.text(1.0, -.95, "3 missed grasps", fontsize=7.2, color="#C8102E")
arr(b, (4.6, .74), (2.92, -1.3), "", rad=-.35, c="#C8102E"); b.text(4.0, -1.35, "unreadable twice /\nlow volume", fontsize=7.2, color="#C8102E")
arr(b, (2.3, 1.26), (2.3, 1.26), ""); b.annotate("", xy=(2.0, 1.27), xytext=(2.6, 1.27), arrowprops=dict(arrowstyle="-|>", connectionstyle="arc3,rad=1.4", color="#B5651D")); b.text(2.3, 1.72, "miss: re-localize, retry", ha="center", fontsize=7.2, color="#B5651D")
fig.tight_layout(); fig.savefig("final_figs/f0_fsm.png", dpi=170)

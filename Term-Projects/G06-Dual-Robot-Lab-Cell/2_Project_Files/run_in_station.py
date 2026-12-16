# Plays a scenario in the station that is already open in RoboDK (MECE574_Lab_Cell.rdk), without rebuilding it.
# Started by the "Run ..." programs inside the station, or by hand:  python3 run_in_station.py [scenario] [speed]
# Needs only the Python that RoboDK uses (no numpy). The station was saved with rack pose 1, so the runs use seed 1.
import sys, os, time
import lab_sim as Z
from lab_station import layout, S
from robodk.robolink import Robolink, ITEM_TYPE_ROBOT, ITEM_TYPE_FRAME
from robodk.robomath import transl
mode = sys.argv[1] if len(sys.argv) > 1 else "S3F"; SPEED = float(sys.argv[2]) if len(sys.argv) > 2 else 8; seed = 1
RDK = Robolink(); R = {n: RDK.Item(n, ITEM_TYPE_ROBOT) for n in ("R1", "R2")}; T = {n: RDK.Item(n+" gripper") for n in R}
if not all(r.Valid() for r in R.values()):
    RDK.ShowMessage("Robots R1/R2 not found: open MECE574_Lab_Cell.rdk first."); raise SystemExit
P, _ = layout(seed); s = Z.make(seed, mode); log = {n: [l for l in s.log if l[2] == n] for n in R}
F = {k: os.path.join(S, "tube_"+k+".stl") for k in ("glass", "blood", "cap")}
COL = {"glass": [.86, .93, .97, 1], "blood": [.62, .05, .08, 1]}; PAL = [[.5, .2, .65, 1], [.1, .6, .3, 1], [.1, .35, .85, 1]]
old = RDK.Item("Demo tubes", ITEM_TYPE_FRAME)                  # tubes of an earlier run
if old.Valid(): old.Delete()
RDK.Render(False); ROOT = RDK.AddFrame("Demo tubes"); ROOT.setVisible(False, False)
for n in R: R[n].setVisible(True, False); T[n].setVisible(True, False)   # no frame axes on the robots
def tube(name, cap, xy, visible):
    f = RDK.AddFrame(name, ROOT)
    for k in F: o = RDK.AddFile(F[k], f); o.setName(k); o.setColor(COL.get(k, cap)); o.setVisible(visible)
    f.setPoseAbs(transl(xy[0], xy[1], 0)); f.setVisible(False, False); return f   # hidden frame, visible tube
loc, arr = {}, {}
for x in s.S:
    f = tube(f"Tube {x['id']+1}"+(" STAT" if x["stat"] else ""), [.9, .1, .1, 1] if x["stat"] else PAL[x["id"] % 3], P[f"IN{x['id']}"][1], False)
    loc[f"IN{x['id']}"] = f; arr[x["id"]] = (x["t"], f)
BAL = lambda i: tube(f"Balance {Z.DMASS[i]:.0f} g", [.55, .55, .58, 1], P[f"DUMIN{i}"][1], True)
for i in range(4): loc[f"DUMIN{i}"] = BAL(i)
q = {n: Z.J["R1:SCAN" if n == "R1" else "R2:STAT0"][0] for n in R}
for n in R: R[n].setJoints(q[n])
RDK.Render(True); tri = lambda x: 2*x*x if x < .5 else 1-2*(1-x)**2
idx = {n: 0 for n in R}; held = {n: None for n in R}; done = set(); t = 0; w0 = time.time()
def tcp(n): return (R[n].Parent().PoseAbs()*R[n].SolveFK(q[n])*T[n].PoseTool()).Pos()
def show(f): [c.setVisible(True) for c in f.Childs()]
while t < s.now+1:
    t = (time.time()-w0)*SPEED
    for i, (ta, f) in list(arr.items()):
        if t >= ta: show(f); del arr[i]
    for n in R:
        L = log[n]
        while idx[n] < len(L) and t >= L[idx[n]][0]:
            a0, e, r, act, a, b, k = L[idx[n]]; x = min(1, (t-a0)/max(e-a0, 1e-9)); f = tri(x) if act == "MoveJ" else tri(min(1, 2*x)) if x < .5 else tri(2-2*x)
            q[n] = [u+(v-u)*f for u, v in zip(a, b)]
            if act != "MoveJ" and x >= .5 and (n, idx[n]) not in done:
                done.add((n, idx[n]))
                if act == "pick":
                    held[n] = loc.pop(k, None)
                    if k.startswith("DUMIN"): loc[k] = BAL(int(k[5:]))   # operator refills the balance rack
                elif act == "place" and held[n] is not None: held[n].setPoseAbs(transl(P[k][1][0], P[k][1][1], 0)); loc[k] = held[n]; held[n] = None
            if x >= 1: idx[n] += 1
            else: break
        R[n].setJoints(q[n])
        if held[n] is not None: p = tcp(n); held[n].setPoseAbs(transl(p[0], p[1], p[2]-115))
    ev = [e for e in s.events if e[0] <= t and t-e[0] < 40]
    RDK.ShowMessage(f"{mode}  t = {t:.0f} s   delivered {sum(1 for k in loc if k.startswith(('ANA', 'STAT')))} / {len(s.done)}   exception {sum(k.startswith('REJ') for k in loc)}"+(f"   |  {ev[-1][0]:.0f} s: {ev[-1][1]}" if ev else ""), False)
    time.sleep(.02)
RDK.ShowMessage(f"{mode} finished: {len(s.done)} delivered, {len(s.rej)} to exception, completion {s.now:.0f} s (simulated)", False)

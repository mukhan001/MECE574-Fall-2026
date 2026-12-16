# Event-driven simulation of the lab cell (virtual PLC). Move times: joint-trapezoid model on RoboDK IK solutions
# (120 deg/s, 300 deg/s2 - UR10/UR10e base and shoulder limits), vertical strokes 175 mm at 250 mm/s, grip 0.4 s.
# Final version: random rack pose per run + camera localization, missed grasps with retry, centrifuge failure with
# batch transfer. With faults=False and rack=False it reproduces the feasibility model of the proposal.
import json, os, random, math, itertools, heapq, statistics as st, sys
D = os.path.dirname(os.path.abspath(__file__)); J = json.load(open(D+"/joints.json"))
JR = json.load(open(D+"/joints_racks.json")) if os.path.exists(D+"/joints_racks.json") else {}
SPIN, SCAN, ANALYSE_N = 60.0, 1.0, 24           # s (time-scaled spin)
STROKE, GRIP = 175/250+250/1000, .4             # s incl. accel/decel at 1000 mm/s2
CAM = dict(sxy=3.0, sth=1.0, fine=0.5, tol=2.5, look=0.8, slip=0.02, tries=3)   # mm, deg, mm, mm, s, -, -
P_FAIL, REPAIR, IMB_LIMIT = 0.10, 300.0, 3.0    # centrifuge failure per spin, repair time (s), imbalance limit (g)
DMASS = (10., 12., 14., 16.)                    # balance tubes in DUMIN0..3 (water-filled, refilled by the operator)
def tj(a, b):
    d = max(abs(x-y) for x, y in zip(a, b)); V, A = 120., 300.
    return 2*math.sqrt(d/A) if d < V*V/A else d/V+V/A
def imb(ms): return math.hypot(sum(m*math.cos(k*math.pi/4) for k,m in ms.items()), sum(m*math.sin(k*math.pi/4) for k,m in ms.items()))
def arrange(m):      # exhaustive slot search (rotation fixed): minimum imbalance
    best = None; it = list(m.items());
    for p in itertools.permutations(range(1, 8), len(it)-1):
        s = dict(zip((0,)+p, (x[1] for x in it))); v = imb(s)
        if best is None or v < best[0]: best = (v, (0,)+p)
    return best
def samples(seed):
    r = random.Random(seed); t = 0; o = []
    for i in range(ANALYSE_N):
        t += r.expovariate(1/8.0)
        o.append(dict(id=i, t=t, stat=r.random()<.2, mass=r.uniform(10, 16), unread=r.random()<.08, low=r.random()<.06))
    return o
def rack_slot(pose, i, p=45):   # slot centre of the 6x4 inbound rack for a rack pose (x, y, theta)
    cx, cy, a = pose; u, v = (i % 6 - 2.5)*p, (i // 6 - 1.5)*p
    return cx+math.cos(a)*u-math.sin(a)*v, cy+math.sin(a)*u+math.cos(a)*v
class Sim:
    def __init__(s, seed, mode, faults=False, rack=False, correct=True):
        s.mode, s.S, s.now, s.q, s.n, s.log = mode, samples(seed), 0., [], 0, []
        s.faults, s.correct = faults, correct; s.J = dict(J)
        s.rng = random.Random(seed+999); s.fr = random.Random(seed*7919+13)   # camera/grasp stream, independent of arrivals
        s.cf = random.Random(seed*31+7)  # centrifuge failures (same draws in every scenario)
        if rack:                                                            # random inbound rack pose of this run
            R = JR[str(seed)]; s.pose = R["pose"]; s.J.update({"R1:"+k: v for k, v in R.items() if k.startswith("IN")})
            e = (s.fr.gauss(0, CAM["sxy"]), s.fr.gauss(0, CAM["sxy"]), math.radians(s.fr.gauss(0, CAM["sth"])))
            s.est = [a+b for a, b in zip(s.pose, e)]                         # pose measured by the overview camera
        s.pos = {"R1": s.J["R1:SCAN"][0], "R2": s.J["R2:STAT0"][0]}; s.busy = {"R1":False,"R2":False}
        s.lock = {"C1":None,"C2":None}; s.C = {c: dict(state="LOAD", tubes={}, batch=None, n=0) for c in ("C1","C2")}
        s.wait, s.ready, s.done, s.rej, s.imb, s.naive, s.dum, s.buf = [], [], {}, [], [], [], 0, {}
        s.used = {"R1":0.,"R2":0.}; s.out = 0; s.sout = 0; s.rack = rack
        s.miss = s.tries = s.fail = s.moved = 0; s.gerr = []; s.events = []
        for x in s.S: s.at(x["t"], lambda x=x: s.wait.append(x))
    def at(s, t, f): s.n += 1; heapq.heappush(s.q, (t, s.n, f))
    def ev(s, txt): s.events.append((round(s.now, 1), txt))
    def run_moves(s, r, stops, fin, ev=None):  # stops: (target, 'pick'|'place'|'scan'|'look'|'miss'|'home')
        t = s.now; s.busy[r] = True
        for k, act in stops:
            j = s.J[r+":"+k][0]; d = tj(s.pos[r], j); s.log.append((t, t+d, r, "MoveJ", s.pos[r], j, k)); t += d; s.pos[r] = j
            if act == "home": pass                # retreat out of the shared zone before the lock is released
            elif act == "scan": t += SCAN
            elif act == "look": t += CAM["look"]  # wrist camera at the approach pose
            else:
                s.log.append((t, t+2*STROKE+GRIP, r, act, j, s.J[r+":"+k][1], k)); t += 2*STROKE+GRIP
        s.used[r] += t-s.now
        def end(): s.busy[r] = False; fin()
        s.at(t, end)
    def grasp(s, x):    # localization + grasp attempts at the inbound rack: returns stops and success flag
        k = f"IN{x['id']}"
        if not s.rack: return [(k, "pick")], True
        tx, ty = rack_slot(s.pose, x["id"]); ex, ey = rack_slot(s.est, x["id"]); stops = []
        for n in range(CAM["tries"]):
            s.tries += 1
            if s.correct or n > 0:            # fine look with the wrist camera (always used for a re-localization)
                stops.append((k, "look")); err = math.hypot(s.fr.gauss(0, CAM["fine"]), s.fr.gauss(0, CAM["fine"]))
            else: err = math.hypot(tx-ex, ty-ey)
            s.gerr.append(err)
            if err <= CAM["tol"] and s.fr.random() > CAM["slip"]: return stops+[(k, "pick")], True
            s.miss += 1; stops.append((k, "miss")); s.ev(f"missed grasp tube {x['id']+1}, re-localize")
        return stops, False
    def free(s, r):
        if s.busy[r]: return False
        return not (s.mode == "S1" and any(s.busy.values()))
    def step(s):
        ch = True
        while ch:
            ch = s.r1() or s.r2()
    def spin(s, c):     # rotor loaded: start the spin, or fail and wait for a transfer
        v = s.C[c]
        if s.faults and s.cf.random() < P_FAIL:
            v["state"] = "FAULT"; s.fail += 1; s.ev(f"{c} failure, batch to be transferred")
            return
        v["state"] = "SPIN"
        def stop(v=v): v["state"] = "UNLOAD"
        s.at(s.now+SPIN, stop)
    def balance(s, b):  # fewest balance tubes (odd batch: 1, else 0; 2 more if still above the limit) and best slots
        m = [x["mass"] for x in b]; res = None
        for k in ((1, 3) if len(b) % 2 else (0, 2)):
            if len(b)+k > 8 or len(b)+k < 2: continue
            for add in itertools.combinations_with_replacement(range(4), k):
                v, slots = arrange(dict(enumerate(m+[DMASS[d] for d in add])))
                if res is None or v < res[0]: res = (v, slots, add)
            if res[0] <= IMB_LIMIT: break
        return res
    def r1(s):
        if not s.free("R1"): return False
        pri = (lambda x: (not x["stat"], x["t"])) if s.mode == "S3" else (lambda x: x["t"])
        # 0) transfer the batch of a failed centrifuge to the other one, slot by slot (balance is kept)
        for c, v in s.C.items():
            o = "C1" if c == "C2" else "C2"; w = s.C[o]
            if v["state"] != "FAULT" or s.lock[c] or s.lock[o]: continue
            if w["state"] == "XFER" or (w["state"] == "LOAD" and not w["tubes"] and not w["batch"]):
                w["state"] = "XFER"; slot, x = next(iter(v["tubes"].items())); s.lock[c] = s.lock[o] = "R1"
                def fin(c=c, o=o, v=v, w=w, slot=slot, x=x):
                    w["tubes"][slot] = v["tubes"].pop(slot); s.lock[c] = s.lock[o] = None; s.moved += 1
                    if not v["tubes"]:
                        v["state"] = "REPAIR"; s.ev(f"batch moved {c} -> {o}")
                        def ok(v=v): v["state"] = "LOAD"
                        s.at(s.now+REPAIR, ok); s.spin(o)
                s.run_moves("R1", [(f"{c}_{slot}","pick"),(f"{o}_{slot}","place"),("BUF12","home")], fin); return True
        # 1) load a planned batch
        for c, v in s.C.items():
            if v["state"] == "BATCH" and v["batch"] and s.lock[c] in (None, "R1") and not (s.lock["C1" if c=="C2" else "C2"]):
                x, slot = v["batch"].pop(0); s.lock[c] = "R1"; src = x["src"]
                def fin(c=c, v=v, x=x, slot=slot):
                    v["tubes"][slot] = x; s.lock[c] = None
                    if not v["batch"]: s.spin(c)
                if x["id"] >= 0: s.buf.pop(src, None)
                s.run_moves("R1", [(src,"pick"),(f"{c}_{slot}","place"),("BUF12","home")], fin); return True
        # 3) plan a batch
        left = [x for x in s.S if x["t"] > s.now] or s.wait
        for c, v in s.C.items():
            if v["state"] != "LOAD" or not s.ready or (s.mode == "S1" and any(w["state"] != "LOAD" for w in s.C.values())): continue
            go = len(s.ready) >= 8 or not left or (s.mode == "S3" and any(x["stat"] for x in s.ready))
            if not go: continue
            s.ready.sort(key=pri); b = s.ready[:8]; s.ready = s.ready[8:]
            best, slots, add = s.balance(b)
            for d in add: b.append(dict(id=-1-s.dum, mass=DMASS[d], stat=False, t=0, src=f"DUMIN{d}")); s.dum += 1
            if best > IMB_LIMIT: s.ev(f"imbalance {best:.2f} g above limit")
            s.imb.append(best); s.naive.append(imb({i: x["mass"] for i, x in enumerate(b)})); v["batch"] = list(zip(b, slots)); v["state"] = "BATCH"; return True
        # 2) scan a waiting sample
        if s.wait:
            free = [i for i in range(24) if f"BUF{i}" not in s.buf]
            if free:
                x = min(s.wait, key=pri); s.wait.remove(x)
                g, ok = s.grasp(x)
                if not ok:                         # three missed grasps: operator handles the tube
                    s.rej.append(x); x["why"] = "grasp"; s.run_moves("R1", g+[("BUF12","home")], lambda: None); return True
                bad = x["low"] or (x["unread"] and s.rng.random() < .5)  # one rescan
                if x["unread"]: s.rescans = getattr(s,"rescans",0)+1
                dst = f"REJ{len(s.rej)%8}" if bad else f"BUF{free[0]}"
                if bad: s.rej.append(x); x["why"] = "volume" if x["low"] else "barcode"
                else: s.buf[dst] = x; x["src"] = dst
                def fin(x=x, bad=bad):
                    if not bad: s.ready.append(x)
                s.run_moves("R1", g+[("SCAN","scan")]+([("SCAN","scan")] if x["unread"] else [])+[(dst,"place")], fin); return True
        return False
    def r2(s):
        if not s.free("R2"): return False
        cs = [c for c, v in s.C.items() if v["state"] == "UNLOAD" and s.lock[c] is None and s.lock["C1" if c=="C2" else "C2"] is None]
        if s.mode == "S3": cs.sort(key=lambda c: not any(x["stat"] for x in s.C[c]["tubes"].values()))
        for c in cs:
            v = s.C[c]; it = list(v["tubes"].items())
            if s.mode == "S3": it.sort(key=lambda e: (e[1]["id"] < 0, not e[1]["stat"]))
            slot, x = it[0]; s.lock[c] = "R2"
            if x["id"] < 0: dst = f"DUM{(-x['id']-1)%4}"
            elif x["stat"] and s.mode == "S3": dst = f"STAT{s.sout%8}"; s.sout += 1
            else: dst = f"ANA{s.out}"; s.out += 1
            def fin(c=c, v=v, slot=slot, x=x):
                del v["tubes"][slot]; s.lock[c] = None
                if x["id"] >= 0: s.done[x["id"]] = s.now-x["t"]
                if not v["tubes"]: v["state"] = "LOAD"; v["batch"] = None
            s.run_moves("R2", [(f"{c}_{slot}","pick"),(dst,"place")], fin); return True
        return False
    def go(s):
        s.step()
        while s.q:
            s.now, _, f = heapq.heappop(s.q); f(); s.step()
        assert len(s.done)+len(s.rej) == ANALYSE_N, (len(s.done), len(s.rej)); return s
def stats(R):
    stat = [r.done[x["id"]] for r in R for x in r.S if x["stat"] and x["id"] in r.done]; rout = [r.done[x["id"]] for r in R for x in r.S if not x["stat"] and x["id"] in r.done]
    q = lambda v, p: sorted(v)[int(p*(len(v)-1))]
    return dict(stat=st.mean(stat), stat_p95=q(stat,.95), routine=st.mean(rout), routine_p95=q(rout,.95), makespan=st.mean(r.now for r in R),
        makespan_sd=st.pstdev([r.now for r in R]), batches=st.mean(len(r.imb) for r in R), u1=st.mean(r.used["R1"]/r.now for r in R),
        u2=st.mean(r.used["R2"]/r.now for r in R), imb=st.mean(i for r in R for i in r.imb), imb_max=max(i for r in R for i in r.imb),
        naive=st.mean(i for r in R for i in r.naive), naive_over=sum(i > IMB_LIMIT for r in R for i in r.naive)/sum(len(r.naive) for r in R),
        rej=st.mean(len(r.rej) for r in R), dum=st.mean(r.dum for r in R), miss=st.mean(r.miss for r in R), tries=st.mean(r.tries for r in R),
        grasp_rej=st.mean(sum(x.get("why")=="grasp" for x in r.rej) for r in R), fail=st.mean(r.fail for r in R), moved=st.mean(r.moved for r in R))
CASES = {m: (m, False, True, True) for m in ("S1","S2","S3")}                  # name: (mode, faults, rack, correct)
CASES.update({m+"F": (m, True, True, True) for m in ("S1","S2","S3")}); CASES["S3_nocorr"] = ("S3", False, True, False)
def make(seed, name): return Sim(seed, *CASES[name]).go() if name in CASES else Sim(seed, name).go()
if __name__ == "__main__":
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 20; res = {}
    cases = [(m, m, False, False, True) for m in ("S1","S2","S3")] if not JR else [(k,)+v for k, v in CASES.items()]
    for name, m, f, rk, c in cases:
        res[name] = stats([Sim(k, m, f, rk, c).go() for k in range(N)])
        print(name, {k: round(v,2) for k,v in res[name].items()})
    json.dump(res, open(D+("/results_final.json" if JR else "/results.json"),"w"), indent=1)

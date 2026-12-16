# Builds the dual-robot clinical laboratory station and checks it (reach, wrist, collisions).
import os, json, random, itertools
from robodk.robolink import *
from robodk.robomath import *
D = os.path.dirname(os.path.abspath(__file__)); S = os.path.join(D, "stl"); os.makedirs(S, exist_ok=True)
UR10 = next((p for p in (os.path.expanduser(f"{a}/Library/01-Robot painting/Parts/UR10.robot") for a in ("~/Desktop/RoboDK.app/Contents", "/Applications/RoboDK.app/Contents", "~/RoboDK", "C:/RoboDK")) if os.path.exists(p)),
            os.path.join(D, "stl", "UR10.robot"))   # RoboDK library example (macOS / Windows install); copy UR10.robot into stl/ otherwise
TOP, GRIP_Z, APP_Z = 130, 115, 290            # tube top, grasp TCP, approach TCP (mm, table = 0)
BASE = {"R1": (0, 0), "R2": (1200, 0)}
CENT = {"C1": (600, 430), "C2": (600, -430)}

def stl(name, boxes=(), cyls=()):
    T = []
    for x0, y0, z0, x1, y1, z1 in boxes:
        v = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
        for f in ((0,2,3,1),(4,5,7,6),(0,1,5,4),(2,6,7,3),(0,4,6,2),(1,3,7,5)):
            a, b, c, d = (v[i] for i in f); T += [(a, b, c), (a, c, d)]
    for cx, cy, z0, z1, r in cyls:
        n = 24; p = [(cx+r*cos(2*pi*i/n), cy+r*sin(2*pi*i/n)) for i in range(n)]
        for i in range(n):
            (a, b), (c, d) = p[i], p[(i+1) % n]
            T += [((a,b,z0),(c,d,z0),(c,d,z1)), ((a,b,z0),(c,d,z1),(a,b,z1)), ((cx,cy,z1),(a,b,z1),(c,d,z1)), ((cx,cy,z0),(c,d,z0),(a,b,z0))]
    f = os.path.join(S, name+".stl")
    with open(f, "w") as h:
        h.write("solid s\n")
        for t in T:
            h.write("facet normal 0 0 0\nouter loop\n"+"".join("vertex %.3f %.3f %.3f\n" % q for q in t)+"endloop\nendfacet\n")
        h.write("endsolid s\n")
    return f

def down(x, y, z): return transl(x, y, z)*rotx(pi)
def rack_slots(cx, cy, yaw, nx, ny, p=45):
    return [(cx+cos(yaw)*u-sin(yaw)*v, cy+sin(yaw)*u+cos(yaw)*v) for v in [(j-(ny-1)/2)*p for j in range(ny)] for u in [(i-(nx-1)/2)*p for i in range(nx)]]

def layout(seed):
    r = random.Random(seed)   # random pose of the inbound rack
    P = {}
    cx, cy, yaw = -480+r.uniform(-50, 50), 330+r.uniform(-50, 50), r.uniform(-pi/4, pi/4)
    for i, p in enumerate(rack_slots(cx, cy, yaw, 6, 4)): P[f"IN{i}"] = ("R1", p)
    P["SCAN"] = ("R1", (-100, 600))
    for i, p in enumerate(rack_slots(-560, -250, 0, 3, 8)): P[f"BUF{i}"] = ("R1", p)
    for i, p in enumerate(rack_slots(-150, -600, 0, 4, 2)): P[f"REJ{i}"] = ("R1", p)
    for c, (x, y) in CENT.items():
        for k in range(8): P[f"{c}_{k}"] = ("both", (x+80*cos(k*pi/4), y+80*sin(k*pi/4)))
    for i, p in enumerate(rack_slots(1700, 300, 0, 4, 6)): P[f"ANA{i}"] = ("R2", p)
    for i, p in enumerate(rack_slots(1700, -300, 0, 4, 2)): P[f"STAT{i}"] = ("R2", p)
    for i, p in enumerate(rack_slots(1300, -600, 0, 4, 1)): P[f"DUM{i}"] = ("R2", p)
    for i, p in enumerate(rack_slots(-560, 20, 0, 4, 1)): P[f"DUMIN{i}"] = ("R1", p)
    return P, (cx, cy, yaw)

def build(seed=1):
    RDK = Robolink(); RDK.Render(False)
    for st in RDK.getOpenStations():
        if st.Name().startswith("MECE574_Lab"): RDK.setActiveStation(st); RDK.CloseStation()
    RDK.AddStation("MECE574_Lab_Cell")
    P, (cx, cy, yaw) = layout(seed)
    import scene as G
    def put(n, c, tris, pose=None):
        f = os.path.join(S, n.replace(" ", "_")+".stl")
        with open(f, "w") as h:
            h.write("solid s\n"+"".join("facet normal 0 0 0\nouter loop\n"+"".join("vertex %.2f %.2f %.2f\n" % tuple(q) for q in t)+"endloop\nendfacet\n" for t in tris)+"endsolid s\n")
        o = RDK.AddFile(f); o.setName(n); o.setColor(list(c)+[.45 if n.endswith("lid") else .16 if n=="Env guard" else .4 if n=="Env glass" else 1])
        if pose is not None: o.setPose(pose)
        return o
    for n, c, t in G.parts(cx, cy, yaw, CENT): put(n, c, t)
    for c, (x, y) in CENT.items():
        a, h = G.rotor(); put("Rotor "+c, (.60,.64,.70), a, transl(x,y,0)); put("Rotor "+c+" holes", (.05,.06,.08), h, transl(x,y,0))
    R, T = {}, {}
    for n,(x,y) in BASE.items():
        r = RDK.AddFile(UR10); r.setName(n); b = r.Parent(); b.setName(n+" base"); b.setPose(transl(x,y,0))
        t = r.AddTool(transl(0,0,150), n+" gripper")
        g = RDK.AddFile(stl("gripper", boxes=[(-14,-5,95,-8,5,155),(8,-5,95,14,5,155)], cyls=[(0,0,0,95,32)]))
        t.AddGeometry(g, eye(4)); g.Delete(); t.setColor([.95,.6,.1,1]); R[n], T[n] = r, t
    RDK.Render(True)
    return RDK, R, T, P

REF = {"R1": [-80,100,-110,-90], "R2": [-80,100,-110,-90]}
def ik(r, t, xy, z, j1ref=None):
    b = r.Parent().PoseAbs(); best = None; c = b.Pos()
    az = atan2(xy[1]-c[1], xy[0]-c[0])*180/pi
    for w in range(0, 360, 90):   # symmetric gripper: yaw is free
        M = r.SolveIK_All(invH(b)*down(xy[0],xy[1],z)*rotz(w*pi/180)*invH(t.PoseTool()))
        for i in range(M.size(1)):
            j = [M[k,i] for k in range(6)]
            if len(j) < 6 or abs(j[4]+90) > 1 or not (-160 < j[1] < -10) or j[2] < 5: continue
            for k in (0,):
                cost = sum(abs(a-q) for a, q in zip(j[1:4], REF["R1"][:3]))
                # J1 and J6 wrapped close to a fixed branch so that moves are short
                jj = list(j); jj[0] = (j[0]-(0 if j1ref is None else j1ref)+180) % 360-180+(0 if j1ref is None else j1ref); jj[5] = (j[5]+180) % 360-180
                cost += .2*abs(jj[5])
                if best is None or cost < best[0]: best = (cost, jj)
    return None if best is None else best[1]

if __name__ == "__main__":
    RDK, R, T, P = build()
    J, bad = {}, []
    RDK.setCollisionActive(COLLISION_ON)
    for n, r in R.items():
        park = [(-160 if n=="R1" else 0), -110, 130, -110, -90, 0]; r.setJoints(park)
    print("collisions at park:", RDK.Collisions(), [[x.Name() if hasattr(x,"Name") else x for x in p] for p in RDK.CollisionPairs()])
    for k,(own, xy) in P.items():
        for n in (("R1","R2") if own=="both" else (own,)):
            o = []
            for z in (APP_Z, GRIP_Z):
                j = ik(R[n], T[n], xy, z, -15 if n=="R1" else 165)
                if j is None: bad.append((n,k,z,"IK")); continue
                R[n].setJoints(j); c = RDK.Collisions()
                if c: bad.append((n,k,z,[[x.Name() if hasattr(x,"Name") else x for x in p] for p in RDK.CollisionPairs()]))
                o.append(j)
            R[n].setJoints([(-160 if n=="R1" else 0), -110, 130, -110, -90, 0])
            J[n+":"+k] = o
    print("targets", len(J), "problems", len(bad)); [print(b) for b in bad[:25]]
    for n in R: print(n, "J1 range", min(v[0][0] for k,v in J.items() if k.startswith(n) and v), max(v[0][0] for k,v in J.items() if k.startswith(n) and v))

import json, math, struct, time
from pathlib import Path
from collections import Counter
import numpy as np
from robodk.robolink import *
from robodk.robomath import Mat
from robodk.robomath import Mat

folder = Path(__file__).resolve().parent
geometry = json.loads((folder / "G9_Phase3_Trajectories.json").read_text(encoding="utf-8-sig"))
mesh = json.loads((folder / "Mirror_Housing_mesh.json").read_text(encoding="utf-8-sig"))
passes = {p["pass_id"]: p["samples"] for p in geometry["passes"]}
assert len(passes) == 32 and all(len(p) == 19 for p in passes.values())

# Regenerate the four lower-edge tracks on ring 22.
v = np.asarray(mesh["vertices"], float)
f = np.asarray(mesh["faces"], int)
faces = f[np.asarray(mesh["paintable_face_indices"], int)]
triangles = v[faces]
n = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
vn = np.zeros_like(v)
for k in range(3):
    np.add.at(vn, faces[:,k], n)
vn /= np.maximum(np.linalg.norm(vn,axis=1)[:,None],1e-20)

modified = 0
for p in geometry["passes"]:
    if p["ring"] != 24:
        continue
    for w in p["samples"]:
        i = w["vertex_index"] - 144
        surface = v[i].copy()
        normal = vn[i].copy()
        if normal @ np.array(w["normal_out"]) < 0:
            normal = -normal
        z = -normal
        x = np.array(w["pose"])[:3,0]
        x -= (x@z)*z
        x /= np.linalg.norm(x)
        P = np.eye(4)
        P[:3,:3] = np.column_stack((x,np.cross(z,x),z))
        P[:3,3] = surface + 150*normal
        w.update(vertex_index=int(i),surface_mm=surface.tolist(),
                 normal_out=normal.tolist(),tool_z=z.tolist(),
                 tcp_mm=P[:3,3].tolist(),pose=P.tolist())
        modified += 1
    p["ring"] = 22

assert modified == 76
geometry["original_statistics"] = geometry.pop("statistics",{})
geometry["statistics"] = {"passes":32,"waypoints":608,"optimized_edge_ring":22,
                          "modified_waypoints":modified,"stand_off_mm":150}
(folder/"G9_Phase3_Edge_Optimized_Trajectories.json").write_text(
    json.dumps(geometry,indent=2),encoding="utf-8")
print("EDGE OPTIMIZATION: PASS | Corrected waypoints:",modified)

RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
robot = RDK.Item("UR10", ITEM_TYPE_ROBOT)
tool = RDK.Item("G9_Spray_Gun", ITEM_TYPE_TOOL)
part = RDK.Item("Mirror_Housing", ITEM_TYPE_OBJECT)
frame = RDK.Item("Workpiece_Frame", ITEM_TYPE_FRAME)
assert all(x.Valid() for x in (robot, tool, part, frame))
assert part.Parent().Name() == frame.Name()
robot.setPoseTool(tool)
RDK.Spray_SetState(SPRAY_OFF)
RDK.setCollisionActive(COLLISION_ON)

def arr(P):
    return np.array([[P[i,j] for j in range(4)] for i in range(4)])

def cmap():
    return {tuple(sorted(((a.Name(), int(i)), (b.Name(), int(j)))))
            for a,b,i,j in RDK.CollisionActivePairList()}

pairs = cmap()
assert len(pairs) == 65, "Expected elevated station with 65 pairs"
assert abs(frame.Pose().Pos()[2] - 101.2) < 0.1, "Fixture height differs"
start = np.array(robot.Joints().list(), dtype=float)
assert len(start) == 7
low, high, _ = robot.JointLimits()
low = np.array(low.list(), dtype=float)
high = np.array(high.list(), dtype=float)
assert len(low) == len(high) == 7
home = np.array([0,-90,-90,0,90,0,0.], dtype=float)

def setq(q):
    robot.setJoints(q.tolist())
    RDK.Update()

def actual():
    return arr(tool.PoseAbs() * robot.PoseTool())

def skew(w):
    x,y,z = w
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])

def rot(w,t):
    K = skew(w)
    return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*(K@K)

def rv(R):
    a = math.acos(np.clip((np.trace(R)-1)/2,-1,1))
    v = np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]])/2
    if a < 1e-7: return v
    if math.pi-a < 1e-4:
        _, V = np.linalg.eigh((R+R.T)/2)
        w = V[:,-1]
        if w@v < 0: w = -w
        return a*w
    return a/math.sin(a)*v

Z = np.array([0.,0.,1.])
def rz(deg):
    T = np.eye(4)
    T[:3,:3] = rot(Z, math.radians(deg))
    return T

def error(P,G):
    return np.r_[G[:3,3]-P[:3,3],180*rv(G[:3,:3]@P[:3,:3].T)]

print("G9 - ELEVATED PHYSICAL PLANNER V7")
print("Collision pairs:", len(pairs))
mode = input("1=Synchronized, 2=Indexed [1]: ").strip() or "1"
assert mode in ("1","2")
strategy = "synchronized" if mode == "1" else "indexed"
output = folder / ("G9_Elevated_V7_" + strategy + "_Plan.json")
records = []
t0 = time.time()
painted = False
old_speed = RDK.SimulationSpeed()

try:
    RDK.Render(False)
    setq(home)
    assert RDK.Collisions() == 0, "Home collision"
    M = actual()
    F = arr(frame.PoseAbs())
    assert np.max(abs(F - arr(part.PoseAbs()))) < 0.01, "Part frame differs"
    axes = []
    for j in range(6):
        q = home.copy()
        q[j] += 20
        setq(q)
        D = actual() @ np.linalg.inv(M)
        w = rv(D[:3,:3])
        w /= np.linalg.norm(w)
        r = np.linalg.lstsq(np.eye(3)-D[:3,:3],D[:3,3],rcond=None)[0]
        axes.append((w,r))

    def fk(q, jac=False):
        T = np.eye(4)
        A = []
        for i,(w,r) in enumerate(axes):
            if jac:
                A.append((T[:3,:3]@w,T[:3,:3]@r+T[:3,3]))
            R = rot(w,q[i]-np.deg2rad(home[i]))
            D = np.eye(4)
            D[:3,:3] = R
            D[:3,3] = r-R@r
            T = T@D
        P = T@M
        if not jac: return P
        J = np.array([np.r_[np.cross(w,P[:3,3]-r),180*w] for w,r in A]).T
        return P,J

    def workpose(j7):
        T = rz(j7) @ F
        T[:3,3] = F[:3,3]
        return T

    q = home + np.array([12,13,-15,7,8,-20,90])
    setq(q)
    modelerr = np.max(abs(actual()-fk(np.deg2rad(q[:6]))))
    frameerr = np.max(abs(arr(frame.PoseAbs())-workpose(90)))
    print("Physical model error:", modelerr)
    print("Rotary frame error:", frameerr)
    assert modelerr < 0.05 and frameerr < 0.05, "Physical calibration failed"
    setq(home)

    def solve(G, seed):
        lo,hi = np.deg2rad(low[:6]),np.deg2rad(high[:6])
        q = np.clip(np.deg2rad(seed),lo,hi)
        for _ in range(90):
            P,J = fk(q,True)
            e = error(P,G)
            if np.linalg.norm(e[:3]) < 0.05 and np.linalg.norm(e[3:]) < 0.05:
                return np.rad2deg(q)
            step = J.T@np.linalg.solve(J@J.T+9*np.eye(6),e)
            step *= min(1,0.35/max(np.max(abs(step)),1e-12))
            n = np.linalg.norm(e)
            for m in (1,.5,.25,.125):
                q2 = np.clip(q+m*step,lo,hi)
                if np.linalg.norm(error(fk(q2),G)) < n-1e-8:
                    q = q2
                    break
            else: return None
        return None

    stl = folder / "G9_Actual_Elevated_Mesh.stl"
    part.Save(str(stl))
    raw = stl.read_bytes()
    ntri = struct.unpack_from("<I",raw,80)[0] if len(raw)>=84 else 0
    if len(raw) == 84+50*ntri:
        dt = np.dtype([("normal","<f4",3),("vertices","<f4",(3,3)),("attribute","<u2")])
        tri = np.frombuffer(raw,dtype=dt,offset=84)["vertices"].astype(float)
    else:
        vertices = [list(map(float,line.split()[1:4])) for line in raw.decode("ascii").splitlines() if line.strip().startswith("vertex ")]
        tri = np.array(vertices).reshape(-1,3,3)
    assert len(tri) == 3456, "Actual mesh triangle count changed"
    orig = np.asarray(mesh["vertices"],float)
    v = np.unique(tri.reshape(-1,3),axis=0)
    deviation = max(float(np.sqrt(((b[:,None,:]-orig[None,:,:])**2).sum(2).min(1)).max()) for b in np.array_split(v,20))
    print("Actual mesh deviation:", deviation)
    assert deviation < 0.02, "Actual STL does not match original mesh"
    A = tri[:,0]
    E1 = tri[:,1]-A
    E2 = tri[:,2]-A

    def raydist(o,d):
        h = np.cross(d,E2)
        det = np.einsum("ij,ij->i",E1,h)
        ok = abs(det)>1e-9
        inv = np.divide(1,det,out=np.zeros_like(det),where=ok)
        s = o-A
        u = inv*np.einsum("ij,ij->i",s,h)
        cross = np.cross(s,E1)
        v = inv*(cross@d)
        t = inv*np.einsum("ij,ij->i",E2,cross)
        hit = ok&(u>=-1e-7)&(v>=-1e-7)&(u+v<=1+1e-7)&(t>0)
        return float(t[hit].min()) if hit.any() else float("inf")

    def verify(q,G):
        if np.any(q<low) or np.any(q>high): return "LIMIT"
        setq(q)
        if RDK.Collisions(): return "WAYPOINT COLLISION"
        P = actual()
        if np.linalg.norm(P[:3,3]-G[:3,3]) > 0.5 or np.linalg.norm(rv(P[:3,:3]@G[:3,:3].T)) > math.radians(0.5): return "TCP ERROR"
        L = np.linalg.inv(arr(part.PoseAbs()))@P
        hits = 0
        for x in (-8,0,8):
            for y in (-8,0,8):
                o = L[:3,3]+L[:3,0]*x+L[:3,1]*y
                dist = raydist(o,L[:3,2])
                if 135 <= dist <= 175:
                    w = P[:3,3]+P[:3,0]*x+P[:3,1]*y
                    d = P[:3,2]
                    hit,item,_ = RDK.Collision_Line((w+5*d).tolist(),(w+(dist-5)*d).tolist())
                    if not hit or (item.Valid() and item.Name()==part.Name()):
                        hits += 1
        if hits < 5: return "FOOTPRINT %d/9"%hits
        return None

    def segment(a,b):
        steps = max(1,math.ceil(np.max(abs(b-a))/2))
        for i in range(1,steps):
            setq(a+(b-a)*(i/steps))
            if RDK.Collisions(): return False
        return True

    def save():
        n = len(records)
        result = {"strategy":strategy,"physical_coordinates":True,"fixture_height_mm":100,
                  "complete":n==32,"completed_passes":n,"required_passes":32,
                  "painting_waypoints":19*n,"painting_segments":18*n,
                  "passes":sorted(records,key=lambda r:r["pass_id"])}
        tmp = output.with_suffix(".tmp")
        tmp.write_text(json.dumps(result,indent=2),encoding="utf-8")
        tmp.replace(output)

    seeds = [np.array(s,float) for s in ([180,-60,-90,50,90,0],[-180,-60,-90,-50,90,0],
             [0,-90,-90,0,90,0],[-271,-87,-32,-147,101,-102],[180,-90,90,0,-90,0],
             [0,-60,90,-90,90,0])]
    priority = [8,16,24,32]+[i for i in range(1,33) if i%8]
    print("Testing difficult lower passes first")
    for pid in priority:
        print("\nPlanning pass",pid,"/32",flush=True)
        samples = passes[pid]
        avg = np.mean([s["normal_out"][:2] for s in samples],axis=0)
        preferred = 180-math.degrees(math.atan2(avg[1],avg[0]))
        reasons = Counter()
        accepted = None
        offsets = [0,15,-15,30,-30,45,-45,60,-60,90,-90,120,-120,150,-150,180]
        for off in offsets:
            center = (preferred+off+180)%360-180
            angles = [center+(1 if pid%2 else -1)*(5-10*i/18) if mode=="1" else center for i in range(19)]
            if min(angles)<low[6] or max(angles)>high[6]: continue
            for roll in (0,90,-90,180):
                goals = [workpose(a)@np.array(s["pose"])@rz(roll) for a,s in zip(angles,samples)]
                for seed in seeds:
                    points = []
                    q6 = seed.copy()
                    for i,G in enumerate(goals):
                        q6 = solve(G,q6)
                        if q6 is None:
                            reasons["IK"] += 1
                            break
                        q = np.r_[q6,angles[i]]
                        why = verify(q,G)
                        if why:
                            reasons[why] += 1
                            break
                        if points and np.max(abs(points[-1]-q)) > 35:
                            reasons["JOINT STEP"] += 1
                            break
                        if points and not segment(points[-1],q):
                            reasons["SEGMENT COLLISION"] += 1
                            break
                        points.append(q)
                    if len(points)==19:
                        accepted = {"pass_id":pid,"center_deg":center,"roll_deg":roll,
                                    "verified_points":19,"verified_segments":18,
                                    "waypoints":[{"joints":q.tolist()} for q in points]}
                        seeds = [points[-1][:6]]+seeds[:6]
                        break
                if accepted: break
            if accepted: break
        if not accepted:
            print("PASS FAILED:",pid,"Reasons:",dict(reasons))
            break
        records.append(accepted)
        save()
        print("Pass %02d | 19/19 | J7 %.1f to %.1f | PASS"%(pid,angles[0],angles[-1]),flush=True)

    save()
    print("\nVerified passes:",len(records),"/32")
    print("Verified waypoints:",19*len(records),"/608")
    print("Verified painting segments:",18*len(records),"/576")
    print("Elapsed seconds:",round(time.time()-t0,2))
    print("Saved:",output)
    print("PHYSICAL PLAN:", "PASS" if len(records)==32 else "INCOMPLETE")
    assert cmap()==pairs,"Collision map changed"
    if len(records) != 32:
        raise RuntimeError("Incomplete plan. No spray playback started.")

    print("\nVERIFYING BETWEEN-PASS TRANSFERS")
    byid = {p["pass_id"]:p for p in records}
    paths = {pid:[np.array(w["joints"]) for w in byid[pid]["waypoints"]]
             for pid in range(1,33)}

    def clear(q):
        if np.any(q<low) or np.any(q>high): return False
        setq(q)
        return RDK.Collisions()==0

    def check_route(a,route):
        current = a
        for b in route:
            if not clear(b) or not segment(current,b):
                return False
            current = b
        return True

    def retreats(q):
        # Nothing is assumed clear: each candidate will be tested.
        result = [q]
        P = fk(np.deg2rad(q[:6]))
        for d in (40,80,20,120):
            G = P.copy()
            G[:3,3] -= d*P[:3,2]
            sol = solve(G,q[:6])
            if sol is not None:
                a = np.r_[sol,q[6]]
                if clear(a) and segment(q,a):
                    result.append(a)
        return result

    def transfer(a,b):
        if check_route(a,[b]): return [b]
        for c in retreats(a):
            for d in retreats(b):
                if check_route(a,[c,d,b]):
                    return [c,d,b]
                for park in (home[:6],np.array([0,-110,-65,0,90,0]),
                             np.array([0,-75,-100,0,90,0])):
                    h1 = np.r_[park,c[6]]
                    h2 = np.r_[park,d[6]]
                    route = [c,h1,h2,d,b]
                    if check_route(a,route):
                        return route
        return None

    commands=[]
    current=home.copy()
    for pid in range(1,33):
        path=paths[pid]
        route=transfer(current,path[0])
        if route is None:
            raise RuntimeError("Transfer failed before pass %d"%pid)
        commands.append({"pass_id":pid,"transfer":[q.tolist() for q in route],
                         "painting":[q.tolist() for q in path]})
        current=path[-1]
        print("Transfer to pass %02d | PASS"%pid,flush=True)

    route=transfer(current,home)
    if route is None:
        raise RuntimeError("Return-home transfer failed")
    cycle={"strategy":strategy,"commands":commands,"return":[q.tolist() for q in route]}
    (folder/("G9_Elevated_V7_"+strategy+"_Cycle.json")).write_text(
        json.dumps(cycle,indent=2),encoding="utf-8")
    assert cmap()==pairs
    print("COMPLETE CYCLE TRANSFERS: PASS")

    print("\nSTARTING ACTUAL NATIVE SPRAY")
    setq(home)
    RDK.Render(True)
    RDK.setSimulationSpeed(5)
    RDK.Spray_Clear()
    color=[1.,0.8,0.,1.]
    near=[0,0,0,1,0,0,0,1,0]+color
    far=[0,0,210,35,0,210,0,35,210]+color
    spray=RDK.Spray_Add(tool,part,
        "ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.5) STEP=8x8 RAND=0",
        Mat([near,far]).tr())
    assert spray>=0
    previous_hits=0.0
    missed=[]
    def move(q):
        robot.MoveJ(q)
        RDK.Update()
        if RDK.Collisions():
            raise RuntimeError("Collision detected during playback")
    for cmd in commands:
        RDK.Spray_SetState(SPRAY_OFF,spray)
        for q in cmd["transfer"]: move(q)
        RDK.Spray_SetState(SPRAY_ON,spray)
        for q in cmd["painting"][1:]: move(q)
        RDK.Spray_SetState(SPRAY_OFF,spray)
        _, stats=RDK.Spray_GetStats(spray)
        count=float(stats[3,0])
        pct=float(stats[1,0])
        hits=count*pct/100
        if hits<=previous_hits+0.01:
            missed.append(cmd["pass_id"])
        previous_hits=hits
        print("Pass %02d | Native cumulative target hits %.1f%% | Particles %.0f"
              %(cmd["pass_id"],pct,count),flush=True)
    for q in cycle["return"]: move(q)
    RDK.Spray_SetState(SPRAY_OFF,spray)
    painted=True
    print("NATIVE PLAYBACK COMPLETE")
    print("Native particle hits (%):",pct)
    print("Passes without detected added target hits:",missed)
    result={"strategy":strategy,"painted_passes":32,"native_target_hits_percent":pct,
             "particles":count,"passes_without_added_target_hits":missed,
             "collision_pairs":len(pairs),"current_collisions":RDK.Collisions()}
    (folder/("G9_Elevated_V7_"+strategy+"_Native_Results.json")).write_text(
        json.dumps(result,indent=2),encoding="utf-8")
    print("FINAL RESULT:", "PASS" if count>0 and pct>0 and not missed else "REVIEW NATIVE DEPOSITION")


finally:
    RDK.Spray_SetState(SPRAY_OFF)
    if not painted: setq(start)
    RDK.setSimulationSpeed(old_speed)
    RDK.Render(True)
    RDK.Update()
    print("Current collisions:",RDK.Collisions())
    print("Station not automatically saved")

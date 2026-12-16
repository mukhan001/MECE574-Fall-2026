# Robot model selection: reach, singularity margin and payload of candidate UR robots over every target of the cell
# (fixed stations + inbound rack slots of 40 random rack poses), numerical IK with the tool pointing down.
import json, math, numpy as np
from lab_station import layout, BASE, APP_Z, GRIP_Z
TOOL = 150.0                                  # TCP offset of the gripper along the flange z axis (mm)
CAND = {  # d1, a2, a3, d4, d5, d6 (mm), payload (kg), reach (mm), mass (kg), J1/J2 speed (deg/s)
    "UR5e":  (162.5, -425.0, -392.2, 133.3, 99.7, 99.6, 5.0, 850, 20.6, 180),
    "UR16e": (180.7, -478.4, -360.0, 174.15, 119.85, 116.55, 16.0, 900, 33.1, 120),
    "UR10":  (118.0, -612.0, -572.3, 163.9, 115.7, 92.2, 10.0, 1300, 28.9, 120),
    "UR10e": (180.7, -612.7, -571.55, 174.15, 119.85, 116.55, 12.5, 1300, 33.5, 120)}
LOAD = 1.0 + 0.016                            # gripper + heaviest tube (kg)
def fk(q, p):
    d1, a2, a3, d4, d5, d6 = p[:6]; M = np.eye(4)
    for (a, al, d), t in zip(((0, math.pi/2, d1), (a2, 0, 0), (a3, 0, 0), (0, math.pi/2, d4), (0, -math.pi/2, d5), (0, 0, d6+TOOL)), q):
        c, s, ca, sa = math.cos(t), math.sin(t), math.cos(al), math.sin(al)
        M = M @ np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s], [0, sa, ca, d], [0, 0, 0, 1]])
    return M
def A(i, t, p):
    d1, a2, a3, d4, d5, d6 = p[:6]; a, al, d = ((0, math.pi/2, d1), (a2, 0, 0), (a3, 0, 0), (0, math.pi/2, d4), (0, -math.pi/2, d5), (0, 0, d6))[i]
    c, s, ca, sa = math.cos(t), math.sin(t), math.cos(al), math.sin(al)
    return np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s], [0, sa, ca, d], [0, 0, 0, 1]])
def ik_all(p, T):   # analytic UR inverse kinematics of the flange pose T (up to 8 solutions, each checked by FK)
    d1, a2, a3, d4, d5, d6 = p[:6]; out = []
    p05 = T[:3, 3]-d6*T[:3, 2]; r = math.hypot(p05[0], p05[1])
    if r < abs(d4): return out
    for s1 in (1, -1):
        t1 = math.atan2(p05[1], p05[0])+s1*math.acos(d4/r)+math.pi/2; c1, n1 = math.cos(t1), math.sin(t1)
        c5 = (T[0, 3]*n1-T[1, 3]*c1-d4)/d6
        if abs(c5) > 1: continue
        for s5 in (1, -1):
            t5 = s5*math.acos(c5); n5 = math.sin(t5)
            if abs(n5) < 1e-6: continue
            t6 = math.atan2((-T[0, 1]*n1+T[1, 1]*c1)/n5, (T[0, 0]*n1-T[1, 0]*c1)/n5)
            T14 = np.linalg.inv(A(0, t1, p)) @ T @ np.linalg.inv(A(4, t5, p) @ A(5, t6, p))
            P13 = (T14 @ np.array([0, -d4, 0, 1]))[:3]; L = math.hypot(P13[0], P13[1])
            c3 = (L*L-a2*a2-a3*a3)/(2*a2*a3)
            if abs(c3) > 1: continue
            for s3 in (1, -1):
                t3 = s3*math.acos(c3); t2 = -math.atan2(P13[1], -P13[0])+math.asin(a3*math.sin(t3)/L)
                T34 = np.linalg.inv(A(1, t2, p) @ A(2, t3, p)) @ T14; t4 = math.atan2(T34[1, 0], T34[0, 0])
                q = np.array([t1, t2, t3, t4, t5, t6]); q = (q+math.pi) % (2*math.pi)-math.pi
                M = np.eye(4)
                for k in range(6): M = M @ A(k, q[k], p)
                if np.abs(M-T).max() < 1e-3*max(1, abs(T).max()): out.append(q)
    return out
def ik(p, x):       # same configuration as the RoboDK station: wrist down (J5 = -90), elbow up, yaw of the gripper free
    best = None
    for w in range(0, 360, 45):
        c, s = math.cos(math.radians(w)), math.sin(math.radians(w))
        Tt = np.array([[c, s, 0, x[0]], [s, -c, 0, x[1]], [0, 0, -1, x[2]], [0, 0, 0, 1.]])   # TCP pointing down, yaw w
        F = Tt @ np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -TOOL], [0, 0, 0, 1.]])
        for q in ik_all(p, F):
            d = np.degrees(q)
            if abs(d[4]+90) > 1 or not (-160 < d[1] < -10) or d[2] < 5: continue
            cost = abs(d[1]+80)+abs(d[2]-100)+abs(d[3]+110)
            if best is None or cost < best[0]: best = (cost, q)
    return None if best is None else best[1]
def margins(q, p):
    d1, a2, a3, d4 = p[:4]; M = np.eye(4); pts = []
    for (a, al, d), t in zip(((0, math.pi/2, d1), (a2, 0, 0), (a3, 0, 0)), q[:3]):
        c, s, ca, sa = math.cos(t), math.sin(t), math.cos(al), math.sin(al)
        M = M @ np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s], [0, sa, ca, d], [0, 0, 0, 1]]); pts.append(M[:3, 3])
    w = pts[2]; ext = np.linalg.norm(w-pts[0])/(abs(a2)+abs(a3))      # arm extension (1 = elbow singularity)
    return ext, math.hypot(w[0], w[1]), abs(math.degrees(q[4]))         # reach ratio, wrist distance to J1 axis, |J5|
T = []
for seed in range(40):
    P, _ = layout(seed)
    for k, (own, xy) in P.items():
        if k.startswith("IN") or seed == 1:
            for n in (("R1", "R2") if own == "both" else (own,)):
                for z in (APP_Z, GRIP_Z): T.append((n, k, np.array([xy[0]-BASE[n][0], xy[1]-BASE[n][1], z], float)))
out = {}
for name, p in CAND.items():
    ok, E, W = 0, [], []
    for n, k, x in T:
        q = ik(p, x)
        if q is not None: ok += 1; e, w, _ = margins(q, p); E.append(e); W.append(w)
    out[name] = dict(targets=len(T), reachable=ok, max_extension=max(E) if E else None, over_90=sum(e > .9 for e in E), mean_extension=sum(E)/len(E), min_wrist_to_J1=min(W) if W else None,
                     payload=p[6], payload_margin=p[6]/LOAD, reach=p[7], mass=p[8], speed=p[9])
    print(name, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in out[name].items()})
json.dump(out, open("robot_selection.json", "w"), indent=1, default=float)

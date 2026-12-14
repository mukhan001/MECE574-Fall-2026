"""
planner.py - Obstacle-aware transfer planner (motion-planning sub-FSM).

Sub-FSM states (Figure 2b of the proposal):
    GENERATE -> CHECK -> (ADD_VIA_POINT -> CHECK)* -> OPTIMIZE -> PATH_READY | NO_PATH

GENERATE   candidate paths between two standby poses:
             DIRECT  : one joint move
             HIGH    : lift over the obstacle, swing, lower
CHECK      every segment with Item.MoveJ_Test (collision checking ON). 0 = free.
ADD_VIA    if a segment collides, insert a via point at the middle of that segment
           (mid J1 angle), pulled towards the robot base and lifted a little;
           repeat up to MAX_VIA_TRIES times.
OPTIMIZE   estimated motion time of a path with k segments
               T = sum_k  max_j |dq_jk| / w_j
           the collision-free candidate with the smallest T is chosen.

Note: if the DIRECT move is free it is always the optimum, because for any via point
max_j|a_j + b_j| / w_j <= max_j|a_j|/w_j + max_j|b_j|/w_j (triangle inequality),
so the other candidates are only generated when DIRECT collides.
"""
import math
import time

from rdk_compat import *   # noqa: F401,F403
import config as C
import layout as L


class MotionPlanner:
    def __init__(self, RDK, robot, log=print):
        self.RDK = RDK
        self.robot = robot
        self.log = log
        self.tool = robot.PoseTool()
        self.w = [min(wmax, C.JOINT_SPEED) for wmax in C.JOINT_MAX_SPEED]
        self.cache = {}
        self.records = []           # one row per planning request (for the report)

    # ------------------------------------------------------------------ kinematics
    def ik(self, point, angle_deg, approx):
        """Joints that put the TCP at point with the tool pointing down, or None."""
        pose = L.tool_down_pose(point, angle_deg)
        j = self.robot.SolveIK(pose, approx, self.tool, None)
        j = j.list() if hasattr(j, "list") else list(j)
        return j[:6] if len(j) >= 6 else None

    def fk_point(self, joints):
        p = self.robot.SolveFK(joints) * self.tool
        return [p[0, 3], p[1, 3], p[2, 3]]

    def est_time(self, path):
        """T(path) = sum over segments of the slowest joint's time."""
        t = 0.0
        for a, b in zip(path[:-1], path[1:]):
            t += max(abs(b[j] - a[j]) / self.w[j] for j in range(6))
        return t

    # ------------------------------------------------------------------ CHECK
    def first_collision(self, path):
        """Index of the first colliding segment of a joint path, or -1 if free."""
        for k, (a, b) in enumerate(zip(path[:-1], path[1:])):
            if self.robot.MoveJ_Test(a, b, C.PLAN_STEP_DEG) != 0:
                return k
        return -1

    # ------------------------------------------------------------------ helpers
    def _to_joints(self, start_j, points_angles, goal_j=None):
        """Convert a list of (point, angle) into a joint path that starts at start_j.
        If goal_j is given it is used for the last point, so the robot always arrives
        in the same arm configuration as the station's taught standby pose."""
        path = [list(start_j)]
        for k, (pt, ang) in enumerate(points_angles):
            if goal_j is not None and k == len(points_angles) - 1:
                path.append(list(goal_j))
                continue
            j = self.ik(pt, ang, path[-1])
            if j is None:
                return None
            path.append(j)
        return path

    def _via_for(self, path, k, attempt):
        """Via point for the colliding segment k: mid J1 angle, smaller radius, a bit higher."""
        a, b = path[k], path[k + 1]
        pa, pb = self.fk_point(a), self.fk_point(b)
        ang = (a[0] + b[0]) / 2.0                      # J1 = polar angle of the TCP (base at origin)
        r = min(math.hypot(pa[0], pa[1]), math.hypot(pb[0], pb[1])) * (C.VIA_RADIUS_SHRINK ** (attempt + 1))
        z = max(pa[2], pb[2]) + C.VIA_Z_STEP * attempt
        return L.polar(r, ang, z), ang

    def _obstacle_signature(self):
        """Pose of the obstacle; the cache is invalidated if someone moves it (dynamic obstacle)."""
        sig = []
        for n in ("Safety Column", "Safety Zone"):
            it = self.RDK.Item(n, ITEM_TYPE_OBJECT)
            if it.Valid():
                p = it.PoseAbs()
                sig += [round(p[0, 3]), round(p[1, 3]), round(p[2, 3])]
        return tuple(sig)

    # ------------------------------------------------------------------ main entry
    def plan(self, start_key, start_j, goal_key, goal_pt, goal_ang, on_event=None, goal_j=None):
        """
        Plan a transfer from the current joints (standby pose of start_key)
        to the standby pose of goal_key. Returns a joint path (without the start)
        or None (NO_PATH).
        """
        key = (start_key, goal_key, self._obstacle_signature())
        if key in self.cache:
            return self.cache[key]

        t0 = time.time()
        self.RDK.Render(False)
        self.RDK.setCollisionActive(COLLISION_ON)
        start_pt = self.fk_point(start_j)
        rec = {"from": start_key, "to": goal_key, "candidates": []}
        best = None
        try:
            # GENERATE + CHECK: direct joint move
            direct = self._to_joints(start_j, [(goal_pt, goal_ang)], goal_j)
            if direct is not None and self.first_collision(direct) < 0:
                best = ("DIRECT", direct)
                rec["candidates"].append(("DIRECT", True, 0, self.est_time(direct)))
            else:
                rec["candidates"].append(("DIRECT", False, 0, None))
                if on_event:
                    on_event("COLLISION_PREDICTED", "%s->%s" % (start_key, goal_key))
                start_ang = start_j[0]
                hi_s = [start_pt[0], start_pt[1], C.HIGH_Z]
                hi_g = [goal_pt[0], goal_pt[1], C.HIGH_Z]
                cands = [
                    ("DIRECT+VIA", [(goal_pt, goal_ang)]),
                    ("HIGH", [(hi_s, start_ang), (hi_g, goal_ang), (goal_pt, goal_ang)]),
                ]
                feasible = []
                for name, pts in cands:
                    pts = list(pts)
                    path = self._to_joints(start_j, pts, goal_j)
                    vias = 0
                    k = self.first_collision(path) if path else 0
                    # ADD_VIA_POINT loop
                    while path is not None and k >= 0 and vias < C.MAX_VIA_TRIES:
                        via, vang = self._via_for(path, k, vias)
                        pts.insert(k, (via, vang))
                        vias += 1
                        path = self._to_joints(start_j, pts, goal_j)
                        k = self.first_collision(path) if path else 0
                    ok = path is not None and k < 0
                    T = self.est_time(path) if ok else None
                    rec["candidates"].append((name, ok, vias, T))
                    if ok:
                        feasible.append((T, name, path))
                # OPTIMIZE: smallest estimated time
                if feasible:
                    feasible.sort(key=lambda x: x[0])
                    best = (feasible[0][1], feasible[0][2])
        finally:
            self.robot.setJoints(start_j)        # MoveJ_Test leaves the robot elsewhere
            self.RDK.setCollisionActive(COLLISION_OFF)
            self.RDK.Render(True)

        rec["chosen"] = best[0] if best else "NO_PATH"
        rec["path_deg"] = [[round(v, 1) for v in j] for j in best[1]] if best else []
        rec["T_est"] = self.est_time(best[1]) if best else None
        rec["plan_time_s"] = round(time.time() - t0, 2)
        self.records.append(rec)
        self.log("PLAN %s -> %s : %s  %s" % (start_key, goal_key, rec["chosen"],
                 ", ".join("%s(%s,via=%d,T=%s)" % (n, "free" if ok else "blocked", v,
                                                  "%.2f" % T if T else "-")
                           for n, ok, v, T in rec["candidates"])))
        result = best[1][1:] if best else None
        self.cache[key] = result
        return result

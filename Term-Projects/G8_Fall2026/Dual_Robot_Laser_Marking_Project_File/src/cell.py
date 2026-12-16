"""
cell.py - Shared helpers for the Dual Robot Laser Marking cell.

Contents
  * mesh helpers (boxes, cylinders) used to build simple fixtures and tools
  * item lookup by name
  * coordinate-transform helpers (see "Coordinate frames" below)
  * RobotAgent: IK, joint-limit checks, path tests (MoveJ_Test / MoveL_Test)
    and execution for one robot
  * logging to JSON

Coordinate frames (all 4x4 homogeneous transforms, RoboDK robomath.Mat):
  {W}   world / station frame, origin at R1 base, Z up, table top Z = 0
  {B1}  R1 base frame        T_W_B1 = config.R1_BASE_XYZ_RZ
  {B2}  R2 base frame        T_W_B2 = config.R2_BASE_XYZ_RZ
  {F}   robot flange         T_B_F  = forward kinematics(q)
  {T}   tool centre point    T_F_T  = transl(0,0,GRIPPER_TCP_Z) or laser TCP
  {P}   plate frame          origin = centre of the top surface, Z = normal
  {G}   grasp frame          T_P_G  = transl(-L/2+GRIP_DEPTH, 0, -t/2) * roty(90)
                             (gripper TCP in plate coordinates)
  Laser TCP while marking point p=(x, y) of the text:
                             T_P_L(p) = transl(x, y, 0) * rotx(180)
  World poses sent to the robots:
        R1 holding plate:    T_W_T1 = T_W_P * T_P_G
        R2 marking point p:  T_W_T2 = T_W_P * T_P_L(p)
  The robots are driven with a world reference frame (setPoseFrame), so
  RoboDK internally applies  T_B_F = inv(T_W_B) * T_W_T * inv(T_F_T).
"""
import json
import math
import os
import time

from robodk import robolink, robomath
from robodk.robomath import Mat, transl, rotx, roty, rotz

try:
    from . import config
except ImportError:
    import config

RAD = math.pi / 180.0

# ---------------------------------------------------------------------------
# Mesh helpers
# ---------------------------------------------------------------------------

def box_tris(x0, x1, y0, y1, z0, z1):
    """Triangles (list of [x,y,z], 3 vertices per triangle) of an axis-aligned box."""
    v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
         [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    out = []
    for f in faces:
        out.extend([list(v[i]) for i in f])
    return out


def cylinder_tris(r, z0, z1, n=24, cx=0.0, cy=0.0):
    """Closed cylinder along Z."""
    out = []
    for i in range(n):
        a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        p0 = [cx + r * math.cos(a0), cy + r * math.sin(a0)]
        p1 = [cx + r * math.cos(a1), cy + r * math.sin(a1)]
        out += [[p0[0], p0[1], z0], [p1[0], p1[1], z0], [p1[0], p1[1], z1]]
        out += [[p0[0], p0[1], z0], [p1[0], p1[1], z1], [p0[0], p0[1], z1]]
        out += [[cx, cy, z0], [p1[0], p1[1], z0], [p0[0], p0[1], z0]]
        out += [[cx, cy, z1], [p0[0], p0[1], z1], [p1[0], p1[1], z1]]
    return out


def segment_tris(p0, p1, width, height, z0=0.05):
    """Thin box along the segment p0->p1 (2D points in the plate frame),
    from z = z0 to z0 + height: the visible 'burn mark' of one laser segment.
    It floats z0 = 0.05 mm above the surface so it never intersects the plate
    mesh (no artificial collision between the mark and its own plate)."""
    (x0, y0), (x1, y1) = p0, p1
    dx, dy = x1 - x0, y1 - y0
    L = math.hypot(dx, dy)
    if L < 1e-9:
        dx, dy, L = 1.0, 0.0, 1.0
    ux, uy = dx / L, dy / L
    nx, ny = -uy * width / 2, ux * width / 2
    # extend by half width at both ends so consecutive segments join cleanly
    ex, ey = ux * width / 2, uy * width / 2
    c = [(x0 - ex + nx, y0 - ey + ny), (x1 + ex + nx, y1 + ey + ny),
         (x1 + ex - nx, y1 + ey - ny), (x0 - ex - nx, y0 - ey - ny)]
    v = [[c[i][0], c[i][1], z0] for i in range(4)] + [[c[i][0], c[i][1], z0 + height] for i in range(4)]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    out = []
    for f in faces:
        out.extend([list(v[i]) for i in f])
    return out


def tris_mat(tris):
    return Mat(tris).tr()          # 3 x N matrix expected by RoboDK


# ---------------------------------------------------------------------------
# Poses
# ---------------------------------------------------------------------------

def base_pose(xyz_rz):
    x, y, z, rz = xyz_rz
    return transl(x, y, z) * rotz(rz * RAD)


def T_P_G():
    """Grasp frame (gripper TCP) expressed in the plate frame {P}.
    Tool Z points into the plate along +X_P (approach from the -X edge),
    tool X points along -Z_P, so the jaws close on the plate thickness."""
    return transl(-config.PLATE_LENGTH / 2 + config.GRIP_DEPTH, 0, -config.PLATE_THICKNESS / 2) * roty(90 * RAD)


def T_P_L(x, y, z=0.0):
    """Laser TCP (focal point) in {P} for text point (x, y); z > 0 = lifted.
    Tool Z points down onto the surface (rotation of 180 deg about X)."""
    return transl(x, y, z) * rotx(math.pi)


def plate_pose_at(xy, top_z):
    """Plate frame pose in world for a plate lying flat (plate X = world X)."""
    return transl(xy[0], xy[1], top_z)


def mark_plate_pose():
    x, y, z = config.MARK_PLATE_XYZ
    return transl(x, y, z)


def pose_xyz(pose):
    p = pose.Pos()
    return [round(p[0], 3), round(p[1], 3), round(p[2], 3)]


# ---------------------------------------------------------------------------
# Items
# ---------------------------------------------------------------------------

def item(RDK, name, itype=None, required=True):
    it = RDK.Item(name, itype) if itype is not None else RDK.Item(name)
    if required and not it.Valid():
        raise LookupError("Station item not found: %s" % name)
    return it


def tcp_world(robot, tool):
    """World pose of the TCP of *robot* with *tool* at the current joints."""
    base_abs = robot.Parent().PoseAbs()
    return base_abs * robot.SolveFK(robot.Joints()) * tool.PoseTool()


# ---------------------------------------------------------------------------
# Robot agent
# ---------------------------------------------------------------------------

class MotionError(RuntimeError):
    pass


class RobotAgent:
    """Wraps one robot: IK in world coordinates, limit checks, path tests and
    execution. Every move is first tested (collision + reachability along the
    whole path) and only executed if the test passes."""

    def __init__(self, RDK, robot, tool, world_frame, log, label):
        self.RDK, self.robot, self.tool, self.world = RDK, robot, tool, world_frame
        self.log, self.label = log, label
        robot.setPoseFrame(world_frame)
        robot.setPoseTool(tool)
        lo, hi, _ = robot.JointLimits()
        self.lo, self.hi = lo.list(), hi.list()
        self.base_abs = robot.Parent().PoseAbs()
        self.T_F_T = tool.PoseTool()
        self.min_margin = 1e9
        self.shoulder_rng, self.elbow_rng = config.IK_PREFERRED[label]

    # --- kinematics -------------------------------------------------------
    def ik(self, T_W_T, seed=None):
        """Joint solution for a world TCP pose, nearest to *seed*."""
        T_B_F = robomath.invH(self.base_abs) * T_W_T * robomath.invH(self.T_F_T)
        seed = seed if seed is not None else self.robot.Joints().list()
        sol = self.robot.SolveIK(T_B_F, seed)
        q = sol.list()
        if len(q) < 6:
            raise MotionError("%s: target not reachable (no IK solution) at %s" % (self.label, pose_xyz(T_W_T)))
        self._check_limits(q, T_W_T)
        return q

    def ik_pref(self, T_W_T, ref):
        """Joint solution chosen among ALL IK solutions: keep the preferred arm
        configuration (shoulder/elbow ranges from config = elbow-up family) and,
        among those, take the one closest to *ref* (usually the current joints).
        Used for joint moves, where RoboDK would otherwise accept any branch."""
        T_B_F = robomath.invH(self.base_abs) * T_W_T * robomath.invH(self.T_F_T)
        sols = self.robot.SolveIK_All(T_B_F)
        cands = []
        try:
            nrow, ncol = sols.size(0), sols.size(1)
        except Exception:
            nrow, ncol = 0, 0
        for c in range(ncol if nrow >= 6 else 0):
            q = [sols[i, c] for i in range(6)]
            sh_lo, sh_hi = self.shoulder_rng
            el_lo, el_hi = self.elbow_rng
            if not (sh_lo <= q[1] <= sh_hi and el_lo <= q[2] <= el_hi):
                continue
            if any(v < lo or v > hi for v, lo, hi in zip(q, self.lo, self.hi)):
                continue
            cands.append(q)
        if not cands:
            raise MotionError("%s: no IK solution in the preferred configuration at %s" % (self.label, pose_xyz(T_W_T)))
        q = min(cands, key=lambda q: sum((a - b) ** 2 for a, b in zip(q, ref)))
        self._check_limits(q, T_W_T)
        return q

    def _check_limits(self, q, T):
        for i, (v, lo, hi) in enumerate(zip(q, self.lo, self.hi)):
            if v < lo or v > hi:
                raise MotionError("%s: joint %d = %.1f outside limits [%.1f, %.1f]" % (self.label, i + 1, v, lo, hi))
            self.min_margin = min(self.min_margin, v - lo, hi - v)

    # --- moves --------------------------------------------------------------
    def move(self, kind, T_W_T, name, execute=True, seed=None, q_target=None):
        """kind = 'J' (joint move) or 'L' (linear move). Tests the path from
        the current joints, then executes. Returns target joints."""
        q0 = self.robot.Joints().list()
        if kind == "J" and q_target is not None:
            q1 = list(q_target)                 # explicit joint target (e.g. home)
            self._check_limits(q1, T_W_T)
        elif kind == "J":
            q1 = self.ik_pref(T_W_T, seed if seed is not None else q0)
        else:
            q1 = self.ik(T_W_T, seed if seed is not None else q0)
        # The path tests move the robot model: in RoboDK 6.1.1 MoveL_Test
        # leaves the robot at joints [0,0,0,0,0,0] (arm stretched out
        # horizontally). Rendering is switched off during the test and the
        # robot is restored to q0 before the view is redrawn, so this test
        # pose never appears on screen.
        self.RDK.Render(False)
        try:
            if kind == "L":
                jump = max(abs(a - b) for a, b in zip(q0, q1))
                if jump > config.MAX_JOINT_JUMP_LINEAR and self._dist(q0) > 1e-3:
                    # large joint change for a linear move -> possible flip; the
                    # MoveL_Test below decides whether the linear path is feasible
                    self.log.event(self.label, "warning", "large joint change %.1f deg on linear move %s" % (jump, name))
                res = self.robot.MoveL_Test(q0, T_W_T, config.MOVEL_TEST_STEP_MM)
            else:
                res = self.robot.MoveJ_Test(q0, q1, config.MOVEJ_TEST_STEP_DEG)
            self.robot.setJoints(q0)    # restore the real joints
        finally:
            self.RDK.Render(True)
        print("  %s Move%s %-14s test=%d q=%s" % (self.label, kind, name, res, [round(v, 1) for v in q1]), flush=True)
        if res != 0:
            meaning = {-1: "linear path not feasible (singularity/limits)", -2: "target unreachable"}.get(res, "collision detected along the path (%d pairs)" % res)
            raise MotionError("%s: Move%s to %s failed the path test: %s" % (self.label, kind, name, meaning))
        self.log.count(self.label, kind)
        if execute:
            # non-blocking start + polling: if RoboDK stops the robot (e.g. a
            # collision during execution) we report it instead of hanging
            if kind == "L":
                self.robot.MoveL(T_W_T, False)
            else:
                self.robot.MoveJ(q1, False)
            t0 = time.time()
            while self.robot.Busy():
                if self.RDK.Collisions() > 0:
                    self.robot.Stop()
                    raise MotionError("%s: collision detected while executing Move%s to %s" % (self.label, kind, name))
                if time.time() - t0 > config.MOVE_TIMEOUT_S:
                    self.robot.Stop()
                    raise MotionError("%s: Move%s to %s timed out" % (self.label, kind, name))
                time.sleep(0.01)
            qe = self.robot.Joints().list()
            pe = self.tcp().Pos()
            pt = T_W_T.Pos()
            if math.sqrt(sum((a - b) ** 2 for a, b in zip(pe, pt))) > 0.5:
                raise MotionError("%s: Move%s to %s stopped before the target (collision?) at joints %s"
                                  % (self.label, kind, name, [round(v, 1) for v in qe]))
        return q1

    def _dist(self, q):
        return sum(abs(v) for v in q)

    def tcp(self):
        return tcp_world(self.robot, self.tool)


# ---------------------------------------------------------------------------
# Log
# ---------------------------------------------------------------------------

class CycleLog:
    def __init__(self, RDK, verbose=True):
        self.RDK = RDK
        self.t0 = time.time()
        self.events = []
        self.counts = {}
        self.data = {}
        self.verbose = verbose

    def event(self, who, kind, msg):
        e = {"t_wall_s": round(time.time() - self.t0, 2), "who": who, "kind": kind, "msg": msg}
        self.events.append(e)
        if self.verbose:
            try:
                self.RDK.ShowMessage("[%s] %s" % (who, msg), False)
            except Exception:
                pass
        print("[%s] %s: %s" % (who, kind, msg))

    def count(self, who, kind):
        key = "%s_Move%s" % (who, kind)
        self.counts[key] = self.counts.get(key, 0) + 1

    def save(self, filename):
        os.makedirs(config.LOG_DIR, exist_ok=True)
        path = os.path.join(config.LOG_DIR, filename)
        with open(path, "w") as f:
            json.dump({"data": self.data, "move_counts": self.counts, "events": self.events}, f, indent=2, default=str)
        return path

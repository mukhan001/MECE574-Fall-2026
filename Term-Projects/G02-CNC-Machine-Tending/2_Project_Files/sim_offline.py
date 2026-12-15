"""Offline backend: runs the cell program without RoboDK.

* Virtual clock. Robot motion times come from the kinematic model of the FANUC
  M-20iD/25 (kin.py) with the same speed / acceleration settings as the RoboDK run:
  MoveJ = synchronised joint trapezoid, MoveL = Cartesian trapezoid.
* Every MoveL is followed with IK in small steps: a configuration flip, a joint limit
  or a jump on the way is an error (RoboDK would refuse such a MoveL too).
* Every motion is swept against the fixed geometry of layout.py (robot links, twin
  gripper and held parts as capsules), with the doors in their real state.
* The PLC safety monitor sees the robot geometry along every motion.

Used for the long scenario comparison (hundreds of parts in seconds), for the unit
tests and to check the robot programs before running them in RoboDK.
"""
import math

import numpy as np

import collision as CO
import config as C
import paths
import targets as TG

SPEEDS = {"fast": C.SPEED_LIN, "slow": C.SPEED_SLOW, "air": C.SPEED_AIR}
ROT_SPEED, ROT_ACCEL = 180.0, 720.0       # deg/s, deg/s2 for the orientation part of MoveL


def trapezoid(d, v, a):
    """Time to travel d with max speed v and acceleration a (rest to rest)."""
    d = abs(d)
    if d < 1e-9:
        return 0.0
    if d <= v * v / a:
        return 2.0 * math.sqrt(d / a)
    return d / v + v / a


def rot_angle(R0, R1):
    R = R0.T @ R1
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def slerp_R(R0, R1, s):
    """Rotation interpolation R0 -> R1 (axis-angle)."""
    R = R0.T @ R1
    ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
    if ang < 1e-9:
        return R0.copy()
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang))
    a = ang * s
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    return R0 @ (np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K)


_TABLE = []
_LIN_CACHE = {}       # MoveL paths (start joints, target, speed) -> (path, duration)
_SEG_CACHE = {}       # swept segments -> worst clearance (same for every run)
_ZONE_CACHE = {}      # swept segments -> machine zones along the path


def shared_table():
    """The offline joint table is the same for every run: build it once per process."""
    if not _TABLE:
        _TABLE.append(TG.JointTable(TG.offline_solver()))
    return _TABLE[0]


class MotionError(RuntimeError):
    pass


class CollisionError(RuntimeError):
    pass


class OfflineBackend:
    name = "offline"

    def __init__(self, check_collisions=True, strict=True):
        self.t = 0.0
        self.jt = shared_table()
        self.J = self.jt.J
        self.planner = paths.shared_planner(self.J["home"])
        self.vias = 0
        self.joints = list(self.J["home"])
        self.target_name = "home"
        self.tool = "A"
        self.held = {"A": None, "B": None}
        self.door_open = {"Lathe": False, "VMC": False}
        self.check = check_collisions
        self.strict = strict
        self.plc = None
        self.scan_cb = None
        self.moves = 0
        self.move_time = 0.0
        self.segments = {}            # (from, to, kind, tool, held, doors) -> clearance info
        self.violations = []
        self.min_clear = math.inf
        self.min_clear_where = None
        self.part_where = {}

    # ------------------------------------------------------------ wiring
    def attach_plc(self, plc, scan):
        self.plc, self.scan_cb = plc, scan

    def now(self):
        return self.t

    def reset(self, parts):
        self.held = {"A": None, "B": None}
        self.door_open = {"Lathe": False, "VMC": False}
        for p in parts:
            self.part_where[p.id] = "infeed"

    def _advance(self, dt):
        self.t += dt
        if self.scan_cb:
            self.scan_cb(self.t)

    # ------------------------------------------------------------ cosmetics (no-ops offline)
    def message(self, text):
        pass

    def light(self, label, state):
        pass

    def animate(self, t, plc):
        pass

    def air(self, on):
        pass

    def set_part_state(self, part):
        pass

    def robot_inside(self):
        return None                    # checked along every motion instead (see _sweep)

    # ------------------------------------------------------------ parts
    def attach(self, part, tool):
        assert self.held[tool] is None, f"gripper {tool} already holds a part"
        self.held[tool] = part
        self.part_where[part.id] = f"gripper {tool}"

    def detach(self, part, where, k=None):
        for tool in ("A", "B"):
            if self.held[tool] is part:
                self.held[tool] = None
                self.part_where[part.id] = where
                return
        raise AssertionError(f"{part.name} is not held")

    def beam_detect(self, part):
        if self.held["B"] is not part:
            return False
        P = TG.held_part(TG.world_tcp(self.joints, "B"))
        return TG.beam_hit(P)

    # ------------------------------------------------------------ waits / doors
    def wait(self, dt):
        self._advance(dt)

    def wait_until(self, pred, label=""):
        if self.scan_cb:
            self.scan_cb(self.t)
        while not pred():
            t_next = self.plc.next_event()
            if t_next is None:
                raise RuntimeError(f"deadlock: waiting for {label} but nothing is running")
            self.t = max(self.t, t_next)
            self.scan_cb(self.t)

    def door(self, label, is_open):
        self._advance(C.DOOR_TIME)
        self.door_open[label] = is_open

    # ------------------------------------------------------------ motion
    def set_tool(self, tool):
        self.tool = tool

    def _held(self):
        return (self.held["A"] is not None, self.held["B"] is not None)

    def _doors(self):
        return (self.door_open["Lathe"], self.door_open["VMC"])

    def move_j(self, name):
        """Joint move to a table target; the planner adds tucked via points if the
        straight joint move is not clear (paths.py)."""
        target = self.J[name]
        vias = self.planner.route(self.joints, target, self._held(), self._doors())
        for k, v in enumerate(vias):
            self._joint_move(v, f"{name} (via {k + 1})")
        self._joint_move(target, name)
        self.vias += len(vias)

    def _joint_move(self, target, name):
        q0, q1 = np.array(self.joints), np.array(target)
        dur = max(trapezoid(d, C.SPEED_JOINT, C.ACCEL_JOINT) for d in np.abs(q1 - q0))
        self._sweep(CO.joint_path(q0, q1, C.PLAN_STEP_DEG), name, "J")
        self._finish_move(target, name, dur)

    def move_l(self, name, speed="fast"):
        target = self.J[name]
        T_name, tool = self.jt.pose[name]
        if tool != self.tool:
            raise MotionError(f"MoveL to '{name}' (a gripper {tool} target) with gripper "
                              f"{self.tool} active - set_tool() missing")
        key = (tuple(round(v, 6) for v in self.joints), name, speed)
        if key not in _LIN_CACHE:
            _LIN_CACHE[key] = self._plan_l(name, target, tool, speed)
        path, dur = _LIN_CACHE[key]
        self._sweep(path, name, "L")
        self._finish_move(target, name, dur)

    def _plan_l(self, name, target, tool, speed):
        """Cartesian path of a MoveL followed with IK in small steps (cached per segment)."""
        T0 = TG.world_tcp(self.joints, tool)
        T1 = TG.world_tcp(target, tool)
        dist = float(np.linalg.norm(T1[:3, 3] - T0[:3, 3]))
        ang = rot_angle(T0[:3, :3], T1[:3, :3])
        dur = max(trapezoid(dist, SPEEDS[speed], C.ACCEL_LIN), trapezoid(ang, ROT_SPEED, ROT_ACCEL))
        n = max(2, int(max(dist / 10.0, ang / 2.0)) + 1)
        solve = TG.offline_solver(margin=0.0)
        path, prev = [], list(self.joints)
        for s in np.linspace(0.0, 1.0, n):
            T = np.eye(4)
            T[:3, :3] = slerp_R(T0[:3, :3], T1[:3, :3], s)
            T[:3, 3] = T0[:3, 3] + s * (T1[:3, 3] - T0[:3, 3])
            j = solve(T, tool, prev)
            if j is None:
                raise MotionError(f"MoveL to '{name}': no IK solution at {s:.0%} of the path")
            if max(abs(a - b) for a, b in zip(j, prev)) > 15.0:
                raise MotionError(f"MoveL to '{name}': configuration jump at {s:.0%} of the path "
                                  f"({[round(v) for v in prev]} -> {[round(v) for v in j]})")
            path.append(j)
            prev = j
        if max(abs(a - b) for a, b in zip(prev, target)) > 1.0:
            raise MotionError(f"MoveL to '{name}' ends in another configuration than the target "
                              f"({[round(v, 1) for v in prev]} vs {[round(v, 1) for v in target]})")
        return path, dur

    def _finish_move(self, target, name, dur):
        self.moves += 1
        self.move_time += dur
        self.joints = list(target)
        self.target_name = name
        self._advance(dur)

    # ------------------------------------------------------------ collision + safety sweep
    def _sweep(self, path, name, kind):
        held, doors = self._held(), self._doors()
        key = (self.target_name, name, kind, self.tool, held, doors)
        # PLC safety monitor along the motion (door / running state is fixed during a move);
        # the geometry along a segment is always the same, so it is computed once
        if self.plc is not None:
            if key not in _ZONE_CACHE:
                _ZONE_CACHE[key] = [TG.inside_machines(j, held)
                                    for j in path[:: max(1, len(path) // 24)] + [path[-1]]]
            for inside in _ZONE_CACHE[key]:
                self.plc.safety_monitor(self.t, inside)
        if not self.check:
            return
        if key in self.segments:
            return
        if key not in _SEG_CACHE:
            _SEG_CACHE[key] = CO.path_check(path, held, doors, min_clear=-np.inf)[1]
        worst = _SEG_CACHE[key]
        self.segments[key] = worst
        if worst[0] < self.min_clear:
            self.min_clear = worst[0]
            self.min_clear_where = (self.target_name, name, worst[1], worst[2])
        if worst[0] < 0.0:
            v = dict(t=round(self.t, 2), move=f"{self.target_name} -> {name}", kind=kind,
                     link=worst[1], obstacle=worst[2], penetration_mm=round(-worst[0], 1))
            self.violations.append(v)
            if self.strict:
                raise CollisionError(f"collision on move {v['move']}: {v['link']} hits "
                                     f"{v['obstacle']} by {v['penetration_mm']} mm")

    # ------------------------------------------------------------ report
    def report(self):
        clear = sorted(((v[0], k[0], k[1], v[1], v[2]) for k, v in self.segments.items()))[:8]
        return dict(
            moves=self.moves, via_moves=self.vias, robot_motion_time_s=round(self.move_time, 1),
            segments_checked=len(self.segments),
            collision_violations=self.violations,
            min_clearance_mm=None if self.min_clear == math.inf else round(self.min_clear, 1),
            min_clearance_at=self.min_clear_where,
            tightest_segments=[dict(clearance_mm=round(c, 1), move=f"{a} -> {b}", link=l, obstacle=o)
                               for c, a, b, l, o in clear],
        )

"""Robot targets of the cell: part poses at every station, gripper TCPs and the joint
table used by the robot programs.

All poses are 4x4 numpy matrices in the world frame. A part pose has its origin at the
centre of the part's free (bottom) end and its z axis along the part. Both grippers
hold the part axially: the TCP sits on the part axis, 30 mm inside the gripped end,
with the TCP z axis pointing along the part towards its free end.

The joint table is built by `JointTable(solver)`. The solver turns (world pose, tool,
seed joints) into joints: offline it is kin.ik, in RoboDK it is the robot's own IK
(cell_robodk.py), seeded with the offline answer so both pick the same configuration.
"""
import math

import numpy as np

import config as C
import kin
from kin import inv, rotx, roty, rotz, transl

DEG = math.pi / 180.0


# ------------------------------------------------------------------ frames
def robot_base():
    """World pose of the robot's kinematic base (J2 height, FANUC convention)."""
    return transl(0, 0, C.PEDESTAL_TOP + C.ROBOT_J2_HEIGHT) @ rotz(C.ROBOT_RZ * DEG)


def tcp(tool):
    """Flange -> TCP of gripper 'A' or 'B'."""
    a = C.V_ANGLE * DEG * (1 if tool == "A" else -1)
    return transl(0, 0, C.BRACKET_APEX) @ roty(a) @ transl(0, 0, C.GRIP_LEN)


def grasp(P, roll=0.0):
    """TCP pose that holds the part with pose P (roll = free rotation about the part axis)."""
    return P @ transl(0, 0, C.GRASP_Z) @ rotx(math.pi) @ rotz(roll * DEG)


def held_part(T_tcp):
    """Part pose for a part held by a gripper whose TCP is at T_tcp."""
    return T_tcp @ inv(transl(0, 0, C.GRASP_Z) @ rotx(math.pi))


def back(T, d):
    """Move a TCP pose back along its own approach axis by d mm."""
    return T @ transl(0, 0, -d)


def shifted(T, dx=0.0, dy=0.0, dz=0.0):
    """Same orientation, translated in world coordinates."""
    return transl(dx, dy, dz) @ T


# ------------------------------------------------------------------ part poses at the stations
def _grid_xy(cx, cy, k):
    row, col = divmod(k, C.GRID_COLS)
    return (cx + (col - (C.GRID_COLS - 1) / 2) * C.GRID_PITCH,
            cy + ((C.GRID_ROWS - 1) / 2 - row) * C.GRID_PITCH)   # row 0 is the back row


def infeed_part(k):
    x, y = _grid_xy(*C.INFEED_XY, k)
    return transl(x, y, C.PLATE_Z)


def outfeed_part(k):
    x, y = _grid_xy(*C.OUTFEED_XY, k)
    return transl(x, y, C.PLATE_Z)


def tray_part(s):
    return transl(C.TRAY_XY[0] + (s - (C.TRAY_SLOTS - 1) / 2) * C.TRAY_PITCH, C.TRAY_XY[1], C.PLATE_Z)


def chuck_part():
    """Part clamped in the lathe chuck: axis along +y, free end 40 mm inside the jaws."""
    return transl(C.X_CHUCK, C.Y_PART_BOTTOM, C.Z_SPINDLE) @ rotx(-math.pi / 2)


def vise_part():
    return transl(C.X_VISE, C.Y_VISE, C.Z_VISE_SEAT)


def inspect_part():
    """Part standing in the horizontal laser curtain, which crosses it 25 mm above its free end."""
    mx, my = C.INSP_XY
    return transl(mx, my, C.Z_BEAM - C.BEAM_CUT_Z)


def reject_part(k):
    """Resting pose of the k-th part in the reject bin: lying along x, side by side across y
    (centre row first, 60 mm pitch, 5 per layer), so a few scrap parts stay apart and visible."""
    i, layer = (2, 1, 3, 0, 4)[k % 5], k // 5
    x = C.REJECT_XY[0] - C.PART_L / 2
    y = C.REJECT_XY[1] + (i - 2) * 60.0
    z = 15 + C.PART_D_RAW / 2 + layer * C.PART_D_RAW
    return transl(x, y, z) @ roty(math.pi / 2)


# ------------------------------------------------------------------ offline solver
def offline_solver(margin=2.0):
    B = robot_base()
    Bi = inv(B)

    def solve(T_world, tool, seed):
        return kin.ik(Bi @ T_world @ inv(tcp(tool)), seed, margin)
    return solve


def world_tcp(joints, tool):
    """Offline FK: world TCP pose for joints."""
    return robot_base() @ kin.fk(joints) @ tcp(tool)


def flip_j6(j):
    """Same flange position, J6 turned by 180 deg: swaps gripper A <-> B."""
    out = list(j)
    a, b = out[5] + 180.0, out[5] - 180.0
    ok = [v for v in (a, b) if kin.LOWER[5] + 2 <= v <= kin.UPPER[5] - 2]
    if not ok:
        raise ValueError(f"J6 flip out of range from J6 = {j[5]:.1f}")
    out[5] = min(ok, key=abs)
    return out


# ------------------------------------------------------------------ comfort seeds
def seed_towards(x, y, j2=20.0, j3=0.0, j5=-60.0):
    """A natural elbow-up seed facing world point (x, y)."""
    B = robot_base()
    p = inv(B) @ np.array([x, y, 0.0, 1.0])
    j1 = math.degrees(math.atan2(p[1], p[0]))
    return [j1, j2, j3, 0.0, j5, 0.0]


def _cost(j, seed):
    w = np.array([1.0, 1.0, 1.0, 0.6, 1.0, 0.3])
    c = float(np.sum(w * (np.array(j) - np.array(seed)) ** 2))
    if abs(j[4]) < 15:                      # keep away from the wrist singularity
        c += 4000.0 * (15 - abs(j[4]))
    r = kin.wrist_reach_ratio(j)
    if r > 0.88:                            # keep away from the stretched-arm singularity
        c += 1e5 * (r - 0.88)
    return c


def clearance_penalty(held, doors=(False, False)):
    """Roll choice: prefer configurations that keep STATION_CLEARANCE from the cell."""
    import collision

    def pen(r, j):
        c = collision.clearance(j, held, doors)[0]
        return 0.0 if c >= C.STATION_CLEARANCE else 2e4 * (C.STATION_CLEARANCE - c)
    return pen


def _sum(*fs):
    fs = [f for f in fs if f is not None]
    return lambda r, j: sum(f(r, j) for f in fs)


def best_roll(solve, P, tool, seed, rolls=range(-180, 180, 15), extra=None):
    """Free rotation about the part axis: pick the roll with the most comfortable joints.
    Returns (roll, joints)."""
    best = None
    for r in rolls:
        j = solve(grasp(P, r), tool, seed)
        if j is None:
            continue
        c = _cost(j, seed) + (extra(r, j) if extra else 0.0)
        if best is None or c < best[0]:
            best = (c, r, j)
    if best is None:
        raise RuntimeError(f"no IK solution for any roll (tool {tool}, part at {P[:3, 3].round(0)})")
    return best[1], best[2]


# ------------------------------------------------------------------ joint table
class JointTable:
    """Every joint target of the cell, solved once at start-up.

    Naming: <station>_<what>_<tool>, e.g. 'infeed3_app_A', 'lathe_grasp_B'.
    The robot programs only use names from this table, so a bad target is found here,
    before the robot moves.
    """

    def __init__(self, solver):
        self.solve = solver
        self.J = {}
        self.pose = {}       # name -> (world TCP pose, tool) for MoveL / reporting
        self._build()

    # -------------------------------------------------------------- helpers
    def _put(self, name, T, tool, seed):
        j = self.solve(T, tool, seed)
        if j is None:
            raise RuntimeError(f"target '{name}' is not reachable (tool {tool}, "
                               f"xyz = {np.round(T[:3, 3], 1).tolist()})")
        self.J[name] = [float(v) for v in j]
        self.pose[name] = (T, tool)
        return self.J[name]

    def _put_joints(self, name, j, tool):
        self.J[name] = [float(v) for v in j]
        self.pose[name] = (world_tcp(j, tool), tool)
        return self.J[name]

    def _down_station(self, prefix, P, tool, seed, z_app=C.APPROACH_DZ):
        """Vertical pick / place: grasp pose and an approach pose straight above it.
        The gripper doing the job holds a part there (worst case for the clearance)."""
        held = (tool == "A", tool == "B")
        roll, j = best_roll(self.solve, P, tool, seed, extra=clearance_penalty(held))
        T = grasp(P, roll)
        self._put(f"{prefix}_grip_{tool}", T, tool, j)
        self._put(f"{prefix}_app_{tool}", shifted(T, dz=z_app), tool, j)

    # -------------------------------------------------------------- build
    def _build(self):
        # home: gripper A down above the operator side
        hx, hy, hz = C.HOME_XYZ
        Phome = transl(hx, hy, hz - C.GRASP_Z)                 # a "virtual part" under gripper A
        _, jh = best_roll(self.solve, Phome, "A", seed_towards(hx, hy))
        self._put_joints("home", jh, "A")

        # infeed / outfeed grids (gripper A), rework tray (A picks, B places), reject (B)
        for k in range(C.GRID_ROWS * C.GRID_COLS):
            P = infeed_part(k)
            self._down_station(f"infeed{k}", P, "A", seed_towards(*P[:2, 3]))
            P = outfeed_part(k)
            self._down_station(f"outfeed{k}", P, "A", seed_towards(*P[:2, 3]))
        for s in range(C.TRAY_SLOTS):
            P = tray_part(s)
            self._down_station(f"tray{s}", P, "A", seed_towards(*P[:2, 3]))
            self._down_station(f"tray{s}", P, "B", seed_towards(*P[:2, 3]))
        # reject: B releases the part 150 mm above the bin rim, it drops in
        Pdrop = transl(C.REJECT_XY[0], C.REJECT_XY[1], C.REJECT_SIZE[2] + 150.0)
        self._down_station("reject", Pdrop, "B", seed_towards(*C.REJECT_XY), z_app=150.0)

        self._build_lathe()
        self._build_vmc()
        self._build_inspection()

    def _build_lathe(self):
        """Lathe swap: B unloads (pointing -y into the chuck), J6 +-180, A loads.
        Only gripper B is solved; every A target is the same flange pose with J6 flipped."""
        P = chuck_part()
        seed = seed_towards(C.X_CHUCK, 0.0, j2=10.0, j3=0.0, j5=-45.0)

        def extra(r, j):
            # J6 must be able to turn 180 deg for the swap, and the idle gripper A
            # (same joints, other TCP) must not point down into the lathe bed
            if not _flip_ok(j):
                return 1e9
            return 1e6 if _dir_z(j, "A") < -0.3 else 0.0

        roll, jg = best_roll(self.solve, P, "B", seed,
                             extra=_sum(extra, clearance_penalty((True, True), (True, False))))
        Tg = grasp(P, roll)
        self._put("lathe_grip_B", Tg, "B", jg)
        Tin = back(Tg, C.LATHE_PULL)
        jin = self._put("lathe_in_B", Tin, "B", jg)
        # outside the door: same orientation, TCP pulled out along +x
        out_x = -C.MACHINE_FRONT + 440.0
        Tout = shifted(Tin, dx=out_x - Tin[0, 3])
        jout = self._put("lathe_out_B", Tout, "B", jin)
        for n in ("grip", "in", "out"):
            self._put_joints(f"lathe_{n}_A", flip_j6(self.J[f"lathe_{n}_B"]), "A")

    def _build_vmc(self):
        """VMC swap: A unloads the finished part (pointing down), J6 +-180, B loads."""
        P = vise_part()
        seed = seed_towards(C.X_VISE, C.Y_VISE, j2=10.0, j3=0.0, j5=-60.0)

        def extra(r, j):
            if not _flip_ok(j):
                return 1e9
            # the idle gripper B (holding the next part) should not reach towards the
            # spindle head at the back of the machine
            Tb = world_tcp(j, "B")
            return 0.0 if Tb[0, 3] < C.X_VISE + 100 else 1500.0

        roll, jg = best_roll(self.solve, P, "A", seed,
                             extra=_sum(extra, clearance_penalty((True, True), (False, True))))
        Tg = grasp(P, roll)
        self._put("vmc_grip_A", Tg, "A", jg)
        jab = self._put("vmc_above_A", shifted(Tg, dz=C.VMC_ABOVE), "A", jg)
        Tab = self.pose["vmc_above_A"][0]
        out_x = C.MACHINE_FRONT - 440.0
        self._put("vmc_out_A", shifted(Tab, dx=out_x - Tab[0, 3]), "A", jab)
        for n in ("grip", "above", "out"):
            self._put_joints(f"vmc_{n}_B", flip_j6(self.J[f"vmc_{n}_A"]), "B")

    def _build_inspection(self):
        """B holds the turned part vertically: lowered through the air jet into the
        horizontal light curtain, readings at 0 / 60 / 120 deg about the part axis
        (pure rotations about the TCP, so the part stays in the beam), lifted out."""
        P = inspect_part()
        mx, my = C.INSP_XY
        seed = seed_towards(mx, my)
        held = (False, True)
        clear = clearance_penalty(held)

        def extra(r, j):
            # all 3 measuring angles reachable from one another, all with clearance,
            # and the approach above the beam too
            pen, prev = clear(r, j), j
            for ang in C.INSPECT_ANGLES[1:]:
                jj = self.solve(grasp(P, r + ang), "B", prev)
                if jj is None or max(abs(a - b) for a, b in zip(jj, prev)) > 120:
                    return 1e9
                pen += 0.5 * _cost(jj, prev) + clear(r, jj)
                prev = jj
            ja = self.solve(shifted(grasp(P, r), dz=C.INSP_LIFT), "B", j)
            return 1e9 if ja is None else pen + clear(r, ja)

        roll, j0 = best_roll(self.solve, P, "B", seed, rolls=range(-180, 180, 10), extra=extra)
        self.inspect_roll = roll
        self._put("insp_app_B", shifted(grasp(P, roll), dz=C.INSP_LIFT), "B", j0)
        prev = j0
        for k, ang in enumerate(C.INSPECT_ANGLES):
            prev = self._put(f"insp_meas{k}_B", grasp(P, roll + ang), "B", prev)
        self._put("insp_lift_B", shifted(grasp(P, roll + C.INSPECT_ANGLES[-1]), dz=C.INSP_LIFT),
                  "B", prev)

    # -------------------------------------------------------------- report
    def report(self):
        rows = []
        for name, j in self.J.items():
            rows.append((name, j, kin.wrist_reach_ratio(j)))
        return rows


def _flip_ok(j):
    try:
        flip_j6(j)
        return True
    except ValueError:
        return False


def _dir_z(j, tool):
    """Vertical component of a gripper's pointing direction (its TCP z axis) at joints j."""
    return float(world_tcp(j, tool)[2, 2])


# ------------------------------------------------------------------ robot geometry (collision / zones)
# radii of the capsules that wrap the robot links, the twin gripper and held parts (mm)
R_UPPER, R_ELBOW, R_FORE, R_WRIST = 115.0, 110.0, 85.0, 80.0
R_BRACKET, R_HOUSING, R_FINGERS, R_PART = 60.0, 65.0, 50.0, C.PART_D_RAW / 2


def capsules(joints, held=(False, False), base=None):
    """Capsules (p0, p1, radius, label) in world coordinates for the robot at `joints`.
    held = (gripper A holds a part, gripper B holds a part)."""
    B = robot_base() if base is None else base
    f = [B @ F for F in kin.fk_frames(joints)]
    p = [F[:3, 3] for F in f]
    flange = f[-1]
    apex = (flange @ transl(0, 0, C.BRACKET_APEX))[:3, 3]
    caps = [(p[0], p[1], R_UPPER, "upper arm"), (p[1], p[2], R_ELBOW, "elbow"),
            (p[2], p[3], R_FORE, "forearm"), (p[3], p[4], R_WRIST, "wrist"),
            (p[4], apex, R_BRACKET, "bracket")]
    for k, tool in enumerate(("A", "B")):
        T = flange @ tcp(tool)
        d = T[:3, 2]                                   # gripper axis
        tip = T[:3, 3] + C.TCP_FROM_TIP * d
        body_end = apex + C.GRIPPER_BODY * d
        caps.append((apex, body_end, R_HOUSING, f"gripper {tool}"))
        caps.append((body_end, tip, R_FINGERS, f"fingers {tool}"))
        if held[k]:
            # capsule ends inset by the radius: the round caps then stay inside the
            # part's flat end faces instead of poking 25 mm beyond them
            caps.append((T[:3, 3] - (C.PART_L - C.GRASP_Z - R_PART) * d,
                         T[:3, 3] + (C.GRASP_Z - R_PART) * d, R_PART, f"part in {tool}"))
    return caps


def capsule_points(caps, step=20.0):
    """Sample points along every capsule: (N, 3) points, (N,) radii, (N,) capsule index."""
    pts, rad, idx = [], [], []
    for i, (a, b, r, _) in enumerate(caps):
        n = max(2, int(np.linalg.norm(b - a) / step) + 1)
        s = np.arange(n) / (n - 1)
        pts.append(a + s[:, None] * (b - a))
        rad.append(np.full(n, r))
        idx.append(np.full(n, i))
    return np.concatenate(pts), np.concatenate(rad), np.concatenate(idx)


def inside_machines(joints, held=(False, False), base=None):
    """Which machines contain any point of the robot / gripper / held parts?"""
    import layout
    pts, rad, _ = capsule_points(capsules(joints, held, base), step=40.0)
    out = {}
    for label in ("Lathe", "VMC"):
        x0, y0, z0, x1, y1, z1 = layout.machine_zone(label)
        if label == "Lathe":
            hit = (pts[:, 0] - rad < x1)
        else:
            hit = (pts[:, 0] + rad > x0)
        hit &= (pts[:, 1] > y0) & (pts[:, 1] < y1) & (pts[:, 2] < z1)
        out[label] = bool(np.any(hit))
    return out


def beam_hit(part_pose):
    """Geometric laser-curtain test for a part pose: does the part cross the horizontal
    light curtain with its whole diameter inside the scan field? (used offline, and in
    RoboDK as a cross-check of the collision signal)"""
    mx, my = C.INSP_XY
    sx, sy, _ = C.BEAM_SIZE
    o = part_pose[:3, 3]
    d = part_pose[:3, 2]
    if abs(d[2]) < 1e-6:
        return False
    s = (C.Z_BEAM - o[2]) / d[2]                       # where the part axis meets the beam plane
    if not (0.0 <= s <= C.PART_L):
        return False
    x, y = o[0] + s * d[0], o[1] + s * d[1]
    r = C.PART_D / 2
    return abs(x - mx) + r <= sx / 2 and abs(y - my) + r <= sy / 2

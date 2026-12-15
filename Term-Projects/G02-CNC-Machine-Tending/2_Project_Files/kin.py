"""Offline kinematics of the FANUC M-20iD/25 (no RoboDK needed).

The dimensions and joint limits were read from the RoboDK robot file
(robot_models/Fanuc-M-20iD-25.robot) and the joint conventions were fitted to an
IK solution returned by RoboDK itself (tests/test_kin.py keeps that check).

FANUC conventions reproduced here:
  * the kinematic base frame is at the height of the J2 axis (425 mm above the feet)
  * J2 = 0: upper arm vertical, +J2 leans forward
  * J3 is measured from the horizontal (J2/J3 coupling), +J3 lifts the forearm
  * spherical wrist J4/J5/J6, flange 90 mm after the wrist centre

RoboDK always has the final word at run time (cell_robodk.py solves every target with
RoboDK's own IK, seeded with the solution from this file); this module lets the offline
simulation, the layout check and the unit tests run without RoboDK.
"""
import math

import numpy as np

A1, A2, A3, D4, D6 = 75.0, 840.0, 215.0, 890.0, 90.0
J2_HEIGHT = 425.0                      # feet -> J2 axis
SIGNS = (1, 1, -1, -1, -1, -1)         # model angle = sign * FANUC joint angle
# joint limits [deg] from the robot file (the tighter of the two tables)
LOWER = np.array([-170.0, -90.0, -95.0, -190.0, -140.0, -270.0])
UPPER = np.array([170.0, 160.0, 180.0, 190.0, 140.0, 270.0])
REACH_WRIST = A2 + math.hypot(A3, D4)   # J2 -> wrist centre, fully stretched (1755.6 mm)


# ------------------------------------------------------------------ 4x4 helpers
def rotx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def roty(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def transl(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def inv(T):
    R, p = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ p
    return out


FLANGE_FIX = roty(math.pi / 2) @ rotz(math.pi)   # wrist frame -> FANUC flange frame


# ------------------------------------------------------------------ forward kinematics
def _q(j):
    return [math.radians(v) * s for v, s in zip(j, SIGNS)]


def fk_frames(j):
    """Frames in the robot base (J2-height) frame:
    [J2 axis, elbow (J3 axis), forearm start (after the 215 mm offset), wrist centre, flange]."""
    q = _q(j)
    T = rotz(q[0]) @ transl(A1, 0, 0)
    j2 = T
    T = T @ roty(q[1]) @ transl(0, 0, A2)
    elbow = T
    T = T @ roty(q[2] - q[1]) @ transl(0, 0, A3)    # coupled J3: forearm pitch = -J3
    fore = T
    T = T @ rotx(q[3]) @ transl(D4, 0, 0)
    wrist = T
    T = T @ roty(q[4]) @ rotx(q[5]) @ transl(D6, 0, 0)
    flange = T @ FLANGE_FIX
    return [j2, elbow, fore, wrist, flange]


def fk(j):
    """Flange pose in the robot base frame."""
    return fk_frames(j)[-1]


# ------------------------------------------------------------------ inverse kinematics
def _wrap_near(a, ref):
    """a + k*360 closest to ref."""
    return a + 360.0 * round((ref - a) / 360.0)


def ik_all(T):
    """All analytic solutions (deg) for a flange pose T in the robot base frame.
    Joint limits are NOT applied here."""
    T = np.asarray(T, dtype=float)
    p = T[:3, 3] - D6 * T[:3, 2]                 # wrist centre (flange z = approach)
    sols = []
    phi = math.atan2(A3, D4)
    L3 = math.hypot(A3, D4)
    for front in (True, False):
        q1 = math.atan2(p[1], p[0]) + (0.0 if front else math.pi)
        r = math.hypot(p[0], p[1]) * (1 if front else -1) - A1
        h = p[2]
        d = math.hypot(r, h)
        if d > A2 + L3 or d < abs(A2 - L3) or d < 1e-6:
            continue
        # elbow E on circle |E| = A2 with |W - E| = L3
        base = math.atan2(r, h)                  # angle of W measured from vertical
        cosg = (A2 * A2 + d * d - L3 * L3) / (2 * A2 * d)
        g = math.acos(max(-1.0, min(1.0, cosg)))
        for q2 in (base - g, base + g):
            E = np.array([A2 * math.sin(q2), A2 * math.cos(q2)])
            wv = np.array([r, h]) - E
            pitch = math.atan2(wv[1], wv[0]) - phi          # forearm angle above horizontal
            j1 = math.degrees(q1)
            j2 = math.degrees(q2)
            j3 = math.degrees(pitch)
            q = [math.radians(j1), q2, -pitch]
            R03 = (rotz(q[0]) @ roty(q[1]) @ roty(q[2] - q[1]))[:3, :3]
            M = R03.T @ T[:3, :3] @ FLANGE_FIX[:3, :3].T   # = rx(q4) ry(q5) rx(q6)
            c5 = max(-1.0, min(1.0, M[0, 0]))
            for sgn in (1, -1):
                q5 = sgn * math.acos(c5)
                if abs(math.sin(q5)) < 1e-9:     # wrist singularity: put everything on J6
                    q4 = 0.0
                    q6 = math.atan2(M[2, 1], M[1, 1])
                else:
                    s5 = math.sin(q5)
                    q4 = math.atan2(M[1, 0] / s5, -M[2, 0] / s5)
                    q6 = math.atan2(M[0, 1] / s5, M[0, 2] / s5)
                j = [j1, j2, j3, -math.degrees(q4), -math.degrees(q5), -math.degrees(q6)]
                sols.append(j)
    return sols


def within_limits(j, margin=0.0):
    j = np.asarray(j)
    return bool(np.all(j >= LOWER + margin) and np.all(j <= UPPER - margin))


def ik(T, seed, margin=0.0):
    """Solution inside the joint limits closest to `seed` (deg), or None.
    Every joint is also tried +-360 deg (J6 has a +-270 deg range), so the
    solution is continuous with the seed."""
    # Limits and the weighted distance are both per joint, so the best +-360 offset can be
    # chosen joint by joint (same answer as trying all 3^6 combinations, 100x faster).
    best = None
    for j in ik_all(T):
        c, d = [], 0.0
        for k in range(6):
            lo, hi = LOWER[k] + margin, UPPER[k] - margin
            opts = [j[k] + off for off in (0.0, -360.0, 360.0) if lo <= j[k] + off <= hi]
            if not opts:
                break
            v = min(opts, key=lambda a: abs(a - seed[k]))
            c.append(v)
            d += _W[k] * (v - seed[k]) ** 2
        else:
            if best is None or d < best[0]:
                best = (d, c)
    return None if best is None else best[1]


_W = (1.0, 1.0, 1.0, 0.8, 1.0, 0.5)


def pose_error(A, B):
    """(position error mm, rotation error deg) between two 4x4 poses."""
    dp = float(np.linalg.norm(A[:3, 3] - B[:3, 3]))
    R = A[:3, :3].T @ B[:3, :3]
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
    return dp, ang


def wrist_reach_ratio(j):
    """|J2 -> wrist centre| / max: close to 1.0 means the arm is nearly stretched."""
    f = fk_frames(j)
    return float(np.linalg.norm(f[3][:3, 3] - f[0][:3, 3]) / REACH_WRIST)

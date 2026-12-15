"""Offline geometry checks shared by the joint table, the path planner and the offline
backend.

The robot links, the twin gripper and held parts are capsules (targets.capsules); the
cell is the list of 'obstacle' boxes from layout.py, with each door in its real
position. Clearance = smallest distance between any capsule and any box (negative =
penetration).
"""
import numpy as np

import layout
import targets as TG

_OBS = {}


def obstacles(doors=(False, False)):
    """(lo corners, hi corners, names) of the obstacle boxes; doors = (lathe open, VMC open)."""
    key = (bool(doors[0]), bool(doors[1]))
    if key not in _OBS:
        boxes, names = layout.obstacle_boxes({"Lathe": key[0], "VMC": key[1]})
        arr = np.array(boxes, dtype=float)
        _OBS[key] = (arr[:, :3], arr[:, 3:], names)
    return _OBS[key]


def clearance(joints, held=(False, False), doors=(False, False), step=20.0):
    """(clearance mm, robot link, obstacle) for one robot configuration."""
    caps = TG.capsules(joints, held)
    pts, rad, idx = TG.capsule_points(caps, step)
    lo, hi, names = obstacles(doors)
    d = np.maximum(np.maximum(lo[None, :, :] - pts[:, None, :], 0.0), pts[:, None, :] - hi[None, :, :])
    dist = np.sqrt(np.einsum("ijk,ijk->ij", d, d)) - rad[:, None]
    k = np.unravel_index(np.argmin(dist), dist.shape)
    return float(dist[k]), caps[idx[k[0]]][3], names[k[1]]


def joint_path(q0, q1, step_deg=2.0):
    """Configurations along a MoveJ (all joints interpolated together)."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    n = max(2, int(np.max(np.abs(q1 - q0)) / step_deg) + 1)
    return [list(q0 + s * (q1 - q0)) for s in np.linspace(0.0, 1.0, n)]


def zones(joints, held):
    """Set of machine labels the robot geometry is in."""
    return {k for k, v in TG.inside_machines(joints, held).items() if v}


def path_check(path, held, doors, min_clear=0.0, allowed_zones=None):
    """Worst clearance along a path and the first problem found.
    Returns (ok, worst (clear, link, obstacle), problem text or None).
    allowed_zones: machine zones the path may enter (None = do not check zones)."""
    worst = (np.inf, None, None)
    for j in path:
        c = clearance(j, held, doors)
        if c[0] < worst[0]:
            worst = c
        if c[0] < min_clear:
            return False, worst, f"{c[1]} {c[0]:.0f} mm from {c[2]}"
        if allowed_zones is not None:
            z = zones(j, held) - set(allowed_zones)
            if z:
                return False, worst, f"enters the {', '.join(sorted(z))} zone"
    return True, worst, None

"""
layout.py - World coordinates of every station, derived from config.py.

Both build_station.py (which draws the cell) and cell_controller.py
(which moves the robot) use these functions, so the geometry and the
motion can never disagree.
"""
import math
import config as C

# TCP height of every approach / standby pose: part centre + APPROACH_UP.
WORK_Z = C.FIXTURE_TOP + C.PART_SIZE / 2.0 + C.APPROACH_UP


def polar(r, deg, z=0.0):
    """Point at radius r and polar angle deg around the robot base."""
    a = math.radians(deg)
    return [r * math.cos(a), r * math.sin(a), z]


def cnc_frame(name):
    """Row-major 4x4 pose of the CNC's local frame (front-face centre, +X into the machine)."""
    ang = C.CNC_ANGLES[name]
    x, y, _ = polar(C.CNC_FRONT_DIST, ang)
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return [[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1]]


def cnc_part_point(name):
    """World point of the part centre when it sits in the CNC fixture."""
    return polar(C.CNC_FRONT_DIST + C.FIXTURE_X, C.CNC_ANGLES[name],
                 C.FIXTURE_TOP + C.PART_SIZE / 2.0)


def slot_point(pallet, idx):
    """World point of the part centre for pallet slot idx (0 .. rows*cols-1)."""
    ang = C.PALLET_ANGLES[pallet]
    row, col = divmod(idx, C.PALLET_COLS)
    radial = C.PALLET_DIST + (row - (C.PALLET_ROWS - 1) / 2.0) * C.PALLET_PITCH
    tang = (col - (C.PALLET_COLS - 1) / 2.0) * C.PALLET_PITCH
    a = math.radians(ang)
    x = radial * math.cos(a) - tang * math.sin(a)
    y = radial * math.sin(a) + tang * math.cos(a)
    return [x, y, C.PALLET_TOP + C.PART_SIZE / 2.0]


def n_slots():
    return C.PALLET_ROWS * C.PALLET_COLS


def part_list():
    """(name, type) of every workpiece in input-slot order. The type mix is random but
    fixed by RANDOM_SEED, so both controllers see exactly the same job."""
    import random
    rng = random.Random(C.RANDOM_SEED + 2)
    types = list(C.PART_TYPES.keys())
    out = []
    for i in range(n_slots()):
        t = rng.choice(types)
        out.append(("%s%02d_%s" % (C.PART_PREFIX, i + 1, t), t))
    return out


def station_angle(station):
    """Polar angle of a station: 'CNC1', 'CNC2', 'INPUT', 'OUTPUT'."""
    if station in C.CNC_ANGLES:
        return C.CNC_ANGLES[station]
    return C.PALLET_ANGLES[station]


def transit_point(station):
    """Standby point in front of a station; all transfer moves start/end here."""
    return polar(C.TRANSIT_RADIUS, station_angle(station), WORK_Z)


def approach_chain(station, slot=None):
    """
    Points (TCP positions) the robot visits from the standby point to the grasp point:
    [transit, above_part, part_centre]. The tool always points straight down.
    """
    if station in C.CNC_ANGLES:
        part = cnc_part_point(station)
    else:
        part = slot_point(station, slot)
    above = [part[0], part[1], WORK_Z]
    return [transit_point(station), above, part]


# ----------------------------------------------------------------------------
# RoboDK pose helpers (imported lazily so geometry checks work without RoboDK)
# ----------------------------------------------------------------------------
def tool_down_pose(point, angle_deg):
    """Pose with the tool Z axis pointing down and fingers aligned with angle_deg."""
    from rdk_compat import transl, rotz, rotx
    return transl(point[0], point[1], point[2]) * rotz(math.radians(angle_deg)) * rotx(math.pi)

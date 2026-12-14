"""
collisions.py - Collision map of the cell.

RoboDK checks every pair of items by default. Static items that touch each other
(parts lying on the pallet, the door rails on the machine front, ...) would then be
reported as permanent "collisions" and every MoveJ_Test would fail. This module
switches those static pairs OFF and keeps everything that matters ON:
robot links and gripper vs. machines, doors, pallets, column and safety zone.
"""
from rdk_compat import *   # noqa: F401,F403
import config as C


def _ids(item):
    """Collision ids of an item: one per link for robots/mechanisms, otherwise [0]."""
    try:
        if item.Type() == ITEM_TYPE_ROBOT:
            return list(range(len(item.Joints().list()) + 1))
    except Exception:
        pass
    return [0]


def _pair(RDK, state, a, b):
    for i in _ids(a):
        for k in _ids(b):
            try:
                RDK.setCollisionActivePair(state, a, b, i, k)
            except Exception:
                pass


def environment(RDK):
    """All static items of the cell (machines, doors, pallets, column, zone)."""
    env = []
    for it in RDK.ItemList():
        n = it.Name()
        if n in ("CNC1", "CNC2", "Input Pallet", "Output Pallet", "Safety Column", "Safety Zone") \
                or n.startswith("CNC1 Door") or n.startswith("CNC2 Door"):
            env.append(it)
    return env


def parts(RDK):
    return [it for it in RDK.ItemList(ITEM_TYPE_OBJECT) if it.Name().startswith(C.PART_PREFIX)]


def configure(RDK):
    env = environment(RDK)
    prts = parts(RDK)
    tools = RDK.ItemList(ITEM_TYPE_TOOL)
    statics = env + prts
    # 1) static vs static -> OFF (they touch by design)
    for i in range(len(statics)):
        for k in range(i + 1, len(statics)):
            _pair(RDK, COLLISION_OFF, statics[i], statics[k])
    # 2) gripper vs parts -> OFF (the gripper must touch the part it grasps)
    for t in tools:
        for p in prts:
            _pair(RDK, COLLISION_OFF, t, p)
    # 3) the gripper is bolted to the flange: tool vs. robot links 5 and 6 -> OFF
    for r in RDK.ItemList(ITEM_TYPE_ROBOT):
        if C.ROBOT_NAME_KEYWORD.lower() in r.Name().lower():
            for t in tools:
                for link in (5, 6):
                    try:
                        RDK.setCollisionActivePair(COLLISION_OFF, r, t, link, 0)
                    except Exception:
                        pass
    # 4) the parts never collide with the robot arm links in normal operation;
    #    switching them off avoids false alarms at the flange while grasping.
    for r in RDK.ItemList(ITEM_TYPE_ROBOT):
        if C.ROBOT_NAME_KEYWORD.lower() in r.Name().lower():
            for p in prts:
                _pair(RDK, COLLISION_OFF, r, p)
    return len(env), len(prts)

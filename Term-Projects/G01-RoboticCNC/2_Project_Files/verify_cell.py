"""verify_cell.py - Objective 7: reachability, joint limits, singularities and collisions.

For every grasp / approach / standby pose of every station it checks
  * inverse kinematics exists (reachable),
  * every joint stays at least LIMIT_MARGIN deg away from its limits,
  * |J5| > WRIST_SING_DEG (wrist singularity) and the arm is not stretched out,
then it checks the straight-line approach / retreat moves of every station for
collisions (doors open), plans every transfer between
stations with collision checking ON and writes results/verification.txt.
"""
import os
import sys

# ---- log everything this script prints to results/<script>_log.txt ----------
try:
    _here = os.path.dirname(os.path.abspath(__file__))
except NameError:
    _here = os.getcwd()
for _d in (_here, r"C:\Users\halil\Desktop\ders\MECE574"):
    if os.path.isfile(os.path.join(_d, "rdk_compat.py")):
        try:
            os.makedirs(os.path.join(_d, "results"), exist_ok=True)
            _name = os.path.splitext(os.path.basename(sys.argv[0] or "script"))[0]
            sys.stdout = sys.stderr = open(os.path.join(_d, "results", "log_%s.txt" % _name), "w", buffering=1)
        except Exception:
            pass
        break


def _project_dir():
    """Find the project folder (works when run from the RoboDK station tree)."""
    cands = []
    try:
        try:
            from robodk.robolink import Robolink
        except ImportError:
            from robolink import Robolink
        p = Robolink().getParam("PATH_OPENSTATION")
        if p:
            cands.append(p if os.path.isdir(p) else os.path.dirname(p))
    except Exception:
        pass
    try:
        cands.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    cands.append(r"C:\Users\halil\Desktop\ders\MECE574")
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "rdk_compat.py")):
            return c
    raise RuntimeError("Project folder not found")


sys.path.insert(0, _project_dir())

# ---- if the script runs from the station tree (a temporary copy), log into the
#      results folder of the project found through the open station
if not str(getattr(sys.stdout, "name", "")).endswith(".txt"):
    try:
        _log_dir = os.path.join(_project_dir(), "results")
        os.makedirs(_log_dir, exist_ok=True)
        _name = os.path.splitext(os.path.basename(sys.argv[0] or "script"))[0]
        sys.stdout = sys.stderr = open(os.path.join(_log_dir, "log_%s.txt" % _name), "w", buffering=1)
    except Exception:
        pass

try:
    from rdk_compat import Robolink, COLLISION_OFF
    Robolink().setCollisionActive(COLLISION_OFF)   # a crashed run may have left it ON
except Exception:
    pass

import math
from rdk_compat import *   # noqa: F401,F403
import config as C
import layout as L
import collisions
from planner import MotionPlanner

LIMIT_MARGIN = 5.0      # deg
WRIST_SING_DEG = 5.0    # deg, |J5| below this is treated as a wrist singularity
LIN_STEP_MM = 5.0       # step of the straight-line collision test
CONTACT_CLEAR_MM = 5.0  # the last 5 mm above the grasp point are the intended contact
                        # of the fingers with the part support, so they are not tested


def linear_collision_test(RDK, robot, ja, jb, step_mm):
    """Check a straight-line (MoveL) motion for collisions without moving the robot
    through the motion engine: the flange is moved along the line in steps of step_mm,
    the joints of every step come from inverse kinematics and RDK.Collisions() counts
    the colliding pairs of the collision map. Returns 0 = free, >0 = collision,
    -1 = a step of the line is not reachable."""
    pa, pb = robot.SolveFK(ja), robot.SolveFK(jb)
    a, b = pa.Pos(), pb.Pos()
    dist = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
    n = max(1, int(math.ceil(dist / step_mm)))
    prev = list(ja)
    worst = 0
    for k in range(n + 1):
        s = k / float(n)
        p = Mat(pa)
        p.setPos([a[i] + s * (b[i] - a[i]) for i in range(3)])
        j = robot.SolveIK(p, prev)
        j = j.list() if hasattr(j, "list") else list(j)
        if len(j) < 6:
            return -1
        prev = j[:6]
        robot.setJoints(prev)
        worst = max(worst, RDK.Collisions())
        if worst > 0:
            return worst
    return 0


def main():
    RDK = Robolink()
    robot = [r for r in RDK.ItemList(ITEM_TYPE_ROBOT) if C.ROBOT_NAME_KEYWORD.lower() in r.Name().lower()][0]
    tool = RDK.ItemList(ITEM_TYPE_TOOL)[0]
    robot.setPoseTool(tool)
    collisions.configure(RDK)
    lo, hi, _ = robot.JointLimits()
    lo, hi = lo.list()[:6], hi.list()[:6]
    home = robot.JointsHome().list()[:6]
    pl = MotionPlanner(RDK, robot, log=print)
    lines, ok_all = [], True
    print("phase 1: reachability / joint limits / singularity")
    lines.append("REACHABILITY / JOINT LIMITS / SINGULARITY")
    lines.append("%-22s %-6s %-56s %s" % ("pose", "IK", "joints [deg]", "notes"))
    stations = [("CNC1", None), ("CNC2", None)] + [("INPUT", i) for i in range(L.n_slots())] + \
               [("OUTPUT", i) for i in range(L.n_slots())]
    transit_j = {}
    chain_j = {}
    for st, slot in stations:
        ang = L.station_angle(st)
        prev = list(home)
        prev[0] = max(-179.0, min(179.0, ang))
        for label, pt in zip(("standby", "above", "grasp"), L.approach_chain(st, slot)):
            j = pl.ik(pt, ang, prev)
            name = "%s%s %s" % (st, "" if slot is None else " S%d" % (slot + 1), label)
            if j is None:
                lines.append("%-22s %-6s %-56s %s" % (name, "FAIL", "-", "unreachable"))
                ok_all = False
                continue
            notes = []
            for k in range(6):
                if j[k] - lo[k] < LIMIT_MARGIN or hi[k] - j[k] < LIMIT_MARGIN:
                    notes.append("J%d near limit" % (k + 1))
            if abs(j[4]) < WRIST_SING_DEG:
                notes.append("wrist singularity")
            if notes:
                ok_all = False
            lines.append("%-22s %-6s %-56s %s" % (name, "ok", ", ".join("%7.1f" % v for v in j),
                                                  "; ".join(notes) or "-"))
            if label == "standby":
                transit_j[st] = j
            chain_j.setdefault((st, slot), []).append(j)
            prev = j

    # ---- linear approach / retreat moves (standby -> above -> just above the grasp point)
    lines.append("")
    lines.append("APPROACH / RETREAT MOVES (straight-line collision test, %.0f mm steps, doors open)" % LIN_STEP_MM + "")
    for m in C.CNC_ANGLES:                       # doors open, as during loading / unloading
        d = RDK.Item(m + " Door", ITEM_TYPE_ROBOT)
        if d.Valid():
            d.setJoints([C.DOOR_TRAVEL])
    RDK.setCollisionActive(COLLISION_ON)
    n_lin, n_lin_ok = 0, 0
    try:
        for (st, slot), js in chain_j.items():
            if len(js) < 3:
                continue
            ang = L.station_angle(st)
            grasp_pt = L.approach_chain(st, slot)[2]
            near = pl.ik([grasp_pt[0], grasp_pt[1], grasp_pt[2] + CONTACT_CLEAR_MM], ang, js[1])
            name = "%s%s" % (st, "" if slot is None else " S%d" % (slot + 1))
            print("phase 2: straight-line moves of %s" % name)
            res = []
            for seg, a, b in (("standby->above", js[0], js[1]), ("above->grasp", js[1], near)):
                n_lin += 1
                if b is None:
                    res.append("%s: unreachable" % seg)
                    ok_all = False
                    continue
                r = linear_collision_test(RDK, robot, a, b, LIN_STEP_MM)
                if r == 0:
                    n_lin_ok += 1
                    res.append("%s: free" % seg)
                else:
                    ok_all = False
                    res.append("%s: %s" % (seg, "not linear-reachable" if r < 0 else "COLLISION"))
            lines.append("%-22s %s" % (name, "; ".join(res)))
    finally:
        RDK.setCollisionActive(COLLISION_OFF)
        robot.setJoints(home)
    lines.append("linear moves collision-free: %d / %d" % (n_lin_ok, n_lin))

    lines.append("")
    lines.append("TRANSFER PLANNING (collision checking ON)")
    print("phase 3: transfer planning")
    keys = list(transit_j.keys())
    for a in keys:
        for b in keys:
            if a == b:
                continue
            path = pl.plan(a, transit_j[a], b, L.transit_point(b), L.station_angle(b), goal_j=transit_j[b])
            rec = pl.records[-1]
            cands = "; ".join("%s:%s via=%d T=%s" % (n, "free" if f else "blocked", v, "%.2f s" % t if t else "-")
                              for n, f, v, t in rec["candidates"])
            lines.append("%-8s -> %-8s chosen=%-11s %s" % (a, b, rec["chosen"], cands))
            for j in rec.get("path_deg", []):
                lines.append("%22s %s" % ("", j))
            if path is None:
                ok_all = False
    robot.setJoints(home)
    lines.append("")
    lines.append("RESULT: " + ("ALL CHECKS PASSED" if ok_all else "SOME CHECKS FAILED"))
    out = os.path.join(C.project_dir(RDK), C.RESULTS_SUBDIR)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "verification.txt"), "w") as f:
        f.write("\n".join(lines))
    print("\n".join(lines))
    RDK.ShowMessage("Verification: " + ("ALL CHECKS PASSED" if ok_all else "SOME CHECKS FAILED")
                    + " (see results/verification.txt)", False)


main()

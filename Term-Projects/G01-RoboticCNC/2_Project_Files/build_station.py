"""
build_station.py - Builds the complete machine tending cell in RoboDK.

Run once (from RoboDK or any Python with the RoboDK API). It is safe to run again:
every item it creates is deleted first and rebuilt.

What it creates
  * ABB CRB 1300-7/1.4 (loaded from models/*.robot) at the world origin
  * a simplified two-finger gripper with Robotiq 2F-85 dimensions (tool + TCP)
  * CNC 1 and CNC 2: enclosure, front opening, fixture, and a sliding door that is a
    one-axis (1T) mechanism built with RDK.BuildMechanism
  * input pallet with raw parts, output pallet, safety column + safety-margin zone
  * reference targets for every station, station parameters, collision map
  * the Python programs of the project, added to the station tree
Finally the station is saved as MECE574_CNC_Tending_Cell.rdk in the project folder.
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

from rdk_compat import *          # noqa: F401,F403  (Robolink, transl, Mat, ...)
import config as C
import layout as L
import geometry as G
import collisions

STATION_FILE = "MECE574_CNC_Tending_Cell.rdk"
SCRIPTS_IN_STATION = ["main_program.py", "run_dynamic.py", "run_sequential.py", "verify_cell.py", "reset_cell.py"]

COL_BODY = [0.82, 0.84, 0.86, 1.0]
COL_FIXTURE = [0.30, 0.32, 0.36, 1.0]
COL_DOOR = [0.95, 0.75, 0.10, 1.0]
COL_RAIL = [0.25, 0.25, 0.28, 1.0]
COL_PALLET_IN = [0.55, 0.40, 0.25, 1.0]
COL_PALLET_OUT = [0.35, 0.45, 0.55, 1.0]
COL_COLUMN = [0.85, 0.10, 0.10, 1.0]
COL_ZONE = [1.00, 0.30, 0.30, 0.25]      # transparent safety margin
COL_GRIPPER = [0.15, 0.15, 0.17, 1.0]


def mat(pose_list):
    return Mat(pose_list)


def add_object(RDK, name, tris, color, pose_list=None):
    """Create one object from a triangle list, name it, colour it and place it."""
    obj = RDK.AddShape(Mat(tris).tr())
    obj.setName(name)
    obj.setColor(color)
    if pose_list is not None:
        obj.setPose(mat(pose_list))
    return obj


def delete_old(RDK):
    """Remove everything a previous run of this script created (keeps the robot)."""
    names = ["CNC1", "CNC2", "CNC1 Door", "CNC2 Door", "CNC1 Door Base", "CNC2 Door Base", "CNC1 Door Rails", "CNC2 Door Rails",
             "CNC1 Door Slab", "CNC2 Door Slab", "Input Pallet", "Output Pallet",
             "Safety Column", "Safety Zone", "Targets", "Gripper 2F-85 (simplified)"]
    for it in RDK.ItemList():
        try:
            n = it.Name()           # may fail if the parent was deleted just before
        except Exception:
            continue
        if n in names or n.startswith(C.PART_PREFIX) or n in SCRIPTS_IN_STATION \
                or n.replace(".py", "") in [s.replace(".py", "") for s in SCRIPTS_IN_STATION]:
            try:
                it.Delete()
            except Exception:
                pass


def load_robot(RDK, proj):
    """Return the CRB 1300 robot item, loading it from models/ if needed."""
    for it in RDK.ItemList(ITEM_TYPE_ROBOT):
        if C.ROBOT_NAME_KEYWORD.lower() in it.Name().lower():
            return it
    mdir = os.path.join(proj, C.MODELS_SUBDIR)
    if os.path.isdir(mdir):
        for f in os.listdir(mdir):
            if f.lower().endswith(".robot") and C.ROBOT_FILE_KEYWORD.lower() in f.lower():
                return RDK.AddFile(os.path.join(mdir, f))
    return None


def build_gripper(RDK, robot, proj):
    """Simplified parallel gripper: body cylinder + two fingers, saved as STL and
    re-loaded onto the robot flange so RoboDK treats it as a tool."""
    for t in robot.Childs():
        if t.Type() == ITEM_TYPE_TOOL:
            t.Delete()
    f0, f1 = C.FINGER_Z
    tris = G.cylinder(0, 0, 0, C.GRIPPER_BODY_L, C.GRIPPER_BODY_R)
    tris += G.box(-20, 20, -C.FINGER_INNER - C.FINGER_T - 8, C.FINGER_INNER + C.FINGER_T + 8,
                  C.GRIPPER_BODY_L - 10, f0)                       # finger carrier
    tris += G.box(-C.FINGER_T, C.FINGER_T, C.FINGER_INNER, C.FINGER_INNER + C.FINGER_T, f0, f1)
    tris += G.box(-C.FINGER_T, C.FINGER_T, -C.FINGER_INNER - C.FINGER_T, -C.FINGER_INNER, f0, f1)
    tmp = RDK.AddShape(Mat(tris).tr())
    stl = os.path.join(proj, C.MODELS_SUBDIR, "gripper_2F85_simplified.stl")
    os.makedirs(os.path.dirname(stl), exist_ok=True)
    tmp.Save(stl)
    tmp.Delete()
    tool = RDK.AddFile(stl, robot)              # object attached to a robot -> becomes a tool
    tool.setName("Gripper 2F-85 (simplified)")
    tool.setPoseTool(transl(0, 0, C.TCP_Z))
    tool.setColor(COL_GRIPPER)
    robot.setPoseTool(tool)
    return tool


def build_cnc(RDK, name):
    """Machine enclosure + fixture (one object) and a 1-axis sliding door mechanism."""
    D, W, H, T, BH = C.CNC_DEPTH, C.CNC_WIDTH, C.CNC_HEIGHT, C.WALL_T, C.CNC_BASE_H
    hw, ow = W / 2.0, C.OPEN_HALF_W
    body = []
    body += G.box(0, D, -hw, hw, 0, BH)                        # machine base
    body += G.box(D - T, D, -hw, hw, BH, H)                    # back wall
    body += G.box(0, D, -hw, -hw + T, BH, H)                   # side walls
    body += G.box(0, D, hw - T, hw, BH, H)
    body += G.box(0, D, -hw, hw, H - T, H)                     # roof
    body += G.box(0, T, -hw, -ow, BH, H - T)                   # front wall around the opening
    body += G.box(0, T, ow, hw, BH, H - T)
    body += G.box(0, T, -ow, ow, BH, C.OPEN_Z0)
    body += G.box(0, T, -ow, ow, C.OPEN_Z1, H - T)
    frame = L.cnc_frame(name)
    obj = add_object(RDK, name, body, COL_BODY, frame)
    fx, fh = C.FIXTURE_X, C.FIXTURE_HALF
    fixture = G.box(fx - fh, fx + fh, -fh, fh, BH, C.FIXTURE_TOP)
    try:
        obj.AddShape(Mat(fixture).tr())
        obj.setColorShape(COL_FIXTURE, 1)
    except Exception:
        pass

    # Door slab and guide rails, written in WORLD coordinates so the 1T mechanism
    # (which translates along the world Z axis) slides the door straight up.
    x1, x0 = -C.DOOR_GAP, -C.DOOR_GAP - C.DOOR_T
    m = 30.0
    slab = G.transform(G.box(x0, x1, -ow - m, ow + m, C.OPEN_Z0 - m, C.OPEN_Z1 + m), frame)
    rz1 = C.OPEN_Z1 + m + C.DOOR_TRAVEL
    rails = G.transform(G.box(x0 - 10, x1 + 10, ow + m + 5, ow + m + 30, C.OPEN_Z0 - m, rz1), frame)
    rails += G.transform(G.box(x0 - 10, x1 + 10, -ow - m - 30, -ow - m - 5, C.OPEN_Z0 - m, rz1), frame)
    rail_obj = add_object(RDK, name + " Door Rails", rails, COL_RAIL)
    slab_obj = add_object(RDK, name + " Door Slab", slab, COL_DOOR)

    door = None
    try:
        door = RDK.BuildMechanism(MAKE_ROBOT_1T, [rail_obj, slab_obj], [], [0], [0], [1],
                                  [0], [C.DOOR_TRAVEL], eye(4), eye(4), name + " Door")
    except Exception as e:
        print("BuildMechanism failed for %s: %s" % (name, e))
    if door is not None and door.Valid():
        for o in (rail_obj, slab_obj):            # objects were copied into the mechanism
            if o.Valid():
                o.Delete()
        # RoboDK drops the new mechanism's base frame at an arbitrary spot:
        # put it back on the world origin so the door sits in front of the opening.
        base = door.Parent()
        if base.Valid() and base.Type() == ITEM_TYPE_FRAME:
            base.setPose(eye(4))
            base.setName(name + " Door Base")
        door.setPose(eye(4))
        door.setJoints([0])
        print("%s door built as a 1T mechanism" % name)
    else:
        print("%s door kept as a plain object (fallback, animated with setPose)" % name)
    return obj


def build_pallet(RDK, name, color):
    ang = C.PALLET_ANGLES[name.split()[0].upper()]
    rx, ty = C.PALLET_SIZE
    loc = G.box(-rx / 2, rx / 2, -ty / 2, ty / 2, 0, C.PALLET_TOP)
    x, y, _ = L.polar(C.PALLET_DIST, ang)
    return add_object(RDK, name, loc, color, G.rotz_list(ang, x, y, 0))


def build_column(RDK):
    x, y, _ = L.polar(C.COLUMN_DIST, C.COLUMN_ANGLE)
    add_object(RDK, "Safety Column", G.cylinder(0, 0, 0, C.COLUMN_HEIGHT, C.COLUMN_RADIUS),
               COL_COLUMN, G.rotz_list(0, x, y, 0))
    add_object(RDK, "Safety Zone",
               G.cylinder(0, 0, 0, C.COLUMN_HEIGHT + C.SAFETY_MARGIN, C.COLUMN_RADIUS + C.SAFETY_MARGIN),
               COL_ZONE, G.rotz_list(0, x, y, 0))


def part_mesh(ptype):
    s = C.PART_SIZE
    if ptype == "CUBE":
        return G.box_c(0, 0, 0, s, s, s)
    return G.cylinder(0, 0, -s / 2, s / 2, s / 2)


def build_parts(RDK):
    for i, (name, ptype) in enumerate(L.part_list()):
        p = L.slot_point("INPUT", i)
        add_object(RDK, name, part_mesh(ptype), C.PART_TYPES[ptype]["raw"],
                   [[1, 0, 0, p[0]], [0, 1, 0, p[1]], [0, 0, 1, p[2] + 0.5], [0, 0, 0, 1]])


def build_targets(RDK, robot):
    """Cartesian targets for every station (for visual checks and the report)."""
    frame = RDK.AddFrame("Targets")
    frame.setPose(eye(4))                       # new frames are not created at the origin
    stations = [("CNC1", None), ("CNC2", None)] + \
               [("INPUT", i) for i in range(L.n_slots())] + [("OUTPUT", i) for i in range(L.n_slots())]
    done_transit = set()
    for st, slot in stations:
        chain = L.approach_chain(st, slot)
        ang = L.station_angle(st)
        labels = ["Transit", "Above", "Grasp"]
        for k, pt in enumerate(chain):
            if k == 0 and st in done_transit:
                continue
            nm = "%s %s" % (st, labels[k]) if slot is None or k == 0 else "%s S%d %s" % (st, slot + 1, labels[k])
            t = RDK.AddTarget(nm, frame, robot)
            t.setAsCartesianTarget()
            t.setPose(L.tool_down_pose(pt, ang))
            t.setVisible(False)
        done_transit.add(st)
    frame.setVisible(False)


def main():
    RDK = Robolink()
    proj = C.project_dir(RDK)
    RDK.setCollisionActive(COLLISION_OFF)     # collision checking ON would stop the robot while building
    RDK.Render(False)
    delete_old(RDK)

    robot = load_robot(RDK, proj)
    if robot is None or not robot.Valid():
        RDK.ShowMessage("ABB CRB 1300-7/1.4 robot not found. Put the .robot file into "
                        + os.path.join(proj, C.MODELS_SUBDIR) + " and run again.")
        return
    robot.Parent().setPose(eye(4))                 # robot base frame at the world origin
    robot.setPose(eye(4))
    build_gripper(RDK, robot, proj)

    for name in C.CNC_ANGLES:
        build_cnc(RDK, name)
    build_pallet(RDK, "Input Pallet", COL_PALLET_IN)
    build_pallet(RDK, "Output Pallet", COL_PALLET_OUT)
    build_column(RDK)
    build_parts(RDK)
    build_targets(RDK, robot)

    # Station parameters that the controller updates while the cell runs
    for name in C.CNC_ANGLES:
        RDK.setParam(name + "_STATE", "EMPTY")
        RDK.setParam(name + "_DOOR", "OPEN")
    RDK.setParam("ROBOT_STATE", "INIT")
    RDK.setParam("PARTS_DONE", "0")

    # Start the robot at the standby pose of the input pallet
    j = robot.SolveIK(L.tool_down_pose(L.transit_point("INPUT"), C.PALLET_ANGLES["INPUT"]),
                      None, robot.PoseTool(), None)
    if len(j.list()) >= 6:
        robot.setJoints(j.list()[:6])
        robot.setJointsHome(j.list()[:6])

    collisions.configure(RDK)
    RDK.setCollisionActive(COLLISION_OFF)

    for s in SCRIPTS_IN_STATION:
        path = os.path.join(proj, s)
        if os.path.isfile(path):
            RDK.AddFile(path)

    RDK.Render(True)
    out = os.path.join(proj, STATION_FILE)
    RDK.Save(out)
    RDK.ShowMessage("Cell built and saved to " + out, False)
    print("Station saved:", out)


if __name__ == "__main__":
    main()

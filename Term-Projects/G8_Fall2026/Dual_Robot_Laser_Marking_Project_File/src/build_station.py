"""
build_station.py - Builds the complete RoboDK station from scratch and saves it
as DualRobotLaserMarking.rdk in the project folder.

Usage: in RoboDK choose File > New Station, then either drag build_station.py
into the empty station and double-click it, or run "python build_station.py"
from a terminal while the empty station is the active one.

What it creates (English names in the station tree):
  World_Ref            reference frame = world, used by both robots
  CellTable            table (top surface at Z = 0)
  R1_Base / R1_PlateHandler (UR10) + tool R1_EdgeGripper
  R2_Base / R2_LaserMarker  (UR5)  + tool R2_LaserHead + R2_LaserBeam (curve)
  Infeed_Nest_i / Infeed_Slot_i   plate supports and plate frames (input)
  Outfeed_Nest_i / Outfeed_Slot_i plate supports and plate frames (output)
  Mark_Frame           nominal plate pose during marking
  SharedZone_Outline   floor outline of the shared work zone (curve only)
  Python items RunCell, ResetCell
Plates are created by reset_cell.reset() at the end.
"""
import math
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True                       # always use the current .py files
shutil.rmtree(os.path.join(HERE, "__pycache__"), ignore_errors=True)
sys.path.insert(0, HERE)

from robodk import robolink, robomath
from robodk.robomath import transl, rotx, roty, rotz, eye

import config
import cell
import reset_cell

RAD = math.pi / 180.0
GREY = [0.55, 0.57, 0.60, 1.0]
DARK = [0.20, 0.22, 0.25, 1.0]
NEST_COLOR = [0.30, 0.35, 0.45, 1.0]


def add_box(RDK, name, parent, x0, x1, y0, y1, z0, z1, color, add_to=0):
    obj = RDK.AddShape(cell.tris_mat(cell.box_tris(x0, x1, y0, y1, z0, z1)), add_to)
    if add_to == 0:
        obj.setName(name)
        obj.setParent(parent)
        obj.setPose(eye())
        obj.setColor(color)
    return obj


def build():
    RDK = robolink.Robolink()
    RDK.Render(False)
    # Build inside the ACTIVE station, which must be empty (File > New Station).
    # (Creating a new station from a script is avoided on purpose: RoboDK stops
    # a script that belongs to a station when another station becomes active.)
    station = RDK.ActiveStation()
    # NOTE: deleting a populated station from a script crashed RoboDK 6.1.1
    # in our tests, so a re-build always starts from a new, empty station.
    others = [it for it in station.Childs() if it.Type() != robolink.ITEM_TYPE_PROGRAM_PYTHON]
    if others or RDK.ItemList(robolink.ITEM_TYPE_ROBOT):
        raise RuntimeError("The active station already contains robots. Open an empty station "
                           "(File > New Station), add build_station.py to it and run it there.")
    station.setName("DualRobotLaserMarking")

    world = RDK.AddFrame("World_Ref", station)
    world.setPose(eye())

    print("build:", 'table', flush=True)
    # --- table ------------------------------------------------------------
    tx0, tx1 = config.TABLE_X
    ty0, ty1 = config.TABLE_Y
    table = add_box(RDK, "CellTable", station, tx0, tx1, ty0, ty1, -config.TABLE_THICKNESS, 0, GREY)
    for lx in (tx0 + 60, tx1 - 60):
        for ly in (ty0 + 60, ty1 - 60):
            RDK.AddShape(cell.tris_mat(cell.box_tris(lx - 30, lx + 30, ly - 30, ly + 30,
                                                     -config.TABLE_HEIGHT, -config.TABLE_THICKNESS)), table)
    table.setColor(GREY)

    print("build:", 'robots', flush=True)
    # --- robots -----------------------------------------------------------
    robots = {}
    for key, name, fname, base_cfg in (("R1", config.R1_NAME, config.R1_ROBOT_FILE, config.R1_BASE_XYZ_RZ),
                                       ("R2", config.R2_NAME, config.R2_ROBOT_FILE, config.R2_BASE_XYZ_RZ)):
        bframe = RDK.AddFrame(key + "_Base", station)
        bframe.setPose(cell.base_pose(base_cfg))
        rob = RDK.AddFile(fname, bframe)
        if rob.Type() != robolink.ITEM_TYPE_ROBOT:
            raise RuntimeError("Loading %s did not return a robot" % fname)
        rob.setName(name)
        # robot files carry their own base frame (e.g. "UR10 Base") with an
        # arbitrary saved pose: make it coincide with our base frame
        inner = rob.Parent()
        if inner.Type() == robolink.ITEM_TYPE_FRAME and inner.Name() != bframe.Name():
            inner.setPose(eye())
        robots[key] = rob
    r1, r2 = robots["R1"], robots["R2"]

    print("build:", 'R1 edge gripper', flush=True)
    # --- R1 edge gripper (geometry in flange coordinates) -------------------
    gz = config.GRIPPER_TCP_Z
    grip = r1.AddTool(transl(0, 0, gz), "R1_EdgeGripper")
    t2 = config.PLATE_THICKNESS / 2
    body_end = gz - 55.0
    jaw_tip = gz + 15.0
    tris = cell.box_tris(-35, 35, -40, 40, 0, body_end)                     # body
    tris += cell.box_tris(-11.5, -t2, -30, 30, body_end, jaw_tip)           # upper jaw (plate top side)
    tris += cell.box_tris(t2, 11.5, -30, 30, body_end, jaw_tip)             # lower jaw (plate bottom side)
    RDK.AddShape(cell.tris_mat(tris), grip)
    grip.setColor([0.95, 0.65, 0.10, 1.0])

    print("build:", 'R2 laser head', flush=True)
    # --- R2 laser head ------------------------------------------------------
    laser = r2.AddTool(transl(0, 0, config.LASER_TCP_Z), "R2_LaserHead")
    lt = cell.cylinder_tris(30, 0, config.LASER_BODY_LENGTH - 30)
    lt += cell.cylinder_tris(10, config.LASER_BODY_LENGTH - 30, config.LASER_BODY_LENGTH)
    RDK.AddShape(cell.tris_mat(lt), laser)
    laser.setColor(DARK)

    print("build:", 'nests and slot frames', flush=True)
    # --- nests and slot frames ---------------------------------------------
    top = config.NEST_HEIGHT + config.PLATE_THICKNESS
    nests = []
    for prefix, slots in (("Infeed", config.INFEED_SLOTS), ("Outfeed", config.OUTFEED_SLOTS)):
        for i, (x, y) in enumerate(slots, start=1):
            cx = x + config.NEST_OFFSET_X
            n = add_box(RDK, "%s_Nest_%d" % (prefix, i), station,
                        cx - config.NEST_SIZE_X / 2, cx + config.NEST_SIZE_X / 2,
                        y - config.NEST_SIZE_Y / 2, y + config.NEST_SIZE_Y / 2,
                        0, config.NEST_HEIGHT, NEST_COLOR)
            nests.append(n)
            f = RDK.AddFrame("%s_Slot_%d" % (prefix, i), world)
            f.setPose(cell.plate_pose_at((x, y), top))
            f.setVisible(True, 0)   # keep children visible, hide frame axes

    mark = RDK.AddFrame("Mark_Frame", world)
    mark.setPose(cell.mark_plate_pose())

    # shared work-zone outline on the table (curve only: no collision geometry)
    zx0, zx1 = config.SHARED_ZONE_X_MIN, config.SHARED_ZONE_X_MAX
    zy = 250.0
    zone = RDK.AddCurve(robomath.Mat([[zx0, -zy, 1], [zx1, -zy, 1], [zx1, zy, 1], [zx0, zy, 1], [zx0, -zy, 1]]).tr(),
                        0, False, robolink.PROJECTION_NONE)
    zone.setName("SharedZone_Outline")
    zone.setParent(world)
    zone.setColor([1.0, 0.8, 0.0, 1.0])

    print("build:", 'home positions', flush=True)
    # --- home positions (defined as TCP poses, solved with IK) --------------
    log = cell.CycleLog(RDK, verbose=False)
    a1 = cell.RobotAgent(RDK, r1, grip, world, log, "R1")
    a2 = cell.RobotAgent(RDK, r2, laser, world, log, "R2")
    q1 = a1.ik_pref(transl(*config.R1_HOME_TCP_XYZ) * roty(90 * RAD), config.R1_IK_SEED)
    q2 = a2.ik_pref(transl(*config.R2_HOME_TCP_XYZ) * rotx(math.pi), config.R2_IK_SEED)
    r1.setJoints(q1); r1.setJointsHome(q1)
    r2.setJoints(q2); r2.setJointsHome(q2)
    r1.setSpeed(config.R1_LINEAR_SPEED, config.R1_JOINT_SPEED, config.R1_LINEAR_ACCEL, config.R1_JOINT_ACCEL)
    r2.setSpeed(config.TRAVEL_SPEED, config.R2_JOINT_SPEED, config.R2_LINEAR_ACCEL, config.R2_JOINT_ACCEL)

    print("build:", 'laser beam', flush=True)
    # --- laser beam: red line from nozzle to focal point, follows the tool ----
    beam = RDK.AddCurve(robomath.Mat([[0, 0, -config.LASER_STANDOFF], [0, 0, 0]]).tr(), 0, False, robolink.PROJECTION_NONE)
    beam.setName("R2_LaserBeam")
    beam.setPoseAbs(cell.tcp_world(r2, laser))
    beam.setParentStatic(laser)
    beam.setColor([1.0, 0.0, 0.0, 1.0])
    beam.setVisible(False)

    print("build:", 'collision map', flush=True)
    # --- collision map --------------------------------------------------------
    # Keep collision checking ON. Only physically intended contacts are
    # excluded: robot bases standing on the table (link 0 only).
    RDK.setCollisionActive(robolink.COLLISION_ON)
    RDK.setCollisionActivePair(robolink.COLLISION_OFF, r1, table, 0, 0)
    RDK.setCollisionActivePair(robolink.COLLISION_OFF, r2, table, 0, 0)

    print("build:", 'python program items', flush=True)
    # --- python program items ----------------------------------------------
    # The station items are thin starters (src/station_items/*.py) that run
    # src/run_cell.py / src/reset_cell.py from the project folder, so the
    # station always uses the current source files.
    try:
        station.setParam("PROJECT_DIR", os.path.dirname(HERE))
    except Exception as e:
        print("build: could not store PROJECT_DIR:", e)
    for iname in ("RunCell", "ResetCell"):
        it = RDK.AddFile(os.path.join(HERE, "station_items", iname + ".py"), station)
        it.setName(iname)

    print("build:", 'plates + final reset state', flush=True)
    # plates + final reset state
    reset_cell.reset(RDK)
    RDK.Render(True)
    RDK.Save(config.STATION_FILE, station)

    log.data = {"station": config.STATION_FILE, "R1_home_joints": q1, "R2_home_joints": q2,
                "R1_joint_limits": [a1.lo, a1.hi], "R2_joint_limits": [a2.lo, a2.hi],
                "R1_base": cell.pose_xyz(r1.Parent().PoseAbs()), "R2_base": cell.pose_xyz(r2.Parent().PoseAbs()),
                "R1_home_tcp": cell.pose_xyz(cell.tcp_world(r1, grip)), "R2_home_tcp": cell.pose_xyz(cell.tcp_world(r2, laser))}
    print("Saved", log.save("build_station.json"))


if __name__ == "__main__":
    build()

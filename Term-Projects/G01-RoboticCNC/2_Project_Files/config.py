r"""
config.py - Single place for every number that defines the cell.

All lengths are in mm, angles in degrees, times in SIMULATED seconds.
The robot base sits at the world origin (0, 0, 0) with Z pointing up.

Layout (top view, angles measured from +X around the robot base R):
      OUTPUT pallet (+135 deg)        CNC 2 (+45 deg)
                          \          /
                           R ---- column (0 deg, between the machines)
                          /          \
      INPUT pallet (-135 deg)         CNC 1 (-45 deg)
All stations stay well inside the J1 range of +/-180 deg.
"""
import os

# ----------------------------------------------------------------------------
# Files and names
# ----------------------------------------------------------------------------
PROJECT_DIR_FALLBACK = r"C:\Users\halil\Desktop\ders\MECE574"
MODELS_SUBDIR = "models"          # .robot / .tool files downloaded from the RoboDK library
RESULTS_SUBDIR = "results"        # CSV / JSON logs written by the controller
ROBOT_FILE_KEYWORD = "CRB"        # used to find the robot file inside models/

ROBOT_NAME_KEYWORD = "CRB 1300"   # how the robot shows up in the station tree
PART_PREFIX = "Part_"             # every workpiece name starts with this

# ----------------------------------------------------------------------------
# Simulation
# ----------------------------------------------------------------------------
SIM_SPEED = 1.0          # RoboDK simulation speed factor (1 = real time, 4 = 4x faster)
RANDOM_SEED = 574        # same seed -> same part list and machining times for both controllers

# ----------------------------------------------------------------------------
# Robot motion settings
# ----------------------------------------------------------------------------
LINEAR_SPEED = 400.0     # mm/s  for approach / retreat moves
JOINT_SPEED = 120.0      # deg/s for transfer moves (RoboDK speed setting)
BLEND_MM = 20.0          # corner rounding at via points

# Max joint speeds of ABB CRB 1300-7/1.4 (ABB datasheet, axes 1-4).
# Axes 5 and 6 are not printed in the datasheet excerpt we used -> assumed values.
JOINT_MAX_SPEED = [249.0, 180.0, 247.0, 500.0, 500.0, 720.0]

# ----------------------------------------------------------------------------
# CNC machines (local frame: origin = centre of the front face at floor level,
# local +X points INTO the machine, Z up)
# ----------------------------------------------------------------------------
CNC_FRONT_DIST = 600.0   # distance from robot base to the front face of each machine
CNC_DEPTH = 800.0
CNC_WIDTH = 900.0
CNC_HEIGHT = 1500.0
CNC_BASE_H = 300.0       # solid machine base under the work area
WALL_T = 40.0            # wall thickness

# Door opening in the front wall
OPEN_HALF_W = 260.0      # opening spans local y in [-OPEN_HALF_W, +OPEN_HALF_W]
OPEN_Z0 = 420.0
OPEN_Z1 = 1220.0

# Door (vertical sliding door in front of the opening)
DOOR_GAP = 15.0          # gap between door and front wall (avoids static contact)
DOOR_T = 25.0
DOOR_TRAVEL = 850.0      # how far the door slides up when it opens
DOOR_TIME = 2.0          # s, time to open or close the door

# Fixture (vise) inside the machine
FIXTURE_X = 380.0        # local x of the part centre
FIXTURE_HALF = 120.0
FIXTURE_TOP = 560.0      # part rests on this height

# Machine placement: name -> (polar angle of the machine axis in deg)
CNC_ANGLES = {"CNC1": -45.0, "CNC2": 45.0}

# ----------------------------------------------------------------------------
# Pallets
# ----------------------------------------------------------------------------
PALLET_DIST = 650.0      # distance from robot base to pallet centre
PALLET_TOP = 560.0       # table top height
PALLET_SIZE = (360.0, 660.0)   # (radial, tangential) size of the table
PALLET_ROWS = 2          # radial direction
PALLET_COLS = 4          # tangential direction
PALLET_PITCH = 140.0
PALLET_ANGLES = {"INPUT": -135.0, "OUTPUT": 135.0}

# ----------------------------------------------------------------------------
# Obstacle (safety column)
# ----------------------------------------------------------------------------
COLUMN_ANGLE = 0.0
COLUMN_DIST = 520.0      # distance of column axis from robot base (blocks the direct CNC1<->CNC2 swing)
COLUMN_RADIUS = 70.0
COLUMN_HEIGHT = 1100.0
SAFETY_MARGIN = 40.0     # d_safe: the "safety zone" cylinder is drawn this much larger

# ----------------------------------------------------------------------------
# Workpieces
# ----------------------------------------------------------------------------
PART_SIZE = 50.0         # cube edge / cylinder diameter and height
PART_TYPES = {
    #            mean machining time [s], colour raw, colour finished (RGBA 0-1)
    "CUBE":     {"t_mean": 30.0, "raw": [0.70, 0.70, 0.72, 1.0], "done": [0.10, 0.70, 0.20, 1.0]},
    "CYLINDER": {"t_mean": 70.0, "raw": [0.80, 0.60, 0.35, 1.0], "done": [0.10, 0.45, 0.90, 1.0]},
}
TIME_SPREAD = 0.35       # machining time = t_mean * U(1 - spread, 1 + spread)

# ----------------------------------------------------------------------------
# Gripper: simplified two-finger parallel gripper with Robotiq 2F-85 dimensions
# (built from primitives by build_station.py, tool Z axis points out of the flange)
# ----------------------------------------------------------------------------
GRIPPER_BODY_R = 40.0
GRIPPER_BODY_L = 100.0
FINGER_Z = (100.0, 160.0)       # finger extent along tool Z
FINGER_INNER = 31.0             # half opening between finger faces (part is 25 mm half width)
FINGER_T = 12.0                 # finger thickness
TCP_Z = 135.0                   # TCP = centre of the grasped part

# ----------------------------------------------------------------------------
# Grasping geometry (tool points straight down)
# ----------------------------------------------------------------------------
APPROACH_UP = 150.0      # height above the grasp point used for approach / retreat
TRANSIT_RADIUS = 480.0   # radius of the "standby" pose in front of each station
TRANSIT_Z = 820.0        # TCP height of the standby pose (inside the door opening)
GRASP_TOL = 60.0         # mm, tolerance for AttachClosest
GRIP_TIME = 0.4          # s, time the gripper needs to close or open

# ----------------------------------------------------------------------------
# Motion planner
# ----------------------------------------------------------------------------
PLAN_STEP_DEG = 3.0      # joint step used by MoveJ_Test
MAX_VIA_TRIES = 4        # how many times a via point may be inserted
VIA_RADIUS_SHRINK = 0.75 # each retry pulls the via point this much closer to the base
VIA_Z_STEP = 120.0       # and lifts it by this much
HIGH_Z = COLUMN_HEIGHT + SAFETY_MARGIN + 150.0   # TCP height of the "go over" candidate


def project_dir(RDK=None):
    """Return the folder that holds this project (station file + scripts)."""
    candidates = []
    if RDK is not None:
        try:
            p = RDK.getParam("PATH_OPENSTATION")
            if p:
                candidates.append(p if os.path.isdir(p) else os.path.dirname(p))
        except Exception:
            pass
    candidates.append(os.path.dirname(os.path.abspath(__file__)))
    candidates.append(PROJECT_DIR_FALLBACK)
    for c in candidates:
        if c and os.path.isfile(os.path.join(c, "rdk_compat.py")):
            return c
    return PROJECT_DIR_FALLBACK

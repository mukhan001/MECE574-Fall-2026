"""config.py - Central configuration for the "Dual Robot Laser Marking Based on
Plate Color" RoboDK project

Every value that change lives here: colour -> text mapping,
plate and cell dimensions, robot placement, speeds and validation tolerances.
All lengths are in millimetres, all angles in degrees, colours are RGB in 0..1."""

import os

# 1) COLOUR -> TEXT MAPPING  (edit here to change colours or texts)

COLOR_TEXT_MAP = [
    {"name": "RED",   "rgb": (0.85, 0.10, 0.10), "text": "MECE 574"},
    {"name": "GREEN", "rgb": (0.10, 0.65, 0.20), "text": "ROBOTICS"},
]

COLOR_MATCH_TOLERANCE = 0.25

INFEED_PLATES = [
    {"name": "Plate_01", "rgb": (0.85, 0.10, 0.10)},   # red plate
    {"name": "Plate_02", "rgb": (0.10, 0.65, 0.20)},   # green plate
]
# Optional third plate with an undefined colour, to demonstrate the error path.
INCLUDE_UNKNOWN_COLOR_PLATE = False
UNKNOWN_PLATE = {"name": "Plate_03", "rgb": (0.15, 0.30, 0.85)}   # blue

# 2) PLATE AND MARKING AREA  (120 x 80 x 3 mm)

# Plate frame {P}: origin at the centre of the TOP surface, X:length, Y:width, Z:surface normal
PLATE_LENGTH = 120.0      # along plate X
PLATE_WIDTH = 80.0        # along plate Y
PLATE_THICKNESS = 3.0
GRIP_STRIP = 30.0         # strip at the -X edge reserved for the gripper jaws
EDGE_MARGIN = 8.0         # clearance from plate edges and from the grip strip

# Usable marking rectangle
MARK_X_MIN = -PLATE_LENGTH / 2 + GRIP_STRIP + EDGE_MARGIN
MARK_X_MAX = PLATE_LENGTH / 2 - EDGE_MARGIN
MARK_Y_MIN = -PLATE_WIDTH / 2 + EDGE_MARGIN
MARK_Y_MAX = PLATE_WIDTH / 2 - EDGE_MARGIN

# 3) TEXT PATH GENERATION

MAX_CHAR_HEIGHT = 14.0    # mm, cap height upper bound (text may be smaller)
LINE_SPACING = 1.5        # line pitch as a multiple of cap height
CHAR_SPACING = 0.0        # extra spacing between characters (font units)
CURVE_STEP_MAX = 2.0      # mm, re-sample long straight segments (visual trace)

# 4) LASER PROCESS

LASER_STANDOFF = 30.0     # mm, nozzle tip -> plate surface (focal distance)
LASER_APPROACH = 60.0     # mm, approach/retract height of the focal point
LASER_LIFT = 8.0          # mm, lift between strokes (laser OFF travel)
MARKING_SPEED = 25.0      # mm/s, laser ON
TRAVEL_SPEED = 120.0      # mm/s, laser OFF linear travel
TRACE_COLOR = (0.08, 0.08, 0.08, 1.0)   # colour of the marked lines
TRACE_WIDTH = 0.8         # mm, width of the visual burn mark
TRACE_HEIGHT = 0.15       # mm, the mark is a thin strip on top of the surface

# 5) CELL LAYOUT (world frame: origin at R1 base, Z up, table top at Z = 0)

# Robot 1 = UR10 (reach 1300 mm, payload 10 kg) handles the plate,Robot 2 = UR5  (reach 850 mm) carries the laser marking head.
R1_NAME = "R1_PlateHandler"
R2_NAME = "R2_LaserMarker"
R1_BASE_XYZ_RZ = (0.0, 0.0, 0.0, 0.0)          # x, y, z, rotation about Z
R2_BASE_XYZ_RZ = (1250.0, 0.0, 0.0, 180.0)     # facing R1

TABLE_X = (-450.0, 1650.0)
TABLE_Y = (-800.0, 800.0)
TABLE_THICKNESS = 40.0
TABLE_HEIGHT = 750.0

NEST_HEIGHT = 250.0       # plate support pedestal height (top at Z = 250)
NEST_SIZE_X = 75.0        # support under plate X in [-25, 50]: leaves the
NEST_OFFSET_X = 12.5      # grip strip free for the lower jaw
NEST_SIZE_Y = 60.0

# Plate centre positions (world) - plates lie flat, plate X = world X
INFEED_SLOTS = [(620.0, -380.0), (620.0, -580.0), (820.0, -480.0)]
OUTFEED_SLOTS = [(620.0, 380.0), (620.0, 580.0), (820.0, 480.0)]

# Plate pose while being marked (held by R1), world frame
MARK_PLATE_XYZ = (700.0, 0.0, 420.0)

# Shared work zone: R2 must be outside before R1 moves the plate
SHARED_ZONE_X_MIN = 560.0
SHARED_ZONE_X_MAX = 900.0

# 6) GRIPPER (R1) AND LASER HEAD (R2) GEOMETRY

GRIPPER_TCP_Z = 150.0     # flange -> TCP distance (TCP = centre between jaws)
GRIP_DEPTH = 12.0         # TCP lies 12 mm inside the plate from the -X edge
GRIP_APPROACH = 70.0      # approach/retreat distance along tool -Z
LIFT_HEIGHT = 60.0        # lift after pick / before place
LASER_BODY_LENGTH = 110.0 # flange -> nozzle tip
# Laser TCP = focal point, which must lie ON the plate surface while marking
LASER_TCP_Z = LASER_BODY_LENGTH + LASER_STANDOFF

# 7) ROBOT SPEEDS

R1_LINEAR_SPEED = 200.0   # mm/s
R1_JOINT_SPEED = 60.0     # deg/s
R1_LINEAR_ACCEL = 600.0   # mm/s^2
R1_JOINT_ACCEL = 120.0    # deg/s^2
R2_JOINT_SPEED = 60.0
R2_LINEAR_ACCEL = 600.0
R2_JOINT_ACCEL = 120.0

# Home positions are defined as TCP poses (world) and converted with IK when
# the station is built; the seeds select the arm configuration.
R1_HOME_TCP_XYZ = (520.0, 0.0, 650.0)     # gripper horizontal, pointing +X
R2_HOME_TCP_XYZ = (1040.0, 0.0, 590.0)    # laser pointing down, outside zone
R1_IK_SEED = [0.0, -90.0, 90.0, -90.0, -90.0, 0.0]
R2_IK_SEED = [0.0, -90.0, 90.0, -90.0, -90.0, 0.0]
# Preferred arm configuration for joint moves: allowed (shoulder J2, elbow J3)
# ranges in degrees. Keeps the "elbow-up" family and avoids branch flips.
IK_PREFERRED = {
    "R1": ((-150.0, -20.0), (10.0, 170.0)),
    "R2": ((-180.0, -20.0), (10.0, 170.0)),
}

# 8) SIMULATION AND VALIDATION

SIMULATION_SPEED = 3.0        # RoboDK simulation speed factor (1 = real time)
CHECK_COLLISIONS = True       # collision checking stays ON during the cycle
MOVEL_TEST_STEP_MM = 1.0      # step for MoveL_Test path checks
MOVEJ_TEST_STEP_DEG = 1.0     # step for MoveJ_Test path checks
MOVE_TIMEOUT_S = 120.0        # max time for one executed move
MAX_JOINT_JUMP_LINEAR = 30.0  # deg, flag config flips along linear moves
JOINT_LIMIT_MARGIN = 5.0      # deg, warn when closer than this to a limit

# 9) FILES

SRC_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SRC_DIR)
ASSETS_DIR = os.path.join(PROJECT_DIR, "assets")
LOG_DIR = os.path.join(PROJECT_DIR, "logs")
STATION_FILE = os.path.join(PROJECT_DIR, "DualRobotLaserMarking.rdk")
R1_ROBOT_FILE = os.path.join(ASSETS_DIR, "UR10.robot")
R2_ROBOT_FILE = os.path.join(ASSETS_DIR, "UR5.robot")

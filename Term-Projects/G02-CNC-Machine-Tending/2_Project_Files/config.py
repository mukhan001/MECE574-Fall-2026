"""Single source of truth for the CNC machine tending cell.

Every dimension, pose, process value and speed lives here, so the RoboDK station
(build_station.py), the robot targets (targets.py), the virtual PLC (plc.py) and the
offline simulation all use the same numbers.

World frame: floor at z = 0, robot axis at (0, 0), +x towards the machining centre,
-x towards the lathe, -y towards the operator side (infeed / outfeed). mm, deg, s.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RESULTS = os.path.join(HERE, "results")
RUNS = os.path.join(RESULTS, "runs")
FIGS = os.path.join(RESULTS, "figs")

STATION_NAME = "CNC Machine Tending Cell"
STATION_FILE = os.path.join(HERE, "CNC Machine Tending Cell.rdk")

# =============================================================== robot
ROBOT_FILE = os.path.join(HERE, "robot_models", "Fanuc-M-20iD-25.robot")
ROBOT_NAME = "FANUC M-20iD/25"
PEDESTAL_TOP = 400.0          # robot feet stand on the pedestal
ROBOT_RZ = -90.0              # base rotation: J1 = 0 faces the operator side (-y)
ROBOT_J2_HEIGHT = 425.0       # feet -> J2 axis (FANUC base frame is at J2 height)

# speeds (RoboDK setSpeed: linear mm/s, joint deg/s, linear mm/s2, joint deg/s2)
SPEED_JOINT = 150.0
ACCEL_JOINT = 400.0
SPEED_LIN = 800.0             # linear moves through the machine doors
ACCEL_LIN = 2000.0
SPEED_SLOW = 150.0            # last 100-200 mm: grasp, insert, release
SPEED_AIR = 120.0             # pass under the air-blow nozzle

# =============================================================== twin gripper
# Two Robotiq 2F-140 grippers on a V bracket, +-45 deg from the flange axis (90 deg
# apart). Turning J6 by 180 deg puts gripper B exactly where gripper A was: the
# "swap" at a machine is a single J6 rotation, no tool change.
FLANGE_ADAPTER = 30.0         # flange adapter plate thickness
BRACKET_APEX = 110.0          # flange -> V apex along the flange z axis
V_ANGLE = 45.0                # each gripper axis vs. the flange axis
GRIPPER_BODY = 150.0          # housing length along the gripper axis
FINGER_LEN = 70.0             # fingers beyond the housing
TCP_FROM_TIP = 30.0           # TCP = centre of the finger pads, 30 mm inside the tips
GRIP_LEN = GRIPPER_BODY + FINGER_LEN - TCP_FROM_TIP   # apex -> TCP (190 mm)
TOOL_A = "Gripper A"
TOOL_B = "Gripper B"

# =============================================================== part
PART_D_RAW = 50.0             # C45 blank
PART_D = 48.0                 # turned diameter (OP10)
PART_L = 120.0
PART_MASS = 1.85              # kg
GRASP_Z = PART_L - TCP_FROM_TIP   # TCP on the part axis, 30 mm from the gripped end

# =============================================================== process (OP10 / OP20)
NOMINAL_D = 48.000
TOL = 0.020                   # +-0.020 mm
DEV_MEAN = 0.005              # first-pass diameter error ~ N(mean, sigma)
DEV_SIGMA = 0.010
REWORK_SIGMA = 0.008          # after the correction pass ~ N(0, sigma)
GAUGE_NOISE = 0.0004          # laser micrometer repeatability (1 sigma) << 0.004 mm (10:1 rule)
OVALITY = 0.0015              # 2-lobe ovality amplitude; cancels in the mean of 0/60/120 deg
MAX_REWORK = 1                # a part may be reworked once, then it is scrap
INSPECT_ANGLES = (0.0, 60.0, 120.0)

OP10_TIME = 45.0              # lathe: turn Ø48 (s)
OP10_REWORK_TIME = 20.0       # lathe: correction (finishing) pass only
OP20_TIME = 40.0              # machining centre: mill flat + drill
DWELL_GRIP = 0.4              # gripper close / open
DWELL_CLAMP = 0.6             # chuck / vise clamp or unclamp
DWELL_MEASURE = 0.4           # one laser micrometer reading
DOOR_TIME = 2.5               # automatic door open / close

# forced parts for the demo video (--demo), the same in every scenario. Without forcing,
# a short run rarely shows a rework (6.7 % of parts) and almost never a failed one
# (6.7 % x 1.2 %). Part id -> first-pass deviation (mm) / deviation after the rework pass:
#   part 1  +0.006                    good first time        -> VMC -> outfeed
#   part 2  +0.032, rework +0.004     rework works           -> tray -> lathe -> VMC -> outfeed
#   part 3  +0.029, rework +0.026     rework does not hold   -> tray -> lathe -> reject bin
#   part 4  -0.028                    undersize, no fix      -> reject bin
# --parts 3 shows the first three stories only, --parts 4 also the undersize part.
DEMO_FORCED = {1: +0.006, 2: +0.032, 3: +0.029, 4: -0.028}
DEMO_REWORK_RESULT = {2: +0.004, 3: +0.026}
DEMO_STORY = {1: "good", 2: "rework -> good", 3: "rework fails -> scrap", 4: "undersize -> scrap"}

# =============================================================== machines
MACHINE_FRONT = 1000.0        # |x| of the machine fronts (door plane)
MACHINE_BACK = 2900.0
MACHINE_Y = (-600.0, 900.0)
MACHINE_H = 2000.0
DOOR_OPEN_Y = (-250.0, 650.0)     # door opening (y range) in the front wall
DOOR_OPEN_Z = (400.0, 1800.0)
DOOR_SLIDE = 920.0            # door travels +y by this much to open
DOOR_GAP = 25.0               # door panel runs 25 mm in front of the front wall
ZONE_MARGIN = 0.0             # robot "inside the machine" = any point beyond the door plane

# lathe (OP10): spindle axis along world y, chuck face looking to +y
X_CHUCK = -1400.0
Z_SPINDLE = 1150.0
Y_CHUCK_FACE = -50.0
JAW_DEPTH = 40.0              # the part goes 40 mm into the jaws
Y_PART_BOTTOM = Y_CHUCK_FACE - JAW_DEPTH     # = -90; part axis +y from here
LATHE_PULL = 100.0            # TCP backs off 100 mm along the spindle axis before swapping

# machining centre (OP20): part standing in a vise
X_VISE = 1320.0
Y_VISE = 100.0
Z_VISE_SEAT = 960.0           # part bottom
VMC_ABOVE = 150.0             # TCP lift above the grasp height before swapping

# =============================================================== operator side
PLATE_Z = 800.0               # infeed / outfeed / tray: parts stand on z = 800
GRID_ROWS, GRID_COLS, GRID_PITCH = 4, 5, 90.0
INFEED_XY = (-330.0, -950.0)
OUTFEED_XY = (330.0, -950.0)
TRAY_XY = (760.0, -950.0)
TRAY_SLOTS = 4
TRAY_PITCH = 95.0
REJECT_XY = (1150.0, -950.0)
REJECT_SIZE = (360.0, 360.0, 600.0)
APPROACH_DZ = 200.0           # vertical approach above the operator-side stations

# inspection station (laser micrometer + air blow), next to the lathe.
# The light curtain is horizontal (z = Z_BEAM): emitter at x - 80, receiver at x + 80,
# scanning along y. Gripper B lowers the part vertically into it, so the shadow width
# is the diameter, and turns it about its axis for the 0 / 60 / 120 deg readings.
# The air-blow nozzle sits on the receiver housing and blows across the part while it
# is lowered into the beam (chips / coolant off the measuring zone).
INSP_XY = (-800.0, -800.0)
Z_BEAM = 1050.0
BEAM_SIZE = (160.0, 90.0, 6.0)    # (x, y, z): light travels along x, 90 mm scan field
MICROMETER_GAP = 160.0        # free space between emitter and receiver
BEAM_CUT_Z = 25.0             # beam crosses the part 25 mm above its free end
INSP_LIFT = 200.0             # vertical approach above the measuring position
AIR_NOZZLE_Z = Z_BEAM + 45.0  # air jet height (the part is lowered through it)

# home: gripper A pointing down above the operator side
HOME_XYZ = (0.0, -700.0, 1350.0)

# =============================================================== fence / safety
FENCE_X = (-3200.0, 3200.0)
FENCE_Y = (-1350.0, 1750.0)
FENCE_H = 2000.0
LIGHT_CURTAIN_X = (-700.0, 1400.0)   # operator access to infeed / outfeed / tray / reject bin

# =============================================================== motion planning (offline model)
PLAN_CLEARANCE = 10.0         # transfer moves keep 10 mm from every obstacle (capsules are already conservative)
PLAN_STEP_DEG = 1.0           # joint-path sampling of the checks (about 35 mm at full reach)
TUCK_J2 = (-10.0, -30.0)      # via points: J2 pulled back to these angles
STATION_CLEARANCE = 40.0      # preferred static clearance when choosing the roll at a station

# =============================================================== run
# laser micrometer part-in-beam signal in RoboDK: "collision" = RDK.Collision(beam, part)
# decides (pose test logged as cross-check); "pose" = fallback if self_test.py reports that
# the collision check does not see the held part
BEAM_SENSOR = "collision"
SIM_SPEED = 5.0               # RoboDK simulation speed factor
SCAN_SLEEP = 0.005            # real seconds between PLC scans while the robot moves
DEFAULT_SEED = 574
MAX_PARTS_ROBODK = GRID_ROWS * GRID_COLS   # parts that physically fit in the infeed

# RoboDK station item "ResetCell".
# Thin starter: runs src/reset_cell.py from the project folder, i.e. the folder
# that contains the opened DualRobotLaserMarking.rdk (fallback: the folder
# stored in the station parameter PROJECT_DIR by build_station.py).
# The station therefore always uses the current source files on disk;
# editing src/*.py needs no rebuild.
import os
import runpy
import sys
from robodk import robolink

RDK = robolink.Robolink()
candidates = [RDK.getParam("PATH_OPENSTATION")]
try:
    candidates.append(RDK.ActiveStation().getParam("PROJECT_DIR"))
except Exception:
    pass
script = None
for d in candidates:
    if d and os.path.isfile(os.path.join(str(d), "src", "reset_cell.py")):
        script = os.path.join(str(d), "src", "reset_cell.py")
        break
if script is None:
    RDK.ShowMessage("src/reset_cell.py not found. Open DualRobotLaserMarking.rdk from the project folder.", True)
    sys.exit(1)
sys.path.insert(0, os.path.dirname(script))
runpy.run_path(script, run_name="__main__")

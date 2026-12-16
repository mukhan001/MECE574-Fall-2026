"""
prepare_assets.py - One-time step: collect the robot model files used by the
project into the local "assets" folder so build_station.py does not depend on
other stations or on an internet connection.

  * UR10.robot : copied from the RoboDK installation library
                 (Library/01-Robot painting/Parts/UR10.robot)
  * UR5.robot  : exported (Item.Save) from a robot item named "UR5" in the
                 currently open station, if the file is not already present.

Alternative (manual): File > Open online library, download UR10 and UR5 and
save them in the assets folder with these names.
"""
import os, shutil, sys
from robodk import robolink

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import config

RDK = robolink.Robolink()
os.makedirs(config.ASSETS_DIR, exist_ok=True)
report = []

lib = RDK.getParam("PATH_LIBRARY")
src_ur10 = os.path.join(lib, "01-Robot painting", "Parts", "UR10.robot")
if not os.path.isfile(config.R1_ROBOT_FILE):
    shutil.copyfile(src_ur10, config.R1_ROBOT_FILE)
    report.append("copied " + src_ur10)

if not os.path.isfile(config.R2_ROBOT_FILE):
    ur5 = RDK.Item("UR5", robolink.ITEM_TYPE_ROBOT)
    if not ur5.Valid():
        raise LookupError("No robot named UR5 in the open station; download UR5 manually into assets/")
    ur5.Save(config.R2_ROBOT_FILE)
    report.append("exported UR5 to " + config.R2_ROBOT_FILE)

report.append("assets: " + ", ".join(sorted(os.listdir(config.ASSETS_DIR))))
os.makedirs(config.LOG_DIR, exist_ok=True)
with open(os.path.join(config.LOG_DIR, "prepare_assets.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))

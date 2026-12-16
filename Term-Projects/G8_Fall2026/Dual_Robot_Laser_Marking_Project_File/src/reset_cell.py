"""
reset_cell.py - Puts the cell back to its initial state:
  * removes plates (and their marking traces) and generated programs/targets
  * creates fresh plates on the infeed nests with the colours from config
  * robots to home, laser OFF, handshake signals cleared
  * collision exceptions for the intended contacts of each plate

Run from RoboDK (double-click "ResetCell") before every demo.
"""
import os
import shutil
import sys


def _src_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    if os.path.isfile(os.path.join(here, "config.py")):
        return here
    from robodk import robolink              # embedded copy run from a temp folder
    return os.path.join(robolink.Robolink().getParam("PATH_OPENSTATION"), "src")


SRC = _src_dir()
sys.dont_write_bytecode = True                       # always use the current .py files
shutil.rmtree(os.path.join(SRC, "__pycache__"), ignore_errors=True)
sys.path.insert(0, SRC)

from robodk import robolink
from robodk.robomath import eye

import config
import cell


def reset(RDK=None):
    RDK = RDK or robolink.Robolink()
    RDK.Render(False)
    # 1) remove previous plates, generated programs and target folders
    world = cell.item(RDK, "World_Ref", robolink.ITEM_TYPE_FRAME)
    # Delete the marking-trace objects first, then the plates, each from a
    # fresh item list: touching an item whose parent was already deleted
    # (e.g. Plate_01_Marking after Plate_01) blocked the API in RoboDK 6.1.1.
    for suffix_is_marking in (True, False):
        for it in RDK.ItemList(robolink.ITEM_TYPE_OBJECT):
            nm = it.Name()
            if nm.startswith("Plate_") and nm.endswith("_Marking") == suffix_is_marking:
                # a plate may still hang below the gripper (aborted cycle)
                if it.Parent().Type() == robolink.ITEM_TYPE_TOOL:
                    it.setParentStatic(world)
                it.Delete()
    for it in RDK.ItemList(robolink.ITEM_TYPE_PROGRAM):
        if it.Name().startswith("Plate_"):
            it.Delete()
    for it in RDK.ItemList(robolink.ITEM_TYPE_FRAME):
        if it.Name().startswith("Targets_Plate_"):
            it.Delete()

    r1 = cell.item(RDK, config.R1_NAME, robolink.ITEM_TYPE_ROBOT)
    r2 = cell.item(RDK, config.R2_NAME, robolink.ITEM_TYPE_ROBOT)
    grip = cell.item(RDK, "R1_EdgeGripper", robolink.ITEM_TYPE_TOOL)
    beam = cell.item(RDK, "R2_LaserBeam")
    nests = [it for it in RDK.ItemList(robolink.ITEM_TYPE_OBJECT) if "_Nest_" in it.Name()]

    # 2) robots home, laser off, signals cleared
    r1.setJoints(r1.JointsHome())
    r2.setJoints(r2.JointsHome())
    beam.setVisible(False)
    for p in ("SIG_PLATE_READY", "SIG_R2_CLEAR", "LASER_ON"):
        RDK.setParam(p, "0")
    RDK.setParam("CELL_STATE", "RESET")

    # 3) new plates on the infeed nests (geometry in plate frame {P})
    plates = list(config.INFEED_PLATES)
    if config.INCLUDE_UNKNOWN_COLOR_PLATE:
        plates.append(config.UNKNOWN_PLATE)
    L, W, T = config.PLATE_LENGTH, config.PLATE_WIDTH, config.PLATE_THICKNESS
    created = []
    for i, spec in enumerate(plates, start=1):
        slot = cell.item(RDK, "Infeed_Slot_%d" % i, robolink.ITEM_TYPE_FRAME)
        plate = RDK.AddShape(cell.tris_mat(cell.box_tris(-L / 2, L / 2, -W / 2, W / 2, -T, 0)))
        plate.setName(spec["name"])
        plate.setParent(slot)
        plate.setPose(eye())
        plate.setColor(list(spec["rgb"]) + [1.0])
        # intended contacts: plate resting on the nests, plate between the jaws
        for n in nests:
            RDK.setCollisionActivePair(robolink.COLLISION_OFF, plate, n)
        RDK.setCollisionActivePair(robolink.COLLISION_OFF, plate, grip)
        created.append(spec["name"])
    RDK.Render(True)
    RDK.ShowMessage("Cell reset: plates %s on infeed" % ", ".join(created), False)
    return created


if __name__ == "__main__":
    reset()

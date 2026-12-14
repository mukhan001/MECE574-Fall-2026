"""reset_cell.py - Put every part back on the input pallet, open the doors, robot to home."""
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

from rdk_compat import Robolink
import cell_controller
sup = cell_controller.RobotSupervisor(Robolink(), "dynamic")
sup.reset_cell()
print("Cell reset")

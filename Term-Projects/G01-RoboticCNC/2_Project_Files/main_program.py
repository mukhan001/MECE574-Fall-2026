"""main_program.py - MAIN PROGRAM of the project.

Runs the whole job twice with exactly the same parts and machining times:
  1) the EVENT-DRIVEN controller (dynamic scheduler),
  2) the SEQUENTIAL baseline (fixed CNC1, CNC2 order),
then compares them (results/comparison.md) and shows the result in a message.
Each run resets the cell, processes all parts and stops by itself.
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

import cell_controller
import compare_results
from rdk_compat import Robolink

summaries = {}
for policy in ("dynamic", "sequential"):
    print("=" * 70)
    print("MAIN PROGRAM: running the %s controller" % policy)
    summaries[policy] = cell_controller.run(policy)

compare_results.main()
d, s = summaries["dynamic"], summaries["sequential"]
gain = 100.0 * (s["makespan_s"] - d["makespan_s"]) / s["makespan_s"]
msg = ("MAIN PROGRAM finished (%d parts, same job for both controllers)\n\n"
       "Makespan:          dynamic %.1f s   |   sequential %.1f s   (%.1f %% shorter)\n"
       "Robot utilization: dynamic %.1f %%   |   sequential %.1f %%\n"
       "CNC1 idle:         dynamic %.1f s   |   sequential %.1f s\n"
       "CNC2 idle:         dynamic %.1f s   |   sequential %.1f s\n\n"
       "Details: results/comparison.md"
       % (d["parts_finished"], d["makespan_s"], s["makespan_s"], gain,
          d["robot_utilization_pct"], s["robot_utilization_pct"],
          d["machine_idle_s"]["CNC1"], s["machine_idle_s"]["CNC1"],
          d["machine_idle_s"]["CNC2"], s["machine_idle_s"]["CNC2"]))
print(msg)
Robolink().ShowMessage(msg)

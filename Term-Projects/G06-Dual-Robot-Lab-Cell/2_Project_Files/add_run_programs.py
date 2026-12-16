# Adds double-clickable "Run ..." Python programs to the open station and saves it as MECE574_Lab_Cell.rdk.
# Each program finds the code folder next to the .rdk (or 04_RoboDK_ve_Kod beside it) and starts run_in_station.py.
#   python3 add_run_programs.py [output.rdk]
import os, sys
from robodk.robolink import Robolink, ITEM_TYPE_PROGRAM_PYTHON, ITEM_TYPE_ROBOT
import lab_sim as Z
D = os.path.dirname(os.path.abspath(__file__)); out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(D, "MECE574_Lab_Cell.rdk")
RUNS = [("Run S3 with faults (demo)", "S3F"), ("Run S1 sequential", "S1"), ("Run S2 event-driven", "S2"), ("Run S3 STAT priority", "S3"), ("Run S3 without wrist camera", "S3_nocorr")]
LAUNCHER = '''# MECE574 lab cell: plays scenario {mode} in this station (double-click or right-click > Run).
import os, sys
from robodk.robolink import Robolink
RDK = Robolink()
base = RDK.getParam("PATH_OPENSTATION") or ""
for d in (base, os.path.join(base, "04_RoboDK_ve_Kod"), os.path.dirname(base), os.path.expanduser("~/Desktop/MECE 574 SON HAL\\u0130/04_RoboDK_ve_Kod")):
    if d and os.path.exists(os.path.join(d, "run_in_station.py")):
        break
else:
    RDK.ShowMessage("MECE574 code folder (run_in_station.py) not found next to this .rdk file.")
    raise SystemExit
os.chdir(d); sys.path.insert(0, d); sys.argv = ["run_in_station.py", "{mode}", "{speed}"]
exec(open(os.path.join(d, "run_in_station.py"), encoding="utf-8").read(), {{"__name__": "__main__"}})
'''
RDK = Robolink(); tmp = os.path.join(D, "stl"); st = RDK.ActiveStation()
for it in RDK.ItemList(ITEM_TYPE_PROGRAM_PYTHON):
    if it.Name().startswith("Run "): it.Delete()
old = RDK.Item("Demo tubes")                # leftovers of a test run
if old.Valid(): old.Delete()
for n in ("R1", "R2"):                     # robots at their start pose, no frame axes
    r = RDK.Item(n, ITEM_TYPE_ROBOT); r.setJoints(Z.J["R1:SCAN" if n == "R1" else "R2:STAT0"][0]); r.setVisible(True, False); RDK.Item(n+" gripper").setVisible(True, False)
for name, mode in RUNS:
    f = os.path.join(tmp, name.replace(" ", "_").replace("(", "").replace(")", "")+".py")
    open(f, "w", encoding="utf-8").write(LAUNCHER.format(mode=mode, speed=8))
    p = RDK.AddFile(f); p.setName(name); os.remove(f)
RDK.Save(out, st); print("saved", out, [p.Name() for p in RDK.ItemList(ITEM_TYPE_PROGRAM_PYTHON)])

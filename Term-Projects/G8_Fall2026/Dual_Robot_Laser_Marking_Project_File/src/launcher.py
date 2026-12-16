# Development launcher: runs the script whose absolute path is stored in the
# RoboDK parameter "RUN_SCRIPT". stdout/stderr go to logs/launcher_out.txt.
import os, sys, runpy, traceback, time
from robodk import robolink

RDK = robolink.Robolink()
path = RDK.getParam("RUN_SCRIPT")
logdir = os.path.join(os.path.dirname(os.path.dirname(path)), "logs") if path else os.getcwd()
os.makedirs(logdir, exist_ok=True)
out = open(os.path.join(logdir, "launcher_out.txt"), "w", buffering=1)
sys.stdout = sys.stderr = out
print(time.strftime("%H:%M:%S"), "START", path)
try:
    sys.path.insert(0, os.path.dirname(path))
    runpy.run_path(path, run_name="__main__")
    print(time.strftime("%H:%M:%S"), "DONE")
except SystemExit:
    print(time.strftime("%H:%M:%S"), "DONE (exit)")
except Exception:
    print(time.strftime("%H:%M:%S"), "ERROR")
    traceback.print_exc()
out.flush()

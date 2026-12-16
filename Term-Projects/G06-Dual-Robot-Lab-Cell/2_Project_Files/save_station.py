# Builds the final station in RoboDK and saves it as MECE574_Lab_Cell.rdk (needs an activated RoboDK license to save).
#   python3 save_station.py [rack_seed]
import sys, view
from lab_station import *
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1
RDK, R, T, P = build(seed); RDK.setViewPose(view.look(**view.VIEW))
out = os.path.join(D, "MECE574_Lab_Cell.rdk"); RDK.Save(out); print("saved", out)

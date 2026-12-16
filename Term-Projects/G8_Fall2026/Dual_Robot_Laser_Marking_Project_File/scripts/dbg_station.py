import time
from robodk import robolink
from robodk.robomath import eye
def p(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)
RDK = robolink.Robolink()
p("connected", RDK.ActiveStation().Name())
st = RDK.AddStation("DbgStation")
p("added", st.Name(), st.Type())
p("active now", RDK.ActiveStation().Name())
f = RDK.AddFrame("F1", st)
p("frame", f.Valid())
f.setPose(eye())
p("pose ok")

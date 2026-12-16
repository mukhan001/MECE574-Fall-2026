# Debug: where does MoveL_Test / MoveJ_Test leave R2 (before we restore q0)?
import time
from robodk import robolink
from robodk.robomath import transl
RDK = robolink.Robolink()
r2 = RDK.Item("R2_LaserMarker", robolink.ITEM_TYPE_ROBOT)
tool = RDK.Item("R2_LaserHead", robolink.ITEM_TYPE_TOOL)
world = RDK.Item("World_Ref", robolink.ITEM_TYPE_FRAME)
r2.setPoseFrame(world); r2.setPoseTool(tool)
home = r2.Joints().list()
q0 = [168.5, -76.3, 55.3, -69.0, -90.0, 78.5]
r2.setJoints(q0)
T0 = r2.Pose()
print("q0", [round(v,1) for v in r2.Joints().list()], "pos", [round(v,1) for v in T0.Pos()])
for d in (2.0, 10.0):
    T = transl(d, 0, 0) * T0
    res = r2.MoveL_Test(q0, T, 1.0)
    qa = r2.Joints().list()
    print("MoveL_Test +%gmm res=%d joints_after=%s" % (d, res, [round(v,1) for v in qa]))
    r2.setJoints(q0)
q1 = list(q0); q1[0] += 3
res = r2.MoveJ_Test(q0, q1, 1.0)
print("MoveJ_Test res=%d joints_after=%s" % (res, [round(v,1) for v in r2.Joints().list()]))
r2.setJoints(home)

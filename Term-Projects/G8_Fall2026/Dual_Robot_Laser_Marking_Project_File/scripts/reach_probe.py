import os, sys, math, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
from robodk import robolink, robomath
from robodk.robomath import transl, rotx, roty, rotz, invH
import config, cell
RDK = robolink.Robolink()
r1 = RDK.Item(config.R1_NAME, robolink.ITEM_TYPE_ROBOT); r2 = RDK.Item(config.R2_NAME, robolink.ITEM_TYPE_ROBOT)
g = RDK.Item("R1_EdgeGripper", robolink.ITEM_TYPE_TOOL); l = RDK.Item("R2_LaserHead", robolink.ITEM_TYPE_TOOL)
print("r1 base", cell.pose_xyz(r1.Parent().PoseAbs()), "r2 base", cell.pose_xyz(r2.Parent().PoseAbs()))
print("r1 joints", r1.Joints().list(), "fk flange(base)", cell.pose_xyz(r1.SolveFK(r1.Joints())))
print("g tool", cell.pose_xyz(g.PoseTool()), "l tool", cell.pose_xyz(l.PoseTool()))
def test(rob, tool, T, label):
    B = rob.Parent().PoseAbs()
    F = invH(B) * T * invH(tool.PoseTool())
    sols = rob.SolveIK_All(F)
    n = 0
    try:
        n = sols.size(1) if sols.size(0) >= 6 else 0
    except Exception as e:
        n = str(e)
    q = rob.SolveIK(F, config.R1_IK_SEED).list()
    print(label, "T", cell.pose_xyz(T), "flange(base)", cell.pose_xyz(F), "nsol", n, "q", [round(v,1) for v in q])
for x in (380, 500, 600):
    for z in (400, 520, 650):
        test(r1, g, transl(x, 0, z) * roty(math.pi/2), "R1home x%d z%d" % (x, z))
G = cell.T_P_G()
top = config.NEST_HEIGHT + config.PLATE_THICKNESS
for i, s in enumerate(config.INFEED_SLOTS):
    test(r1, g, cell.plate_pose_at(s, top) * G, "R1 pick%d" % i)
for i, s in enumerate(config.OUTFEED_SLOTS):
    test(r1, g, cell.plate_pose_at(s, top) * G, "R1 place%d" % i)
test(r1, g, cell.mark_plate_pose() * G, "R1 mark")
M = cell.mark_plate_pose()
for (x, y) in ((-22, -32), (52, 32), (15, 0)):
    test(r2, l, M * cell.T_P_L(x, y), "R2 mark %d,%d" % (x, y))
for x in (1000, 1060):
    for z in (450, 560):
        test(r2, l, transl(x, 0, z) * rotx(math.pi), "R2home x%d z%d" % (x, z))

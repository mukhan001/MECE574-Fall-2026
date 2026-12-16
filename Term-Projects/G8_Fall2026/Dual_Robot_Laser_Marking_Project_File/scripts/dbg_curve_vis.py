from robodk import robolink
from robodk.robomath import Mat
RDK = robolink.Robolink()
p = RDK.Item("Plate_01", robolink.ITEM_TYPE_OBJECT)
T = p.Pose()
pts = [T * [-20, -20, 1.0], T * [40, 20, 1.0], T * [40, -20, 1.0]]
c = RDK.AddCurve(Mat(pts).tr(), p, True, robolink.PROJECTION_NONE)
p.setColorCurve([0, 0, 0, 1])
print("added", c.Valid() if c else c)

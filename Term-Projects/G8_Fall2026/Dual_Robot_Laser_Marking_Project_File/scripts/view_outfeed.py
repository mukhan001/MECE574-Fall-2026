import math
from robodk import robolink
from robodk.robomath import transl, rotx, rotz, invH
RDK = robolink.Robolink()
for f in RDK.ItemList(robolink.ITEM_TYPE_FRAME):
    f.setVisible(True, 0)          # hide frame axes, keep children
for t in RDK.ItemList(robolink.ITEM_TYPE_TARGET):
    t.setVisible(False)
# OpenGL view: the camera looks along its -Z axis
cam = transl(640, 480, 253 + 420) * rotz(math.pi / 2)
RDK.setViewPose(invH(cam))
RDK.Render(True)

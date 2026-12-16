# View helper: camera behind R1 (negative world X), on the right side
# (negative world Y when looking towards R2), looking at the marking area.
# Run it any time, also while RunCell is running.
import math
from robodk import robolink
from robodk.robomath import Mat, invH
RDK = robolink.Robolink()
E = [-1500.0, -1600.0, 1900.0]     # eye position (world, mm)
C = [650.0, 0.0, 300.0]           # look-at point (marking area)


def norm(v):
    n = math.sqrt(sum(a * a for a in v))
    return [a / n for a in v]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


z = norm([e - c for e, c in zip(E, C)])     # the view camera looks along its -Z
x = norm(cross([0.0, 0.0, 1.0], z))
y = cross(z, x)
cam = Mat([[x[0], y[0], z[0], E[0]],
           [x[1], y[1], z[1], E[1]],
           [x[2], y[2], z[2], E[2]],
           [0, 0, 0, 1]])
RDK.setViewPose(invH(cam))
RDK.Render(True)

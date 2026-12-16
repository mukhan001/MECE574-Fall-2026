# Camera of the RoboDK main view used for the figures and the video (OpenGL convention: the camera looks along -z, y up).
import numpy as np
from robodk.robomath import Mat
def look(eye, at):
    e, a = np.array(eye, float), np.array(at, float); z = e-a; z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z); x /= np.linalg.norm(x); y = np.cross(z, x)
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, y, z, e
    return Mat(np.linalg.inv(M).tolist())
VIEW = dict(eye=(650, -3150, 2550), at=(650, 80, 0))

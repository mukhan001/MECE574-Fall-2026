"""
geometry.py - Triangle meshes for simple primitives (box, cylinder).

RoboDK's AddShape() takes a list of vertices grouped by triangles.
Each triangle is written counter-clockwise when seen from outside,
so the face normals point outwards and the shading looks right.
Pure Python, no RoboDK import, so it can be unit-tested anywhere.
"""
import math


def box(x0, x1, y0, y1, z0, z1):
    """Axis-aligned box -> list of 36 vertices (12 triangles)."""
    def v(x, y, z):
        return [x, y, z]
    quads = [
        (v(x0, y0, z0), v(x0, y1, z0), v(x1, y1, z0), v(x1, y0, z0)),  # -Z
        (v(x0, y0, z1), v(x1, y0, z1), v(x1, y1, z1), v(x0, y1, z1)),  # +Z
        (v(x0, y0, z0), v(x1, y0, z0), v(x1, y0, z1), v(x0, y0, z1)),  # -Y
        (v(x0, y1, z0), v(x0, y1, z1), v(x1, y1, z1), v(x1, y1, z0)),  # +Y
        (v(x0, y0, z0), v(x0, y0, z1), v(x0, y1, z1), v(x0, y1, z0)),  # -X
        (v(x1, y0, z0), v(x1, y1, z0), v(x1, y1, z1), v(x1, y0, z1)),  # +X
    ]
    tris = []
    for a, b, c, d in quads:
        tris += [a, b, c, a, c, d]   # split every quad into two triangles
    return tris


def box_c(cx, cy, cz, sx, sy, sz):
    """Box given by its centre and its full sizes."""
    return box(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, cz - sz / 2, cz + sz / 2)


def cylinder(cx, cy, z0, z1, r, n=28):
    """Vertical cylinder (axis along Z) with both caps."""
    tris = []
    for i in range(n):
        a0 = 2 * math.pi * i / n
        a1 = 2 * math.pi * (i + 1) / n
        p0 = [cx + r * math.cos(a0), cy + r * math.sin(a0)]
        p1 = [cx + r * math.cos(a1), cy + r * math.sin(a1)]
        # side quad
        tris += [[p0[0], p0[1], z0], [p1[0], p1[1], z0], [p1[0], p1[1], z1]]
        tris += [[p0[0], p0[1], z0], [p1[0], p1[1], z1], [p0[0], p0[1], z1]]
        # caps
        tris += [[cx, cy, z1], [p0[0], p0[1], z1], [p1[0], p1[1], z1]]
        tris += [[cx, cy, z0], [p1[0], p1[1], z0], [p0[0], p0[1], z0]]
    return tris


def transform(points, pose_list):
    """Apply a 4x4 pose (given as nested list, row-major) to a vertex list."""
    out = []
    for x, y, z in points:
        out.append([
            pose_list[0][0] * x + pose_list[0][1] * y + pose_list[0][2] * z + pose_list[0][3],
            pose_list[1][0] * x + pose_list[1][1] * y + pose_list[1][2] * z + pose_list[1][3],
            pose_list[2][0] * x + pose_list[2][1] * y + pose_list[2][2] * z + pose_list[2][3],
        ])
    return out


def rotz_list(deg, tx=0.0, ty=0.0, tz=0.0):
    """Row-major 4x4 pose: translation followed by a rotation about Z."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[c, -s, 0, tx], [s, c, 0, ty], [0, 0, 1, tz], [0, 0, 0, 1]]

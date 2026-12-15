import sys

from robodk.robolink import *
from robodk.robomath import *

RDK = Robolink()
STATION = RDK.ActiveStation()

FLOOR_Z = -110.0
CARTON_BOTTOM = -91.377
CARTON_X = 2441.921
CARDBOARD = [0.77, 0.60, 0.40, 1.0]
YELLOW = [1.0, 0.8, 0.0, 1.0]
LINE_RGB = {'yellow': [1.0, 0.8, 0.05, 1.0], 'red': [0.85, 0.12, 0.1, 1.0], 'green': [0.12, 0.65, 0.2, 1.0]}
LINE_Y = {'yellow': 334.343, 'red': -265.657, 'green': -865.657}


def box_tris(x0, y0, z0, x1, y1, z1):
    v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
         [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]
    tris = []
    for a, b, c, d in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]:
        tris += [v[a], v[b], v[c], v[a], v[c], v[d]]
    return tris


def add(name, parts, rgb, parent):
    tris = []
    for p in parts:
        tris += box_tris(*p)
    obj = RDK.AddShape(tris)
    obj.setName(name)
    obj.setParentStatic(parent)
    obj.setColor(rgb)
    obj.setVisible(True, False)
    return obj


def outline(cx, cy, w, h, t, z0, z1):
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    return [(x0, y0, z0, x1, y0 + t, z1), (x0, y1 - t, z0, x1, y1, z1),
            (x0, y0, z0, x0 + t, y1, z1), (x1 - t, y0, z0, x1, y1, z1)]


def build():
    old = RDK.Item('Environment', ITEM_TYPE_FRAME)
    if old.Valid() and old.Name() == 'Environment':
        old.Delete()
    env = RDK.AddFrame('Environment', STATION)
    env.setPose(eye(4))
    env.setVisible(True, False)

    add('Floor', [(-3400, -1700, FLOOR_Z - 20, 3900, 1500, FLOOR_Z)], [0.58, 0.58, 0.56, 1.0], env)
    add('Floor_Walkway', outline(250, -100, 7300, 3200, 250, FLOOR_Z, FLOOR_Z + 0.5), [0.46, 0.47, 0.47, 1.0], env)

    for name, (x, y) in {'R1': (-200, 0), 'R2': (2150, 600), 'R3': (2150, 0), 'R4': (2150, -600)}.items():
        add('Pedestal_' + name, [(x - 130, y - 130, FLOOR_Z + 0.5, x + 130, y + 130, -20.5),
                                 (x - 150, y - 150, -20.5, x + 150, y + 150, -0.5)], [0.22, 0.24, 0.27, 1.0], env)

    add('Plinth_C0', [(-2860, -390, FLOOR_Z + 0.5, -750, 230, -59.7)], [0.3, 0.32, 0.35, 1.0], env)

    for c, y in LINE_Y.items():
        x0, x1 = CARTON_X - 110, CARTON_X + 3 * 350 + 110
        add('Outfeed_Table_' + c.capitalize(), [(x0, y - 110, FLOOR_Z + 0.5, x1, y + 110, CARTON_BOTTOM - 0.5)],
            [0.62, 0.64, 0.67, 1.0], env)
        add('Line_Stripe_' + c.capitalize(), [(x0, y - 125, FLOOR_Z + 0.5, x1, y - 111, CARTON_BOTTOM - 0.5)],
            LINE_RGB[c], env)

    add('Marking_R1', outline(-200, 0, 900, 900, 50, FLOOR_Z, FLOOR_Z + 1), YELLOW, env)
    add('Marking_Packing', outline(2600, -130, 1500, 2200, 50, FLOOR_Z, FLOOR_Z + 1), YELLOW, env)

    x0, x1, y0, y1, h = -2950, 3800, -1600, 1400, 1100
    posts, panels, rails = [], [], []

    def fence(xa, ya, xb, yb):
        n = max(1, int(round(max(abs(xb - xa), abs(yb - ya)) / 1000.0)))
        for i in range(n + 1):
            x, y = xa + (xb - xa) * i / n, ya + (yb - ya) * i / n
            posts.append((x - 20, y - 20, FLOOR_Z + 0.5, x + 20, y + 20, FLOOR_Z + h))
        lo_x, hi_x = (xa - 4, xa + 4) if xa == xb else (min(xa, xb), max(xa, xb))
        lo_y, hi_y = (min(ya, yb), max(ya, yb)) if xa == xb else (ya - 4, ya + 4)
        panels.append((lo_x, lo_y, FLOOR_Z + 80, hi_x, hi_y, FLOOR_Z + h - 60))
        rails.append((lo_x - 8, lo_y - 8, FLOOR_Z + h - 60, hi_x + 8, hi_y + 8, FLOOR_Z + h - 20))

    fence(x0, y1, x1, y1)
    fence(x1, y0, x1, y1)
    add('Fence_Posts', posts, YELLOW, env)
    add('Fence_Rails', rails, YELLOW, env)
    add('Fence_Panels', panels, [0.55, 0.6, 0.65, 0.12], env)

    for n in ('Carton_Yellow', 'Carton_Red', 'Carton_Green'):
        it = RDK.Item(n, ITEM_TYPE_OBJECT)
        if it.Valid() and it.Name() == n:
            it.setColor(CARDBOARD)


def clean_display():
    RDK.Command('ShowCoords', '0')
    RDK.Command('ShowText', '0')
    RDK.Command('ColorBgTop', '#F4F6F8')
    RDK.Command('ColorBgBottom', '#C9D1D9')
    for t in RDK.ItemList(ITEM_TYPE_TARGET):
        t.setVisible(False)
    for p in RDK.ItemList(ITEM_TYPE_PROGRAM):
        p.setVisible(False)
    for f in RDK.ItemList(ITEM_TYPE_FRAME):
        f.setVisible(True, False)
    RDK.setViewPose(transl(-100, 250, -4600) * rotx(-1.0) * rotz(0.45) * transl(-450, 50, 0))
    RDK.Render(True)


if __name__ == '__main__':
    if '--view' not in sys.argv:
        build()
    clean_display()

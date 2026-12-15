"""Cell geometry as a list of solids (boxes and cylinders), built from config.py.

The same list is used twice:
  * build_station.py turns every solid into a RoboDK object (what you see)
  * sim_offline.py uses the 'obstacle' solids for its collision check (robot links
    and gripper as capsules against these boxes), so the offline run can prove that
    every robot motion is collision free without RoboDK.

kind:
  obstacle - fixed machine / station geometry the robot must never touch
  fixture  - chuck, vise, plates: parts touch them on purpose (not collision checked)
  visual   - decoration (stack lights, trims, light curtain, fence mesh)
  sensor   - the laser curtain (RoboDK collision check = part-in-beam signal)
  door     - the automatic doors (moved by the PLC)
"""
import math

import config as C

# colours (RGBA 0..1)
WHITE = [0.90, 0.91, 0.92, 1]
WALL = [0.88, 0.90, 0.93, 0.40]
TRIM = [0.16, 0.24, 0.40, 1]
DARK = [0.20, 0.20, 0.22, 1]
STEEL = [0.70, 0.72, 0.75, 1]
GLASS = [0.70, 0.85, 1.00, 0.30]
YELLOW = [0.97, 0.78, 0.05, 1]
FENCE = [0.35, 0.35, 0.38, 0.15]
RED = [0.75, 0.12, 0.12, 1]
FLOOR = [0.62, 0.64, 0.66, 1]
ORANGE = [0.95, 0.55, 0.08, 1]
GREEN = [0.25, 0.60, 0.30, 1]
BEAM = [1.0, 0.10, 0.10, 0.45]
AIR = [0.55, 0.80, 1.00, 0.35]
BIN = [0.30, 0.30, 0.33, 0.30]        # reject bin walls: see-through

# part colours by state (set by the PLC as the part moves through the process)
PART_COLORS = {
    "raw": [0.42, 0.38, 0.35, 1],       # mill-scale blank
    "turned": [0.80, 0.82, 0.86, 1],    # bright turned steel (OP10 done)
    "finished": [0.45, 0.62, 0.90, 1],  # OP20 done
    "rework": ORANGE,
    "scrap": RED,
}

# stack light colours by machine state
LIGHT_COLORS = {
    "EMPTY": [0.55, 0.55, 0.55, 1],
    "RUNNING": [0.10, 0.85, 0.20, 1],
    "DONE": [1.00, 0.75, 0.05, 1],
    "OPEN": [0.15, 0.45, 1.00, 1],      # door open, robot may enter
    "FAULT": [1.00, 0.10, 0.10, 1],
}


class Solid:
    """A named group of boxes / cylinders with one colour."""

    def __init__(self, name, kind, color, parent=None):
        self.name, self.kind, self.color, self.parent = name, kind, color, parent
        self.boxes = []        # (x0, y0, z0, x1, y1, z1)
        self.cyls = []         # (axis 'x'|'y'|'z', centre (x, y, z), radius, length)

    def box(self, x0, x1, y0, y1, z0, z1):
        self.boxes.append((min(x0, x1), min(y0, y1), min(z0, z1), max(x0, x1), max(y0, y1), max(z0, z1)))
        return self

    def boxc(self, cx, cy, z0, sx, sy, sz):
        return self.box(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, z0, z0 + sz)

    def cyl(self, axis, centre, r, length):
        """Cylinder whose axis starts at `centre` and runs `length` along +axis."""
        self.cyls.append((axis, tuple(centre), r, length))
        return self

    def aabbs(self):
        """Axis-aligned boxes for the collision check (cylinders -> bounding boxes)."""
        out = list(self.boxes)
        for axis, (x, y, z), r, L in self.cyls:
            if axis == "x":
                out.append((x, y - r, z - r, x + L, y + r, z + r))
            elif axis == "y":
                out.append((x - r, y, z - r, x + r, y + L, z + r))
            else:
                out.append((x - r, y - r, z, x + r, y + r, z + L))
        return [(min(a[0], a[3]), min(a[1], a[4]), min(a[2], a[5]),
                 max(a[0], a[3]), max(a[1], a[4]), max(a[2], a[5])) for a in out]


# ------------------------------------------------------------------ machines
def _machine(side, label):
    """Enclosure of the lathe (side -1) or VMC (side +1); door opening in the front wall."""
    s = side
    xf, xb = s * C.MACHINE_FRONT, s * C.MACHINE_BACK
    y0, y1 = C.MACHINE_Y
    oy0, oy1 = C.DOOR_OPEN_Y
    oz0, oz1 = C.DOOR_OPEN_Z
    H, t = C.MACHINE_H, 40.0
    xin = xf + s * t                                   # inner face of the front wall
    base = Solid(f"{label} base", "obstacle", WHITE).box(xf, xb, y0, y1, 0, 300)
    walls = Solid(f"{label} enclosure", "obstacle", WALL)
    walls.box(xf, xb, y0, y0 + t, 300, H).box(xf, xb, y1 - t, y1, 300, H)     # side walls
    walls.box(xb - s * t, xb, y0, y1, 300, H)                                  # back wall
    walls.box(xf, xb, y0, y1, H - t, H)                                        # roof
    front = Solid(f"{label} front", "obstacle", TRIM)
    front.box(xf, xin, y0, oy0, 300, H).box(xf, xin, oy1, y1, 300, H)          # pillars
    front.box(xf, xin, oy0, oy1, oz1, H).box(xf, xin, oy0, oy1, 300, oz0)      # lintel / sill
    panel = Solid(f"{label} control panel", "obstacle", DARK)
    panel.box(xf - s * 40, xf, -560, -330, 1050, 1450)
    # stack light on the roof (front corner): pole + light (light colour set by the PLC)
    pole = Solid(f"{label} light pole", "visual", DARK).cyl("z", (xf + s * 80, -520, H), 12, 160)
    light = Solid(f"{label} light", "visual", LIGHT_COLORS["EMPTY"]).cyl("z", (xf + s * 80, -520, H + 160), 45, 110)
    # door: modelled CLOSED, the PLC slides it +y by DOOR_SLIDE to open it
    door = Solid(f"{label} door", "door", GLASS)
    dx0, dx1 = xf - s * (C.DOOR_GAP + 30), xf - s * C.DOOR_GAP
    door.box(dx0, dx1, oy0 - 20, oy1 + 20, oz0 - 20, oz1 + 20)
    frame = Solid(f"{label} door frame", "door", TRIM)
    frame.box(dx0, dx1, oy0 - 20, oy0 + 20, oz0 - 20, oz1 + 20).box(dx0, dx1, oy1 - 20, oy1 + 20, oz0 - 20, oz1 + 20)
    frame.box(dx0, dx1, oy0 - 20, oy1 + 20, oz1 - 20, oz1 + 20).box(dx0, dx1, oy0 - 20, oy1 + 20, oz0 - 20, oz0 + 20)
    rail = Solid(f"{label} door rail", "obstacle", DARK)
    rail.box(xf - s * (C.DOOR_GAP + 40), xf, oy0 - 40, oy1 + C.DOOR_SLIDE + 40, oz1 + 30, oz1 + 70)
    return [base, walls, front, panel, pole, light, door, frame, rail]


def lathe():
    out = _machine(-1, "Lathe")
    xc, zc = C.X_CHUCK, C.Z_SPINDLE
    out.append(Solid("Lathe bed", "obstacle", DARK).box(-2860, -1040, -560, 860, 300, 750))
    out.append(Solid("Lathe headstock", "obstacle", TRIM).box(xc - 260, xc + 260, -560, C.Y_CHUCK_FACE - 150, 750, 1480))
    chuck = Solid("Lathe chuck", "fixture", STEEL)
    chuck.cyl("y", (xc, C.Y_CHUCK_FACE - 140, zc), 150, 140)
    for a in (90, 210, 330):                                     # 3 jaws on the chuck face
        jx, jz = xc + 70 * math.cos(math.radians(a)), zc + 70 * math.sin(math.radians(a))
        chuck.boxc(jx, C.Y_CHUCK_FACE + 7.5, jz - 25, 40, 15, 50)   # 15 mm proud: clear of the fingers
    out.append(chuck)
    out.append(Solid("Lathe turret", "obstacle", DARK)
               .box(-2650, -1950, -100, 700, 750, 950)               # cross slide (parked at the back)
               .box(-2400, -2050, 50, 450, 950, 1320))               # turret
    return out


def vmc():
    out = _machine(1, "VMC")
    xv, yv = C.X_VISE, C.Y_VISE
    out.append(Solid("VMC table", "obstacle", DARK).box(xv - 300, xv + 380, yv - 420, yv + 420, 300, 880))
    vise = Solid("VMC vise", "fixture", STEEL)
    vise.boxc(xv, yv, 880, 200, 260, 80)                              # body, part seat at z = 960
    vise.boxc(xv, yv - C.PART_D / 2 - 16, C.Z_VISE_SEAT, 160, 32, 50)  # fixed jaw
    vise.boxc(xv, yv + C.PART_D / 2 + 16, C.Z_VISE_SEAT, 160, 32, 50)  # moving jaw
    out.append(vise)
    out.append(Solid("VMC column", "obstacle", TRIM).box(2250, 2840, -400, 600, 300, 1950))
    head = Solid("VMC spindle head", "obstacle", WHITE)
    head.box(xv - 180, 2250, yv - 160, yv + 160, 1790, 1950)
    head.cyl("z", (xv, yv, 1700), 60, 90)                             # spindle nose, parked high
    out.append(head)
    return out


# ------------------------------------------------------------------ operator side
def stations():
    out = []
    for (cx, cy), name in ((C.INFEED_XY, "Infeed"), (C.OUTFEED_XY, "Outfeed")):
        sx = (C.GRID_COLS - 1) * C.GRID_PITCH + 100       # 25 mm rim around the parts; clear of the tray
        sy = (C.GRID_ROWS - 1) * C.GRID_PITCH + 140
        out.append(Solid(f"{name} stand", "obstacle", TRIM).boxc(cx, cy, 0, sx - 20, sy - 20, C.PLATE_Z - 20))
        out.append(Solid(f"{name} plate", "fixture", STEEL).boxc(cx, cy, C.PLATE_Z - 20, sx, sy, 20))
    tx, ty = C.TRAY_XY
    sx = (C.TRAY_SLOTS - 1) * C.TRAY_PITCH + 110
    out.append(Solid("Rework tray stand", "obstacle", TRIM).boxc(tx, ty, 0, sx - 20, 160, C.PLATE_Z - 20))
    tray = Solid("Rework tray", "fixture", ORANGE).boxc(tx, ty, C.PLATE_Z - 20, sx, 180, 20)
    for s in range(C.TRAY_SLOTS):                                     # pocket rims
        x = tx + (s - (C.TRAY_SLOTS - 1) / 2) * C.TRAY_PITCH
        tray.boxc(x - 34, ty, C.PLATE_Z, 8, 60, 15).boxc(x + 34, ty, C.PLATE_Z, 8, 60, 15)
    out.append(tray)
    # slot number markers: 1..4 small bars in front of each pocket
    marks = Solid("Rework tray slot marks", "visual", DARK)
    for s in range(C.TRAY_SLOTS):
        x = tx + (s - (C.TRAY_SLOTS - 1) / 2) * C.TRAY_PITCH
        for k in range(s + 1):
            marks.boxc(x - 3 * s + 6 * k, ty - 75, C.PLATE_Z, 3, 12, 2)
    out.append(marks)
    # reject bin (open top)
    rx, ry = C.REJECT_XY
    bx, by, bz = C.REJECT_SIZE
    w = 15.0
    # see-through walls so the scrap parts (red) stay visible inside; red rim marks the bin
    rej = Solid("Reject bin", "obstacle", BIN)
    rej.boxc(rx, ry, 0, bx, by, w)
    rej.box(rx - bx / 2, rx + bx / 2, ry - by / 2, ry - by / 2 + w, 0, bz)
    rej.box(rx - bx / 2, rx + bx / 2, ry + by / 2 - w, ry + by / 2, 0, bz)
    rej.box(rx - bx / 2, rx - bx / 2 + w, ry - by / 2, ry + by / 2, 0, bz)
    rej.box(rx + bx / 2 - w, rx + bx / 2, ry - by / 2, ry + by / 2, 0, bz)
    out.append(rej)
    rim, o, h, wi = Solid("Reject bin rim", "visual", RED), 3.0, 50.0, w + 1.0   # encloses the wall tops
    rim.box(rx - bx / 2 - o, rx + bx / 2 + o, ry - by / 2 - o, ry - by / 2 + wi, bz - h, bz + o)
    rim.box(rx - bx / 2 - o, rx + bx / 2 + o, ry + by / 2 - wi, ry + by / 2 + o, bz - h, bz + o)
    rim.box(rx - bx / 2 - o, rx - bx / 2 + wi, ry - by / 2 - o, ry + by / 2 + o, bz - h, bz + o)
    rim.box(rx + bx / 2 - wi, rx + bx / 2 + o, ry - by / 2 - o, ry + by / 2 + o, bz - h, bz + o)
    out.append(rim)
    out += inspection()
    return out


def inspection():
    mx, my = C.INSP_XY
    zt = C.Z_BEAM - 70.0                                          # stand top
    g = C.MICROMETER_GAP / 2
    out = [Solid("Inspection stand", "obstacle", TRIM).boxc(mx, my, 0, 360, 360, zt)]
    mic = Solid("Laser micrometer", "obstacle", DARK)
    mic.box(mx - g - 60, mx - g, my - 60, my + 60, zt, C.Z_BEAM + 20)      # emitter
    mic.box(mx + g, mx + g + 60, my - 60, my + 60, zt, C.Z_BEAM + 20)      # receiver
    out.append(mic)
    sx, sy, sz = C.BEAM_SIZE
    out.append(Solid("Laser beam", "sensor", BEAM).boxc(mx, my, C.Z_BEAM - sz / 2, sx, sy, sz))
    # air-blow nozzle on the receiver housing: blows across the part (towards -x) while
    # gripper B lowers it into the beam
    zn = C.AIR_NOZZLE_Z
    nozzle = Solid("Air blow nozzle", "obstacle", STEEL)
    nozzle.box(mx + g + 15, mx + g + 45, my - 15, my + 15, C.Z_BEAM + 20, zn + 10)      # block
    nozzle.cyl("x", (mx + g - 5, my, zn), 6, 20)                                      # nozzle tip
    out.append(nozzle)
    jet = Solid("Air jet", "visual", AIR).box(mx - 30, mx + g - 5, my - 12, my + 12, zn - 12, zn + 12)
    out.append(jet)
    return out


def cell():
    """Floor, pedestal, fence and light curtain."""
    out = [Solid("Floor", "visual", FLOOR).box(-3500, 3500, -1600, 2050, -10, 0)]
    # top 2 mm below the robot feet: RoboDK's collision check must not see a contact there
    ped = Solid("Robot pedestal", "obstacle", TRIM).boxc(0, 0, 0, 700, 700, 50).boxc(0, 0, 50, 500, 500, C.PEDESTAL_TOP - 52)
    out.append(ped)
    x0, x1 = C.FENCE_X
    y0, y1 = C.FENCE_Y
    h = C.FENCE_H
    posts = Solid("Fence posts", "obstacle", YELLOW)
    mesh = Solid("Fence mesh", "obstacle", FENCE)
    nx, ny = 8, 5
    for i in range(nx + 1):
        x = x0 + i * (x1 - x0) / nx
        posts.boxc(x, y1, 0, 60, 60, h)
    for i in range(ny + 1):
        y = y0 + i * (y1 - y0) / ny
        posts.boxc(x0, y, 0, 60, 60, h).boxc(x1, y, 0, 60, 60, h)
    mesh.box(x0, x1, y1 - 3, y1 + 3, 100, h - 50)
    mesh.box(x0 - 3, x0 + 3, y0, y1, 100, h - 50).box(x1 - 3, x1 + 3, y0, y1, 100, h - 50)
    lc0, lc1 = C.LIGHT_CURTAIN_X
    for a, b in ((x0, lc0), (lc1, x1)):                          # front fence beside the opening
        mesh.box(a, b, y0 - 3, y0 + 3, 100, h - 50)
        posts.boxc(a, y0, 0, 60, 60, h).boxc(b, y0, 0, 60, 60, h)
    out += [posts, mesh]
    curtain = Solid("Light curtain", "visual", DARK).boxc(lc0 + 50, y0, 0, 70, 70, 1800).boxc(lc1 - 50, y0, 0, 70, 70, 1800)
    lens = Solid("Light curtain lens", "visual", ORANGE).boxc(lc0 + 90, y0, 200, 15, 15, 1500).boxc(lc1 - 90, y0, 200, 15, 15, 1500)
    out += [curtain, lens]
    return out


def all_solids():
    return cell() + lathe() + vmc() + stations()


def obstacle_boxes(door_open=None):
    """Boxes for the offline collision check. door_open: dict label -> bool (False = closed)."""
    door_open = door_open or {}
    boxes, names = [], []
    for s in all_solids():
        if s.kind == "obstacle":
            for b in s.aabbs():
                boxes.append(b)
                names.append(s.name)
        elif s.kind == "door" and s.name.endswith("door"):
            label = s.name.split()[0]
            dy = C.DOOR_SLIDE if door_open.get(label, False) else 0.0
            for b in s.aabbs():
                boxes.append((b[0], b[1] + dy, b[2], b[3], b[4] + dy, b[5]))
                names.append(s.name)
    return boxes, names


def machine_zone(label):
    """Interior of a machine (beyond the door plane) as a box: x range, y range, z range."""
    s = -1 if label == "Lathe" else 1
    xf = s * (C.MACHINE_FRONT + C.ZONE_MARGIN)
    xb = s * C.MACHINE_BACK
    return (min(xf, xb), C.MACHINE_Y[0], 0.0, max(xf, xb), C.MACHINE_Y[1], C.MACHINE_H)

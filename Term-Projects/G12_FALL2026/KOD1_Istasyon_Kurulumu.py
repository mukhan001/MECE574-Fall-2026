# -*- coding: utf-8 -*-
"""
===============================================================================
 MECE 574 - Dual-Robot Battery Module Assembly
 KOD 1 / 2  :  ISTASYON KURULUMU (Station Setup)
-------------------------------------------------------------------------------
 Ne yapar?
   - Istasyondaki ABB IRB 1200-5/0.9 ve KUKA KR 10 R1100 sixx robotlarini bulur
     ve masa uzerinde dogru konumlara yerlestirir.
   - Masa, aluminyum profil cerceve, hucre besleme tepsisi, montaj fiksturu,
     batarya modul tabani (housing), kapak bekleme standi, 4 adet prizmatik
     hucre (VDA PHEV2: 148 x 26.5 x 91 mm) ve modul ust kapagini olusturur.
   - ABB'ye paralel (2 parmakli) hucre tutucu, KUKA'ya vakumlu kapak tutucu
     takar; TCP'leri tanimlar.
   - Referans frame'leri (Module_Frame, Cell_Supply_Frame, Cover_Staging_Frame)
     olusturur.
   - Her iki robot icin "Home" konumunu ters kinematikle hesaplar, robotlari
     Home'a alir ve tum kritik noktalar icin erisilebilirlik testi yapar.

 Kullanim: RoboDK'da sadece iki robot acikken  Add Python Program -> bu kodu
           yapistir -> Run.  Tekrar calistirilabilir (eski elemanlari siler).
 Sonra KOD 2'yi calistirin.
===============================================================================
"""
import os
import math
import struct
import tempfile

try:
    from robodk.robolink import *      # RoboDK v5.5+
    from robodk.robomath import *
except ImportError:                     # eski RoboDK surumleri
    from robolink import *
    from robodk import *

# =============================================================================
#  ORTAK PARAMETRELER (KOD 2 ile birebir ayni olmali)  - birim: mm, derece
# =============================================================================
# Hucre: VDA PHEV2 prizmatik Li-ion hucre (uzunluk x kalinlik x yukseklik)
CELL_L, CELL_W, CELL_H = 148.0, 26.5, 91.0
TERM_H = 4.0                      # kutup basi yuksekligi
CELL_GAP = 2.0                    # modulde hucreler arasi bosluk
CELL_PITCH = CELL_W + CELL_GAP    # 28.5 mm
SLOT_Y = [-1.5 * CELL_PITCH, -0.5 * CELL_PITCH, 0.5 * CELL_PITCH, 1.5 * CELL_PITCH]

# Dunya (masa ustu z = 0) yerlesimi : (x, y, z, rz_deg)
ABB_BASE = (0.0, 0.0, 0.0, 0.0)
KUKA_BASE = (1200.0, 0.0, 0.0, 180.0)
MODULE_FRAME = (500.0, 0.0, 30.0, 0.0)        # hucre oturma yuzeyi (modul tabani ici)
SUPPLY_FRAME = (250.0, -310.0, 10.0, 0.0)     # besleme tepsisi ust yuzeyi
STAGING_FRAME = (950.0, -480.0, 100.0, 0.0)   # kapak bekleme standi ust yuzeyi
SUPPLY_Y = [165.0, 55.0, -55.0, -165.0]       # besleme tepsisinde nominal hucre y'leri

# Kapak
COVER_X, COVER_Y, COVER_T = 176.0, 140.0, 6.0  # ust plaka
COVER_SKIRT_H, COVER_SKIRT_T = 50.0, 3.0
COVER_SEAT_Z = CELL_H + TERM_H + 1.0           # 96 mm (Module_Frame'e gore)

# Tutucular (TCP flansa gore +Z)
ABB_TCP_Z = 90.0
KUKA_TCP_Z = 65.0
GRIP_DEPTH = 15.0                 # TCP, hucre ust yuzeyinin 15 mm altinda

# Home TCP noktalari (dunya, takim asagi bakar)
ABB_HOME_TCP = (300.0, -250.0, 420.0)
KUKA_HOME_TCP = (850.0, 250.0, 500.0)
ABB_NOMINAL_J23 = (0.0, 0.0)      # ABB: J2=0, J3=0 dirsek-yukari referansi
KUKA_NOMINAL_J23 = (-90.0, 90.0)  # KUKA: A2=-90, A3=90

# Isimler
N_ABB_TOOL = 'ABB_Cell_Gripper'
N_KUKA_TOOL = 'KUKA_Vacuum_Gripper'
N_MODULE_FRAME = 'Module_Frame'
N_SUPPLY_FRAME = 'Cell_Supply_Frame'
N_STAGING_FRAME = 'Cover_Staging_Frame'
N_CELLS = ['Battery_Cell_1', 'Battery_Cell_2', 'Battery_Cell_3', 'Battery_Cell_4']
N_COVER = 'Module_Top_Cover'
N_ABB_HOME = 'ABB_Home'
N_KUKA_HOME = 'KUKA_Home'
STATIC_OBJECTS = ['Work_Table', 'Cell_Frame_Profiles', 'Cell_Supply_Tray', 'Assembly_Fixture',
                  'Battery_Module_Base', 'Cover_Staging_Stand', 'ABB_Pedestal_Plate', 'KUKA_Pedestal_Plate']


def P(x, y, z, rz_deg=0.0):
    return transl(x, y, z) * rotz(math.radians(rz_deg))


def PT(t):
    return P(t[0], t[1], t[2], t[3])


# =============================================================================
#  STL GEOMETRI URETICI
# =============================================================================
def _tri_fix(a, b, c, center):
    """Ucgen normalini cisim merkezinden disari dogru cevirir (konveks parcalar)."""
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
    g = [(a[i] + b[i] + c[i]) / 3.0 - center[i] for i in range(3)]
    if n[0] * g[0] + n[1] * g[1] + n[2] * g[2] < 0:
        return (a, c, b)
    return (a, b, c)


def add_box(tris, x0, x1, y0, y1, z0, z1):
    x0, x1 = min(x0, x1), max(x0, x1)
    y0, y1 = min(y0, y1), max(y0, y1)
    z0, z1 = min(z0, z1), max(z0, z1)
    c = ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0)
    v = {}
    for i, x in enumerate((x0, x1)):
        for j, y in enumerate((y0, y1)):
            for k, z in enumerate((z0, z1)):
                v[(i, j, k)] = (x, y, z)
    quads = [((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)),
             ((0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)),
             ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)),
             ((0, 1, 0), (1, 1, 0), (1, 1, 1), (0, 1, 1)),
             ((0, 0, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1)),
             ((1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1))]
    for q in quads:
        p = [v[k] for k in q]
        tris.append(_tri_fix(p[0], p[1], p[2], c))
        tris.append(_tri_fix(p[0], p[2], p[3], c))


def add_cyl(tris, cx, cy, z0, z1, r, n=28):
    c = (cx, cy, (z0 + z1) / 2.0)
    pts = [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        tris.append(_tri_fix((a[0], a[1], z0), (b[0], b[1], z0), (b[0], b[1], z1), c))
        tris.append(_tri_fix((a[0], a[1], z0), (b[0], b[1], z1), (a[0], a[1], z1), c))
        tris.append(_tri_fix((cx, cy, z0), (b[0], b[1], z0), (a[0], a[1], z0), c))
        tris.append(_tri_fix((cx, cy, z1), (a[0], a[1], z1), (b[0], b[1], z1), c))


def write_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'RoboDK battery cell geometry'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            L = math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2) or 1.0
            f.write(struct.pack('<3f', n[0] / L, n[1] / L, n[2] / L))
            for p in (a, b, c):
                f.write(struct.pack('<3f', p[0], p[1], p[2]))
            f.write(struct.pack('<H', 0))


TMP_DIR = os.path.join(tempfile.gettempdir(), 'robodk_battery_station')
if not os.path.isdir(TMP_DIR):
    os.makedirs(TMP_DIR)


def make_object(RDK, name, tris, parent, color, pose=None):
    path = os.path.join(TMP_DIR, name + '.stl')
    write_stl(path, tris)
    obj = RDK.AddFile(path, parent) if parent is not None else RDK.AddFile(path)
    if not obj.Valid():
        raise Exception('Nesne yuklenemedi: ' + name)
    obj.setName(name)
    obj.setColor(color)
    obj.setPose(pose if pose is not None else eye(4))
    return obj


# ---------------------------- parca geometrileri -----------------------------
def geo_cell():
    t = []
    add_box(t, -CELL_L / 2, CELL_L / 2, -CELL_W / 2, CELL_W / 2, 0, CELL_H)          # govde
    add_box(t, 35, 55, -7, 7, CELL_H, CELL_H + TERM_H)                                # + kutup
    add_box(t, -55, -35, -7, 7, CELL_H, CELL_H + TERM_H)                              # - kutup
    add_cyl(t, 0, 0, CELL_H, CELL_H + 1.0, 6, 16)                                     # gaz tahliye valfi
    return t


def geo_module_base():
    """Orijin = hucre oturma yuzeyi (taban icinin ortasi)."""
    t = []
    xi = CELL_L / 2 + 2.0                                      # ic cep x: +-76 mm
    yi = 2 * CELL_W + 1.5 * CELL_GAP + 2.0                     # ic cep y: +-58 mm
    w, h = 6.0, 40.0                                           # duvar kalinligi / yuksekligi
    add_box(t, -(xi + w), xi + w, -(yi + w), yi + w, -10, 0)   # taban plakasi
    add_box(t, xi, xi + w, -(yi + w), yi + w, 0, h)            # uc duvarlar
    add_box(t, -(xi + w), -xi, -(yi + w), yi + w, 0, h)
    add_box(t, -xi, xi, yi, yi + w, 0, h)                      # yan duvarlar
    add_box(t, -xi, xi, -(yi + w), -yi, 0, h)
    for s in (-1, 1):                                          # montaj kulaklari
        add_box(t, s * (xi + w), s * (xi + w + 14), -20, 20, -10, 0)
    return t


def geo_cover():
    """Orijin = ust plakanin alt yuzeyi ortasi."""
    t = []
    hx, hy, s = COVER_X / 2, COVER_Y / 2, COVER_SKIRT_T
    add_box(t, -hx, hx, -hy, hy, 0, COVER_T)
    add_box(t, -hx, hx, hy - s, hy, -COVER_SKIRT_H, 0)
    add_box(t, -hx, hx, -hy, -hy + s, -COVER_SKIRT_H, 0)
    add_box(t, hx - s, hx, -hy + s, hy - s, -COVER_SKIRT_H, 0)
    add_box(t, -hx, -hx + s, -hy + s, hy - s, -COVER_SKIRT_H, 0)
    add_box(t, -30, 30, -20, 20, COVER_T, COVER_T + 1.5)      # etiket kabartmasi
    return t


def geo_abb_gripper():
    """Flans koordinatlarinda paralel tutucu (Z flanstan disari)."""
    t = []
    add_cyl(t, 0, 0, 0, 15, 32)              # adaptor flansi
    add_box(t, -40, 40, -30, 30, 15, 45)     # pnomatik silindir govdesi
    add_box(t, -95, 95, -25, 25, 45, 60)     # uzun stroklu kizak
    for s in (-1, 1):                        # parmaklar (ic yuzeyler x = +-77)
        add_box(t, s * 77, s * 87, -15, 15, 60, 105)
    return t


def geo_kuka_gripper():
    t = []
    add_cyl(t, 0, 0, 0, 20, 35)              # adaptor
    add_box(t, -80, 80, -55, 55, 20, 35)     # vakum plakasi
    for sx in (-1, 1):
        for sy in (-1, 1):
            add_cyl(t, sx * 55, sy * 32, 35, 50, 8, 16)   # vantuz govdesi
            add_cyl(t, sx * 55, sy * 32, 50, 65, 14, 20)  # vantuz dudagi
    return t


def geo_table():
    t = []
    x0, x1, y0, y1 = -300.0, 1500.0, -700.0, 500.0
    add_box(t, x0, x1, y0, y1, -40, 0)
    for x in (x0 + 40, x1 - 100):
        for y in (y0 + 40, y1 - 100):
            add_box(t, x, x + 60, y, y + 60, -800, -40)
    add_box(t, x0 + 40, x1 - 40, y0 + 50, y0 + 90, -600, -560)   # alt baglanti
    add_box(t, x0 + 40, x1 - 40, y1 - 90, y1 - 50, -600, -560)
    return t


def geo_profiles():
    t = []
    x0, x1, y0, y1, H = -280.0, 1480.0, -680.0, 480.0, 1100.0
    for x in (x0, x1 - 40):
        for y in (y0, y1 - 40):
            add_box(t, x, x + 40, y, y + 40, 0, H)
    add_box(t, x0, x1, y0, y0 + 40, H - 40, H)
    add_box(t, x0, x1, y1 - 40, y1, H - 40, H)
    add_box(t, x0, x0 + 40, y0, y1, H - 40, H)
    add_box(t, x1 - 40, x1, y0, y1, H - 40, H)
    return t


# =============================================================================
#  KINEMATIK YARDIMCILARI
# =============================================================================
def jlist(j):
    if j is None:
        return []
    if hasattr(j, 'list'):
        return [float(v) for v in j.list()]
    return [float(v) for v in j]


class RobotCtx(object):
    def __init__(self, robot, tool_pose):
        self.robot = robot
        self.tcp = tool_pose
        self.tcp_inv = invH(tool_pose)
        self.update_base()
        lim = robot.JointLimits()
        self.lo = jlist(lim[0])[:6]
        self.hi = jlist(lim[1])[:6]
        if len(self.lo) < 6 or len(self.hi) < 6:
            self.lo, self.hi = [-360.0] * 6, [360.0] * 6

    def update_base(self):
        self.base_abs = self.robot.PoseAbs()
        self.base_inv = invH(self.base_abs)


def ik_one(ctx, tcp_abs, seed):
    flange = ctx.base_inv * tcp_abs * ctx.tcp_inv
    try:
        q = jlist(ctx.robot.SolveIK(flange, [float(s) for s in seed[:6]]))
    except Exception:
        return None
    if len(q) < 6:
        return None
    q = q[:6]
    for i in range(6):
        if q[i] < ctx.lo[i] - 1e-3 or q[i] > ctx.hi[i] + 1e-3:
            return None
    try:
        fk = ctx.robot.SolveFK(q)
        a, b = fk.Pos(), flange.Pos()
        if math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3))) > 0.5:
            return None
    except Exception:
        return None
    return q


def home_joints(ctx, tcp_abs, nominal23):
    best, best_c = None, 1e18
    for j1 in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180):
        for j5 in (90, -90):
            q = ik_one(ctx, tcp_abs, [j1, nominal23[0], nominal23[1], 0, j5, 0])
            if q is None:
                continue
            c = abs(q[1] - nominal23[0]) + abs(q[2] - nominal23[1]) + 0.5 * abs(q[3]) + 0.2 * abs(q[5])
            if c < best_c:
                best, best_c = q, c
    return best


def tool_down(x, y, z, rz_deg=0.0):
    return transl(x, y, z) * rotz(math.radians(rz_deg)) * rotx(math.pi)


# =============================================================================
#  ISTASYON KURULUMU
# =============================================================================
def find_robots(RDK):
    robots = RDK.ItemList(ITEM_TYPE_ROBOT)
    abb = kuka = None
    for r in robots:
        n = r.Name().upper()
        if 'ABB' in n and (abb is None or '1200' in n):
            abb = r
        if 'KUKA' in n and (kuka is None or '1100' in n):
            kuka = r
    if abb is None or kuka is None:
        names = [r.Name() for r in robots]
        raise Exception('ABB ve KUKA robotlari bulunamadi. Istasyondaki robotlar: %s' % str(names))
    return abb, kuka


def delete_by_name(RDK, name):
    for _ in range(10):
        it = RDK.Item(name)
        if it.Valid() and it.Name() == name and it.Type() != ITEM_TYPE_ROBOT:
            it.Delete()
        else:
            break


def place_robot(RDK, robot, pose_abs, frame_name, other_parent=None):
    parent = robot.Parent()
    need_new = (not parent.Valid()) or parent.Type() != ITEM_TYPE_FRAME
    if not need_new and other_parent is not None and parent.item == other_parent.item:
        need_new = True
    if need_new:
        frame = RDK.AddFrame(frame_name)
        try:
            robot.setParentStatic(frame)
        except Exception:
            robot.setParent(frame)
        parent = frame
    parent.setName(frame_name)
    rel = invH(parent.PoseAbs()) * robot.PoseAbs()
    parent.setPoseAbs(pose_abs * invH(rel))
    err = robot.PoseAbs().Pos()
    target = pose_abs.Pos()
    if math.sqrt(sum((err[i] - target[i]) ** 2 for i in range(3))) > 0.5:
        print('UYARI: %s tabani beklenen konuma tam oturmadi.' % robot.Name())
    return parent


def attach_tool(RDK, robot, name, tris, tcp_z, color):
    path = os.path.join(TMP_DIR, name + '.stl')
    write_stl(path, tris)
    tool = None
    try:
        tool = RDK.AddFile(path, robot)        # STL robota eklenince otomatik takim olur
        if not (tool.Valid() and tool.Type() == ITEM_TYPE_TOOL):
            if tool.Valid():
                tool.Delete()
            tool = None
    except Exception:
        tool = None
    if tool is None:                            # yedek yontem
        tool = robot.AddTool(transl(0, 0, tcp_z), name)
        geo = RDK.AddFile(path)
        tool.AddGeometry(geo, eye(4))
        geo.Delete()
    tool.setName(name)
    tool.setPoseTool(transl(0, 0, tcp_z))
    tool.setColor(color)
    robot.setPoseTool(tool)
    return tool


def main():
    RDK = Robolink()
    RDK.Render(False)
    try:
        RDK.setCollisionActive(COLLISION_OFF)
    except Exception:
        pass

    abb, kuka = find_robots(RDK)
    print('Robotlar bulundu: %s  |  %s' % (abb.Name(), kuka.Name()))

    # ---- onceki calistirmalardan kalanlari temizle ----
    for n in STATIC_OBJECTS + N_CELLS + [N_COVER, N_ABB_TOOL, N_KUKA_TOOL, N_MODULE_FRAME,
                                          N_SUPPLY_FRAME, N_STAGING_FRAME, N_ABB_HOME, N_KUKA_HOME]:
        delete_by_name(RDK, n)
    for t in RDK.ItemList(ITEM_TYPE_TARGET):
        try:
            if t.Name().startswith('T_ABB_') or t.Name().startswith('T_KUKA_'):
                t.Delete()
        except Exception:
            pass

    # ---- robot tabanlari ----
    abb_frame = place_robot(RDK, abb, PT(ABB_BASE), 'ABB_Base')
    kuka_frame = place_robot(RDK, kuka, PT(KUKA_BASE), 'KUKA_Base', other_parent=abb_frame)

    # ---- statik cevre ----
    make_object(RDK, 'Work_Table', geo_table(), None, [0.78, 0.80, 0.83, 1.0])
    make_object(RDK, 'Cell_Frame_Profiles', geo_profiles(), None, [0.70, 0.73, 0.77, 1.0])
    t = []
    add_box(t, -120, 120, -120, 120, 0, 2)
    make_object(RDK, 'ABB_Pedestal_Plate', t, None, [0.25, 0.25, 0.27, 1.0], PT(ABB_BASE))
    t = []
    add_box(t, -170, 170, -170, 170, 0, 2)
    make_object(RDK, 'KUKA_Pedestal_Plate', t, None, [0.25, 0.25, 0.27, 1.0], PT(KUKA_BASE))

    # Besleme tepsisi (ust yuzey z = 10)
    t = []
    add_box(t, -130, 130, -235, 235, -10, 0)
    for y in (-235, 231):
        add_box(t, -130, 130, y, y + 4, 0, 8)
    make_object(RDK, 'Cell_Supply_Tray', t, None, [0.16, 0.20, 0.28, 1.0], PT(SUPPLY_FRAME))

    # Montaj fiksturu (z 0..20) - modul tabani ustune oturur
    t = []
    add_box(t, -140, 140, -110, 110, 0, 20)
    for sx in (-1, 1):
        for sy in (-1, 1):
            add_cyl(t, sx * 115, sy * 85, 20, 35, 6, 16)   # pozisyonlama pimleri
    make_object(RDK, 'Assembly_Fixture', t, None, [0.58, 0.60, 0.64, 1.0],
                P(MODULE_FRAME[0], MODULE_FRAME[1], 0, MODULE_FRAME[3]))

    # Kapak standi
    t = []
    add_box(t, -120, 120, -100, 100, 0, 10)
    add_box(t, -75, 75, -55, 55, 10, STAGING_FRAME[2])
    make_object(RDK, 'Cover_Staging_Stand', t, None, [0.40, 0.42, 0.46, 1.0],
                P(STAGING_FRAME[0], STAGING_FRAME[1], 0, STAGING_FRAME[3]))

    # ---- referans frame'ler ----
    f_mod = RDK.AddFrame(N_MODULE_FRAME)
    f_mod.setPoseAbs(PT(MODULE_FRAME))
    f_sup = RDK.AddFrame(N_SUPPLY_FRAME)
    f_sup.setPoseAbs(PT(SUPPLY_FRAME))
    f_stg = RDK.AddFrame(N_STAGING_FRAME)
    f_stg.setPoseAbs(PT(STAGING_FRAME))

    make_object(RDK, 'Battery_Module_Base', geo_module_base(), f_mod, [0.22, 0.24, 0.27, 1.0])
    cell_geo = geo_cell()
    for i, n in enumerate(N_CELLS):
        make_object(RDK, n, cell_geo, f_sup, [0.10, 0.36, 0.86, 1.0], transl(0, SUPPLY_Y[i], 0))
    make_object(RDK, N_COVER, geo_cover(), f_stg, [0.80, 0.82, 0.85, 1.0])

    # ---- tutucular ----
    abb_tool = attach_tool(RDK, abb, N_ABB_TOOL, geo_abb_gripper(), ABB_TCP_Z, [0.22, 0.22, 0.24, 1.0])
    kuka_tool = attach_tool(RDK, kuka, N_KUKA_TOOL, geo_kuka_gripper(), KUKA_TCP_Z, [0.12, 0.12, 0.14, 1.0])
    abb.setPoseFrame(abb_frame)
    kuka.setPoseFrame(kuka_frame)

    # ---- Home konumlari ----
    ca = RobotCtx(abb, transl(0, 0, ABB_TCP_Z))
    ck = RobotCtx(kuka, transl(0, 0, KUKA_TCP_Z))
    h_abb = home_joints(ca, tool_down(*ABB_HOME_TCP), ABB_NOMINAL_J23)
    h_kuka = home_joints(ck, tool_down(*KUKA_HOME_TCP), KUKA_NOMINAL_J23)
    if h_abb is None or h_kuka is None:
        raise Exception('Home konumu icin ters kinematik cozumu bulunamadi.')
    for name, frame, rob, q in ((N_ABB_HOME, abb_frame, abb, h_abb), (N_KUKA_HOME, kuka_frame, kuka, h_kuka)):
        tg = RDK.AddTarget(name, frame, rob)
        tg.setAsJointTarget()
        tg.setJoints(q)
        rob.setJoints(q)

    # ---- erisilebilirlik oz-testi (rastgele sinirlarin en kotu durumlari dahil) ----
    report = []
    ok_all = True
    sup = PT(SUPPLY_FRAME)
    mod = PT(MODULE_FRAME)
    stg = PT(STAGING_FRAME)
    grasp = transl(0, 0, CELL_H - GRIP_DEPTH) * rotx(math.pi)
    tests = []
    for y in SUPPLY_Y:
        for dx in (-10, 10):
            for dy in (-10, 10):
                for rz in (-15, 15):
                    tests.append(('ABB pick', ca, h_abb, sup * P(dx, y + dy, 0, rz) * grasp))
    for y in SLOT_Y:
        tests.append(('ABB place', ca, h_abb, mod * transl(0, y, 0) * grasp))
        tests.append(('ABB approach', ca, h_abb, transl(0, 0, 150) * mod * transl(0, y, 0) * grasp))
    cg = transl(0, 0, COVER_T) * rotx(math.pi)
    tests.append(('KUKA cover pick', ck, h_kuka, stg * cg))
    tests.append(('KUKA cover place', ck, h_kuka, mod * transl(0, 0, COVER_SEAT_Z) * cg))
    for label, ctx, seed, T in tests:
        found = False
        for v in (0.0, math.pi):
            for s in (seed, [seed[0], seed[1], seed[2], seed[3] + 180 if seed[3] < 0 else seed[3] - 180, -seed[4], seed[5]]):
                if ik_one(ctx, T * rotz(v), s) is not None:
                    found = True
                    break
            if found:
                break
        if not found:
            ok_all = False
            report.append('ERISILEMEZ: ' + label + ' ' + str([round(p, 1) for p in T.Pos()]))

    RDK.Render(True)
    print('-' * 70)
    print('ISTASYON HAZIR')
    print('  ABB Home  : ' + str([round(v, 2) for v in h_abb]))
    print('  KUKA Home : ' + str([round(v, 2) for v in h_kuka]))
    print('  Erisilebilirlik testi: %d nokta -> %s' % (len(tests), 'TAMAM' if ok_all else 'SORUNLU'))
    for r in report:
        print('  ' + r)
    print('Simdi KOD 2 (montaj simulasyonu) calistirilabilir.')
    print('-' * 70)
    RDK.ShowMessage('Istasyon kuruldu. Erisilebilirlik: %s. Simdi KOD 2 calistirin.' %
                    ('TAMAM' if ok_all else 'SORUNLU'), False)


main()

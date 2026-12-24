# -*- coding: utf-8 -*-
"""
===============================================================================
 MECE 574 - Dual-Robot Battery Module Assembly
 KOD 2 / 2  :  MONTAJ SIMULASYONU (Targets + Motion Planning + Error Correction)
-------------------------------------------------------------------------------
 Akis (proje onerisi Bolum 2.2 ile birebir):
   1) Baslangic durumu : robotlar Home, kapak standta, hucreler tepside.
   2) Rastgele hucre konumlandirma : 4 hucre +-10 mm / +-15 deg sinirlar icinde.
   3) Hedef poz hesabi : her hucre icin Pick_Approach / Pick / Pick_Retract /
      Place_Approach / Place_Inspect / Place / Place_Retract target'lari.
   4) ABB hucre yerlestirme : MoveJ (RRT-Connect ile planlanan yol), MoveL
      (yaklasma / alma / birakma / geri cekilme).
   5) Hata enjeksiyonu + duzeltme : tutma kaymasi + robot konumlama hatasi,
      p_err = p_gercek - p_hedef ;  R_err = R_hedef^T * R_gercek
      duzeltici donusum -> MoveL -> tolerans kontrolu.
   6) ABB Home'a doner (koordinasyon kilidi).
   7) KUKA kapak alir (kapak standta bilinmeyen ofsetle durur), hizalama
      hatasini olcer, duzeltir, kapagi modulun ustune oturtur, Home'a doner.
   8) Duzeltme oncesi / sonrasi hatalar konsola ve CSV raporuna yazilir.

 Kullanim: once KOD 1 calistirilmis olmali. Add Python Program -> yapistir -> Run.
           Her calistirmada yeni bir rastgele senaryo uretilir.
===============================================================================
"""
import os
import math
import time
import random
import tempfile

try:
    from robodk.robolink import *
    from robodk.robomath import *
except ImportError:
    from robolink import *
    from robodk import *

# =============================================================================
#  ORTAK PARAMETRELER (KOD 1 ile birebir ayni)
# =============================================================================
CELL_L, CELL_W, CELL_H = 148.0, 26.5, 91.0
TERM_H = 4.0
CELL_GAP = 2.0
CELL_PITCH = CELL_W + CELL_GAP
SLOT_Y = [-1.5 * CELL_PITCH, -0.5 * CELL_PITCH, 0.5 * CELL_PITCH, 1.5 * CELL_PITCH]
SUPPLY_Y = [165.0, 55.0, -55.0, -165.0]
COVER_T = 6.0
COVER_SEAT_Z = CELL_H + TERM_H + 1.0
ABB_TCP_Z = 90.0
KUKA_TCP_Z = 65.0
GRIP_DEPTH = 15.0
ABB_HOME_TCP = (300.0, -250.0, 420.0)
KUKA_HOME_TCP = (850.0, 250.0, 500.0)
ABB_NOMINAL_J23 = (0.0, 0.0)
KUKA_NOMINAL_J23 = (-90.0, 90.0)

N_ABB_TOOL = 'ABB_Cell_Gripper'
N_KUKA_TOOL = 'KUKA_Vacuum_Gripper'
N_MODULE_FRAME = 'Module_Frame'
N_SUPPLY_FRAME = 'Cell_Supply_Frame'
N_STAGING_FRAME = 'Cover_Staging_Frame'
N_CELLS = ['Battery_Cell_1', 'Battery_Cell_2', 'Battery_Cell_3', 'Battery_Cell_4']
N_COVER = 'Module_Top_Cover'
N_ABB_HOME = 'ABB_Home'
N_KUKA_HOME = 'KUKA_Home'

# =============================================================================
#  SENARYO / ALGORITMA PARAMETRELERI
# =============================================================================
RANDOM_SEED = None              # sabit senaryo icin bir tamsayi verin (or. 42)
RAND_XY = 10.0                  # hucre baslangic konumu +- mm
RAND_RZ = 15.0                  # hucre baslangic yonelimi +- deg

APPROACH = 150.0                # yaklasma / geri cekilme yuksekligi (mm)
INSPECT_H = 45.0                # hucre olcum/duzeltme yuksekligi (duvar ustu)
COVER_HOVER = 20.0              # kapak olcum/duzeltme yuksekligi

# Yapay hatalar
SLIP_XY, SLIP_Z, SLIP_RZ, SLIP_RXY = 2.0, 1.5, 2.0, 0.5      # tutma kaymasi (mm, deg)
EXEC_XY, EXEC_Z, EXEC_RZ, EXEC_RXY = 3.0, 2.0, 1.5, 0.5      # robot konumlama hatasi
STAGE_XY, STAGE_RZ = 4.0, 3.0                                 # kapak stand ofseti
REPEAT_MM, REPEAT_DEG = 0.02, 0.01                            # tekrarlanabilirlik (datasheet seviyesi)

POS_TOL = 0.10                  # mm
ROT_TOL = 0.10                  # deg
MAX_CORR_ITER = 4

# Hiz
SPEED_FAST = (500.0, 120.0)     # mm/s, deg/s
SPEED_SLOW = (100.0, 40.0)

# RRT
RRT_STEP = 8.0                  # deg
RRT_ITERS = 600
CHECK_STEP = 3.0                # deg (kenar carpisma kontrol cozunurlugu)
ABB_ZMIN = 215.0                # transferde TCP alt siniri (tasinan hucre diger parcalarin ustunde)
KUKA_ZMIN = 240.0


def P(x, y, z, rz_deg=0.0):
    return transl(x, y, z) * rotz(math.radians(rz_deg))


def err_pose(rng, xy, z, rz, rxy, z_positive=False):
    dz = rng.uniform(0.0, z) if z_positive else rng.uniform(-z, z)
    return (transl(rng.uniform(-xy, xy), rng.uniform(-xy, xy), dz) *
            rotz(math.radians(rng.uniform(-rz, rz))) *
            roty(math.radians(rng.uniform(-rxy, rxy))) *
            rotx(math.radians(rng.uniform(-rxy, rxy))))


def jlist(j):
    if j is None:
        return []
    if hasattr(j, 'list'):
        return [float(v) for v in j.list()]
    return [float(v) for v in j]


def r3(v):
    return [round(x, 3) for x in v]


# =============================================================================
#  POZ HATASI  (p_err = p_gercek - p_hedef ; R_err = R_hedef^T R_gercek)
# =============================================================================
def pose_error(T_act, T_tgt):
    pa, pt = T_act.Pos(), T_tgt.Pos()
    dp = [pa[i] - pt[i] for i in range(3)]
    E = invH(T_tgt) * T_act
    tr_ = E[0, 0] + E[1, 1] + E[2, 2]
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (tr_ - 1.0) / 2.0))))
    xyzrpw = pose_2_xyzrpw(E)
    return {'dx': dp[0], 'dy': dp[1], 'dz': dp[2],
            'dpos': math.sqrt(dp[0] ** 2 + dp[1] ** 2 + dp[2] ** 2),
            'rx': xyzrpw[3], 'ry': xyzrpw[4], 'rz': xyzrpw[5], 'dang': ang}


def fmt_err(e):
    return ('dx=%+7.3f dy=%+7.3f dz=%+7.3f |p|=%7.3f mm | rx=%+6.3f ry=%+6.3f rz=%+6.3f |R|=%6.3f deg'
            % (e['dx'], e['dy'], e['dz'], e['dpos'], e['rx'], e['ry'], e['rz'], e['dang']))


def in_tol(e):
    return e['dpos'] <= POS_TOL and e['dang'] <= ROT_TOL


# =============================================================================
#  ROBOT BAGLAMI + TERS KINEMATIK
# =============================================================================
W = [1.0, 1.0, 1.0, 0.5, 0.5, 0.3]


def jdist(a, b):
    return sum(W[i] * abs(a[i] - b[i]) for i in range(6))


class RobotCtx(object):
    def __init__(self, name, robot, tool, tcp_z, zmin, keepout):
        self.name = name
        self.robot = robot
        self.tool = tool
        self.tcp = transl(0, 0, tcp_z)
        self.tcp_inv = invH(self.tcp)
        self.base_abs = robot.PoseAbs()
        self.base_inv = invH(self.base_abs)
        lim = robot.JointLimits()
        self.lo = jlist(lim[0])[:6]
        self.hi = jlist(lim[1])[:6]
        if len(self.lo) < 6 or len(self.hi) < 6:
            self.lo, self.hi = [-360.0] * 6, [360.0] * 6
        self.zmin = zmin
        self.keepout = keepout      # [(x, y, r)] dunya XY'de girilmez daireler
        try:
            robot.setPoseTool(tool)
        except Exception:
            pass

    def joints(self):
        return jlist(self.robot.Joints())[:6]

    def tcp_abs(self, q=None):
        if q is None:
            q = self.joints()
        return self.base_abs * self.robot.SolveFK(q) * self.tcp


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


def flip_seed(s):
    s = list(s)
    return [s[0], s[1], s[2], s[3] - 180.0 if s[3] > 0 else s[3] + 180.0, -s[4], s[5]]


def ik_best(ctx, candidates, ref):
    """candidates: dunya TCP pozlari listesi (ornegin 0/180 deg simetrik varyantlar).
    En kucuk eklem degisimi gerektiren cozumu dondurur: (q, T, index)."""
    best = (None, None, None, 1e18)
    for k, T in enumerate(candidates):
        for s in (ref, flip_seed(ref)):
            q = ik_one(ctx, T, s)
            if q is None:
                continue
            c = jdist(q, ref)
            if c < best[3]:
                best = (q, T, k, c)
    return best[0], best[1], best[2]


def ik_or_fail(ctx, T, ref, label):
    q = ik_one(ctx, T, ref)
    if q is None:
        q = ik_one(ctx, T, flip_seed(ref))
    if q is None:
        raise Exception('%s: %s icin ters kinematik cozumu yok. Poz: %s' % (ctx.name, label, r3(T.Pos())))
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


# =============================================================================
#  RRT-CONNECT  (eklem uzayinda hareket planlama)
# =============================================================================
def q_valid(ctx, q):
    for i in range(6):
        if q[i] < ctx.lo[i] or q[i] > ctx.hi[i]:
            return False
    p = ctx.tcp_abs(q).Pos()
    if p[2] < ctx.zmin:
        return False
    for (cx, cy, r) in ctx.keepout:
        if math.hypot(p[0] - cx, p[1] - cy) < r:
            return False
    return True


def seg_valid(ctx, a, b):
    n = max(1, int(math.ceil(max(abs(b[i] - a[i]) for i in range(6)) / CHECK_STEP)))
    for k in range(1, n + 1):
        if not q_valid(ctx, [a[i] + (b[i] - a[i]) * k / float(n) for i in range(6)]):
            return False
    return True


def _steer(a, b, step):
    d = max(abs(b[i] - a[i]) for i in range(6))
    if d <= step:
        return list(b)
    return [a[i] + (b[i] - a[i]) * step / d for i in range(6)]


def _nearest(nodes, q):
    best, bd = 0, 1e18
    for i, n in enumerate(nodes):
        d = sum((n[j] - q[j]) ** 2 for j in range(6))
        if d < bd:
            best, bd = i, d
    return best


def _trace(tree, idx):
    out = []
    while idx >= 0:
        out.append(tree['n'][idx])
        idx = tree['p'][idx]
    return out


def _extend(ctx, tree, q):
    i = _nearest(tree['n'], q)
    qn = _steer(tree['n'][i], q, RRT_STEP)
    if not seg_valid(ctx, tree['n'][i], qn):
        return None
    tree['n'].append(qn)
    tree['p'].append(i)
    return len(tree['n']) - 1


def _connect(ctx, tree, q):
    for _ in range(200):
        idx = _extend(ctx, tree, q)
        if idx is None:
            return None
        if max(abs(tree['n'][idx][j] - q[j]) for j in range(6)) < 1e-6:
            return idx
    return None


def shortcut(ctx, path, rng, tries=40):
    path = [list(p) for p in path]
    for _ in range(tries):
        if len(path) <= 2:
            break
        i = rng.randint(0, len(path) - 3)
        j = rng.randint(i + 2, len(path) - 1)
        if seg_valid(ctx, path[i], path[j]):
            path = path[:i + 1] + path[j:]
    return path


def rrt_connect(ctx, qs, qg, rng):
    if seg_valid(ctx, qs, qg):
        return [list(qs), list(qg)], 'direkt (tek segment carpismasiz)'
    lo = [max(ctx.lo[i], min(qs[i], qg[i]) - 45.0) for i in range(6)]
    hi = [min(ctx.hi[i], max(qs[i], qg[i]) + 45.0) for i in range(6)]
    Ts = {'n': [list(qs)], 'p': [-1]}
    Tg = {'n': [list(qg)], 'p': [-1]}
    Ta, Tb = Ts, Tg
    for it in range(RRT_ITERS):
        qr = [rng.uniform(lo[i], hi[i]) for i in range(6)]
        ia = _extend(ctx, Ta, qr)
        if ia is not None:
            ib = _connect(ctx, Tb, Ta['n'][ia])
            if ib is not None:
                if Ta is Ts:
                    path = _trace(Ts, ia)[::-1] + _trace(Tg, ib)[1:]
                else:
                    path = _trace(Ts, ib)[::-1] + _trace(Tg, ia)[1:]
                n_nodes = len(Ts['n']) + len(Tg['n'])
                path = shortcut(ctx, path, rng)
                return path, 'RRT-Connect (%d dugum, %d ara nokta)' % (n_nodes, len(path) - 2)
        Ta, Tb = Tb, Ta
    return None, 'RRT basarisiz'


def lifted_via(ctx, qs, qg):
    """Yedek plan: iki noktanin ortasinda yuksek bir ara nokta."""
    a, b = ctx.tcp_abs(qs), ctx.tcp_abs(qg)
    pa, pb = a.Pos(), b.Pos()
    T = transl((pa[0] + pb[0]) / 2.0, (pa[1] + pb[1]) / 2.0, max(pa[2], pb[2]) + 120.0) * rotx(math.pi)
    mid = [(qs[i] + qg[i]) / 2.0 for i in range(6)]
    cand = [T * rotz(math.radians(a_)) for a_ in range(0, 360, 30)]
    q, _, _ = ik_best(ctx, cand, mid)
    if q is not None and seg_valid(ctx, qs, q) and seg_valid(ctx, q, qg):
        return [list(qs), q, list(qg)]
    return None


def plan_and_move(ctx, qg, rng, label):
    qs = ctx.joints()
    t0 = time.time()
    path, info = rrt_connect(ctx, qs, qg, rng)
    if path is None:
        path = lifted_via(ctx, qs, qg)
        info = 'yedek: yukseltilmis ara nokta' if path is not None else 'yedek: dogrudan MoveJ'
        if path is None:
            path = [qs, list(qg)]
    print('   [%s] %-28s %s  (%.2f s)' % (ctx.name, label, info, time.time() - t0))
    ctx.robot.setSpeed(*SPEED_FAST)
    for q in path[1:]:
        ctx.robot.MoveJ(q)


def move_lin(ctx, q, slow=True):
    ctx.robot.setSpeed(*(SPEED_SLOW if slow else SPEED_FAST))
    try:
        ctx.robot.MoveL(q)
    except Exception as e:
        print('   [%s] MoveL yapilamadi (%s) -> MoveJ ile devam' % (ctx.name, str(e)[:60]))
        ctx.robot.MoveJ(q)


def move_lin_pose(ctx, T, label, slow=True):
    q = ik_or_fail(ctx, T, ctx.joints(), label)
    move_lin(ctx, q, slow)
    return q


# =============================================================================
#  TARGET OLUSTURMA (istasyonda gorsel ve incelenebilir hedefler)
# =============================================================================
def add_target(RDK, name, frame, ctx, tcp_abs, seed):
    """Kartezyen target olusturur ve o poza ait GERCEK eklem cozumunu da kaydeder.
    (Eklemler kaydedilmezse RoboDK, target'i olusturuldugu andaki robot eklemleriyle
    saklar; poz ile eklemler uyusmadigi icin agacta sari unlem gosterir.)"""
    try:
        t = RDK.AddTarget(name, frame, ctx.robot)
        t.setPose(invH(frame.PoseAbs()) * tcp_abs)
        q = ik_one(ctx, tcp_abs, seed)
        if q is None:
            q = ik_one(ctx, tcp_abs, flip_seed(seed))
        if q is not None:
            t.setJoints(q)
        return t
    except Exception:
        return None


def get_item(RDK, name, itype):
    it = RDK.Item(name, itype)
    if not it.Valid():
        raise Exception('"%s" bulunamadi. Lutfen once KOD 1 (Istasyon Kurulumu) calistirin.' % name)
    return it


def find_robots(RDK):
    abb = kuka = None
    for r in RDK.ItemList(ITEM_TYPE_ROBOT):
        n = r.Name().upper()
        if 'ABB' in n and (abb is None or '1200' in n):
            abb = r
        if 'KUKA' in n and (kuka is None or '1100' in n):
            kuka = r
    if abb is None or kuka is None:
        raise Exception('ABB / KUKA robotu bulunamadi.')
    return abb, kuka


# =============================================================================
#  ANA PROGRAM
# =============================================================================
def main():
    seed = RANDOM_SEED if RANDOM_SEED is not None else int(time.time()) % 100000
    rng = random.Random(seed)
    RDK = Robolink()
    try:
        RDK.setCollisionActive(COLLISION_OFF)
    except Exception:
        pass
    RDK.Render(True)

    abb, kuka = find_robots(RDK)
    abb_tool = get_item(RDK, N_ABB_TOOL, ITEM_TYPE_TOOL)
    kuka_tool = get_item(RDK, N_KUKA_TOOL, ITEM_TYPE_TOOL)
    f_mod = get_item(RDK, N_MODULE_FRAME, ITEM_TYPE_FRAME)
    f_sup = get_item(RDK, N_SUPPLY_FRAME, ITEM_TYPE_FRAME)
    f_stg = get_item(RDK, N_STAGING_FRAME, ITEM_TYPE_FRAME)
    cells = [get_item(RDK, n, ITEM_TYPE_OBJECT) for n in N_CELLS]
    cover = get_item(RDK, N_COVER, ITEM_TYPE_OBJECT)

    kuka_xy = kuka.PoseAbs().Pos()
    abb_xy = abb.PoseAbs().Pos()
    A = RobotCtx('ABB', abb, abb_tool, ABB_TCP_Z, ABB_ZMIN,
                 [(kuka_xy[0], kuka_xy[1], 450.0), (abb_xy[0], abb_xy[1], 200.0)])
    K = RobotCtx('KUKA', kuka, kuka_tool, KUKA_TCP_Z, KUKA_ZMIN,
                 [(abb_xy[0], abb_xy[1], 350.0), (kuka_xy[0], kuka_xy[1], 250.0)])
    abb_frame, kuka_frame = abb.Parent(), kuka.Parent()

    def get_home(name, ctx, tcp, nom):
        t = RDK.Item(name, ITEM_TYPE_TARGET)
        if t.Valid():
            q = jlist(t.Joints())[:6]
            if len(q) == 6:
                return q
        q = home_joints(ctx, transl(*tcp) * rotx(math.pi), nom)
        if q is None:
            raise Exception('%s Home hesaplanamadi.' % ctx.name)
        return q

    home_A = get_home(N_ABB_HOME, A, ABB_HOME_TCP, ABB_NOMINAL_J23)
    home_K = get_home(N_KUKA_HOME, K, KUKA_HOME_TCP, KUKA_NOMINAL_J23)

    # ---- eski hedefleri sil ----
    for t in RDK.ItemList(ITEM_TYPE_TARGET):
        try:
            nm = t.Name()
            if nm.startswith('T_ABB_') or nm.startswith('T_KUKA_'):
                t.Delete()
        except Exception:
            pass

    print('=' * 100)
    print(' DUAL-ROBOT BATTERY MODULE ASSEMBLY  |  senaryo tohumu (seed) = %d' % seed)
    print('=' * 100)

    # ------------------------------------------------------------------ 1) BASLANGIC
    for c in cells:
        c.setParentStatic(f_sup)
    cover.setParentStatic(f_stg)
    abb.setJoints(home_A)
    kuka.setJoints(home_K)

    mod_abs = f_mod.PoseAbs()
    sup_abs = f_sup.PoseAbs()
    stg_abs = f_stg.PoseAbs()
    G_CELL = transl(0, 0, CELL_H - GRIP_DEPTH) * rotx(math.pi)   # hucre -> TCP
    G_COVER = transl(0, 0, COVER_T) * rotx(math.pi)              # kapak -> TCP
    FLIP = [eye(4), rotz(math.pi)]                                # 180 deg simetrik varyantlar

    # ------------------------------------------------------------------ 2) RASTGELE KONUM
    print('\n[1] Rastgele hucre konumlari (Cell_Supply_Frame, +-%.0f mm, +-%.0f deg):' % (RAND_XY, RAND_RZ))
    init_poses = []
    for i, c in enumerate(cells):
        for attempt in range(60):
            dx, dy = rng.uniform(-RAND_XY, RAND_XY), rng.uniform(-RAND_XY, RAND_XY)
            rz = rng.uniform(-RAND_RZ, RAND_RZ)
            local = P(dx, SUPPLY_Y[i] + dy, 0, rz)
            Tc = sup_abs * local
            ok = True
            for H in (eye(4), transl(0, 0, APPROACH)):
                q, _, _ = ik_best(A, [H * Tc * G_CELL * F for F in FLIP], home_A)
                if q is None:
                    ok = False
            if ok:
                break
        c.setPose(local)
        init_poses.append((dx, dy, rz))
        print('    %s : x=%+6.2f  y=%+7.2f  rz=%+6.2f deg' % (N_CELLS[i], dx, SUPPLY_Y[i] + dy, rz))

    stage_err = err_pose(rng, STAGE_XY, 0.0, STAGE_RZ, 0.0)
    cover.setPose(stage_err)
    se = pose_error(stg_abs * stage_err, stg_abs)
    print('    Kapak stand ofseti (robot tarafindan bilinmiyor): ' + fmt_err(se))

    results = []
    t_cycle = time.time()

    # ------------------------------------------------------------------ 3-6) ABB
    print('\n[2] ABB IRB 1200 - hucre yerlestirme')
    A.robot.setSpeed(*SPEED_FAST)
    A.robot.MoveJ(home_A)
    for i, cell in enumerate(cells):
        tag = 'C%d' % (i + 1)
        print('  - %s' % N_CELLS[i])
        # --- hedef guncelleme: hucrenin GUNCEL pozundan ---
        C0 = cell.PoseAbs()
        q_app, T_pick, kv = ik_best(A, [transl(0, 0, APPROACH) * C0 * G_CELL * F for F in FLIP], A.joints())
        if q_app is None:
            raise Exception('%s alma yaklasmasi erisilemez.' % tag)
        G = G_CELL * FLIP[kv]                      # secilen tutma (cell -> TCP)
        T_grasp = C0 * G
        T_ret = transl(0, 0, APPROACH) * T_grasp
        slot = mod_abs * transl(0, SLOT_Y[i], 0)
        q_papp, _, pv = ik_best(A, [transl(0, 0, APPROACH) * slot * F * G for F in FLIP], q_app)
        if q_papp is None:
            raise Exception('%s yerlestirme yaklasmasi erisilemez.' % tag)
        C_tgt = slot * FLIP[pv]                    # hucrenin hedef pozu
        C_insp = transl(0, 0, INSPECT_H) * C_tgt
        T_papp = transl(0, 0, APPROACH) * C_tgt * G
        T_insp = C_insp * G
        T_place = C_tgt * G
        for nm, fr, T, sd in (('Pick_Approach', f_sup, T_ret, q_app), ('Pick', f_sup, T_grasp, q_app),
                              ('Place_Approach', f_mod, T_papp, q_papp), ('Place_Inspect', f_mod, T_insp, q_papp),
                              ('Place', f_mod, T_place, q_papp)):
            add_target(RDK, 'T_ABB_%s_%s' % (tag, nm), fr, A, T, sd)

        # --- alma ---
        plan_and_move(A, q_app, rng, tag + ' -> Pick_Approach')
        move_lin_pose(A, T_grasp, tag + ' Pick')
        cell.setParentStatic(abb_tool)             # tutucu kapandi
        rel = cell.Pose()                          # yapay tutma kaymasi
        gz = CELL_H - GRIP_DEPTH
        cell.setPose(rel * transl(0, 0, gz) * err_pose(rng, SLIP_XY, SLIP_Z, SLIP_RZ, SLIP_RXY) * transl(0, 0, -gz))
        move_lin_pose(A, T_ret, tag + ' Pick_Retract')

        # --- transfer (RRT) ---
        plan_and_move(A, q_papp, rng, tag + ' -> Place_Approach')

        # --- olcum yuksekligine in (robot konumlama hatasi ile) ---
        move_lin_pose(A, T_insp * err_pose(rng, EXEC_XY, EXEC_Z, EXEC_RZ, EXEC_RXY), tag + ' Inspect')

        # --- hata hesabi + duzeltme ---
        e_before = pose_error(cell.PoseAbs(), C_insp)
        print('      Duzeltme ONCESI : ' + fmt_err(e_before))
        e = e_before
        n_it = 0
        while not in_tol(e) and n_it < MAX_CORR_ITER:
            n_it += 1
            R = invH(A.tcp_abs()) * cell.PoseAbs()           # hucrenin tutucudaki gercek pozu
            T_need = C_insp * invH(R) * err_pose(rng, REPEAT_MM, REPEAT_MM, REPEAT_DEG, REPEAT_DEG)
            move_lin_pose(A, T_need, tag + ' Correction')
            e = pose_error(cell.PoseAbs(), C_insp)
        print('      Duzeltme SONRASI: ' + fmt_err(e) + '  (%d iterasyon)' % n_it)

        # --- yerine indir + birak ---
        R = invH(A.tcp_abs()) * cell.PoseAbs()
        move_lin_pose(A, C_tgt * invH(R) * err_pose(rng, REPEAT_MM, REPEAT_MM, REPEAT_DEG, REPEAT_DEG),
                      tag + ' Place')
        cell.setParentStatic(f_mod)                # tutucu acildi
        e_final = pose_error(cell.PoseAbs(), C_tgt)
        print('      Yuvadaki SON    : ' + fmt_err(e_final) + ('   -> TOLERANS ICINDE' if in_tol(e_final) else '   -> TOLERANS DISI!'))
        T_pr = transl(0, 0, APPROACH) * A.tcp_abs()
        add_target(RDK, 'T_ABB_%s_Place_Retract' % tag, f_mod, A, T_pr, A.joints())
        move_lin_pose(A, T_pr, tag + ' Place_Retract', slow=False)
        results.append((N_CELLS[i], e_before, e, e_final, n_it))

    plan_and_move(A, home_A, rng, 'ABB -> Home')
    print('  ABB Home konumunda. Koordinasyon kilidi acildi -> KUKA basliyor.')

    # ------------------------------------------------------------------ 7) KUKA
    print('\n[3] KUKA KR 10 R1100 sixx - kapak montaji')
    K.robot.setSpeed(*SPEED_FAST)
    K.robot.MoveJ(home_K)
    # robot kapagi NOMINAL stand pozunda varsayar (gercek ofset bilinmiyor)
    Cn = stg_abs
    q_kapp, _, kv = ik_best(K, [transl(0, 0, APPROACH) * Cn * G_COVER * F for F in FLIP], K.joints())
    if q_kapp is None:
        raise Exception('Kapak alma yaklasmasi erisilemez.')
    Gc = G_COVER * FLIP[kv]
    T_kpick = Cn * Gc
    T_kret = transl(0, 0, APPROACH) * T_kpick
    seat = mod_abs * transl(0, 0, COVER_SEAT_Z)
    q_kpapp, _, pv = ik_best(K, [transl(0, 0, APPROACH) * seat * F * Gc for F in FLIP], q_kapp)
    if q_kpapp is None:
        raise Exception('Kapak yerlestirme yaklasmasi erisilemez.')
    Cv_tgt = seat * FLIP[pv]
    Cv_hover = transl(0, 0, COVER_HOVER) * Cv_tgt
    for nm, fr, T, sd in (('Cover_Pick_Approach', f_stg, T_kret, q_kapp), ('Cover_Pick', f_stg, T_kpick, q_kapp),
                          ('Cover_Place_Approach', f_mod, transl(0, 0, APPROACH) * Cv_tgt * Gc, q_kpapp),
                          ('Cover_Hover', f_mod, Cv_hover * Gc, q_kpapp), ('Cover_Place', f_mod, Cv_tgt * Gc, q_kpapp)):
        add_target(RDK, 'T_KUKA_' + nm, fr, K, T, sd)

    plan_and_move(K, q_kapp, rng, '-> Cover_Pick_Approach')
    move_lin_pose(K, T_kpick, 'Cover_Pick')
    cover.setParentStatic(kuka_tool)               # vakum acildi
    move_lin_pose(K, T_kret, 'Cover_Pick_Retract')
    plan_and_move(K, q_kpapp, rng, '-> Cover_Place_Approach')
    move_lin_pose(K, Cv_hover * Gc * err_pose(rng, EXEC_XY, EXEC_Z, EXEC_RZ, EXEC_RXY), 'Cover_Hover')

    e_before = pose_error(cover.PoseAbs(), Cv_hover)
    print('      Kapak hizalama ONCESI : ' + fmt_err(e_before))
    e = e_before
    n_it = 0
    while not in_tol(e) and n_it < MAX_CORR_ITER:
        n_it += 1
        R = invH(K.tcp_abs()) * cover.PoseAbs()
        move_lin_pose(K, Cv_hover * invH(R) * err_pose(rng, REPEAT_MM, REPEAT_MM, REPEAT_DEG, REPEAT_DEG),
                      'Cover_Correction')
        e = pose_error(cover.PoseAbs(), Cv_hover)
    print('      Kapak hizalama SONRASI: ' + fmt_err(e) + '  (%d iterasyon)' % n_it)
    R = invH(K.tcp_abs()) * cover.PoseAbs()
    move_lin_pose(K, Cv_tgt * invH(R) * err_pose(rng, REPEAT_MM, REPEAT_MM, REPEAT_DEG, REPEAT_DEG),
                  'Cover_Place')
    cover.setParentStatic(f_mod)                   # vakum kapandi
    e_final = pose_error(cover.PoseAbs(), Cv_tgt)
    print('      Kapak SON             : ' + fmt_err(e_final) + ('   -> TOLERANS ICINDE' if in_tol(e_final) else '   -> TOLERANS DISI!'))
    results.append((N_COVER, e_before, e, e_final, n_it))
    T_kpr = transl(0, 0, APPROACH) * K.tcp_abs()
    add_target(RDK, 'T_KUKA_Cover_Place_Retract', f_mod, K, T_kpr, K.joints())
    move_lin_pose(K, T_kpr, 'Cover_Place_Retract', slow=False)
    plan_and_move(K, home_K, rng, 'KUKA -> Home')
    cycle = time.time() - t_cycle

    # ------------------------------------------------------------------ 8) RAPOR
    print('\n' + '=' * 100)
    print(' SONUC TABLOSU  (tolerans: %.2f mm / %.2f deg)' % (POS_TOL, ROT_TOL))
    print('-' * 100)
    print(' %-18s | %-21s | %-21s | %-21s | iter' % ('Parca', 'Once |p| / |R|', 'Sonra |p| / |R|', 'Yuvada |p| / |R|'))
    ok_all = True
    for name, b, a, f, n in results:
        ok_all = ok_all and in_tol(f)
        print(' %-18s | %8.3f mm %6.3f deg | %8.3f mm %6.3f deg | %8.3f mm %6.3f deg | %d'
              % (name, b['dpos'], b['dang'], a['dpos'], a['dang'], f['dpos'], f['dang'], n))
    print('-' * 100)
    print(' Toplam cevrim suresi (simulasyon, gercek zaman): %.1f s   |   Durum: %s'
          % (cycle, 'BASARILI' if ok_all else 'KONTROL EDIN'))

    # CSV
    path = None
    try:
        st_dir = str(RDK.getParam('PATH_OPENSTATION'))
    except Exception:
        st_dir = ''
    for d in (st_dir, os.path.expanduser('~'), tempfile.gettempdir()):
        try:
            if d and os.path.isdir(d):
                path = os.path.join(d, 'Battery_Assembly_Report_seed%d.csv' % seed)
                with open(path, 'w') as f:
                    f.write('part,before_dx,before_dy,before_dz,before_dpos_mm,before_rx,before_ry,before_rz,before_dang_deg,'
                            'after_dpos_mm,after_dang_deg,final_dx,final_dy,final_dz,final_dpos_mm,final_dang_deg,iterations\n')
                    for name, b, a, fe, n in results:
                        f.write('%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d\n' % (
                            name, b['dx'], b['dy'], b['dz'], b['dpos'], b['rx'], b['ry'], b['rz'], b['dang'],
                            a['dpos'], a['dang'], fe['dx'], fe['dy'], fe['dz'], fe['dpos'], fe['dang'], n))
                break
        except Exception:
            path = None
    if path:
        print(' Rapor kaydedildi: ' + path)
    print('=' * 100)
    RDK.ShowMessage('Montaj tamamlandi (seed %d): %s' % (seed, 'BASARILI' if ok_all else 'KONTROL EDIN'), False)


main()

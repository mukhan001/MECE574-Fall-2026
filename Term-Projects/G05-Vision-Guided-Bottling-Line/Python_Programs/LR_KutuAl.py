from robodk.robolink import *
from robodk.robomath import *
import time
import math
import random

RDK = Robolink()
RDK.ShowMessage('LR_KutuAl basladi', False)


def bitir(mesaj):
    if str(RDK.getParam('SESSIZ')).strip().startswith('1'):
        RDK.setParam('SON_MESAJ', mesaj)
    else:
        RDK.ShowMessage(mesaj, True)
    RDK.setParam('BITTI', '1')
    quit()


rob = None
for r in RDK.ItemList(ITEM_TYPE_ROBOT):
    if 'LR Mate' in r.Name():
        rob = r
if rob is None:
    adlar = [r.Name() for r in RDK.ItemList(ITEM_TYPE_ROBOT)]
    bitir('LR Mate robotu bulunamadi. Robotlar: ' + ', '.join(adlar))
tool = RDK.Item('Gripper_LRMate_1cup', ITEM_TYPE_TOOL)
kutu_ana = RDK.Item('Box_Test')
palet = RDK.Item('Frame_Pallet_Empty')
bant1 = RDK.Item('Conveyor1_Boxes')
istasyon = RDK.ActiveStation()

# AYARLAR
ADIM_DERECE = 8.0
BEKLE = 0.0
KUTU_X = 412
KUTU_Y = 496
KUTU_YUKSEKLIK = 330
BOS_X = 600
BOS_Y = 720
BOS_Z = 0
BOS_DONUS = 0
BANT_X = 300
KUTU_DURMA = 1300
ON_Z = 200
KAYDIR = True
KAYDIR_ADIM = 40
KAYDIR_BEKLE = 0.01
# Rastgele kutu: kutu Conv1 uzerinde her seferinde farkli yerde ve hafif yamuk durur
RASTGELE_KUTU = True
KUTU_KAYMA_X = 80     # bant yonunde +/- mm
KUTU_KAYMA_Y = 30     # yana +/- mm
KUTU_ACI = 8          # +/- derece

eksik = [ad for ad, x in [('Fanuc LR Mate 200iD/4SH', rob), ('Gripper_LRMate_1cup', tool), ('Box_Test', kutu_ana), ('Frame_Pallet_Empty', palet), ('Conveyor1_Boxes', bant1)] if not x.Valid()]
if eksik:
    bitir('Bulunamadi: ' + ', '.join(eksik))

n_eksen = len(rob.JointsHome().list())
rob.setPoseTool(tool)

def tcp_from(j):
    return rob.PoseAbs() * rob.SolveFK(j, eye(4), eye(4)) * rob.PoseTool()

def mesafe(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a.Pos(), b.Pos())))

def yon_ok(a, b):
    za = a.VZ()
    zb = b.VZ()
    return (za[0] * zb[0] + za[1] * zb[1] + za[2] * zb[2]) > 0.995

def ik_coz(T_abs, onceki):
    try:
        Tb = invH(rob.PoseAbs()) * T_abs
        j = rob.SolveIK(Tb, onceki, rob.PoseTool(), eye(4))
        jl = j.list()
        if len(jl) < n_eksen:
            return None
        jl = jl[:n_eksen]
        T = tcp_from(jl)
        if mesafe(T, T_abs) > 2.0 or not yon_ok(T, T_abs):
            return None
        return jl
    except Exception:
        return None

def ust(T):
    return transl(0, 0, ON_Z) * T

T1 = palet.PoseAbs() * transl(BOS_X, BOS_Y, BOS_Z) * rotz(BOS_DONUS * pi / 180.0)
Tb1 = bant1.PoseAbs()
T2 = Tb1 * transl(BANT_X, 0, 0)

# Kutunun hatasiz durma noktasi (kamera bu noktaya gore olcer)
N = Tb1 * transl(BANT_X + KUTU_DURMA, 0, 0)
RDK.setParam('KUTU_NOMINAL', ' '.join(['%.6f' % v for v in Pose_2_TxyzRxyz(N)]))


def merkez_don(a_derece):
    # Kutuyu kendi merkezi etrafinda dondurur
    return transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0) * rotz(a_derece * pi / 180.0) * transl(-KUTU_X / 2.0, -KUTU_Y / 2.0, 0)


if RASTGELE_KUTU:
    dx = random.uniform(-KUTU_KAYMA_X, KUTU_KAYMA_X)
    dy = random.uniform(-KUTU_KAYMA_Y, KUTU_KAYMA_Y)
    da = random.uniform(-KUTU_ACI, KUTU_ACI)
else:
    dx = 0.0
    dy = 0.0
    da = 0.0
RDK.setParam('KUTU_GERCEK', '%.3f %.3f %.3f' % (dx, dy, da))

GRIPLER = [('duvar x=0', 8, KUTU_Y / 2.0), ('duvar x=max', KUTU_X - 8, KUTU_Y / 2.0), ('duvar y=0', KUTU_X / 2.0, 8), ('duvar y=max', KUTU_X / 2.0, KUTU_Y - 8)]
ACILAR = [0, 45, 90, 135, 180, 225, 270, 315]
j_home = rob.JointsHome().list()[:n_eksen]
b0 = rob.PoseAbs().Pos()

secim = None
bilgi = []
for ad, gx, gy in GRIPLER:
    p1 = (T1 * transl(gx, gy, 0)).Pos()
    p2 = (T2 * transl(gx, gy, 0)).Pos()
    d1 = math.hypot(p1[0] - b0[0], p1[1] - b0[1])
    d2 = math.hypot(p2[0] - b0[0], p2[1] - b0[1])
    bilgi.append('%s: palette %.0f mm, bantta %.0f mm' % (ad, d1, d2))
    if secim is None:
        for a in ACILAR:
            GR = transl(gx, gy, KUTU_YUKSEKLIK) * rotz(a * pi / 180.0) * rotx(pi)
            noktalar = [ust(T1 * GR), T1 * GR, ust(T2 * GR), T2 * GR]
            J = []
            onceki = j_home
            ok = True
            for T in noktalar:
                j = ik_coz(T, onceki)
                if j is None:
                    ok = False
                    break
                J.append(j)
                onceki = j
            if ok:
                secim = (ad, a, GR, J)
                break

if secim is None:
    bitir('ERISILEMEZ, sahne degismedi.\nTutma noktalarinin robot tabanina yatay uzakligi (erisim yaklasik 550 mm):\n' + '\n'.join(bilgi))

secim_ad, secim_aci, GR, J = secim
GR_ters = invH(GR)

sablon = RDK.Item('Box_Sablon')
if not sablon.Valid():
    kutu_ana.Copy()
    sablon = RDK.Paste()
    sablon.setName('Box_Sablon')
    pz0 = sablon.PoseAbs()
    sablon.setParent(istasyon)
    sablon.setPoseAbs(pz0)
    for c in sablon.Childs():
        c.Delete()
    sablon.setVisible(False)

eski = RDK.Item('Box_Yeni')
if eski.Valid():
    eski.Delete()
sablon.Copy()
kutu = RDK.Paste()
kutu.setName('Box_Yeni')
kutu.setParent(istasyon)
kutu.setVisible(True)
kutu.setPoseAbs(T1)

cj = j_home[:]
tasi = False

def hareket(j1):
    global cj
    fark = max(abs(a - b) for a, b in zip(cj, j1))
    adim = max(5, int(fark / ADIM_DERECE))
    for i in range(1, adim + 1):
        u = i / float(adim)
        j = [a + (b - a) * u for a, b in zip(cj, j1)]
        rob.setJoints(j)
        if tasi:
            kutu.setPoseAbs(tcp_from(j) * GR_ters)
        time.sleep(BEKLE)
    cj = j1[:]

mesaj = ''
try:
    rob.setJoints(j_home)

    hareket(J[0])
    hareket(J[1])
    tasi = True

    hareket(J[0])
    hareket(J[2])
    hareket(J[3])
    kutu.setPoseAbs(T2)
    tasi = False

    hareket(J[2])
    hareket(j_home)

    son_x = KUTU_DURMA + dx
    if KAYDIR:
        n = max(1, int(abs(son_x) / float(KAYDIR_ADIM)))
        for i in range(1, n + 1):
            u = i / float(n)
            yum = u * u * (3 - 2 * u)
            T = Tb1 * transl(BANT_X + u * son_x, yum * dy, 0) * merkez_don(yum * da)
            kutu.setPoseAbs(T)
            time.sleep(KAYDIR_BEKLE)
    else:
        kutu.setPoseAbs(N * transl(dx, dy, 0) * merkez_don(da))

    mesaj = 'Bos kutu Conv1 e kondu.\n'
    mesaj += 'Kutu durma: kayma x=%.0f y=%.0f mm, aci=%.1f derece\n' % (dx, dy, da)
    mesaj += 'Tutma: %s, aci %d derece\n' % (secim_ad, secim_aci) + '\n'.join(bilgi)

except Exception as e:
    mesaj = 'HATA: ' + str(e)

bitir(mesaj)

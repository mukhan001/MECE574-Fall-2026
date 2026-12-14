from robodk.robolink import *
from robodk.robomath import *
import time
import math

RDK = Robolink()
RDK.ShowMessage('M_Palet basladi', False)


def bitir(mesaj):
    if str(RDK.getParam('SESSIZ')).strip().startswith('1'):
        RDK.setParam('SON_MESAJ', mesaj)
    else:
        RDK.ShowMessage(mesaj, True)
    RDK.setParam('BITTI', '1')
    quit()


rob = None
for r in RDK.ItemList(ITEM_TYPE_ROBOT):
    if 'M-710' in r.Name():
        rob = r
tool = RDK.Item('Gripper_M710_4cup', ITEM_TYPE_TOOL)
# Tek basina calisinca kutunun adi Box_Yeni, ANA_PLC icinde Box_Test olur
kutu = RDK.Item('Box_Yeni', ITEM_TYPE_OBJECT)
if not kutu.Valid():
    kutu = RDK.Item('Box_Test', ITEM_TYPE_OBJECT)
palet = RDK.Item('Frame_Pallet_Full')

# AYARLAR (ANA_PLC deki palet kontrolu ile ayni olmali)
ADIM_DERECE = 4.0
BEKLE = 0.0
KUTU_YUKSEKLIK = 330
KUTU_X = 412
KUTU_Y = 496
GRIP_X = 206
GRIP_Y = 248
PALET_Z = 0
PALET_X0 = 50
PALET_Y0 = 50
ARALIK = 40
SAYAC_SIFIRLA = False
ON_Z_LISTE = [300, 200, 120]
GRIP_DONUS_LISTE = [0, pi / 2, pi, -pi / 2]
KUTU_DONUS_LISTE = [0, pi]

if rob is None or not tool.Valid() or not kutu.Valid() or not palet.Valid():
    bitir('M_Palet: robot, tutucu, kutu veya Frame_Pallet_Full bulunamadi')

if SAYAC_SIFIRLA:
    RDK.setParam('PaletSayac', '0')
try:
    sayac = int(float(RDK.getParam('PaletSayac')))
except Exception:
    sayac = 0

kat = sayac // 4
yer = sayac % 4
sutun = yer % 2
satir = yer // 2
px = PALET_X0 + sutun * (KUTU_X + ARALIK)
py = PALET_Y0 + satir * (KUTU_Y + ARALIK)
pz = PALET_Z + kat * KUTU_YUKSEKLIK

rob.setPoseTool(tool)
n_eksen = len(rob.JointsHome().list())


def tcp_from(j):
    return rob.PoseAbs() * rob.SolveFK(j, eye(4), eye(4)) * rob.PoseTool()


def mesafe(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a.Pos(), b.Pos())))


def ik_coz(T_abs, onceki):
    try:
        Tb = invH(rob.PoseAbs()) * T_abs
        j = rob.SolveIK(Tb, onceki, rob.PoseTool(), eye(4))
        jl = j.list()
        if len(jl) < n_eksen:
            return None
        jl = jl[:n_eksen]
        if mesafe(tcp_from(jl), T_abs) > 2.0:
            return None
        return jl
    except Exception:
        return None


def kutu_hedef(kd):
    return palet.PoseAbs() * transl(px, py, pz) * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0) * rotz(kd) * transl(-KUTU_X / 2.0, -KUTU_Y / 2.0, 0)


j_home = rob.JointsHome().list()[:n_eksen]
T_kutu1 = kutu.PoseAbs()

secim = None
for kd in KUTU_DONUS_LISTE:
    if secim is not None:
        break
    T_kutu2 = kutu_hedef(kd)
    for gd in GRIP_DONUS_LISTE:
        if secim is not None:
            break
        GR = transl(GRIP_X, GRIP_Y, KUTU_YUKSEKLIK) * rotz(gd) * rotx(pi)
        for onz in ON_Z_LISTE:
            noktalar = [transl(0, 0, onz) * T_kutu1 * GR, T_kutu1 * GR, transl(0, 0, onz) * T_kutu2 * GR, T_kutu2 * GR]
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
                secim = (kd, gd, onz, GR, J, T_kutu2)
                break

if secim is None:
    merkez = (kutu_hedef(0) * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0)).Pos()
    b0 = rob.PoseAbs().Pos()
    d = math.hypot(merkez[0] - b0[0], merkez[1] - b0[1])
    bitir('ERISILEMEZ: kutu no %d (kat %d, yer %d). Yerin robot tabanina yatay uzakligi: %.0f mm. Sahne degismedi.' % (sayac + 1, kat + 1, yer + 1, d))

kd, gd, onz, GR, J, T_kutu2 = secim
GR_ters = invH(GR)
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
    for s in RDK.ItemList(ITEM_TYPE_OBJECT):
        if s.Name().startswith('BB_') and s.Parent().Name() != kutu.Name():
            pzz = s.PoseAbs()
            s.setParent(kutu)
            s.setPoseAbs(pzz)

    rob.setJoints(j_home)
    hareket(J[0])
    hareket(J[1])
    tasi = True
    hareket(J[0])
    hareket(J[2])
    hareket(J[3])
    kutu.setPoseAbs(T_kutu2)
    tasi = False
    hareket(J[2])
    hareket(j_home)

    RDK.setParam('PaletSayac', str(sayac + 1))
    mesaj = 'Kutu %d palete kondu (kat %d, yer %d). Kutu donusu %d, tutma acisi %d, yaklasma %d mm' % (sayac + 1, kat + 1, yer + 1, round(kd * 180 / pi), round(gd * 180 / pi), onz)

except Exception as e:
    mesaj = 'HATA: ' + str(e)

bitir(mesaj)

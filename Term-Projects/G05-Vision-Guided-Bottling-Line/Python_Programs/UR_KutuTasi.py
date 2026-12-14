from robodk.robolink import *
from robodk.robomath import *
import time
import math

RDK = Robolink()
RDK.ShowMessage('UR_KutuTasi basladi', False)


def bitir(mesaj):
    if str(RDK.getParam('SESSIZ')).strip().startswith('1'):
        RDK.setParam('SON_MESAJ', mesaj)
    else:
        RDK.ShowMessage(mesaj, True)
    RDK.setParam('BITTI', '1')
    quit()


ur = RDK.Item('UR10')
tool = RDK.Item('Gripper_UR10_4cup')
# Tek basina calisinca kutunun adi Box_Yeni, ANA_PLC icinde Box_Test olur
kutu = RDK.Item('Box_Yeni', ITEM_TYPE_OBJECT)
if not kutu.Valid():
    kutu = RDK.Item('Box_Test', ITEM_TYPE_OBJECT)
home = RDK.Item('UR_Home')
red = RDK.Item('Red_Kutusu', ITEM_TYPE_OBJECT)
bant2 = RDK.Item('Conveyor2_FullBoxes')

# AYARLAR
ADIM_DERECE = 6.0
YAVAS_IZLE = False        # True: kontrol icin robot yavas hareket eder
BEKLE = 0.04 if YAVAS_IZLE else 0.0
KUTU_X = 412
KUTU_Y = 496
KUTU_YUKSEKLIK = 330
DUVAR_PAY = 20        # kupa merkezinin duvara uzakligi (mm)
ON_Z_LISTE = [250, 200, 150]
KUTU2_X = 200
KAYDIR = True
KAYDIR_MESAFE = 1200
KAYDIR_ADIM = 20
KAYDIR_BEKLE = 0.01
# Tasirken kutu red kutusunun icinden gecmesin
YAN_PAY = 10              # red kutusunun yanindan gecerken yatay bosluk (mm)
UST_PAY = 60              # red kutusunun ustunden gecerken dikey bosluk (mm)
ARA_YUKSEKLIK = [150, 300, 450, 600]   # gerekirse yolun ortasina eklenen yukseklik
KOL_PAY = 60              # kutu ile UR10 un kendi kolu arasindaki bosluk (mm)
ORNEK = 12                # yol kontrolunde her hareket kac adimda kontrol edilir

# Denenecek tutma noktalari (ilki eski ayar: GRIP_X=392, GRIP_Y=248, pi/2)
GRIPLER = [
    ('duvar x=max', KUTU_X - DUVAR_PAY, KUTU_Y / 2.0, pi / 2),
    ('duvar x=max ters', KUTU_X - DUVAR_PAY, KUTU_Y / 2.0, -pi / 2),
    ('duvar x=0', DUVAR_PAY, KUTU_Y / 2.0, pi / 2),
    ('duvar x=0 ters', DUVAR_PAY, KUTU_Y / 2.0, -pi / 2),
    ('duvar y=0', KUTU_X / 2.0, DUVAR_PAY, 0),
    ('duvar y=0 ters', KUTU_X / 2.0, DUVAR_PAY, pi),
    ('duvar y=max', KUTU_X / 2.0, KUTU_Y - DUVAR_PAY, 0),
    ('duvar y=max ters', KUTU_X / 2.0, KUTU_Y - DUVAR_PAY, pi),
]

eksik = [ad for ad, x in [('UR10', ur), ('Gripper_UR10_4cup', tool), ('Box_Yeni / Box_Test', kutu), ('UR_Home', home), ('Conveyor2_FullBoxes', bant2)] if not x.Valid()]
if eksik:
    bitir('Bulunamadi: ' + ', '.join(eksik))

siseler = [it for it in RDK.ItemList(ITEM_TYPE_OBJECT) if it.Name().startswith('BB_')]
if len(siseler) == 0:
    bitir('Kutuda sise yok. Once UR_GorusDoldur calistirin.')

ur.setPoseTool(tool)


def tcp_from(j):
    return ur.PoseAbs() * ur.SolveFK(j, eye(4), eye(4)) * ur.PoseTool()


def mesafe(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a.Pos(), b.Pos())))


def ik_coz(T_abs, onceki):
    try:
        Tb = invH(ur.PoseAbs()) * T_abs
        j = ur.SolveIK(Tb, onceki, ur.PoseTool(), eye(4))
        jl = j.list()
        if len(jl) < 6:
            return None
        jl = jl[:6]
        if mesafe(tcp_from(jl), T_abs) > 1.0:
            return None
        return jl
    except Exception:
        return None


def nokta_engelde(p):
    # p: mutlak nokta. Red kutusunun icinde/ustunde mi?
    if not red.Valid():
        return False
    q = (invH(red.PoseAbs()) * transl(p[0], p[1], p[2])).Pos()
    if q[0] < -YAN_PAY or q[0] > KUTU_X + YAN_PAY:
        return False
    if q[1] < -YAN_PAY or q[1] > KUTU_Y + YAN_PAY:
        return False
    return q[2] < KUTU_YUKSEKLIK + UST_PAY


def kol_temiz(j, Tb):
    # UR10 un taban, omuz, dirsek ve ilk bilegi arasindaki cizgiler kutunun icinden geciyor mu?
    try:
        pozlar = ur.JointPoses(j)
    except Exception:
        return True
    noktalar = [(ur.PoseAbs() * P).Pos() for P in pozlar[0:5]]
    Tb_ters = invH(Tb)
    for a, b in zip(noktalar[:-1], noktalar[1:]):
        for k in range(4):
            t = k / 3.0
            p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
            q = (Tb_ters * transl(p[0], p[1], p[2])).Pos()
            if -KOL_PAY < q[0] < KUTU_X + KOL_PAY and -KOL_PAY < q[1] < KUTU_Y + KOL_PAY and -KOL_PAY < q[2] < KUTU_YUKSEKLIK + KOL_PAY:
                return False
    return True


def yol_temiz(ja, jb, GR_t):
    # Iki eklem durumu arasindaki dogrusal hareketi 25 adimda kontrol eder
    for i in range(ORNEK + 1):
        u = i / float(ORNEK)
        j = [a + (b - a) * u for a, b in zip(ja, jb)]
        Tb = tcp_from(j) * GR_t
        if not kol_temiz(j, Tb):
            return False
        for x in [0, KUTU_X / 2.0, KUTU_X]:
            for y in [0, KUTU_Y / 2.0, KUTU_Y]:
                if nokta_engelde((Tb * transl(x, y, 0)).Pos()):
                    return False
    return True


def ara_noktalar(J, T_u1, T_u2, GR_t, sadece_direkt):
    # Dogrudan yol temizse ara nokta yok; degilse yuksek ara noktalar dener
    if yol_temiz(J[0], J[2], GR_t):
        return []
    if sadece_direkt:
        return None
    p1 = T_u1.Pos()
    p2 = T_u2.Pos()
    for ek in ARA_YUKSEKLIK:
        # 1) Ortada yuksek nokta + birakma yerinin tam ustu (kutu dikey iner)
        mx = (p1[0] + p2[0]) / 2.0
        my = (p1[1] + p2[1]) / 2.0
        mz = max(p1[2], p2[2]) + ek
        Tv1 = transl(mx - p2[0], my - p2[1], mz - p2[2]) * T_u2
        Tv2 = transl(0, 0, mz - p2[2]) * T_u2
        jv1 = ik_coz(Tv1, J[0])
        if jv1 is not None:
            jv2 = ik_coz(Tv2, jv1)
            if jv2 is not None:
                if yol_temiz(J[0], jv1, GR_t) and yol_temiz(jv1, jv2, GR_t) and yol_temiz(jv2, J[2], GR_t):
                    return [jv1, jv2]
        for oran in [0.5, 0.35, 0.65]:
            mx = p1[0] + (p2[0] - p1[0]) * oran
            my = p1[1] + (p2[1] - p1[1]) * oran
            mz = max(p1[2], p2[2]) + ek
            for T_ref, p_ref in [(T_u2, p2), (T_u1, p1)]:
                Tv = transl(mx - p_ref[0], my - p_ref[1], mz - p_ref[2]) * T_ref
                jv = ik_coz(Tv, J[0])
                if jv is None:
                    continue
                if yol_temiz(J[0], jv, GR_t) and yol_temiz(jv, J[2], GR_t):
                    return [jv]
    return None


def bitis_temiz(J, GR_t):
    # Kutu Conv2 ye birakildiginda red kutusuyla ic ice mi?
    return yol_temiz(J[2], J[3], GR_t)


j_home = home.Joints().list()[:6]
T_kutu1 = kutu.PoseAbs()
T_kutu2 = bant2.PoseAbs() * transl(KUTU2_X, 0, 0)

# Erisilebilen ilk tutma noktasini bul
t_plan = time.time()
secim = None
bitis_sorun = False
adaylar = []
for ad, gx, gy, gd in GRIPLER:
    GR = transl(gx, gy, KUTU_YUKSEKLIK) * rotz(gd) * rotx(pi)
    for on_z in ON_Z_LISTE:
        noktalar = [transl(0, 0, on_z) * T_kutu1 * GR, T_kutu1 * GR,
                    transl(0, 0, on_z) * T_kutu2 * GR, T_kutu2 * GR]
        J = []
        onceki = j_home
        for T in noktalar:
            j = ik_coz(T, onceki)
            if j is None:
                break
            J.append(j)
            onceki = j
        if len(J) == 4:
            if not bitis_temiz(J, invH(GR)):
                bitis_sorun = True
                continue
            adaylar.append((ad, on_z, GR, J, noktalar))

# 1. tur: once ara noktasiz (hizli) yol; 2. tur: gerekirse ara noktali yol
for sadece_direkt in [True, False]:
    for ad, on_z, GR, J, noktalar in adaylar:
        ara = ara_noktalar(J, noktalar[0], noktalar[2], invH(GR), sadece_direkt)
        if ara is not None:
            secim = (ad, on_z, GR, J, ara)
            break
    if secim is not None:
        break
t_plan = time.time() - t_plan

if secim is None:
    if bitis_sorun:
        bitir('ERISILEMEZ: Conv2 deki birakma yeri red kutusuyla ic ice. Red kutusunu (masasiyla) Conv2 den biraz uzaklastirin.')
    bitir('ERISILEMEZ: red kutusuna ve robotun kendi koluna carpmadan tasima yolu bulunamadi (sahne degismedi)')

secim_ad, secim_z, GR, J, ARA = secim
GR_ters = invH(GR)
J_ust1, J_grip, J_ust2, J_place = J
cj = j_home[:]
tasi = False


def hareket(j1):
    global cj
    fark = max(abs(a - b) for a, b in zip(cj, j1))
    adim = max(5, int(fark / ADIM_DERECE))
    for i in range(1, adim + 1):
        u = i / float(adim)
        j = [a + (b - a) * u for a, b in zip(cj, j1)]
        ur.setJoints(j)
        if tasi:
            kutu.setPoseAbs(tcp_from(j) * GR_ters)
        time.sleep(BEKLE)
    cj = j1[:]


mesaj = ''
try:
    for s in siseler:
        pz = s.PoseAbs()
        s.setParent(kutu)
        s.setPoseAbs(pz)

    ur.setJoints(j_home)

    hareket(J_ust1)
    hareket(J_grip)
    tasi = True

    hareket(J_ust1)
    for jv in ARA:
        hareket(jv)
    hareket(J_ust2)
    hareket(J_place)
    kutu.setPoseAbs(T_kutu2)
    tasi = False

    hareket(J_ust2)
    hareket(j_home)

    if KAYDIR:
        n = max(1, int(KAYDIR_MESAFE / float(KAYDIR_ADIM)))
        for i in range(1, n + 1):
            kutu.setPoseAbs(T_kutu2 * transl(i * KAYDIR_ADIM, 0, 0))
            time.sleep(KAYDIR_BEKLE)

    mesaj = 'Kutu Conv2 uzerine tasindi, %d sise kutuyla birlikte.\n' % len(siseler)
    mesaj += 'Tutma: %s, yaklasma %d mm\n' % (secim_ad, secim_z)
    if ARA:
        mesaj += 'Red kutusunun ustunden %d ara noktayla gecildi' % len(ARA)
    else:
        mesaj += 'Dogrudan yol (red kutusuna carpma yok)'
    mesaj += '\nYol kontrolu: red kutusu ve UR10 kolu ile carpisma yok'
    mesaj += '\nYol planlama suresi: %.1f s' % t_plan

except Exception as e:
    mesaj = 'HATA: ' + str(e)

bitir(mesaj)

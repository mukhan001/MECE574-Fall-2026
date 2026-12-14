from robodk.robolink import *
from robodk.robomath import *
import os
import math
import time
import random
import cv2
import numpy as np

RDK = Robolink()
RDK.Render(True)
RDK.ShowMessage('UR_GorusDoldur basladi', False)


def bitir(mesaj):
    RDK.Render(True)
    if str(RDK.getParam('SESSIZ')).strip().startswith('1'):
        RDK.setParam('SON_MESAJ', mesaj)
    else:
        RDK.ShowMessage(mesaj, True)
    RDK.setParam('BITTI', '1')
    quit()


# ---------- AYARLAR ----------
TEK_TUR = False       # True: test icin tek besleme turu
HEDEF_SISE = 12
SISE_MIN = 3
SISE_MAX = 6
YATIK_ORANI = 0.4
ALAN_X = 230
ALAN_Y = 150
BOSLUK = 25
SISE_BOY = 155
SISE_YARICAP = 33
SISE_UST = 155
UZUN_ORAN = 1.5
MERKEZ_Y = 215
KAMERA_Z = 1500
UR_KENARA = 90
KAMERA_AYAR = 'FOCAL_LENGTH=6 FOV=30 '
KAMERA_AYAR += 'FAR_LENGTH=4000 SIZE=640x480 '
KAMERA_AYAR += 'BG_COLOR=black'
CUP_X = 90
CUP_Y = 42
YAKLASMA = 300
HAZIR_Z = 750
KUTU_TABAN = 10
KUTU_YUKARI = 450
KUTU_X = 412
KUTU_Y = 496
KUTU_H = 330
KUPA_PAY = 35
BOX_CX = 206
BOX_CY = 248
SLOT_X = 120
SLOT_Y = 110
BESLEME_MESAFE = 1500
BESLEME_ADIM = 20
ADIM_DERECE = 6.0
YONLER = [0, 90, 180, 270]
# Dirsek kontrolu: robot kolu kutu ve bandin icinden gecmesin
DIRSEK_KONTROL = True
DIRSEK_PAY = 100      # dirsek, kutu kenarinin en az bu kadar ustunde (mm)
# Red kutusu
YATIK_AL = True
RED_YUKARI = 550
RED_KAPASITE = 5      # bu kadar sise olunca red kutusu bosaltilir
RED_KAYDIR = 66       # kupalar duvardan gecmesin diye sisenin yana kaydirilmasi (mm)
RED_YENIDEN_YERLESTIR = False
# Kutu kamerasi: Conv1 uzerindeki bos kutunun yerini ve acisini bulur
KUTU_KAMERA = True
KUTU_KAM_Z = 1800     # kamera, kutu ust kenarinin bu kadar ustunde (mm)

# ---------- NESNELER ----------
sablon = RDK.Item('Bottle_Sablon', ITEM_TYPE_OBJECT)
pick = RDK.Item('Frame_UR_Pick', ITEM_TYPE_FRAME)
ur = RDK.Item('UR10', ITEM_TYPE_ROBOT)
tool = RDK.Item('Gripper_UR10_4cup', ITEM_TYPE_TOOL)
kutu_sablon = RDK.Item('Box_Sablon', ITEM_TYPE_OBJECT)
kutu = RDK.Item('Box_Yeni', ITEM_TYPE_OBJECT)
if not kutu.Valid():
    kutu = RDK.Item('Box_Test', ITEM_TYPE_OBJECT)
istasyon = RDK.ActiveStation()

eksik = []
for ad, it in [('Bottle_Sablon', sablon), ('Frame_UR_Pick', pick),
               ('UR10', ur), ('Gripper_UR10_4cup', tool),
               ('Box_Sablon', kutu_sablon),
               ('Box_Yeni / Box_Test', kutu)]:
    if not it.Valid():
        eksik.append(ad)
if eksik:
    bitir('Bulunamadi: ' + ', '.join(eksik))


def kalib_oku(ad):
    metin = RDK.getParam(ad)
    if not metin:
        return None
    sayilar = [float(k) for k in str(metin).split()]
    return np.array(sayilar).reshape(3, 2)


P_AYAKTA = kalib_oku('KAMERA_KALIB')
P_YATIK = kalib_oku('KAMERA_KALIB_YATIK')
kayma_metin = RDK.getParam('SISE_KAYMA')
if P_AYAKTA is None or P_YATIK is None or not kayma_metin:
    bitir('Once Kamera_Kalibrasyon calistirin')
KAYMA = float(kayma_metin)

# Kutu kamerasi kalibrasyonu (Kutu_Kalibrasyon programi kaydeder)
P_KUTU = kalib_oku('KUTU_KALIB')
N_KUTU = None
KUTU_ACI_OFSET = 0.0
try:
    N_KUTU = TxyzRxyz_2_Pose([float(v) for v in str(RDK.getParam('KUTU_NOMINAL')).split()])
    KUTU_ACI_OFSET = float(RDK.getParam('KUTU_ACI_OFSET'))
except Exception:
    P_KUTU = None


# ---------- YARDIMCI FONKSIYONLAR ----------
def sil_on_ek(on_ek):
    for it in RDK.ItemList(ITEM_TYPE_OBJECT):
        try:
            if it.Name().startswith(on_ek):
                it.Delete()
        except Exception:
            pass


def kameralari_sil():
    try:
        RDK.Cam2D_Close()
    except Exception:
        pass
    try:
        for c in RDK.ItemList(ITEM_TYPE_CAMERA):
            c.Delete()
    except Exception:
        pass


def resim_oku(dosya):
    veri = np.fromfile(dosya, dtype=np.uint8)
    return cv2.imdecode(veri, cv2.IMREAD_COLOR)


def yesil_konturlar(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    alt = np.array([35, 60, 40])
    ust = np.array([90, 255, 255])
    maske = cv2.inRange(hsv, alt, ust)
    mod = cv2.RETR_EXTERNAL
    yontem = cv2.CHAIN_APPROX_SIMPLE
    konturlar = cv2.findContours(maske, mod, yontem)[0]
    secilen = []
    for c in konturlar:
        if cv2.contourArea(c) > 100:
            secilen.append(c)
    return secilen


def piksel_mm(P, u, v):
    w = np.array([u, v, 1.0]).dot(P)
    return w[0], w[1]


def uclar(s):
    if not s['yatik']:
        return (s['cx'], s['cy']), (s['cx'], s['cy'])
    a = math.radians(s['eksen'])
    dx = math.cos(a) * SISE_BOY / 2.0
    dy = math.sin(a) * SISE_BOY / 2.0
    return (s['cx'] - dx, s['cy'] - dy), (s['cx'] + dx, s['cy'] + dy)


def nokta_cubuk(p, a, b):
    ax = b[0] - a[0]
    ay = b[1] - a[1]
    uz = ax * ax + ay * ay
    if uz < 1e-9:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / uz
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def cubuk_mesafe(s1, s2):
    a1, b1 = uclar(s1)
    a2, b2 = uclar(s2)
    d = [nokta_cubuk(a1, a2, b2), nokta_cubuk(b1, a2, b2),
         nokta_cubuk(a2, a1, b1), nokta_cubuk(b2, a1, b1)]
    return min(d)


def yeni_sise():
    s = {'x': random.uniform(-ALAN_X, ALAN_X),
         'y': random.uniform(-ALAN_Y, ALAN_Y),
         'aci': random.uniform(0, 360),
         'yatik': random.random() < YATIK_ORANI,
         'alindi': False}
    s['eksen'] = (s['aci'] - 90) % 180
    if s['yatik']:
        a = math.radians(s['aci'])
        s['cx'] = s['x'] + KAYMA * math.sin(a)
        s['cy'] = s['y'] - KAYMA * math.cos(a)
    else:
        s['cx'] = s['x']
        s['cy'] = s['y']
    return s


def rastgele_siseler(n):
    liste = []
    deneme = 0
    sinir = 2 * SISE_YARICAP + BOSLUK
    while len(liste) < n and deneme < 3000:
        deneme += 1
        yeni = yeni_sise()
        uygun = True
        for s in liste:
            if cubuk_mesafe(yeni, s) < sinir:
                uygun = False
        if uygun:
            liste.append(yeni)
    return liste


def sise_pozu(g, kayik):
    T = merkez * transl(kayik, 0, 0)
    donus = rotz(g['aci'] * pi / 180.0)
    if g['yatik']:
        poz = T * transl(g['x'], g['y'], SISE_YARICAP)
        poz = poz * donus * rotx(pi / 2)
        return poz * transl(0, 0, -SISE_BOY / 2.0)
    return T * transl(g['x'], g['y'], 0) * donus


def bagla(obj, ebeveyn):
    pz = obj.PoseAbs()
    obj.setParent(ebeveyn)
    obj.setPoseAbs(pz)


def tcp_from(j):
    return ur.PoseAbs() * ur.SolveFK(j, eye(4), eye(4)) * ur.PoseTool()


def mesafe(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a.Pos(), b.Pos())))


def yakin(j, ref):
    # Eklem acilarini onceki duruma en yakin 360 derece esdegerine cevirir
    sonuc = []
    for a, b in zip(j, ref):
        while a - b > 180:
            a -= 360
        while a - b < -180:
            a += 360
        sonuc.append(a)
    return sonuc


def dirsek_z(j):
    # Dirsek ve ilk bilek ekleminin en dusuk yuksekligi (mutlak, mm)
    try:
        pozlar = ur.JointPoses(j)
        zs = []
        for P in pozlar[3:5]:
            zs.append((ur.PoseAbs() * P).Pos()[2])
        if zs:
            return min(zs)
    except Exception:
        pass
    return 1e9


LIMITLER = None


def limit_icinde(j):
    global LIMITLER
    if LIMITLER is None:
        try:
            lo, hi, tip = ur.JointLimits()
            try:
                lo = lo.list()
                hi = hi.list()
            except Exception:
                lo = list(lo)
                hi = list(hi)
            LIMITLER = (lo, hi)
        except Exception:
            LIMITLER = ([-360] * 6, [360] * 6)
    lo, hi = LIMITLER
    for a, l, h in zip(j, lo, hi):
        if a < l - 0.01 or a > h + 0.01:
            return False
    return True


def ik_coz(T_abs, onceki, zmin=None):
    Tb = invH(ur.PoseAbs()) * T_abs
    adaylar = []
    try:
        S = ur.SolveIK_All(Tb, ur.PoseTool(), eye(4))
        satirlar = S.rows
        if len(satirlar) >= 6:
            for c in range(len(satirlar[0])):
                adaylar.append([satirlar[r][c] for r in range(6)])
    except Exception:
        pass
    try:
        j = ur.SolveIK(Tb, onceki, ur.PoseTool(), eye(4)).list()
        if len(j) >= 6:
            adaylar.append(j[:6])
    except Exception:
        pass
    en_iyi = None
    for j0 in adaylar:
        for j in [yakin(j0, onceki), list(j0)]:
            try:
                if not limit_icinde(j):
                    continue
                if mesafe(tcp_from(j), T_abs) > 1.0:
                    continue
                if DIRSEK_KONTROL and zmin is not None and dirsek_z(j) < zmin:
                    continue
            except Exception:
                continue
            skor = max(abs(a - b) for a, b in zip(j, onceki))
            if en_iyi is None or skor < en_iyi[0]:
                en_iyi = (skor, j)
            break
    if en_iyi is None:
        return None
    return en_iyi[1]

def coz(tcp_fn, yonler, yukari, onceki, filtre=None, zmin=None):
    en_iyi = None
    for yaw in yonler:
        T = tcp_fn(yaw)
        if filtre is not None and not filtre(T):
            continue
        ju = ik_coz(transl(0, 0, yukari) * T, onceki, zmin)
        if ju is None:
            continue
        ja = ik_coz(T, ju, zmin)
        if ja is None:
            continue
        skor = max(abs(a - b) for a, b in zip(ju, onceki))
        if en_iyi is None or skor < en_iyi[0]:
            en_iyi = (skor, ju, ja)
    return en_iyi


def alma_fn(x, y, z):
    def f(yaw):
        T = merkez * transl(x, y, z) * rotz(yaw * pi / 180.0)
        return T * rotx(pi) * transl(-CUP_X, -CUP_Y, 0)
    return f


def kutu_fn(Tref, px, py, z):
    def f(yaw):
        T = Tref * transl(px, py, z) * rotz(yaw * pi / 180.0)
        return T * rotx(pi) * transl(-CUP_X, -CUP_Y, 0)
    return f


def kupalar_icinde(Tref):
    def f(T):
        for dx, dy in [(-CUP_X, -CUP_Y), (CUP_X, -CUP_Y),
                       (-CUP_X, CUP_Y), (CUP_X, CUP_Y)]:
            p = (invH(Tref) * T * transl(dx, dy, 0)).Pos()
            if p[0] < KUPA_PAY or p[0] > KUTU_X - KUPA_PAY:
                return False
            if p[1] < KUPA_PAY or p[1] > KUTU_Y - KUPA_PAY:
                return False
        return True
    return f


def slot_listesi():
    liste = []
    for satir in range(4):
        for sutun in [2, 1, 0]:
            sx = BOX_CX + (sutun - 1) * SLOT_X
            sy = BOX_CY + (satir - 1.5) * SLOT_Y
            liste.append((sx, sy))
    return liste


def red_slotu(n):
    kat = n // 5
    yer = n % 5
    px = KUTU_X / 2.0
    py = 70 + yer * 89
    pz = KUTU_TABAN + 2 * SISE_YARICAP + kat * 2 * SISE_YARICAP
    return px, py, pz


def sise_ekseni_acisi(obj, Tp):
    ex = obj.PoseAbs().VZ()
    vx = Tp.VX()
    vy = Tp.VY()
    ax_t = ex[0] * vx[0] + ex[1] * vx[1] + ex[2] * vx[2]
    ay_t = ex[0] * vy[0] + ex[1] * vy[1] + ex[2] * vy[2]
    return math.degrees(math.atan2(ay_t, ax_t))


cj = []


def hareket(j1):
    global cj
    fark = max(abs(a - b) for a, b in zip(cj, j1))
    adim = max(5, int(fark / ADIM_DERECE))
    for i in range(1, adim + 1):
        u = i / float(adim)
        j = [a + (b - a) * u for a, b in zip(cj, j1)]
        ur.setJoints(j)
    cj = j1[:]


def kaydir(nesler, baslangic, bitis):
    fr = RDK.AddFrame('Kaydirma')
    fr.setPoseAbs(merkez * transl(baslangic, 0, 0))
    for s, g in nesler:
        bagla(s, fr)
    n = max(1, int(abs(bitis - baslangic) / float(BESLEME_ADIM)))
    for i in range(1, n + 1):
        x = baslangic + (bitis - baslangic) * i / float(n)
        fr.setPoseAbs(merkez * transl(x, 0, 0))
        time.sleep(0.01)
    for s, g in nesler:
        bagla(s, istasyon)
    fr.Delete()


def fotograf_cek(dosya, T_kam=None, cerceve='Frame_Kamera'):
    kameralari_sil()
    eski = RDK.Item(cerceve, ITEM_TYPE_FRAME)
    if eski.Valid():
        eski.Delete()
    kf = RDK.AddFrame(cerceve)
    if T_kam is None:
        T_kam = merkez * transl(0, 0, KAMERA_Z) * rotx(pi)
    kf.setPoseAbs(T_kam)
    kam = RDK.Cam2D_Add(kf, KAMERA_AYAR)
    img = None
    for deneme in range(10):
        RDK.Render(True)
        time.sleep(0.6)
        RDK.Cam2D_Snapshot(dosya, kam)
        img = resim_oku(dosya)
        if img is not None and 5 < img.mean() < 230:
            break
    if img is not None:
        RDK.setParam('SON_PARLAKLIK', '%.0f' % img.mean())
    time.sleep(0.3)
    kameralari_sil()
    if cerceve != 'Frame_Kamera':
        kf.Delete()
    return img


def goruntu_isle(img):
    bulunan = []
    if img is None:
        return bulunan
    for c in yesil_konturlar(img):
        kutu_r = cv2.minAreaRect(c)
        w, h = kutu_r[1]
        yatik = (max(w, h) / max(min(w, h), 1.0)) > UZUN_ORAN
        if yatik:
            u, v = kutu_r[0]
            x, y = piksel_mm(P_YATIK, u, v)
        else:
            m = cv2.moments(c)
            x, y = piksel_mm(P_AYAKTA, m['m10'] / m['m00'],
                             m['m01'] / m['m00'])
        if w >= h:
            a_px = kutu_r[2]
        else:
            a_px = kutu_r[2] + 90
        du = math.cos(math.radians(a_px))
        dv = math.sin(math.radians(a_px))
        wv = du * P_AYAKTA[0] + dv * P_AYAKTA[1]
        eksen = math.degrees(math.atan2(wv[1], wv[0])) % 180
        bulunan.append({'x': x, 'y': y, 'yatik': yatik, 'eksen': eksen})
    return bulunan


def merkez_don(a_derece):
    # Kutuyu kendi merkezi etrafinda dondurur (LR_KutuAl ile ayni)
    return transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0) * rotz(a_derece * pi / 180.0) * transl(-KUTU_X / 2.0, -KUTU_Y / 2.0, 0)


def kutu_konturu(img):
    # Karton rengi (acik kahverengi) bolgeyi bulur, en buyugunu dondurur
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    maske = cv2.inRange(hsv, np.array([5, 50, 50]), np.array([25, 255, 255]))
    cekirdek = np.ones((7, 7), np.uint8)
    maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, cekirdek)
    konturlar = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    en_buyuk = None
    for c in konturlar:
        if en_buyuk is None or cv2.contourArea(c) > cv2.contourArea(en_buyuk):
            en_buyuk = c
    if en_buyuk is None or cv2.contourArea(en_buyuk) < 3000:
        return None
    return en_buyuk


def kutu_piksel(img):
    if img is None:
        return None
    c = kutu_konturu(img)
    if c is None:
        return None
    r = cv2.minAreaRect(c)
    return r[0][0], r[0][1], r[2], r


def kutu_acisi(P, a_px):
    # Piksel kenar yonunu dunya acisina cevirir, -45..45 araligina indirir
    du = math.cos(math.radians(a_px))
    dv = math.sin(math.radians(a_px))
    wv = du * P[0] + dv * P[1]
    a = math.degrees(math.atan2(wv[1], wv[0]))
    return ((a + 45.0) % 90.0) - 45.0


def kutu_ciz(img, r, dosya_adi):
    try:
        kose = np.int32(cv2.boxPoints(r))
        cv2.drawContours(img, [kose], 0, (0, 0, 255), 2)
        cv2.circle(img, (int(r[0][0]), int(r[0][1])), 5, (0, 0, 255), -1)
        ok, buf = cv2.imencode('.png', img)
        if ok:
            buf.tofile(os.path.join(klasor, dosya_adi))
    except Exception:
        pass


def kutu_bul():
    Tg = kutu.PoseAbs()
    if not KUTU_KAMERA:
        return Tg, 'Kutu kamerasi kapali (gercek konum kullanildi)'
    if P_KUTU is None or N_KUTU is None:
        return Tg, 'UYARI: Kutu_Kalibrasyon yapilmamis, gercek konum kullanildi'
    T_kam = N_KUTU * transl(KUTU_X / 2.0, KUTU_Y / 2.0, KUTU_H + KUTU_KAM_Z) * rotx(pi)
    img = fotograf_cek(os.path.join(klasor, 'kutu_canli.png'), T_kam, 'Frame_Kamera_Kutu')
    olc = kutu_piksel(img)
    if olc is None:
        return Tg, 'UYARI: kamera kutuyu bulamadi, gercek konum kullanildi'
    u, v, a_px, r = olc
    dx, dy = piksel_mm(P_KUTU, u, v)
    da = kutu_acisi(P_KUTU, a_px) - KUTU_ACI_OFSET
    da = ((da + 45.0) % 90.0) - 45.0
    Td = N_KUTU * transl(dx, dy, 0) * merkez_don(da)
    # Gercek konumla karsilastir (sadece rapor icin)
    cg = (Tg * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0)).Pos()
    cd = (Td * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0)).Pos()
    hata = math.hypot(cg[0] - cd[0], cg[1] - cd[1])
    vg = Tg.VX()
    vd = Td.VX()
    ah = math.degrees(math.atan2(vg[0] * vd[1] - vg[1] * vd[0], vg[0] * vd[0] + vg[1] * vd[1]))
    RDK.setParam('KUTU_HATA', '%.2f %.2f' % (hata, abs(ah)))
    kutu_ciz(img, r, 'kutu_sonuc.png')
    bilgi = 'Kutu kamerasi: kayma x=%.0f y=%.0f mm, aci=%.1f derece' % (dx, dy, da)
    bilgi += ' | hata %.1f mm, %.1f derece' % (hata, abs(ah))
    return Td, bilgi


def red_kutusu_hazirla():
    rk = RDK.Item('Red_Kutusu', ITEM_TYPE_OBJECT)
    if rk.Valid() and not RED_YENIDEN_YERLESTIR:
        return rk, 'mevcut red kutusu kullanildi'
    if rk.Valid():
        rk.Delete()
    kutu_sablon.Copy()
    rk = RDK.Paste()
    rk.setName('Red_Kutusu')
    rk.setParent(istasyon)
    for c in rk.Childs():
        c.Delete()
    rk.setVisible(True)
    try:
        rk.setColor([0.85, 0.15, 0.15, 1.0])
    except Exception:
        pass
    zemin = -merkez.Pos()[2]
    ub = ur.PoseAbs().Pos()
    kc = (Tk * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0)).Pos()
    adaylar = [(300, -700), (0, -750), (550, -650), (-300, -700),
               (300, 700), (0, 750), (550, 650), (-300, 700)]
    for ax, ay in adaylar:
        T = merkez * transl(ax - KUTU_X / 2.0, ay - KUTU_Y / 2.0, zemin)
        orta = (T * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0)).Pos()
        if math.hypot(orta[0] - ub[0], orta[1] - ub[1]) < 550:
            continue
        if math.hypot(orta[0] - kc[0], orta[1] - kc[1]) < 700:
            continue
        rk.setPoseAbs(T)
        px, py, pz = red_slotu(0)
        test = coz(kutu_fn(T, px, py, pz), YONLER, RED_YUKARI, J_HAZIR)
        px, py, pz = red_slotu(4)
        test2 = coz(kutu_fn(T, px, py, pz), YONLER, RED_YUKARI, J_HAZIR)
        if test is not None and test2 is not None:
            return rk, 'red kutusu yerlestirildi (%d, %d)' % (ax, ay)
    rk.setPoseAbs(merkez * transl(300 - KUTU_X / 2.0, -700 - KUTU_Y / 2.0, zemin))
    return rk, 'UYARI: red kutusu icin erisilebilir yer bulunamadi'


# ---------- HAZIRLIK ----------
ur.setPoseTool(tool)
kameralari_sil()
sil_on_ek('VB_')
sil_on_ek('KB_')
sil_on_ek('KT_')
sil_on_ek('BB_')
for ad in ['Kaydirma', 'Tasiyici', 'Sise_Grup']:
    x0 = RDK.Item(ad)
    if x0.Valid():
        x0.Delete()

klasor = RDK.getParam('PATH_OPENSTATION')
if not klasor:
    klasor = os.path.expanduser('~')
dosya = os.path.join(klasor, 'gorus_canli.png')

merkez = pick.PoseAbs() * transl(0, MERKEZ_Y, 0)

jk = ur.JointsHome().list()[:6]
jk[0] = jk[0] + UR_KENARA
ur.setJoints(jk)
cj = jk[:]

# Kamera bos kutunun yerini ve acisini bulur (robot kenardayken)
Tk, kutu_bilgi = kutu_bul()
Z_BANT = merkez.Pos()[2] + 150
Z_KUTU = Tk.Pos()[2] + KUTU_H + DIRSEK_PAY

hz = None
for hzz in [HAZIR_Z, 650, 550, 500, 460]:
    for tohum in [jk, ur.JointsHome().list()[:6]]:
        hz = coz(alma_fn(0, 0, hzz), YONLER, 0, tohum, None, Z_BANT)
        if hz is not None:
            break
    if hz is not None:
        break
if hz is None:
    bitir('Hazir noktasina erisilemiyor.')
J_HAZIR = hz[2]

red_kutu = None
red_bilgi = 'red kutusu kapali'
red_sayac = 0
Z_RED = None
if YATIK_AL:
    red_kutu, red_bilgi = red_kutusu_hazirla()
    Tr = red_kutu.PoseAbs()
    Z_RED = None
    for c in red_kutu.Childs():
        try:
            c.Delete()
        except Exception:
            pass

# ---------- ANA DONGU ----------
slotlar = slot_listesi()
konan = 0
red_konan = 0
tur = 0
toplam_gelen = 0
toplam_yatik = 0
toplam_bulunan = 0
geri_giden = 0
erisilemeyen = 0
red_kupa_disari = 0
hatalar = []
mesaj = ''
t0 = time.time()
max_tur = 1 if TEK_TUR else 20

try:
    while konan < HEDEF_SISE and tur < max_tur:
        tur += 1

        # 1) Siseler bandin basinda dogar ve kayarak gelir
        gercek = rastgele_siseler(random.randint(SISE_MIN, SISE_MAX))
        nesler = []
        k = 0
        for g in gercek:
            k += 1
            sablon.Copy()
            s = RDK.Paste()
            s.setName('BB_%d_%d' % (tur, k))
            s.setParent(istasyon)
            s.setVisible(True)
            s.setPoseAbs(sise_pozu(g, -BESLEME_MESAFE))
            g['obj'] = s
            nesler.append((s, g))
        kaydir(nesler, -BESLEME_MESAFE, 0)
        toplam_gelen += len(gercek)
        toplam_yatik += len([g for g in gercek if g['yatik']])

        # 2) Kamera fotograf ceker, siseler bulunur
        bulunan = goruntu_isle(fotograf_cek(dosya))
        toplam_bulunan += len(bulunan)

        # 3) Bulunan siseyi tasinacak nesneyle esle
        for b in bulunan:
            b['g'] = None
            en = 1e9
            aday = None
            for g in gercek:
                if g.get('eslesti'):
                    continue
                d = math.hypot(b['x'] - g['cx'], b['y'] - g['cy'])
                if d < en:
                    en = d
                    aday = g
            if aday is not None and en < 60:
                aday['eslesti'] = True
                b['g'] = aday
                hatalar.append(en)

        hareket(J_HAZIR)

        # 4) Ayakta siseler -> urun kutusu
        for b in bulunan:
            if konan >= HEDEF_SISE:
                break
            if b['yatik'] or b['g'] is None:
                continue
            al = coz(alma_fn(b['x'], b['y'], SISE_UST), YONLER,
                     YAKLASMA, J_HAZIR, None, Z_BANT)
            if al is None:
                erisilemeyen += 1
                continue
            sx, sy = slotlar[konan]
            fn = kutu_fn(Tk, sx, sy, KUTU_TABAN + SISE_UST)
            koy = coz(fn, YONLER, KUTU_YUKARI, al[1], kupalar_icinde(Tk), Z_KUTU)
            if koy is None:
                koy = coz(fn, YONLER, KUTU_YUKARI, al[1], None, Z_KUTU)
            if koy is None:
                erisilemeyen += 1
                continue

            obj = b['g']['obj']
            hareket(al[1])
            hareket(al[2])
            bagla(obj, tool)
            hareket(al[1])
            hareket(koy[1])
            hareket(koy[2])
            bagla(obj, kutu)
            hareket(koy[1])
            hareket(J_HAZIR)
            b['g']['alindi'] = True
            konan += 1

        # 5) Yatik siseler -> kameranin buldugu aciyla alinir, red kutusuna
        if YATIK_AL:
            for b in bulunan:
                if not b['yatik'] or b['g'] is None:
                    continue
                if red_sayac >= RED_KAPASITE:
                    for c in red_kutu.Childs():
                        try:
                            c.Delete()
                        except Exception:
                            pass
                    red_sayac = 0
                yonler = [b['eksen'], b['eksen'] + 180]
                al = coz(alma_fn(b['x'], b['y'], 2 * SISE_YARICAP),
                         yonler, YAKLASMA, J_HAZIR, None, Z_BANT)
                if al is None:
                    erisilemeyen += 1
                    continue

                obj = b['g']['obj']
                yaw = sise_ekseni_acisi(obj, tcp_from(al[2]))
                # Sise ortada kalsin ama 4 kupanin hepsi red kutusunun icinde olsun:
                # kupalar siseden 180 mm bir yana uzandigi icin sise sola veya saga kaydirilir
                px0, py, pz = red_slotu(red_sayac)
                koy = None
                for px in [px0 + RED_KAYDIR, px0 - RED_KAYDIR, px0]:
                    fn = kutu_fn(Tr, px, py, pz)
                    koy = coz(fn, [yaw, yaw + 180], RED_YUKARI, al[1],
                              kupalar_icinde(Tr), Z_RED)
                    if koy is not None:
                        break
                if koy is None:
                    red_kupa_disari += 1
                    fn = kutu_fn(Tr, px0, py, pz)
                    koy = coz(fn, [yaw, yaw + 180], RED_YUKARI, al[1], None, Z_RED)
                if koy is None:
                    erisilemeyen += 1
                    continue

                hareket(al[1])
                hareket(al[2])
                bagla(obj, tool)
                hareket(al[1])
                hareket(J_HAZIR)
                hareket(koy[1])
                hareket(koy[2])
                bagla(obj, red_kutu)
                obj.setName('RB_%d' % (red_konan + 1))
                hareket(koy[1])
                hareket(J_HAZIR)
                b['g']['alindi'] = True
                red_sayac += 1
                red_konan += 1

        # 6) Robot kenara, kalan siseler bandin basina geri doner
        hareket(jk)
        kalan = [(g['obj'], g) for g in gercek if not g['alindi']]
        geri_giden += len(kalan)
        if kalan:
            kaydir(kalan, 0, -BESLEME_MESAFE)
            for s, g in kalan:
                s.Delete()

    sure = time.time() - t0
    satirlar = []
    satirlar.append('Kutuya konan sise: %d / %d' % (konan, HEDEF_SISE))
    satirlar.append('Red kutusuna konan (yatik): %d' % red_konan)
    satirlar.append('Besleme turu: %d' % tur)
    satirlar.append('Gelen sise: %d (%d yatik)' % (toplam_gelen, toplam_yatik))
    satirlar.append('Kamerada bulunan: %d' % toplam_bulunan)
    satirlar.append('Geri donuse giden: %d' % geri_giden)
    satirlar.append('Erisilemeyen: %d' % erisilemeyen)
    satirlar.append('Red kutusunda kupasi duvara degen: %d' % red_kupa_disari)
    if hatalar:
        satirlar.append('Ortalama konum hatasi: %.1f mm' % np.mean(hatalar))
    satirlar.append('Sure: %.1f s' % sure)
    satirlar.append(red_bilgi)
    satirlar.append(kutu_bilgi)
    mesaj = '\n'.join(satirlar)

except Exception as e:
    mesaj = 'HATA: ' + str(e)

bitir(mesaj)

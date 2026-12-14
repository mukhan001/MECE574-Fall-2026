from robodk.robolink import *
from robodk.robomath import *
import os
import math
import time
import cv2
import numpy as np

RDK = Robolink()
RDK.Render(True)
RDK.ShowMessage('Kutu_Kalibrasyon basladi (yaklasik 1 dakika)', False)

# ---------- AYARLAR (LR_KutuAl ve UR_GorusDoldur ile ayni) ----------
BANT_X = 300
KUTU_DURMA = 1300
KUTU_X = 412
KUTU_Y = 496
KUTU_H = 330
KUTU_KAM_Z = 1800
KAMERA_AYAR = 'FOCAL_LENGTH=6 FOV=30 '
KAMERA_AYAR += 'FAR_LENGTH=4000 SIZE=640x480 '
KAMERA_AYAR += 'BG_COLOR=black'
IZGARA_X = [-80, 0, 80]
IZGARA_Y = [-30, 0, 30]
ACILAR = [-8, 0, 8]
TEST = [(50, -20, 5), (-60, 25, -6), (20, 10, 3)]

# Konveyor bir mekanizma oldugu icin tur belirtmeden aranir (LR_KutuAl ile ayni)
bant1 = RDK.Item('Conveyor1_Boxes')
sablon = RDK.Item('Box_Sablon')
istasyon = RDK.ActiveStation()
if not bant1.Valid() or not sablon.Valid():
    RDK.ShowMessage('Conveyor1_Boxes veya Box_Sablon bulunamadi', True)
    quit()

klasor = RDK.getParam('PATH_OPENSTATION')
if not klasor:
    klasor = os.path.expanduser('~')
dosya = os.path.join(klasor, 'kutu_kalib.png')


# ---------- YARDIMCI FONKSIYONLAR ----------
def merkez_don(a_derece):
    return transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0) * rotz(a_derece * pi / 180.0) * transl(-KUTU_X / 2.0, -KUTU_Y / 2.0, 0)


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


def resim_oku(yol):
    veri = np.fromfile(yol, dtype=np.uint8)
    return cv2.imdecode(veri, cv2.IMREAD_COLOR)


def fotograf_cek(yol, T_kam):
    kameralari_sil()
    eski = RDK.Item('Frame_Kamera_Kutu', ITEM_TYPE_FRAME)
    if eski.Valid():
        eski.Delete()
    kf = RDK.AddFrame('Frame_Kamera_Kutu')
    kf.setPoseAbs(T_kam)
    kam = RDK.Cam2D_Add(kf, KAMERA_AYAR)
    img = None
    for deneme in range(10):
        RDK.Render(True)
        time.sleep(0.6)
        RDK.Cam2D_Snapshot(yol, kam)
        img = resim_oku(yol)
        if img is not None and 5 < img.mean() < 230:
            break
    time.sleep(0.3)
    kameralari_sil()
    kf.Delete()
    return img


def kutu_konturu(img):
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
    du = math.cos(math.radians(a_px))
    dv = math.sin(math.radians(a_px))
    wv = du * P[0] + dv * P[1]
    a = math.degrees(math.atan2(wv[1], wv[0]))
    return ((a + 45.0) % 90.0) - 45.0


def aci_fark(a, b):
    return ((a - b + 45.0) % 90.0) - 45.0


# ---------- HAZIRLIK ----------
N = bant1.PoseAbs() * transl(BANT_X + KUTU_DURMA, 0, 0)
RDK.setParam('KUTU_NOMINAL', ' '.join(['%.6f' % v for v in Pose_2_TxyzRxyz(N)]))
T_kam = N * transl(KUTU_X / 2.0, KUTU_Y / 2.0, KUTU_H + KUTU_KAM_Z) * rotx(pi)

# Banttaki kutulari gecici olarak kaldir
saklanan = []
for ad in ['Box_Yeni', 'Box_Test']:
    b = RDK.Item(ad, ITEM_TYPE_OBJECT)
    if b.Valid():
        saklanan.append((b, b.PoseAbs()))
        b.setPoseAbs(transl(0, 0, -5000))

eski = RDK.Item('KK_Kutu', ITEM_TYPE_OBJECT)
if eski.Valid():
    eski.Delete()
sablon.Copy()
kk = RDK.Paste()
kk.setName('KK_Kutu')
kk.setParent(istasyon)
for c in kk.Childs():
    c.Delete()
kk.setVisible(True)

# ---------- OLCUM ----------
veri = []
bulunamayan = 0
for a in ACILAR:
    for dx in IZGARA_X:
        for dy in IZGARA_Y:
            kk.setPoseAbs(N * transl(dx, dy, 0) * merkez_don(a))
            olc = kutu_piksel(fotograf_cek(dosya, T_kam))
            if olc is None:
                bulunamayan += 1
                continue
            veri.append((olc[0], olc[1], olc[2], dx, dy, a))

mesaj = ''
if len(veri) < 6:
    mesaj = 'HATA: kamera kutuyu yeterince bulamadi (%d / %d).\n' % (len(veri), len(veri) + bulunamayan)
    mesaj += 'kutu_kalib.png resmine bakin ve bana gonderin.'
else:
    A = np.array([[u, v, 1.0] for u, v, ap, dx, dy, a in veri])
    B = np.array([[dx, dy] for u, v, ap, dx, dy, a in veri])
    P = np.linalg.lstsq(A, B, rcond=None)[0]
    farklar = [aci_fark(kutu_acisi(P, ap), a) for u, v, ap, dx, dy, a in veri]
    ofset = float(np.mean(farklar))

    hata_mm = []
    hata_aci = []
    for u, v, ap, dx, dy, a in veri:
        w = np.array([u, v, 1.0]).dot(P)
        hata_mm.append(math.hypot(w[0] - dx, w[1] - dy))
        hata_aci.append(abs(aci_fark(kutu_acisi(P, ap) - ofset, a)))

    RDK.setParam('KUTU_KALIB', ' '.join(['%.8f' % x for x in P.flatten()]))
    RDK.setParam('KUTU_ACI_OFSET', '%.4f' % ofset)

    # ---------- DOGRULAMA (kalibrasyonda kullanilmayan konumlar) ----------
    test_mm = []
    test_aci = []
    for dx, dy, a in TEST:
        kk.setPoseAbs(N * transl(dx, dy, 0) * merkez_don(a))
        img = fotograf_cek(dosya, T_kam)
        olc = kutu_piksel(img)
        if olc is None:
            continue
        w = np.array([olc[0], olc[1], 1.0]).dot(P)
        test_mm.append(math.hypot(w[0] - dx, w[1] - dy))
        test_aci.append(abs(aci_fark(kutu_acisi(P, olc[2]) - ofset, a)))
        try:
            kose = np.int32(cv2.boxPoints(olc[3]))
            cv2.drawContours(img, [kose], 0, (0, 0, 255), 2)
            ok, buf = cv2.imencode('.png', img)
            if ok:
                buf.tofile(os.path.join(klasor, 'kutu_kalib_test.png'))
        except Exception:
            pass

    satirlar = []
    satirlar.append('Kutu kamerasi kalibrasyonu tamam')
    satirlar.append('Olcum: %d resim, bulunamayan: %d' % (len(veri), bulunamayan))
    satirlar.append('Konum hatasi: ortalama %.1f mm, en fazla %.1f mm' % (np.mean(hata_mm), np.max(hata_mm)))
    satirlar.append('Aci hatasi: ortalama %.2f, en fazla %.2f derece' % (np.mean(hata_aci), np.max(hata_aci)))
    if test_mm:
        satirlar.append('Dogrulama (%d yeni konum): %.1f mm, %.2f derece (ortalama)' % (len(test_mm), np.mean(test_mm), np.mean(test_aci)))
    else:
        satirlar.append('Dogrulama: kamera kutuyu bulamadi')
    satirlar.append('Aci ofseti: %.2f derece' % ofset)
    mesaj = '\n'.join(satirlar)
    try:
        with open(os.path.join(klasor, 'kutu_kalibrasyon.txt'), 'w', encoding='utf-8') as f:
            f.write(mesaj)
    except Exception:
        pass

# ---------- TEMIZLIK ----------
kk.Delete()
for b, pz in saklanan:
    b.setPoseAbs(pz)
kameralari_sil()
RDK.Render(True)
RDK.ShowMessage(mesaj, True)

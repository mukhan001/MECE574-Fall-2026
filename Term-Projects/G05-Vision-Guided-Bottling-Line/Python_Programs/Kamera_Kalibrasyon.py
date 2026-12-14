from robodk.robolink import *
from robodk.robomath import *
import os
import math
import time
import cv2
import numpy as np

RDK = Robolink()

# ---------- AYARLAR ----------
MERKEZ_Y = 215
KAMERA_Z = 1500
UR_KENARA = 90
SISE_BOY = 155
SISE_YARICAP = 33
KAMERA_AYAR = 'FOCAL_LENGTH=6 FOV=30 '
KAMERA_AYAR += 'FAR_LENGTH=4000 SIZE=640x480 '
KAMERA_AYAR += 'BG_COLOR=black'
IZGARA_X = [-200, 0, 200]
IZGARA_Y = [-120, 0, 120]
YATIK_ACILAR = [0, 40, 80, 120, 160, 200, 240, 280, 320]

# ---------- NESNELER ----------
sablon = RDK.Item('Bottle_Sablon', ITEM_TYPE_OBJECT)
pick = RDK.Item('Frame_UR_Pick', ITEM_TYPE_FRAME)
ur = RDK.Item('UR10', ITEM_TYPE_ROBOT)
istasyon = RDK.ActiveStation()

if not sablon.Valid() or not pick.Valid() or not ur.Valid():
    RDK.ShowMessage('Bottle_Sablon, Frame_UR_Pick veya UR10 yok', True)
    quit()


def sil_on_ek(on_ek):
    for it in RDK.ItemList(ITEM_TYPE_OBJECT):
        try:
            if it.Name().startswith(on_ek):
                it.Delete()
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


def sise_pozu(merkez, x, y, aci, yatik):
    donus = rotz(aci * pi / 180.0)
    if yatik:
        poz = merkez * transl(x, y, SISE_YARICAP)
        poz = poz * donus * rotx(pi / 2)
        poz = poz * transl(0, 0, -SISE_BOY / 2.0)
    else:
        poz = merkez * transl(x, y, 0) * donus
    return poz


def kontur_merkezi(c, yatik):
    if yatik:
        kutu = cv2.minAreaRect(c)
        return kutu[0][0], kutu[0][1]
    m = cv2.moments(c)
    return m['m10'] / m['m00'], m['m01'] / m['m00']


def olcum(sise, kam, dosya, merkez, yatik):
    pikseller = []
    gercekler = []
    eksenler = []
    k = 0
    for x in IZGARA_X:
        for y in IZGARA_Y:
            aci = YATIK_ACILAR[k % len(YATIK_ACILAR)]
            k += 1
            sise.setPoseAbs(sise_pozu(merkez, x, y, aci, yatik))
            RDK.Render()
            time.sleep(0.3)
            RDK.Cam2D_Snapshot(dosya, kam)
            konturlar = yesil_konturlar(resim_oku(dosya))
            if len(konturlar) == 0:
                continue
            c = max(konturlar, key=cv2.contourArea)
            u, v = kontur_merkezi(c, yatik)
            a = math.radians(aci)
            pikseller.append([u, v, 1.0])
            gercekler.append([x, y])
            eksenler.append([math.sin(a), -math.cos(a)])
    return np.array(pikseller), np.array(gercekler), np.array(eksenler)


def formul_ayakta(A, B):
    P = np.linalg.lstsq(A, B, rcond=None)[0]
    hata = np.sqrt(((A.dot(P) - B) ** 2).sum(axis=1))
    return P, hata


def formul_yatik(A, B, E):
    n = len(A)
    M = np.zeros((2 * n, 7))
    r = np.zeros(2 * n)
    for i in range(n):
        M[2 * i, 0:3] = A[i]
        M[2 * i, 6] = -E[i][0]
        r[2 * i] = B[i][0]
        M[2 * i + 1, 3:6] = A[i]
        M[2 * i + 1, 6] = -E[i][1]
        r[2 * i + 1] = B[i][1]
    t = np.linalg.lstsq(M, r, rcond=None)[0]
    P = np.array([[t[0], t[3]], [t[1], t[4]], [t[2], t[5]]])
    kayma = t[6]
    gercek_orta = B + kayma * E
    hata = np.sqrt(((A.dot(P) - gercek_orta) ** 2).sum(axis=1))
    return P, kayma, hata


# ---------- HAZIRLIK ----------
jh = ur.JointsHome().list()
jh[0] = jh[0] + UR_KENARA
ur.setJoints(jh)

sil_on_ek('VB_')
sil_on_ek('KB_')
merkez = pick.PoseAbs() * transl(0, MERKEZ_Y, 0)

try:
    RDK.Cam2D_Close()
except Exception:
    pass
try:
    for c in RDK.ItemList(ITEM_TYPE_CAMERA):
        c.Delete()
except Exception:
    pass
kf = RDK.Item('Frame_Kamera', ITEM_TYPE_FRAME)
if kf.Valid():
    kf.Delete()
kf = RDK.AddFrame('Frame_Kamera')
kf.setPoseAbs(merkez * transl(0, 0, KAMERA_Z) * rotx(pi))
kam = RDK.Cam2D_Add(kf, KAMERA_AYAR)

klasor = RDK.getParam('PATH_OPENSTATION')
if not klasor:
    klasor = os.path.expanduser('~')
dosya = os.path.join(klasor, 'kalib_tmp.png')

sablon.Copy()
sise = RDK.Paste()
sise.setName('KB_1')
sise.setParent(istasyon)
sise.setVisible(True)

# ---------- OLCUMLER ----------
A1, B1, E1 = olcum(sise, kam, dosya, merkez, False)
A2, B2, E2 = olcum(sise, kam, dosya, merkez, True)
sise.Delete()

if len(A1) < 4 or len(A2) < 5:
    RDK.ShowMessage('Yeterli nokta yok: %d / %d' % (len(A1), len(A2)), True)
    quit()

P1, h1 = formul_ayakta(A1, B1)
P2, kayma, h2 = formul_yatik(A2, B2, E2)

m1 = ' '.join(['%.6f' % k for k in P1.flatten()])
m2 = ' '.join(['%.6f' % k for k in P2.flatten()])
RDK.setParam('KAMERA_KALIB', m1)
RDK.setParam('KAMERA_KALIB_YATIK', m2)
RDK.setParam('SISE_KAYMA', '%.3f' % kayma)

kayit = os.path.join(klasor, 'kalibrasyon.txt')
fh = open(kayit, 'w')
fh.write('KAMERA_KALIB ' + m1 + '\n')
fh.write('KAMERA_KALIB_YATIK ' + m2 + '\n')
fh.write('SISE_KAYMA %.3f\n' % kayma)
fh.close()

satirlar = []
satirlar.append('Kalibrasyon tamam.')
satirlar.append('Ayakta: %d nokta, ort. hata %.1f mm, en buyuk %.1f mm'
                % (len(B1), h1.mean(), h1.max()))
satirlar.append('Yatik: %d nokta, ort. hata %.1f mm, en buyuk %.1f mm'
                % (len(B2), h2.mean(), h2.max()))
satirlar.append('Sise ekseni boyunca kayma: %.1f mm' % kayma)
satirlar.append('Kayit: ' + kayit)
RDK.ShowMessage('\n'.join(satirlar), True)

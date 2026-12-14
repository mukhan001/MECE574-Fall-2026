from robodk.robolink import *
from robodk.robomath import *
import time
import os
import math
import random
import re
RDK = Robolink()

# ---------------- AYARLAR ----------------
CEVRIM = 1
ZAMAN_ASIMI = 600
ADIMLAR = ['LR_KutuAl', 'UR_GorusDoldur', 'UR_KutuTasi', 'M_Palet']
DURUM = ['bos kutu Conv1 de', 'dolu (kamera ile)', 'Conv2 de', 'paletlendi']

RASTGELE_PALET = True
PALET_KAYMA = 100        # mm, x ve y icin +/-
PALET_ACI = 10           # derece, +/-
PALET_DENEME = 40
# M_Palet ile ayni ayarlar (palet kontrolu M_Palet in aynisini yapar)
KUTU_X = 412
KUTU_Y = 496
KUTU_YUKSEKLIK = 330
GRIP_X = 206
GRIP_Y = 248
PALET_Z = 0
PALET_X0 = 50
PALET_Y0 = 50
ARALIK = 40
ON_Z_LISTE = [300, 200, 120]
GRIP_DONUS_LISTE = [0, pi / 2, pi, -pi / 2]
KUTU_DONUS_LISTE = [0, pi]
# UR_KutuTasi ile ayni: kutunun Conv2 de durdugu yer
KUTU2_X = 200
KAYDIR_MESAFE = 1200
# -----------------------------------------


def calistir(ad):
    prog = RDK.Item(ad, ITEM_TYPE_PROGRAM_PYTHON)
    if not prog.Valid():
        return 'program bulunamadi'
    RDK.setParam('BITTI', '0')
    RDK.setParam('SON_MESAJ', '')
    t0 = time.time()
    prog.RunProgram()
    while True:
        time.sleep(0.2)
        if str(RDK.getParam('BITTI')).strip().startswith('1'):
            return time.time() - t0
        if time.time() - t0 > ZAMAN_ASIMI:
            return 'zaman asimi (hata penceresi cikmis olabilir)'


def sayi_bul(metin, desen):
    m = re.search(desen, metin)
    if m:
        return float(m.group(1))
    return None


def kutuyu_arsivle(k):
    b = RDK.Item('Box_Test', ITEM_TYPE_OBJECT)
    if not b.Valid():
        return
    if k == 1:
        b.Delete()
        return
    for c in b.Childs():
        if c.Name().startswith('BB_'):
            c.setName('PB%d_' % (k - 1) + c.Name()[3:])
    b.setName('Palet_Kutu_%d' % (k - 1))


# ---------- Palet kontrolu (M_Palet ile birebir ayni hesap) ----------
rob = None
for r in RDK.ItemList(ITEM_TYPE_ROBOT):
    if 'M-710' in r.Name():
        rob = r
m_tool = RDK.Item('Gripper_M710_4cup', ITEM_TYPE_TOOL)
bant2 = RDK.Item('Conveyor2_FullBoxes')
if rob is not None and m_tool.Valid():
    rob.setPoseTool(m_tool)


def tcp_from(j):
    return rob.PoseAbs() * rob.SolveFK(j, eye(4), eye(4)) * rob.PoseTool()


def mesafe(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a.Pos(), b.Pos())))


def ik_coz(T_abs, onceki, n_eksen):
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


def yer_uygun(Tf, sayac, T_kutu1):
    n_eksen = len(rob.JointsHome().list())
    j_home = rob.JointsHome().list()[:n_eksen]
    kat = sayac // 4
    yer = sayac % 4
    px = PALET_X0 + (yer % 2) * (KUTU_X + ARALIK)
    py = PALET_Y0 + (yer // 2) * (KUTU_Y + ARALIK)
    pz = PALET_Z + kat * KUTU_YUKSEKLIK
    for kd in KUTU_DONUS_LISTE:
        T_kutu2 = Tf * transl(px, py, pz) * transl(KUTU_X / 2.0, KUTU_Y / 2.0, 0) * rotz(kd) * transl(-KUTU_X / 2.0, -KUTU_Y / 2.0, 0)
        for gd in GRIP_DONUS_LISTE:
            GR = transl(GRIP_X, GRIP_Y, KUTU_YUKSEKLIK) * rotz(gd) * rotx(pi)
            for onz in ON_Z_LISTE:
                noktalar = [transl(0, 0, onz) * T_kutu1 * GR, T_kutu1 * GR, transl(0, 0, onz) * T_kutu2 * GR, T_kutu2 * GR]
                onceki = j_home
                ok = True
                for T in noktalar:
                    j = ik_coz(T, onceki, n_eksen)
                    if j is None:
                        ok = False
                        break
                    onceki = j
                if ok:
                    return True
    return False


def palet_erisilebilir(Tf):
    if rob is None or not bant2.Valid():
        return True
    T_kutu1 = bant2.PoseAbs() * transl(KUTU2_X + KAYDIR_MESAFE, 0, 0)
    for sayac in range(max(CEVRIM, 5)):
        if not yer_uygun(Tf, sayac, T_kutu1):
            return False
    return True


def engel_listesi():
    engeller = []
    for it in RDK.ItemList(ITEM_TYPE_OBJECT):
        try:
            ad = it.Name()
        except Exception:
            continue
        if 'Conv' in ad or 'Table' in ad or 'Red_' in ad:
            engeller.append(it)
    for r in RDK.ItemList(ITEM_TYPE_ROBOT):
        engeller.append(r)
    return engeller


def carpan_engeller(pal, engeller):
    sonuc = []
    for e in engeller:
        try:
            if RDK.Collision(pal, e) > 0:
                sonuc.append(e.Name())
        except Exception:
            pass
    return sonuc


def palet_rastgele():
    fr = RDK.Item('Frame_Pallet_Full', ITEM_TYPE_FRAME)
    if not fr.Valid():
        return 'Frame_Pallet_Full bulunamadi'
    nom = str(RDK.getParam('PALET_NOMINAL')).strip()
    if nom in ('', 'None'):
        p = Pose_2_TxyzRxyz(fr.PoseAbs())
        RDK.setParam('PALET_NOMINAL', ' '.join(['%.6f' % v for v in p]))
        T_nom = fr.PoseAbs()
    else:
        v = [float(s) for s in nom.split()]
        T_nom = TxyzRxyz_2_Pose(v)
    pal = RDK.Item('Pallet_Full', ITEM_TYPE_OBJECT)
    pal_cocuk = False
    if pal.Valid():
        try:
            pal_cocuk = (pal.Parent().Name() == fr.Name())
        except Exception:
            pal_cocuk = False

    def yerlestir(T):
        T_eski = fr.PoseAbs()
        fr.setPoseAbs(T)
        if pal.Valid() and not pal_cocuk:
            D = T * invH(T_eski)
            pal.setPoseAbs(D * pal.PoseAbs())

    yerlestir(T_nom)
    engeller = engel_listesi()
    temas_nominal = []
    if pal.Valid():
        temas_nominal = carpan_engeller(pal, engeller)
    kontrol = [e for e in engeller if e.Name() not in temas_nominal]

    secilen = T_nom
    sonuc = 'asil yerinde (uygun rastgele yer bulunamadi)'
    if not RASTGELE_PALET:
        sonuc = 'asil yerinde (RASTGELE_PALET=False)'
    else:
        for n in range(PALET_DENEME):
            dx = random.uniform(-PALET_KAYMA, PALET_KAYMA)
            dy = random.uniform(-PALET_KAYMA, PALET_KAYMA)
            da = random.uniform(-PALET_ACI, PALET_ACI)
            T_yeni = T_nom * transl(dx, dy, 0) * rotz(da * pi / 180)
            if not palet_erisilebilir(T_yeni):
                continue
            yerlestir(T_yeni)
            if pal.Valid() and len(carpan_engeller(pal, kontrol)) > 0:
                yerlestir(T_nom)
                continue
            secilen = T_yeni
            sonuc = 'kayma x=%.0f y=%.0f mm, aci=%.1f derece (%d. deneme)' % (dx, dy, da, n + 1)
            break
    yerlestir(secilen)
    RDK.Render(True)
    return sonuc


# ---------------- Baslangic temizligi ----------------
for it in RDK.ItemList(ITEM_TYPE_OBJECT):
    try:
        if it.Name().startswith('Palet_Kutu_'):
            it.Delete()
    except Exception:
        pass
eski = RDK.Item('Box_Yeni', ITEM_TYPE_OBJECT)
if eski.Valid():
    eski.Delete()
b_eski = RDK.Item('Box_Test', ITEM_TYPE_OBJECT)
if b_eski.Valid():
    b_eski.setPoseAbs(transl(0, 0, -5000))
if not RDK.Item('Box_Sablon', ITEM_TYPE_OBJECT).Valid():
    RDK.ShowMessage('Box_Sablon yok. Once LR_KutuAl programini bir kez tek basina calistirin.', True)
    quit()

RDK.ShowMessage('Dolu palet icin uygun rastgele yer araniyor...', False)
palet_bilgi = palet_rastgele()
RDK.ShowMessage('Dolu palet: ' + palet_bilgi, False)

RDK.setParam('SESSIZ', '1')
RDK.setParam('PaletSayac', '0')
log = []
hata = ''
istatistik = dict(kutu_sise=0, red=0, sise_hata=[], kutu_hata=[], kutu_aci=[], palet=0)
t_bas = time.time()
for k in range(1, CEVRIM + 1):
    c0 = time.time()
    satir = ['Cevrim %d' % k]
    for i, ad in enumerate(ADIMLAR):
        RDK.ShowMessage('Cevrim %d/%d: %s calisiyor' % (k, CEVRIM, ad), False)
        sure = calistir(ad)
        if not isinstance(sure, float):
            hata = 'Cevrim %d, %s: %s' % (k, ad, sure)
            break
        son = str(RDK.getParam('SON_MESAJ'))
        if son.startswith('HATA') or son.startswith('ERISILEMEZ') or son.startswith('Bulunamadi'):
            hata = 'Cevrim %d, %s: %s' % (k, ad, son)
            break
        satir.append('%s %.1f s' % (ad, sure))
        if ad == 'UR_GorusDoldur':
            v = sayi_bul(son, r'Kutuya konan sise: (\d+)')
            if v is not None:
                istatistik['kutu_sise'] += int(v)
            v = sayi_bul(son, r'Red kutusuna konan \(yatik\): (\d+)')
            if v is not None:
                istatistik['red'] += int(v)
            v = sayi_bul(son, r'Ortalama konum hatasi: ([\d.]+)')
            if v is not None:
                istatistik['sise_hata'].append(v)
            v = sayi_bul(son, r'hata ([\d.]+) mm, ([\d.]+) derece')
            if v is not None:
                istatistik['kutu_hata'].append(v)
                istatistik['kutu_aci'].append(sayi_bul(son, r'hata [\d.]+ mm, ([\d.]+) derece'))
        if ad == 'M_Palet':
            istatistik['palet'] += 1
        if ad == 'LR_KutuAl':
            kutuyu_arsivle(k)
            b = RDK.Item('Box_Yeni', ITEM_TYPE_OBJECT)
            if b.Valid():
                b.setName('Box_Test')
        RDK.ShowMessage('Cevrim %d: kutu durumu = %s' % (k, DURUM[i]), False)
    if hata:
        break
    satir.append('TOPLAM %.1f s' % (time.time() - c0))
    log.append(' | '.join(satir))
RDK.setParam('SESSIZ', '0')

# ---------------- Ozet ----------------
toplam = time.time() - t_bas
n = len(log)
ozet = []
if hata:
    ozet.append('HATA: ' + hata)
ozet.append('%d cevrim tamamlandi, toplam %.1f s' % (n, toplam))
if n > 0:
    ozet.append('Ortalama cevrim suresi: %.1f s' % (toplam / n))
ozet.append('Dolu palet: ' + palet_bilgi)
ozet.append('Palette %d kutu, toplam %d sise. Red kutusuna giden yatik sise: %d' % (istatistik['palet'], istatistik['kutu_sise'], istatistik['red']))
if istatistik['sise_hata']:
    ozet.append('Sise kamerasi ortalama hata: %.1f mm' % (sum(istatistik['sise_hata']) / len(istatistik['sise_hata'])))
if istatistik['kutu_hata']:
    ozet.append('Kutu kamerasi ortalama hata: %.1f mm, %.1f derece' % (sum(istatistik['kutu_hata']) / len(istatistik['kutu_hata']), sum(istatistik['kutu_aci']) / len(istatistik['kutu_aci'])))
ozet = ozet + log
klasor = RDK.getParam('PATH_OPENSTATION')
dosya = os.path.join(str(klasor), 'cevrim_sureleri.txt')
try:
    with open(dosya, 'w', encoding='utf-8') as f:
        f.write('\n'.join(ozet))
    ozet.append('Kayit: ' + dosya)
except Exception:
    ozet.append('Dosya kaydedilemedi')
# Ozet penceresi: OK e gec basilirsa baglanti zaman asimina ugrayabilir.
# Sonuc zaten cevrim_sureleri.txt dosyasina kaydedildi, bu yuzden hata gosterilmez.
try:
    RDK.ShowMessage('\n'.join(ozet), True)
except Exception:
    pass

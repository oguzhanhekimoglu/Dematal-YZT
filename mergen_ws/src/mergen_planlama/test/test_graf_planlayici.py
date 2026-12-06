# -*- coding: utf-8 -*-
"""GrafPlanlayici sentetik graf, kopukluk atlama ve uzatma_m testleri (ROS'suz)."""
import math
import os
import sys

import numpy as np
import pytest

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_planlama.geo_donusum import VARSAYILAN_GEOREF, ll_to_xy  # noqa: E402
from mergen_planlama.graf_planlayici import GrafPlanlayici, YolBulunamadiHatasi, yaw_fark  # noqa: E402

_GEBZE_GRAF_YOLU = os.path.join(_PKG_KOK, 'haritalar', 'gebze_yol_grafi.json')


def _serit_dugumleri(bas_x, bas_y, yaw_deg, adet, adim_m=1.0, id_ofset=0, sonu_bagla=True):
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    dugumler = []
    for k in range(adet):
        idx = id_ofset + k
        sonraki = [idx + 1] if (k < adet - 1 and sonu_bagla) else []
        dugumler.append({
            'id': idx,
            'x': bas_x + k * adim_m * c,
            'y': bas_y + k * adim_m * s,
            'yaw': yaw_deg,
            'sonraki': sonraki,
        })
    return dugumler


def test_normal_rota_ve_uzatma_graf_uzerinde():
    # 0 -> 19: +X yonunde 19 m duz yol (1 m adim, 20 dugum)
    dugumler = _serit_dugumleri(0.0, 0.0, 0.0, 20, adim_m=1.0)
    gp = GrafPlanlayici({'cerceve': 'enu', 'georeference': VARSAYILAN_GEOREF, 'dugumler': dugumler})

    noktalar = [
        ('arac', 1.0, 0.1, 0.0),
        ('gorev_1', 6.0, 0.0, 0.0),
        ('park_giris', 12.0, 0.0, 0.0),
    ]
    uyarilar = []
    xy, yaw_rad, hedefler = gp.rota(noktalar, uyari=uyarilar.append, uzatma_m=3.0)

    assert uyarilar == []
    assert hedefler['gorev_1'] < hedefler['park_giris']
    # park_giris (x=12) sonrasinda graf boyunca +3 m uzama -> son nokta x=15
    assert abs(xy[hedefler['park_giris'], 0] - 12.0) < 1e-6
    assert abs(xy[-1, 0] - 15.0) < 1e-6
    assert np.all(np.abs(yaw_rad) < 1e-6)


def test_kopukluk_atlama_ve_son_duz_uzatma():
    # Yol A: x=0..6 (0..6 dugumleri)
    # 7 m bosluk (kopru_m=2.0 asar, atlama_m=15.0 icinde)
    # Yol B: x=13..20 (7..14 dugumleri)
    yol_a = _serit_dugumleri(0.0, 0.0, 0.0, 7, id_ofset=0)
    yol_b = _serit_dugumleri(13.0, 0.0, 0.0, 8, id_ofset=7)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': yol_a + yol_b})

    uyarilar = []
    # Son hedef x=20 (yol B'nin en son dugumu -> graf bitiyor, kalan 3 m duz uzatilmali)
    xy, yaw_rad, hedefler = gp.rota(
        [('arac', 0.0, 0.0, 0.0), ('park_giris', 20.0, 0.0, 0.0)],
        uyari=uyarilar.append,
        uzatma_m=3.0,
        aralik_m=0.5,
    )

    assert len(uyarilar) == 1
    assert 'atlamali' in uyarilar[0]
    assert '1 atlama' in uyarilar[0]
    assert abs(xy[hedefler['park_giris'], 0] - 20.0) < 1e-6
    assert abs(xy[-1, 0] - 23.0) < 1e-6
    assert abs(yaw_rad[-1]) < 1e-6


def test_kisa_kopru_ve_yon_ayrimi():
    # Ters yonlu ust uste iki serit: birine dogru yonle, digerine ters yonle oturtma
    ileri_serit = _serit_dugumleri(0.0, 0.0, 0.0, 10, id_ofset=0)
    ters_serit = _serit_dugumleri(9.0, 0.2, 180.0, 10, id_ofset=10)
    # Kisa 1.0 m kavsak koprusu: dugum 9 -> dugum 20 (ikisi de yaw=0)
    devam_serit = _serit_dugumleri(10.0, 0.0, 0.0, 6, id_ofset=20)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': ileri_serit + ters_serit + devam_serit})

    # Ters seride degil, ileri serideki dugum 0'a oturmali
    idx_bas = gp.oturt(5.0, 0.1, yaw_deg=0.0)
    assert idx_bas < 10

    uyarilar = []
    xy, _, _ = gp.rota(
        [('arac', 0.0, 0.0, 0.0), ('hedef', 15.0, 0.0, 0.0)],
        uyari=uyarilar.append,
        uzatma_m=0.0,
    )
    # 1.0 m kopru normal grafikte (< 2.0 m) cozuldugu icin atlama uyarisi olmamali
    assert uyarilar == []
    assert abs(xy[-1, 0] - 15.0) < 1e-6


def test_ulasilamayan_hedef_hata():
    yol_a = _serit_dugumleri(0.0, 0.0, 0.0, 5, id_ofset=0)
    # 50 m uzakta kopuk yol (> atlama_m=15.0)
    yol_b = _serit_dugumleri(55.0, 0.0, 0.0, 5, id_ofset=5)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': yol_a + yol_b})

    with pytest.raises(YolBulunamadiHatasi):
        gp.rota([('arac', 0.0, 0.0, 0.0), ('hedef', 58.0, 0.0, 0.0)])


def test_oturt_yaricap_buyutme_ve_ters_seride_oturmama():
    # Iki yonlu yol: y=0 (+X yonunde, yaw=0) ve y=0.8 (-X yonunde, yaw=180)
    # Arac (5.0, 5.5) konumunda, yaw=0 (y=0 seridine 5.5 m, ters seride 4.7 m uzak).
    # 4 m icinde dugum yok; 8 m yaricapta hem 0 hem 180 var -> 0 deg (5.5 m) secilmeli, ters serit (4.7 m) DEGIL!
    ileri = _serit_dugumleri(0.0, 0.0, 0.0, 12, id_ofset=0)
    ters = _serit_dugumleri(11.0, 0.8, 180.0, 12, id_ofset=12)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': ileri + ters})

    uyarilar = []
    idx = gp.oturt(5.0, 5.5, yaw_deg=0.0, uyari=uyarilar.append)
    assert idx < 12
    assert yaw_fark(gp.yaw_deg[idx], 0.0) < 45.0
    assert uyarilar == []

    # 15 m icinde yon uyumlu dugum hic yoksa son care argmin + uyari verilmeli
    uyarilar_son = []
    idx_son = gp.oturt(5.0, 20.0, yaw_deg=0.0, uyari=uyarilar_son.append)
    assert idx_son >= 0
    assert len(uyarilar_son) == 1


def test_gebze_rotadan_20m_sapmis_arac_kalan_hedeflere_uyumlu_plan():
    gp = GrafPlanlayici.dosyadan(_GEBZE_GRAF_YOLU)
    proj = gp.proj_params

    # ucuncutur hedefleri (gorev_1, gorev_2, park_giris)
    g1x, g1y = ll_to_xy(40.7898375, 29.5085274, proj)
    g2x, g2y = ll_to_xy(40.789983, 29.5087905, proj)
    pgx, pgy = ll_to_xy(40.79015839, 29.5091914, proj)
    kalan = [
        ('gorev_1', g1x, g1y, -50.0),
        ('gorev_2', g2x, g2y, 40.0),
        ('park_giris', pgx, pgy, 40.0),
    ]
    ilk_xy, _, _ = gp.rota([('start', 0.0, 0.0, -140.0)] + kalan)

    # Gebze grafi uzerinde ilk rotadan ~20 m sapmis uygun dugum bul
    sapmis_node = None
    for i in range(0, len(gp.xy), 5):
        d_rota = float(np.min(np.hypot(ilk_xy[:, 0] - gp.xy[i, 0], ilk_xy[:, 1] - gp.xy[i, 1])))
        if d_rota >= 19.5:
            try:
                gp.rota([('arac', float(gp.xy[i, 0]), float(gp.xy[i, 1]), float(gp.yaw_deg[i]))] + kalan)
                sapmis_node = i
                break
            except YolBulunamadiHatasi:
                continue

    assert sapmis_node is not None
    ax, ay = float(gp.xy[sapmis_node, 0]), float(gp.xy[sapmis_node, 1])
    ayaw = float(gp.yaw_deg[sapmis_node])

    uyarilar = []
    xy, yaw_rad, hid = gp.rota([('arac', ax, ay, ayaw)] + kalan, uyari=uyarilar.append, uzatma_m=3.0)
    assert len(xy) > 10
    assert hid['gorev_1'] < hid['gorev_2'] < hid['park_giris']
    # Ilk dugum aracin yonuyle uyumlu (<45 deg)
    assert yaw_fark(math.degrees(float(yaw_rad[0])), ayaw) < 45.0


def test_gebze_iki_yonlu_yolda_ters_seride_oturmaz():
    gp = GrafPlanlayici.dosyadan(_GEBZE_GRAF_YOLU)
    # Grafta birbirine <= 4.5 m yakin, ters yonlu (>150 deg) serit cifti bul
    cift = None
    for i in range(0, len(gp.xy), 3):
        d = np.hypot(gp.xy[:, 0] - gp.xy[i, 0], gp.xy[:, 1] - gp.xy[i, 1])
        tersler = [
            int(j) for j in np.where((d < 4.5) & (d > 0.3))[0]
            if yaw_fark(gp.yaw_deg[i], gp.yaw_deg[j]) > 150.0
        ]
        if tersler:
            cift = (i, tersler[0])
            break

    assert cift is not None
    dogru_i, ters_j = cift
    # Konumu ters seridin yanina koy (ters_j'ye daha yakin), ama yon dogru_i ile ayni
    tx = 0.2 * float(gp.xy[dogru_i, 0]) + 0.8 * float(gp.xy[ters_j, 0])
    ty = 0.2 * float(gp.xy[dogru_i, 1]) + 0.8 * float(gp.xy[ters_j, 1])
    secilen = gp.oturt(tx, ty, yaw_deg=float(gp.yaw_deg[dogru_i]))

    assert secilen != ters_j
    assert yaw_fark(gp.yaw_deg[secilen], gp.yaw_deg[dogru_i]) < 45.0


def test_sola_donulmez_yasagi_gebze_ve_sentetik():
    # 1) Sentetik graf: J(10,0)'dan sola donus L(10,5)->(10,15)->H(25,15) kisa,
    #    duz devam S(15,0)->(25,0)->(25,15) alternatif yol.
    dugumler = [
        {'id': 0, 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [1]},
        {'id': 1, 'x': 5.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [2]},
        {'id': 2, 'x': 10.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [3, 6]},  # kavsak J
        # Kisa sol donus kolu: 2 -> 3 -> 4 -> 5
        {'id': 3, 'x': 10.0, 'y': 5.0, 'yaw': 90.0, 'sonraki': [4]},
        {'id': 4, 'x': 10.0, 'y': 15.0, 'yaw': 90.0, 'sonraki': [5]},
        {'id': 5, 'x': 25.0, 'y': 15.0, 'yaw': 0.0, 'sonraki': []},     # hedef
        # Alternatif duz + ileriden sol kol: 2 -> 6 -> 7 -> 8 -> 5
        {'id': 6, 'x': 15.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [7]},
        {'id': 7, 'x': 25.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [8]},
        {'id': 8, 'x': 25.0, 'y': 8.0, 'yaw': 90.0, 'sonraki': [5]},
    ]
    gp_syn = GrafPlanlayici({'cerceve': 'enu', 'dugumler': dugumler})

    # Yasak yokken kisa sola donusu (2 -> 3) kullanir
    xy_once, _, _ = gp_syn.rota([('arac', 0.0, 0.0, 0.0), ('hedef', 25.0, 15.0, 0.0)])
    assert any(abs(p[0] - 10.0) < 0.5 and abs(p[1] - 5.0) < 0.5 for p in xy_once)

    # J oncesinde (5, 0) sola_donulmez yasagi -> (2, 3) yasaklanir, alternatiften hedefe ulasir
    yasaklanan = gp_syn.yasak_ekle('sola_donulmez', 5.0, 0.0, arac_yaw_deg=0.0)
    assert (2, 3) in yasaklanan
    xy_sonra, _, _ = gp_syn.rota([('arac', 0.0, 0.0, 0.0), ('hedef', 25.0, 15.0, 0.0)])
    assert not any(abs(p[0] - 10.0) < 0.5 and abs(p[1] - 5.0) < 0.5 for p in xy_sonra)
    assert abs(xy_sonra[-1, 0] - 25.0) < 1e-6 and abs(xy_sonra[-1, 1] - 15.0) < 1e-6

    # 2) Gebze grafi: gorev_1 kavsaginda (node 1117 -> 1119 -> road 80 sol donus) sola_donulmez
    gp = GrafPlanlayici.dosyadan(_GEBZE_GRAF_YOLU)
    proj = gp.proj_params
    g1x, g1y = ll_to_xy(40.7898375, 29.5085274, proj)
    g2x, g2y = ll_to_xy(40.789983, 29.5087905, proj)
    pgx, pgy = ll_to_xy(40.79015839, 29.5091914, proj)
    noktalar = [
        ('start', 0.0, 0.0, -140.0),
        ('gorev_1', g1x, g1y, -50.0),
        ('gorev_2', g2x, g2y, 40.0),
        ('park_giris', pgx, pgy, 40.0),
    ]

    # Yasak yokken road 80 (node 975 orta nokta) rotada vardir
    xy_gb_once, _, _ = gp.rota(noktalar)
    n975 = gp.xy[975]
    assert np.min(np.hypot(xy_gb_once[:, 0] - n975[0], xy_gb_once[:, 1] - n975[1])) < 0.5

    # Node 1117 konumunda sola_donulmez yasagi uygula
    l1117 = gp.xy[1117]
    yasak_gb = gp.yasak_ekle('sola_donulmez', float(l1117[0]), float(l1117[1]), arac_yaw_deg=float(gp.yaw_deg[1117]))
    assert len(yasak_gb) > 0

    xy_gb_sonra, _, hid_gb = gp.rota(noktalar)
    assert np.min(np.hypot(xy_gb_sonra[:, 0] - n975[0], xy_gb_sonra[:, 1] - n975[1])) > 1.0
    assert hid_gb['gorev_1'] < hid_gb['gorev_2'] < hid_gb['park_giris']


def test_girilmez_yasagi_sentetik_alternatif_rota():
    dugumler = [
        {'id': 0, 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [1]},
        {'id': 1, 'x': 4.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [2, 4]},
        # Girilmez levhasinin (6, 0) arkasindaki kisa yol: 1 -> 2(8,0) -> 3(16,0)
        {'id': 2, 'x': 8.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': [3]},
        {'id': 3, 'x': 16.0, 'y': 0.0, 'yaw': 0.0, 'sonraki': []},
        # Alternatif yan yol: 1 -> 4 -> 5 -> 6 -> 3
        {'id': 4, 'x': 4.0, 'y': -5.0, 'yaw': -90.0, 'sonraki': [5]},
        {'id': 5, 'x': 16.0, 'y': -5.0, 'yaw': 0.0, 'sonraki': [3]},
    ]
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': dugumler})
    yasaklanan = gp.yasak_ekle('girilmez', 6.0, 0.0, arac_yaw_deg=0.0)
    assert (1, 2) in yasaklanan

    xy, _, _ = gp.rota([('arac', 0.0, 0.0, 0.0), ('hedef', 16.0, 0.0, 0.0)])
    assert not any(abs(p[0] - 8.0) < 0.5 and abs(p[1]) < 0.5 for p in xy)
    assert abs(xy[-1, 0] - 16.0) < 1e-6

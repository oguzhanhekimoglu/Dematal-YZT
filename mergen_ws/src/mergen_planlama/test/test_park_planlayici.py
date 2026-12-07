# -*- coding: utf-8 -*-
"""Park alani dosyasi, secim, smoothstep park yolu, egrilik ve ayak izi carpisma testleri."""
import math
import os
import sys

import numpy as np

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_planlama.graf_planlayici import GrafPlanlayici  # noqa: E402
from mergen_planlama.park_planlayici import (  # noqa: E402
    ayak_izi_carpisma_var_mi,
    park_alani_yukle,
    park_hedef_pozu,
    park_yol_olustur,
    yol_egrilik_hesapla,
)
from mergen_planlama.yerel_kaydirma import _kutu_koseleri, _obb_carpisiyor_mu  # noqa: E402


HARITA_YOLU = os.path.join(_PKG_KOK, 'haritalar', 'gebze_park_alani.json')
GRAF_YOLU = os.path.join(_PKG_KOK, 'haritalar', 'gebze_yol_grafi.json')


def _en_yakin_dugum_mesafesi(graf: GrafPlanlayici, x: float, y: float):
    d = np.hypot(graf.xy[:, 0] - float(x), graf.xy[:, 1] - float(y))
    i = int(np.argmin(d))
    return float(d[i]), float(graf.dugumler[i].get('lane_width', 3.0))


def _yer_sec(yerler, bas_xy, engeller):
    """D2 secim kurali: levha=='park' ve engelsiz en yakin yer; yoksa None."""
    adaylar = []
    for y in yerler:
        if y.get('levha') != 'park':
            continue
        yk = np.array(y['koseler'], dtype=float)
        dolu = False
        for e in engeller:
            # Engel OBB'si yer dikdortgeniyle kesisiyor mu
            ek = _kutu_koseleri(e['x'], e['y'], e.get('yaw', 0.0), e['sx'], e['sy'])
            if _obb_carpisiyor_mu(yk, ek):
                dolu = True
                break
        if not dolu:
            d = math.hypot(y['merkez']['x'] - bas_xy[0], y['merkez']['y'] - bas_xy[1])
            adaylar.append((d, y))
    if not adaylar:
        return None
    adaylar.sort(key=lambda t: t[0])
    return adaylar[0][1]


def test_gebze_park_alani_3_yer_ortusmez_ve_yol_icinde():
    veri = park_alani_yukle(HARITA_YOLU)
    yerler = veri['yerler']
    assert len(yerler) == 3
    assert yerler[0]['levha'] == 'park'
    assert yerler[1]['levha'] == 'park_yasak'
    assert yerler[2]['levha'] == 'park'
    assert veri.get('yerlesim', {}).get('teget_uzatma') is False

    for y in yerler:
        assert y['genislik_m'] >= 1.22 + 0.6  # arac genisligi + iki yanda 0.3 m
        assert math.isclose(y['uzunluk_m'], 3.6, abs_tol=1e-6)  # arac 2.08 m; park_giris sonrasi asfalt (07.12 CARLA olcumu)
        assert len(y['koseler']) == 4

    # Hicbir ikili ortusmemeli
    koseler = [np.array(y['koseler'], dtype=float) for y in yerler]
    for i in range(len(koseler)):
        for j in range(i + 1, len(koseler)):
            assert _obb_carpisiyor_mu(koseler[i], koseler[j]) is False

    # 07.12 CARLA olcumu: park_giris ilerisinde iki serit genisliginde (lat -1.25..+4.5 m) ~16 m'lik duz yol sonu var;
    # seridin sagindaki asfalt 1 m bariyerin otesinde (girilemez). Yerler bu yol sonunda yan yana olmali.
    graf = GrafPlanlayici.dosyadan(GRAF_YOLU)
    x0, y0 = float(graf.xy[80, 0]), float(graf.xy[80, 1])
    yaw = math.radians(float(graf.yaw_deg[80]))
    c, s_ = math.cos(yaw), math.sin(yaw)
    for y in yerler:
        for kx, ky in y['koseler']:
            dx, dy = kx - x0, ky - y0
            ileri = dx * c + dy * s_
            yan = -dx * s_ + dy * c
            assert 0.0 <= ileri <= 14.0, (y['ad'], ileri)
            assert -1.25 - 1e-6 <= yan <= 4.5 + 1e-6, (y['ad'], yan)

def test_park_yeri_secimi_dolu_yasak_ve_hepsi_dolu():
    veri = park_alani_yukle(HARITA_YOLU)
    yerler = veri['yerler']
    bas_xy = (yerler[0]['yol_merkez']['x'], yerler[0]['yol_merkez']['y'])

    # Bos alan: en yakin 'park' levhali yer; park_yasak (2) hic secilmez
    sec0 = _yer_sec(yerler, bas_xy, [])
    assert sec0 is not None and sec0['levha'] == 'park'

    # 1 dolu (+ 2 park_yasak) -> 3 secilir
    e1 = {'x': yerler[0]['merkez']['x'], 'y': yerler[0]['merkez']['y'],
          'yaw': yerler[0]['yaw_rad'], 'sx': 1.0, 'sy': 0.6}
    sec1 = _yer_sec(yerler, bas_xy, [e1])
    assert sec1 is not None and sec1['id'] == 3

    # 1 ve 3 dolu -> uygun yer yok
    e3 = dict(e1, x=yerler[2]['merkez']['x'], y=yerler[2]['merkez']['y'])
    assert _yer_sec(yerler, bas_xy, [e1, e3]) is None


def test_park_yolu_surekli_egrilik_ve_carpisma_kontrolu():
    veri = park_alani_yukle(HARITA_YOLU)
    yerler = veri['yerler']
    graf = GrafPlanlayici.dosyadan(GRAF_YOLU)
    on_uc_m, uzunluk_m, genislik_m, dingil_m, max_steer_deg = 1.80, 2.08, 1.22, 1.50, 25.0
    r_min = dingil_m / math.tan(math.radians(max_steer_deg))

    # Baslangic: park_giris'e oturan dugum 80, serit yonunde
    x0, y0 = float(graf.xy[80, 0]), float(graf.xy[80, 1])
    yaw0 = math.radians(float(graf.yaw_deg[80]))

    for yer in (yerler[0], yerler[2]):
        sonuc = park_yol_olustur(
            (x0, y0, yaw0), yer,
            on_uc_m=on_uc_m, uzunluk_m=uzunluk_m, genislik_m=genislik_m,
            dingil_m=dingil_m, max_steer_deg=max_steer_deg, engeller=[], graf=graf,
        )
        assert sonuc['basarili'] is True
        assert sonuc['carpisma'] is False
        xy = np.asarray(sonuc['xy'], dtype=float)
        adimlar = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
        assert np.all(adimlar < 0.6) and np.all(adimlar > 0.01)       # surekli, sik
        assert math.hypot(xy[0, 0] - x0, xy[0, 1] - y0) < 0.5           # aractan baslar
        hx, hy, _ = park_hedef_pozu(yer, on_uc_m=on_uc_m)
        k = sonuc['hedef_indeks']
        assert math.hypot(xy[k, 0] - hx, xy[k, 1] - hy) < 0.3            # hedefe varir
        kap = yol_egrilik_hesapla(xy[:k + 1])
        assert float(np.max(kap)) <= (1.0 / r_min) + 1e-3               # arac donebilir

    # Hedef yerin icinde engel -> carpisma yakalanir, yol basarisiz
    s3 = park_yol_olustur(
        (x0, y0, yaw0), yerler[2],
        on_uc_m=on_uc_m, uzunluk_m=uzunluk_m, genislik_m=genislik_m,
        dingil_m=dingil_m, max_steer_deg=max_steer_deg, engeller=[], graf=graf,
    )
    xy3 = np.asarray(s3['xy'], dtype=float)
    engeller_hedef = [{
        'x': yerler[2]['merkez']['x'], 'y': yerler[2]['merkez']['y'],
        'yaw': yerler[2]['yaw_rad'], 'sx': 2.0, 'sy': 1.5,
    }]
    s3_dolu = park_yol_olustur(
        (x0, y0, yaw0), yerler[2],
        on_uc_m=on_uc_m, uzunluk_m=uzunluk_m, genislik_m=genislik_m,
        dingil_m=dingil_m, max_steer_deg=max_steer_deg, engeller=engeller_hedef, graf=graf,
    )
    assert s3_dolu['carpisma'] is True
    assert s3_dolu['basarili'] is False

    # Yol uzerinde bir nokta ve normali: 2.5 m yandaki kutu carpismaz, yolun ustundeki yakalanir
    k_orta = int(s3['hedef_indeks']) // 2
    yaw_k = float(s3['yaw'][k_orta])
    nx, ny = -math.sin(yaw_k), math.cos(yaw_k)
    px, py = float(xy3[k_orta, 0]), float(xy3[k_orta, 1])
    yanda = [{'x': px - 2.5 * nx, 'y': py - 2.5 * ny, 'yaw': yaw_k, 'sx': 2.0, 'sy': 1.0}]
    assert ayak_izi_carpisma_var_mi(
        xy3, s3['yaw'], yanda, arac_uzunluk_m=uzunluk_m, arac_genislik_m=genislik_m,
        on_uc_m=on_uc_m, bitis_indeks=s3['hedef_indeks'], yan_pay_m=0.30) is False
    ustunde = [{'x': px - 0.5 * nx, 'y': py - 0.5 * ny, 'yaw': yaw_k + 0.5 * math.pi, 'sx': 2.0, 'sy': 1.0}]
    assert ayak_izi_carpisma_var_mi(
        xy3, s3['yaw'], ustunde, arac_uzunluk_m=uzunluk_m, arac_genislik_m=genislik_m,
        on_uc_m=on_uc_m, bitis_indeks=s3['hedef_indeks'], yan_pay_m=0.30) is True

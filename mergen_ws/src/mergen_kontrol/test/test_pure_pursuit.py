# -*- coding: utf-8 -*-
"""Pure Pursuit geometrisi, hiz/fren profili ve waypoint_takip regresyon testleri (ROS'suz)."""
import math
import os
import sys

import numpy as np

# mergen_kontrol paketi ve carla waypoint_takip modulu icin yol ekle
_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
_REPO_KOK = os.path.dirname(os.path.dirname(os.path.dirname(_PKG_KOK)))
_CARLA_PKG = os.path.join(_REPO_KOK, 'carla', 'ros2_ws', 'src', 'demetal_lane')

if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)
if _CARLA_PKG not in sys.path:
    sys.path.insert(0, _CARLA_PKG)

from mergen_kontrol.pure_pursuit import (  # noqa: E402
    PurePursuitKontrolcu,
    geri_hizalama_acisi,
    plan_yok_komutu,
)
from demetal_lane.waypoint_takip import WaypointTakip  # noqa: E402


def _duz_yol(uzunluk_m=40, adim_m=1.0):
    xs = np.arange(0.0, uzunluk_m + 1e-9, adim_m)
    xy = np.column_stack([xs, np.zeros_like(xs)])
    yaw = np.zeros_like(xs)
    return xy, yaw


def _sola_yay(yaricap=15.0, nokta_sayisi=35):
    # (0, 0) noktasindan doguya baslayip sola (+Y) donen ceyrek+ cember yayi
    yay_acisi = np.linspace(0.0, math.pi * 0.75, nokta_sayisi)
    # Teget baslangic +X, merkez (0, yaricap)
    x = yaricap * np.sin(yay_acisi)
    y = yaricap * (1.0 - np.cos(yay_acisi))
    xy = np.column_stack([x, y])
    yaw = yay_acisi
    return xy, yaw


def test_duz_yol_direksiyon_sifir():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0)
    xy, yaw = _duz_yol(40)
    pp.rota_guncelle(xy, yaw)

    delta_rad, v_hedef, durum = pp.adim(5.0, 0.0, 0.0, 2.0)
    assert abs(delta_rad) < 1e-6
    assert abs(v_hedef - 3.0) < 1e-6
    assert durum['bitti'] is False


def test_sola_yay_direksiyon_pozitif():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0)
    xy, yaw = _sola_yay(yaricap=15.0, nokta_sayisi=40)
    pp.rota_guncelle(xy, yaw)

    # REP-103: sola donus +aci
    delta_rad, v_hedef, _ = pp.adim(0.0, 0.0, 0.0, 2.0)
    assert delta_rad > 0.05
    assert v_hedef > 0.0


def test_saga_yay_direksiyon_negatif():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0)
    xy, yaw = _sola_yay(yaricap=15.0, nokta_sayisi=40)
    xy[:, 1] = -xy[:, 1]
    yaw = -yaw
    pp.rota_guncelle(xy, yaw)

    delta_rad, _, _ = pp.adim(0.0, 0.0, 0.0, 2.0)
    assert delta_rad < -0.05


def test_egrilik_hiz_siniri():
    pp = PurePursuitKontrolcu(
        dingil_m=1.50,
        varsayilan_hiz=6.0,
        wp_yanal_ivme=1.5,
        wp_fren_ivme=1.0,
    )
    # R = 6 m keskin viraj -> kappa ~ 1/6 = 0.1667 -> v <= sqrt(1.5 * 6) = 3.0 m/s
    xy, yaw = _sola_yay(yaricap=6.0, nokta_sayisi=60)
    pp.rota_guncelle(xy, yaw)

    _, v_hedef, durum = pp.adim(float(xy[5, 0]), float(xy[5, 1]), float(yaw[5]), 3.0)
    assert durum['egrilik'] > 0.1
    assert v_hedef <= 3.15


def test_son_fren_profili_ve_bitis():
    pp = PurePursuitKontrolcu(
        dingil_m=1.50,
        varsayilan_hiz=5.0,
        wp_fren_ivme=1.0,
        wp_min_hiz=0.8,
        wp_bitis_m=1.0,
    )
    xy, yaw = _duz_yol(30)
    pp.rota_guncelle(xy, yaw)

    # Sona 5 m kala -> kalan - bitis = 4 m -> v <= sqrt(2 * 1.0 * 4.0) = sqrt(8) ~ 2.828 m/s
    _, v_5m, _ = pp.adim(25.0, 0.0, 0.0, 4.0)
    assert v_5m <= math.sqrt(8.0) + 1e-6
    assert v_5m >= 0.8

    # Sona 0.8 m kala -> bitis kosulu saglanir
    delta_son, v_son, durum_son = pp.adim(29.2, 0.0, 0.0, 0.5)
    assert durum_son['bitti'] is True
    assert delta_son == 0.0
    assert v_son == 0.0


def test_karar_ust_hiz_kisiti():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0)
    xy, yaw = _duz_yol(40)
    pp.rota_guncelle(xy, yaw)

    _, v_dusuk, _ = pp.adim(5.0, 0.0, 0.0, 1.0, hedef_hiz_ust=0.5)
    assert abs(v_dusuk - 0.5) < 1e-6


def test_plan_yok_yon_arama_duz_ilerle():
    # Plan yokken karar 'waypoint' ve hiz > 0 ise aci=0, hiz <= 2.0 m/s
    aci, v, etiket = plan_yok_komutu(True, False, 'waypoint', 2.0, max_hiz=2.0)
    assert aci == 0.0
    assert abs(v - 2.0) < 1e-6
    assert etiket == 'plan_yok_duz_ilerle'

    # 2.0 m/s ustu karar gelse bile yon_arama tavani 2.0 m/s asilmaz
    aci2, v2, etiket2 = plan_yok_komutu(True, False, 'waypoint', 3.5, max_hiz=2.0)
    assert aci2 == 0.0
    assert abs(v2 - 2.0) < 1e-6
    assert etiket2 == 'plan_yok_duz_ilerle'

    # Karar 'dur' veya bayat ise arac durur
    assert plan_yok_komutu(True, False, 'dur', 0.0) == (0.0, 0.0, None)
    assert plan_yok_komutu(True, True, 'waypoint', 2.0) == (0.0, 0.0, None)
    assert plan_yok_komutu(False, False, 'waypoint', 2.0) == (0.0, 0.0, None)


def _sentetik_waypoint_takip(xy_carla, yaw_carla_deg, dingil_m, P):
    wp = WaypointTakip.__new__(WaypointTakip)
    wp.P = dict(P)
    wp.L = float(dingil_m)
    wp.uyarilar = []
    wp.hedefler = {'son': len(xy_carla) - 1}
    wp.xy = np.asarray(xy_carla, dtype=float)
    wp.yaw = np.asarray(yaw_carla_deg, dtype=float)
    d = np.hypot(*np.diff(wp.xy, axis=0).T)
    wp.s = np.concatenate([[0.0], np.cumsum(d)])
    wp.uzunluk = float(wp.s[-1])
    wp.kappa = wp._egrilik()
    wp.i = 0
    wp.bitti = False
    wp.hedef_xy = wp.xy[0]
    wp.kalan = wp.uzunluk
    wp.yanal_hata = 0.0
    return wp


def test_waypoint_takip_regresyon_birebir():
    """Ayni sentetik yolda WaypointTakip ile PurePursuitKontrolcu < 1e-6 uyusmali."""
    # 1 m adimli karmasik rota: duz + sola viraj + duz (ROS sag-el)
    parca1_x = np.arange(0.0, 15.0, 1.0)
    parca1_y = np.zeros_like(parca1_x)
    parca1_yaw = np.zeros_like(parca1_x)

    r = 12.0
    ds = 1.0
    n_yay = 20
    acilar = np.arange(0, n_yay) * (ds / r)
    parca2_x = 15.0 + r * np.sin(acilar)
    parca2_y = r * (1.0 - np.cos(acilar))
    parca2_yaw = acilar

    son_x, son_y, son_yaw = parca2_x[-1], parca2_y[-1], parca2_yaw[-1]
    uzak = np.arange(1.0, 16.0, 1.0)
    parca3_x = son_x + uzak * math.cos(son_yaw)
    parca3_y = son_y + uzak * math.sin(son_yaw)
    parca3_yaw = np.full_like(uzak, son_yaw)

    xy_ros = np.column_stack([
        np.concatenate([parca1_x, parca2_x, parca3_x]),
        np.concatenate([parca1_y, parca2_y, parca3_y]),
    ])
    yaw_ros = np.concatenate([parca1_yaw, parca2_yaw, parca3_yaw])

    # CARLA karsiligi: y -> -y, yaw -> -yaw (derece)
    xy_carla = np.column_stack([xy_ros[:, 0], -xy_ros[:, 1]])
    yaw_carla_deg = -np.degrees(yaw_ros)

    dingil_m = 1.50
    P = {
        'target_speed': 3.5,
        'wp_lookahead_min': 3.0,
        'wp_lookahead_k': 0.8,
        'wp_yanal_ivme': 1.5,
        'wp_fren_ivme': 1.0,
        'wp_min_hiz': 0.8,
        'wp_bitis_m': 1.0,
    }
    wp = _sentetik_waypoint_takip(xy_carla, yaw_carla_deg, dingil_m, P)
    pp = PurePursuitKontrolcu(
        dingil_m=dingil_m,
        varsayilan_hiz=P['target_speed'],
        wp_lookahead_min=P['wp_lookahead_min'],
        wp_lookahead_k=P['wp_lookahead_k'],
        wp_yanal_ivme=P['wp_yanal_ivme'],
        wp_fren_ivme=P['wp_fren_ivme'],
        wp_min_hiz=P['wp_min_hiz'],
        wp_bitis_m=P['wp_bitis_m'],
    )
    pp.rota_guncelle(xy_ros, yaw_ros)

    # Yol boyunca farkli konumlarda (yanal ve yon sapmali dahil) karsilastir
    ornek_indeksler = [0, 5, 14, 18, 25, 32, 42, 47, len(xy_ros) - 1]
    for idx in ornek_indeksler:
        x = float(xy_ros[idx, 0]) + 0.15
        y = float(xy_ros[idx, 1]) - 0.12
        yr = float(yaw_ros[idx]) + 0.08
        hiz = 2.4

        delta_deg, v_wp = wp.adim(x, -y, -math.degrees(yr), hiz)
        delta_rad, v_pp, _ = pp.adim(x, y, yr, hiz)

        assert abs(delta_rad - (-math.radians(delta_deg))) < 1e-6
        assert abs(v_pp - v_wp) < 1e-6
        assert wp.i == pp.i
        assert wp.bitti == pp.bitti


def test_yeni_plan_ilerlemeyi_sifirlar_ve_en_yakin_noktadan_baslar():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0, wp_bitis_m=0.0)
    xy1, yaw1 = _duz_yol(20)
    pp.rota_guncelle(xy1, yaw1)

    # Eski planin sonuna kadar ilerle
    _, _, d1 = pp.adim(19.8, 0.0, 0.0, 1.0)
    assert d1['bitti'] is True
    assert pp.i > 0

    # Yeni plan gelir (aracin bulundugu x=20 cevresinden baslar, x=18..45)
    xs2 = np.arange(18.0, 46.0, 1.0)
    xy2 = np.column_stack([xs2, np.full_like(xs2, 5.0)])
    yaw2 = np.zeros_like(xs2)
    pp.rota_guncelle(xy2, yaw2)

    assert pp.i == 0
    assert pp.bitti is False

    # Arac (21.0, 5.2) konumundayken yeni plandaki en yakin noktadan (x=21 -> indeks 3) baslar
    delta, v, d2 = pp.adim(21.0, 5.2, 0.0, 1.0)
    assert pp.i == 3
    assert d2['bitti'] is False
    assert v > 0.0
    assert delta < 0.0  # y=5.2 -> rota y=5.0'a donmek icin saga (-) kirar


def test_kaydirilmis_plan_konuma_gore_en_yakin_ileri_nokta():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0, wp_bitis_m=0.0)
    xy, yaw = _duz_yol(50, adim_m=1.0)
    pp.rota_guncelle(xy, yaw)
    # Arac yolun ortasinda x=22.2 m'de ilerliyor
    pp.adim(22.2, 0.0, 0.0, 2.0)
    assert pp.i >= 22

    # Yerel planlayici x=23..35 arasini sola y=2.0 m kaydirdi; arac (22.2, 0.0) konumundayken plan yenilenir
    xy_kay = xy.copy()
    xy_kay[23:36, 1] = 2.0
    pp.rota_guncelle(xy_kay, yaw, x=22.2, y=0.0, yaw_rad=0.0)
    # Ilerleme 0'a donmemeli, en yakin ileri nokta (x=22 veya 23) secilmeli
    assert pp.i in (22, 23)
    delta_rad, v_hedef, durum = pp.adim(22.2, 0.0, 0.0, 2.0)
    assert delta_rad > 0.05  # sola kaydirilmis yola yonelir
    assert v_hedef > 0.0
    assert durum['kalan_m'] < 32.0


def test_park_dusuk_hiz_lookahead_ve_geri_hizalama():
    pp = PurePursuitKontrolcu(dingil_m=1.50, varsayilan_hiz=3.0, wp_lookahead_min=3.0, wp_bitis_m=0.0)
    xy, yaw = _duz_yol(15)
    pp.rota_guncelle(xy, yaw)
    _, _, d_park = pp.adim(0.0, 0.0, 0.0, 0.6, hedef_hiz_ust=0.6, lookahead_ust=1.8)
    assert 1.5 <= d_park['bakma_noktasi'][0] <= 2.1
    assert abs(d_park['hedef_hiz'] - 0.6) < 1e-6

    aci_geri = geri_hizalama_acisi(yaw_rad=0.0, hedef_yaw_rad=math.radians(10.0))
    assert aci_geri < 0.0
    assert abs(geri_hizalama_acisi(0.5, 0.5)) < 1e-9

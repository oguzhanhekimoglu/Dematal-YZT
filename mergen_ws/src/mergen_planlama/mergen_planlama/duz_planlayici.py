# -*- coding: utf-8 -*-
"""GEOJSON ayristirma ve grafsiz ortamlar (Gazebo vb.) icin duz cizgi planlayici.

Eski mergen_kontrol/scripts/geojson_plan.py siklastirma mantigi buraya tasinmistir;
ek olarak planin son hedefin onune tasmasini saglayan uzatma_m destegi icerir.
"""
import json
import math


def _yaw_sar(deg: float) -> float:
    return ((float(deg) + 180.0) % 360.0) - 180.0


def geojson_oku(yol: str):
    """GEOJSON dosyasindan datum ve sirali hedefleri okur.

    Returns:
        (datum_ll, hedefler)
        - datum_ll: (lat, lon) veya None
        - hedefler: [{'ad': str, 'lat': float, 'lon': float,
                      'yaw_enu_deg': float | None, 'park_mi': bool}, ...]
          ('datum' ve 'start' disinda kalan tum Point ogeleri, dosya sirasiyla)
    """
    with open(yol, encoding='utf-8') as f:
        gj = json.load(f)

    features = gj.get('features', []) if gj.get('type') == 'FeatureCollection' else [gj]
    datum_ll = None
    hedefler = []

    for i, ft in enumerate(features):
        geom = ft.get('geometry') or {}
        if geom.get('type') != 'Point':
            continue
        coords = geom.get('coordinates') or []
        if len(coords) < 2:
            continue
        lon = float(coords[0])
        lat = float(coords[1])
        props = ft.get('properties') or {}
        ad = str(props.get('name') or ('hedef_%d' % (i + 1))).strip()
        ad_kucuk = ad.lower()

        if abs(lat) > 90.0 or abs(lon) > 180.0:
            raise ValueError(
                '%s: gecersiz koordinat (lat=%.6f, lon=%.6f) — '
                'GEOJSON sirasi [boylam, enlem] olmalidir' % (ad, lat, lon)
            )

        if ad_kucuk == 'datum':
            datum_ll = (lat, lon)
            continue
        if ad_kucuk == 'start':
            continue

        heading = props.get('heading')
        yaw_enu_deg = _yaw_sar(90.0 - float(heading)) if heading is not None else None
        hedefler.append({
            'ad': ad,
            'lat': lat,
            'lon': lon,
            'yaw_enu_deg': yaw_enu_deg,
            'park_mi': ad_kucuk.startswith('park'),
        })

    return datum_ll, hedefler


def kalan_hedefleri_sec(hedefler, gorev_indeksi: int):
    """gorev_indeksi'ne gore kalan gorevler + varsa park noktasini dondurur."""
    gorevler = [h for h in hedefler if not h.get('park_mi', False)]
    parklar = [h for h in hedefler if h.get('park_mi', False)]
    idx = max(0, int(gorev_indeksi))
    return gorevler[idx:] + parklar


def duz_siklastir(noktalar, aralik_m: float = 0.5):
    """[(x, y), ...] listesini duz cizgilerle aralik_m adimla siklastirir -> [(x, y, yaw_rad)]."""
    if not noktalar:
        return []
    temiz = [(float(noktalar[0][0]), float(noktalar[0][1]))]
    for x, y in noktalar[1:]:
        fx, fy = float(x), float(y)
        if math.hypot(fx - temiz[-1][0], fy - temiz[-1][1]) > 1e-4:
            temiz.append((fx, fy))
    if len(temiz) == 1:
        return [(temiz[0][0], temiz[0][1], 0.0)]

    out = []
    adim = max(0.05, float(aralik_m))
    for idx in range(len(temiz) - 1):
        x0, y0 = temiz[idx]
        x1, y1 = temiz[idx + 1]
        dx, dy = x1 - x0, y1 - y0
        mesafe = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)
        n_parca = max(1, int(math.ceil(mesafe / adim)))
        bas = 0 if idx == 0 else 1
        for k in range(bas, n_parca + 1):
            t = k / float(n_parca)
            out.append((x0 + t * dx, y0 + t * dy, yaw))
    return out


def sona_uzat(yol_xy_yaw, uzatma_m: float, aralik_m: float = 0.5):
    """Yolun son noktasindan son yon dogrultusunda uzatma_m kadar duz kuyruk ekler."""
    if not yol_xy_yaw or float(uzatma_m) <= 0.0:
        return list(yol_xy_yaw)

    out = [(float(x), float(y), float(yaw)) for x, y, yaw in yol_xy_yaw]
    x_son, y_son, yaw_son = out[-1]
    adim = max(0.05, float(aralik_m))
    uzatma = float(uzatma_m)
    n_parca = max(1, int(math.ceil(uzatma / adim)))
    c = math.cos(yaw_son)
    s = math.sin(yaw_son)
    for k in range(1, n_parca + 1):
        d = uzatma * (k / float(n_parca))
        out.append((x_son + d * c, y_son + d * s, yaw_son))
    return out


def duz_planla(noktalar, aralik_m: float = 0.5, uzatma_m: float = 0.0):
    """Hedef noktalarini duz cizgilerle birlestirip siklastirir ve sona uzatma_m ekler."""
    sik = duz_siklastir(noktalar, aralik_m=aralik_m)
    return sona_uzat(sik, uzatma_m=uzatma_m, aralik_m=aralik_m)


def toplam_uzunluk(yol_xy_yaw) -> float:
    """[(x, y, ...), ...] yolunun toplam yay uzunlugunu (m) dondurur."""
    if len(yol_xy_yaw) < 2:
        return 0.0
    toplam = 0.0
    for a, b in zip(yol_xy_yaw[:-1], yol_xy_yaw[1:]):
        toplam += math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
    return toplam

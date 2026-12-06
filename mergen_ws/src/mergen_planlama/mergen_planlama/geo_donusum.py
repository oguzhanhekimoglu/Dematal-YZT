# -*- coding: utf-8 -*-
"""WGS84 <-> tmerc/ENU donusumleri ve navsat_transform map tabani (harici PROJ kutuphanesiz).

Kaynak:
  - WGS84 elipsoidi (a = 6378137.0 m, e^2 = 6.69437999014e-3) ve datum merkezli
    meridyen/dikey egrilik yaricaplari (M, N): mergen_localization/scripts/geo_utils.py
    ile birebir ayni kucuk alan ENU formulasyonu.
  - gebze.xodr <geoReference>:
    "+proj=tmerc +lat_0=40.7903314 +lon_0=29.50896659 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs"
    Datum merkezli ~1 km icinde bu dogrusal ENU yaklasimi Transverse Mercator (tmerc)
    projeksiyonuna milimetre-santimetre duzeyinde esdegerdir ve gidis-donus hatasi
    makine hassasiyetindedir (< 1e-9 m).
"""
import math
import re

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3

VARSAYILAN_GEOREF = (
    '+proj=tmerc +lat_0=40.7903314 +lon_0=29.50896659 '
    '+k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs'
)


def egri_yaricaplari(lat_deg: float):
    """Verilen enlemde WGS84 (M: meridyen, N: dikey) egrilik yaricaplari [m]."""
    s = math.sin(math.radians(float(lat_deg)))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    m = WGS84_A * (1.0 - WGS84_E2) / (w ** 3)
    n = WGS84_A / w
    return m, n


def tmerc_parametreleri(georef_str: str) -> dict:
    """PROJ +proj=tmerc metninden lat0, lon0, k, x0, y0 parametrelerini ayristirir."""
    if not georef_str or not isinstance(georef_str, str):
        raise ValueError('Bos georeference metni')
    bul = {}
    for anahtar in ('lat_0', 'lon_0', 'k', 'k_0', 'x_0', 'y_0'):
        es = re.search(r'\+%s=([^\s]+)' % re.escape(anahtar), georef_str)
        if es:
            bul[anahtar] = float(es.group(1))
    if 'lat_0' not in bul or 'lon_0' not in bul:
        raise ValueError('georeference icinde +lat_0 ve +lon_0 bulunamadi: %r' % georef_str)
    return {
        'lat0': bul['lat_0'],
        'lon0': bul['lon_0'],
        'k': bul.get('k', bul.get('k_0', 1.0)),
        'x0': bul.get('x_0', 0.0),
        'y0': bul.get('y_0', 0.0),
    }


def ll_to_enu(lat: float, lon: float, lat0: float, lon0: float):
    """WGS84 (lat, lon) [derece] -> datum merkezli (Dogu, Kuzey) [m]."""
    m, nr = egri_yaricaplari(lat0)
    cos_lat0 = math.cos(math.radians(float(lat0)))
    e = math.radians(float(lon) - float(lon0)) * nr * cos_lat0
    n = math.radians(float(lat) - float(lat0)) * m
    return e, n


def enu_to_ll(e: float, n: float, lat0: float, lon0: float):
    """Datum merkezli (Dogu, Kuzey) [m] -> WGS84 (lat, lon) [derece]."""
    m, nr = egri_yaricaplari(lat0)
    cos_lat0 = math.cos(math.radians(float(lat0)))
    lat = float(lat0) + math.degrees(float(n) / m)
    lon = float(lon0) + math.degrees(float(e) / (nr * cos_lat0))
    return lat, lon


def ll_to_xy(lat: float, lon: float, proj_params: dict):
    """WGS84 (lat, lon) -> datum merkezli tmerc/ENU (x, y) [m]."""
    e, n = ll_to_enu(lat, lon, proj_params['lat0'], proj_params['lon0'])
    k = float(proj_params.get('k', 1.0))
    x0 = float(proj_params.get('x0', 0.0))
    y0 = float(proj_params.get('y0', 0.0))
    return x0 + k * e, y0 + k * n


def xy_to_ll(x: float, y: float, proj_params: dict):
    """Datum merkezli tmerc/ENU (x, y) [m] -> WGS84 (lat, lon) [derece]."""
    k = float(proj_params.get('k', 1.0))
    if abs(k) < 1e-12:
        raise ValueError('Gecersiz tmerc olcegi k=%r' % k)
    x0 = float(proj_params.get('x0', 0.0))
    y0 = float(proj_params.get('y0', 0.0))
    e = (float(x) - x0) / k
    n = (float(y) - y0) / k
    return enu_to_ll(e, n, proj_params['lat0'], proj_params['lon0'])


class MapDonusumu:
    """Datum merkezli ENU ile navsat_transform 'map' cercevesi arasinda 2B afin donusum.

    Not (navsat_transform varsayimi):
      dual_ekf.yaml icinde yaw_offset=0.0 olsa bile gps_heading.py (mode='datum')
      /datum servisine aracin baslangic ENU yonunu (theta0: Gazebo'da ~180 deg,
      CARLA'da ~-139 deg) verir. Bu nedenle navsat 'map' x ekseni Dogu ile degil
      aracin ilk yonuyle (theta0) hizalidir. Yalnız p0 + (e, n) eklemek theta0 != 0
      iken yanlis olur; p0 (datum), pE (+baz_m Dogu) ve pN (+baz_m Kuzey) icin
      yalniz 3 kez /fromLL cagrisi yapilarak olusturulan bu 2x2 Jakobyen hem
      theta0 donuklugunu hem UTM meridyen yakinsamasini (~0.9 deg) hem de olcegi
      ek servis cagrisi olmadan tam dogrulukla tasir.
    """

    def __init__(self, lat0: float, lon0: float, p0, pE, pN, baz_m: float = 100.0):
        self.lat0 = float(lat0)
        self.lon0 = float(lon0)
        self.baz_m = float(baz_m)
        self.p0 = (float(p0[0]), float(p0[1]))
        self.j00 = (float(pE[0]) - self.p0[0]) / self.baz_m
        self.j10 = (float(pE[1]) - self.p0[1]) / self.baz_m
        self.j01 = (float(pN[0]) - self.p0[0]) / self.baz_m
        self.j11 = (float(pN[1]) - self.p0[1]) / self.baz_m
        self.det = self.j00 * self.j11 - self.j01 * self.j10
        if abs(self.det) < 1e-6:
            raise ValueError('MapDonusumu tekil Jakobyen (det=%.3e)' % self.det)

    def enu_to_map(self, e: float, n: float):
        """(Dogu, Kuzey) [m] -> map (x, y) [m]."""
        mx = self.p0[0] + self.j00 * float(e) + self.j01 * float(n)
        my = self.p0[1] + self.j10 * float(e) + self.j11 * float(n)
        return mx, my

    def map_to_enu(self, mx: float, my: float):
        """map (x, y) [m] -> (Dogu, Kuzey) [m]."""
        dx = float(mx) - self.p0[0]
        dy = float(my) - self.p0[1]
        e = (self.j11 * dx - self.j01 * dy) / self.det
        n = (-self.j10 * dx + self.j00 * dy) / self.det
        return e, n

    def ll_to_map(self, lat: float, lon: float):
        """WGS84 (lat, lon) -> map (x, y) [m]."""
        e, n = ll_to_enu(lat, lon, self.lat0, self.lon0)
        return self.enu_to_map(e, n)

    def map_to_ll(self, mx: float, my: float):
        """map (x, y) [m] -> WGS84 (lat, lon)."""
        e, n = self.map_to_enu(mx, my)
        return enu_to_ll(e, n, self.lat0, self.lon0)

    def yaw_enu_to_map(self, yaw_enu_rad: float) -> float:
        """ENU yaw (rad, Dogu=0, +sol) -> map yaw (rad)."""
        ce = math.cos(float(yaw_enu_rad))
        sn = math.sin(float(yaw_enu_rad))
        vx = self.j00 * ce + self.j01 * sn
        vy = self.j10 * ce + self.j11 * sn
        return math.atan2(vy, vx)

    def yaw_map_to_enu(self, yaw_map_rad: float) -> float:
        """map yaw (rad) -> ENU yaw (rad, Dogu=0, +sol)."""
        cm = math.cos(float(yaw_map_rad))
        sm = math.sin(float(yaw_map_rad))
        ve = (self.j11 * cm - self.j01 * sm) / self.det
        vn = (-self.j10 * cm + self.j00 * sm) / self.det
        return math.atan2(vn, ve)

"""WGS84 <-> yerel ENU donusumleri (harici kutuphane gerektirmez).

Kucuk alan yaklasimi: datum etrafinda egriligin yarıçaplariyla (M: meridyen, N: dikey)
dogrusal donusum. 1 km icinde hata milimetre-santimetre mertebesinde; yaris pisti icin yeterli.
Kure varsaymiyoruz: kuzey ve dogu yonunde olcek binde ~3 farkli (Gazebo'da olculdu:
0.99818 / 1.00113, tam bu formulun verdigi degerler).
"""
import math
import os

WGS84_A = 6378137.0                 # ekvator yaricapi [m]
WGS84_E2 = 6.69437999014e-3         # birinci eksantrikligin karesi


def yaw_of(q):
    """Quaternion (x, y, z, w) -> ENU yaw acisi [rad]."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def results_dir():
    """<workspace>/results: paketin kurulu oldugu workspace'ten hesaplanir."""
    try:
        from ament_index_python.packages import get_package_prefix
        ws = os.path.dirname(os.path.dirname(get_package_prefix('mergen_localization')))
        return os.path.join(ws, 'results')
    except Exception:  # noqa: BLE001
        return os.path.join(os.getcwd(), 'results')


def radii(lat_deg):
    """(M, N): meridyen ve dikey egrilik yaricaplari [m]."""
    s = math.sin(math.radians(lat_deg))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    return WGS84_A * (1.0 - WGS84_E2) / w ** 3, WGS84_A / w


def ll_to_enu(lat, lon, lat0, lon0):
    """Enlem/boylam -> datum'a gore (Dogu, Kuzey) [m]."""
    m, n = radii(lat0)
    e = math.radians(lon - lon0) * n * math.cos(math.radians(lat0))
    nn = math.radians(lat - lat0) * m
    return e, nn


def enu_to_ll(e, n, lat0, lon0):
    """Datum'a gore (Dogu, Kuzey) [m] -> enlem/boylam."""
    m, nr = radii(lat0)
    lat = lat0 + math.degrees(n / m)
    lon = lon0 + math.degrees(e / (nr * math.cos(math.radians(lat0))))
    return lat, lon


# Gazebo Classic (11) dunya cercevesi ENU'ya gore 180 derece donuk: x = bati, y = guney.
# 26.11.2026'da olculdu (gps_fit.py: donme 179.999 deg). Sadece SIM test hedefleri icin gerekli.
def gazebo_world_to_enu(x, y, heading_deg=180.0):
    h = math.radians(heading_deg)
    return x * math.cos(h) - y * math.sin(h), x * math.sin(h) + y * math.cos(h)


def enu_to_gazebo_world(e, n, heading_deg=180.0):
    h = -math.radians(heading_deg)
    return e * math.cos(h) - n * math.sin(h), e * math.sin(h) + n * math.cos(h)

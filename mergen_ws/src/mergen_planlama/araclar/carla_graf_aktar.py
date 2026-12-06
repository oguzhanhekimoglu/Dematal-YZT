#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CARLA OpenDRIVE yol agini tek seferde JSON graf dosyasina aktarir.

Kullanim (CARLA sunucusu acikken, kopru KAPALIYKEN):
  ~/.venvs/carla/bin/python mergen_ws/src/mergen_planlama/araclar/carla_graf_aktar.py

Notlar:
  - CARLA sol-el koordinatlari (x=Dogu, y=-Kuzey, yaw=saat yonu deg)
    disa aktarim sirasinda standart ROS/ENU sag-el sistemine (x=Dogu, y=Kuzey,
    yaw=saat yonu tersi deg) cevrilir ve cerceve="enu" olarak yazilir.
  - georeference alani gebze.xodr basligindan (+proj=tmerc ...) okunur.
  - Calisma aninda planlayici.py bu JSON uzerinde CARLA'ya baglanmadan calisir.
"""
import argparse
import json
import math
import os
import re
import sys

VARSAYILAN_GEOREF = (
    '+proj=tmerc +lat_0=40.7903314 +lon_0=29.50896659 '
    '+k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs'
)
VARSAYILAN_XODR = os.path.expanduser(
    '~/carla/CarlaUE4/Content/gebze/Maps/gebze/OpenDrive/gebze.xodr'
)
VARSAYILAN_CIKTI = os.path.join(
    os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
    'haritalar',
    'gebze_yol_grafi.json',
)


def _yaw_fark(a_deg: float, b_deg: float) -> float:
    return abs(((float(a_deg) - float(b_deg)) + 180.0) % 360.0 - 180.0)


def _yaw_sar(deg: float) -> float:
    return ((float(deg) + 180.0) % 360.0) - 180.0


def _xodr_georef_oku(xodr_yolu: str):
    if not xodr_yolu or not os.path.isfile(xodr_yolu):
        return None
    with open(xodr_yolu, encoding='utf-8', errors='replace') as f:
        baslik = f.read(8192)
    es = re.search(
        r'<geoReference>\s*(?:<!\[CDATA\[)?(.*?)(?:\]\]>)?\s*</geoReference>',
        baslik,
        re.S,
    )
    if es:
        return es.group(1).strip()
    return None


def _tmerc_datum_ayristir(georef: str):
    lat_es = re.search(r'\+lat_0=([^\s]+)', georef or '')
    lon_es = re.search(r'\+lon_0=([^\s]+)', georef or '')
    if lat_es and lon_es:
        return float(lat_es.group(1)), float(lon_es.group(1))
    return None


def _wp_anahtar(w):
    return (int(w.road_id), int(w.section_id), int(w.lane_id), round(float(w.s), 1))


def _wp_bul(w, idx_haritasi, enu_xy, enu_yaw):
    i = idx_haritasi.get(_wp_anahtar(w))
    if i is not None:
        return i
    lx = float(w.transform.location.x)
    ly = -float(w.transform.location.y)
    lyaw = _yaw_sar(-float(w.transform.rotation.yaw))
    en_yakin_i = None
    en_yakin_d = 0.8
    for k, ((kx, ky), kyaw) in enumerate(zip(enu_xy, enu_yaw)):
        if _yaw_fark(kyaw, lyaw) > 30.0:
            continue
        d = math.hypot(kx - lx, ky - ly)
        if d < en_yakin_d:
            en_yakin_d = d
            en_yakin_i = k
    return en_yakin_i


def graf_aktar(args):
    try:
        import carla
    except ImportError as exc:
        raise RuntimeError(
            'carla modulu bulunamadi (%s). ~/.venvs/carla/bin/python ile calistirin.' % exc
        ) from exc

    client = carla.Client(args.host, int(args.port))
    client.set_timeout(float(args.timeout))
    world = client.get_world()
    mevcut_harita = world.get_map().name
    if args.map and args.map.lower() not in mevcut_harita.lower():
        adaylar = [m for m in client.get_available_maps() if args.map.lower() in m.lower()]
        if not adaylar:
            raise RuntimeError(
                'Harita bulunamadi: %r (mevcut: %s)' % (args.map, client.get_available_maps())
            )
        print('[aktar] Harita yukleniyor: %s' % adaylar[0], flush=True)
        world = client.load_world(adaylar[0])

    cmap = world.get_map()
    print('[aktar] Bagli harita: %s' % cmap.name, flush=True)

    georef = _xodr_georef_oku(args.xodr) or VARSAYILAN_GEOREF
    datum_xodr = _tmerc_datum_ayristir(georef)
    g0 = cmap.transform_to_geolocation(carla.Location(0.0, 0.0, 0.0))
    if datum_xodr is not None:
        lat0, lon0 = datum_xodr
        fark_lat = abs(lat0 - float(g0.latitude))
        fark_lon = abs(lon0 - float(g0.longitude))
        if fark_lat > 1e-5 or fark_lon > 1e-5:
            print(
                '[uyari] xodr datum (%.7f, %.7f) ile CARLA origin (%.7f, %.7f) farkli'
                % (lat0, lon0, g0.latitude, g0.longitude),
                file=sys.stderr,
            )
    else:
        lat0, lon0 = float(g0.latitude), float(g0.longitude)

    aralik = float(args.aralik)
    tum_wps = cmap.generate_waypoints(aralik)
    wps = [w for w in tum_wps if w.lane_type == carla.LaneType.Driving]
    if not wps:
        wps = list(tum_wps)

    idx_haritasi = {_wp_anahtar(w): i for i, w in enumerate(wps)}
    enu_xy = [
        (round(float(w.transform.location.x), 3), round(-float(w.transform.location.y), 3))
        for w in wps
    ]
    enu_yaw = [round(_yaw_sar(-float(w.transform.rotation.yaw)), 2) for w in wps]

    dugumler = []
    kenar_sayisi = 0
    for i, w in enumerate(wps):
        sonraki = []
        gorulen = set()
        for nw in w.next(aralik):
            j = _wp_bul(nw, idx_haritasi, enu_xy, enu_yaw)
            if j is not None and j != i and j not in gorulen:
                sonraki.append(int(j))
                gorulen.add(j)
        kenar_sayisi += len(sonraki)

        lc_str = str(w.lane_change).split('.')[-1].lower()
        dugumler.append({
            'id': i,
            'x': enu_xy[i][0],
            'y': enu_xy[i][1],
            'yaw': enu_yaw[i],
            'road_id': int(w.road_id),
            'section_id': int(w.section_id),
            'lane_id': int(w.lane_id),
            's': round(float(w.s), 2),
            'lane_change': lc_str,
            'is_junction': bool(w.is_junction),
            'lane_width': round(float(w.lane_width), 2),
            'sonraki': sonraki,
        })

    # NOT: 'topoloji' alani su an GrafPlanlayici tarafindan okunmuyor; yalniz inceleme/JSON semasi uyumu icin yaziliyor.
    topoloji = []
    for w_bas, w_son in cmap.get_topology():
        u = _wp_bul(w_bas, idx_haritasi, enu_xy, enu_yaw)
        v = _wp_bul(w_son, idx_haritasi, enu_xy, enu_yaw)
        if u is not None and v is not None:
            topoloji.append([int(u), int(v)])

    veri = {
        'surum': 1,
        'harita': str(cmap.name),
        'cerceve': 'enu',
        'aralik_m': aralik,
        'georeference': georef,
        'datum': {'lat': lat0, 'lon': lon0},
        'topoloji': topoloji,
        'dugumler': dugumler,
    }

    os.makedirs(os.path.dirname(os.path.abspath(args.cikti)), exist_ok=True)
    with open(args.cikti, 'w', encoding='utf-8') as f:
        json.dump(veri, f, ensure_ascii=False, separators=(',', ':'))

    boyut_mb = os.path.getsize(args.cikti) / (1024.0 * 1024.0)
    print(
        '[aktar] Tamam: %d dugum, %d sonraki kenar, %d topoloji segmenti -> %s (%.3f MB)'
        % (len(dugumler), kenar_sayisi, len(topoloji), args.cikti, boyut_mb)
    )
    if boyut_mb >= float(args.max_mb):
        print(
            '[uyari] Dosya %.2f MB (>= %.2f MB); gerekirse --aralik 2.0 ile tekrar aktarin.'
            % (boyut_mb, float(args.max_mb)),
            file=sys.stderr,
        )


def main():
    ap = argparse.ArgumentParser(description='CARLA yol agini JSON grafa aktarir')
    ap.add_argument('--host', default='127.0.0.1', help='CARLA sunucu adresi')
    ap.add_argument('--port', type=int, default=2000, help='CARLA RPC portu')
    ap.add_argument('--timeout', type=float, default=20.0, help='Baglanti zaman asimi (sn)')
    ap.add_argument('--map', default='gebze', help='Beklenen harita adi')
    ap.add_argument('--aralik', type=float, default=1.0, help='Waypoint ornekleme araligi (m)')
    ap.add_argument('--xodr', default=VARSAYILAN_XODR, help='OpenDRIVE (.xodr) dosya yolu')
    ap.add_argument('--cikti', default=VARSAYILAN_CIKTI, help='Cikti JSON dosya yolu')
    ap.add_argument('--max-mb', type=float, default=10.0, help='Boyut uyari esigi (MB)')
    args = ap.parse_args()
    graf_aktar(args)


if __name__ == '__main__':
    main()

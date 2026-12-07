#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Yol grafi ve park_giris noktasindan 3 paralel park yeri (ENU JSON) uretir.

Kullanim:
  python3 mergen_ws/src/mergen_planlama/araclar/park_alani_uret.py

Varsayilan olarak gebze_yol_grafi.json icindeki serit yonu ve lane_width
kullanilarak park yerleri surus seridinin DISINDA (yer sol kenari =
serit sag kenari + 0.2 m) ve yalniz gercek graf dugumleri boyunca (teget
uzatma olmadan) uretilir. park_giris ilerisindeki gercek yol yetmezse,
park_giris oncesindeki rota disinda, park_giris civarindaki en uzun duz
kisim secilir.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

_ARACLAR_DIR = os.path.dirname(os.path.realpath(__file__))
_PKG_DIR = os.path.dirname(_ARACLAR_DIR)
_REPO_KOK = os.path.dirname(os.path.dirname(os.path.dirname(_PKG_DIR)))
if _PKG_DIR not in sys.path:
    sys.path.insert(0, _PKG_DIR)

from mergen_planlama.duz_planlayici import geojson_oku  # noqa: E402
from mergen_planlama.geo_donusum import ll_to_xy  # noqa: E402
from mergen_planlama.graf_planlayici import GrafPlanlayici, YolBulunamadiHatasi, yaw_fark  # noqa: E402
from mergen_planlama.yerel_kaydirma import _kutu_koseleri, _obb_carpisiyor_mu  # noqa: E402


VARSAYILAN_GRAF = os.path.join(_PKG_DIR, 'haritalar', 'gebze_yol_grafi.json')
VARSAYILAN_GEOJSON = os.path.join(
    _REPO_KOK, 'carla', 'ros2_ws', 'src', 'demetal_lane', 'rotalar', 'ucuncutur.geojson'
)
VARSAYILAN_CIKTI = os.path.join(_PKG_DIR, 'haritalar', 'gebze_park_alani.json')


def _dikdortgen_koseleri(cx: float, cy: float, yaw_rad: float, uzunluk_m: float, genislik_m: float):
    """On-sol, on-sag, arka-sag, arka-sol sirasiyla 4 kose (ENU) dondurur."""
    hx = 0.5 * float(uzunluk_m)
    hy = 0.5 * float(genislik_m)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return [
        [round(cx + c * dx - s * dy, 4), round(cy + s * dx + c * dy, 4)]
        for dx, dy in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))
    ]


def _graf_serit_kutulari(graf: GrafPlanlayici):
    """Yol grafindaki tum gercek surus seridi kenarlari icin 2B OBB listesi dondurur."""
    kutular = []
    for u in range(len(graf.dugumler)):
        lw = float(graf.dugumler[u].get('lane_width', 3.0))
        ux, uy = float(graf.xy[u, 0]), float(graf.xy[u, 1])
        for v, _w, atl in graf.adj[u]:
            if atl:
                continue
            vx, vy = float(graf.xy[v, 0]), float(graf.xy[v, 1])
            dx, dy = vx - ux, vy - uy
            seg_len = math.hypot(dx, dy)
            yaw = math.atan2(dy, dx) if seg_len > 1e-6 else math.radians(float(graf.yaw_deg[u]))
            kutular.append(_kutu_koseleri(0.5 * (ux + vx), 0.5 * (uy + vy), yaw, max(0.5, seg_len), lw))
    return kutular


def _ileri_serit_cizgisi_cikar(
    graf: GrafPlanlayici,
    bas_idx: int,
    max_uzunluk_m=None,
    max_adim_yaw_deg: float = 20.0,
    max_ref_yaw_deg: float = 25.0,
):
    """bas_idx dugumunden baslayarak YALNIZ gercek graf kenarlari boyunca serit cizgisi cikarir.

    Teget uzatma yapmaz.
    Donus: ([(x, y, yaw_rad, lane_width, idx), ...], toplam_uzunluk_m)
    """
    yol_idx = [bas_idx]
    gorulen = {bas_idx}
    cur = bas_idx
    ref_yaw = float(graf.yaw_deg[bas_idx])
    toplam = 0.0

    while max_uzunluk_m is None or toplam < float(max_uzunluk_m):
        cur_yaw = float(graf.yaw_deg[cur])
        adaylar = []
        for (v, _w, atl) in graf.adj[cur]:
            if atl or v in gorulen:
                continue
            seg_len = float(math.hypot(graf.xy[v, 0] - graf.xy[cur, 0], graf.xy[v, 1] - graf.xy[cur, 1]))
            if seg_len < 1e-4:
                continue
            dy_ref = yaw_fark(ref_yaw, graf.yaw_deg[v])
            dy_cur = yaw_fark(cur_yaw, graf.yaw_deg[v])
            if dy_cur < max_adim_yaw_deg and dy_ref < max_ref_yaw_deg:
                adaylar.append((v, seg_len, dy_ref, dy_cur))
        if not adaylar:
            break
        v, seg_len, _, _ = min(adaylar, key=lambda item: (item[2], item[3], item[1]))
        yol_idx.append(v)
        gorulen.add(v)
        toplam += seg_len
        cur = v

    noktalar = [
        (
            float(graf.xy[idx, 0]),
            float(graf.xy[idx, 1]),
            math.radians(float(graf.yaw_deg[idx])),
            float(graf.dugumler[idx].get('lane_width', 3.0)),
            int(idx),
        )
        for idx in yol_idx
    ]
    return noktalar, toplam


def _cizgi_ornekle(noktalar, s_hedef: float):
    """[(x, y, yaw_rad, lw, idx), ...] cizgisini yay uzunlugu s_hedef'te ornekler."""
    s = 0.0
    for a, b in zip(noktalar[:-1], noktalar[1:]):
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        if s + ds >= s_hedef or ds <= 1e-9:
            t = max(0.0, min(1.0, (s_hedef - s) / max(1e-9, ds)))
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if ds > 1e-6 else a[2]
            lw = a[3] + t * (b[3] - a[3])
            idx = a[4] if t < 0.5 else b[4]
            return x, y, yaw, lw, idx
        s += ds
    return noktalar[-1]


def _onceki_rota_dugumleri(graf: GrafPlanlayici, hedefler, park_giris_idx: int):
    """park_giris oncesindeki rota uzerindeki graf dugumlerini dondurur."""
    haric = set()
    rota_noktalari = []
    for h in hedefler:
        hx, hy = ll_to_xy(h['lat'], h['lon'], graf.proj_params)
        rota_noktalari.append((h['ad'], hx, hy, h.get('yaw_enu_deg')))
        if h['ad'].strip().lower() == 'park_giris':
            break
    if len(rota_noktalari) >= 2:
        for (ad0, x0, y0, yw0), (_ad1, x1, y1, yw1) in zip(rota_noktalari[:-1], rota_noktalari[1:]):
            try:
                u0 = graf.oturt(x0, y0, yaw_deg=yw0)
                parca, _ = graf._bacak(u0, x1, y1, yw1)
                for n_idx in parca:
                    if n_idx != park_giris_idx:
                        haric.add(int(n_idx))
            except YolBulunamadiHatasi:
                continue
    return haric


def _yerler_olustur_ve_dogrula(
    cizgi,
    s_baslangic: float,
    yer_sayisi: int,
    yer_genislik_m: float,
    yer_uzunluk_m: float,
    ara_bosluk_m: float,
    sag_kenar_bosluk_m: float,
    serit_kutulari,
    graf: GrafPlanlayici,
    levhalar,
):
    """Verilen cizgi ve s_baslangic icin yerleri olusturur; serit kesismesi varsa None doner."""
    yerler = []
    for k in range(yer_sayisi):
        s_bas = s_baslangic + k * (yer_uzunluk_m + ara_bosluk_m)
        s_orta = s_bas + 0.5 * yer_uzunluk_m
        mx, my, yaw_rad, lane_width, yol_dugum_id = _cizgi_ornekle(cizgi, s_orta)

        yer_sol_ofset = 0.5 * lane_width + sag_kenar_bosluk_m
        d_sag = yer_sol_ofset + 0.5 * yer_genislik_m
        cx = mx + d_sag * math.sin(yaw_rad)
        cy = my - d_sag * math.cos(yaw_rad)

        yer_kutu = _kutu_koseleri(cx, cy, yaw_rad, yer_uzunluk_m, yer_genislik_m)
        for sk in serit_kutulari:
            if _obb_carpisiyor_mu(yer_kutu, sk):
                return None

        koseler = _dikdortgen_koseleri(cx, cy, yaw_rad, yer_uzunluk_m, yer_genislik_m)
        kose_mesafeleri = [
            round(float(np.min(np.hypot(graf.xy[:, 0] - kx, graf.xy[:, 1] - ky))), 3)
            for kx, ky in koseler
        ]
        yaw_deg = ((math.degrees(yaw_rad) + 180.0) % 360.0) - 180.0

        yerler.append({
            'id': k + 1,
            'ad': 'park_%d' % (k + 1),
            'tip': 'paralel',
            'levha': levhalar[k],
            'merkez': {'x': round(cx, 4), 'y': round(cy, 4)},
            'yaw_deg': round(yaw_deg, 2),
            'yaw_rad': round(yaw_rad, 6),
            'genislik_m': float(yer_genislik_m),
            'uzunluk_m': float(yer_uzunluk_m),
            'koseler': koseler,
            'kose_yol_mesafeleri_m': kose_mesafeleri,
            'yol_merkez': {'x': round(mx, 4), 'y': round(my, 4)},
            'yol_yaw_deg': round(yaw_deg, 2),
            'yol_dugum_id': int(yol_dugum_id),
            'serit_genisligi_m': round(lane_width, 2),
            'yer_sol_ofset_m': round(yer_sol_ofset, 3),
            'sag_ofset_m': round(d_sag, 3),
        })
    return yerler


def park_alani_olustur(
    graf_yolu: str = VARSAYILAN_GRAF,
    geojson_yolu: str = VARSAYILAN_GEOJSON,
    yer_sayisi: int = 3,
    yer_genislik_m: float = 2.4,
    yer_uzunluk_m: float = 3.6,  # arac 2.08 m; ileri girisli paralel park icin yeterli, park_giris ilerisi ~16 m
    ara_bosluk_m: float = 0.5,
    baslangic_ofset_m: float = 3.0,
    sag_kenar_bosluk_m: float = 0.2,
):
    """Yol grafindan serit disinda, gercek yol boyunca paralel park yerleri (ENU) uretir."""
    graf = GrafPlanlayici.dosyadan(graf_yolu)
    _datum_gj, hedefler = geojson_oku(geojson_yolu)

    park_giris = None
    for h in hedefler:
        if h['ad'].strip().lower() == 'park_giris':
            park_giris = h
            break
    if park_giris is None:
        raise ValueError('GEOJSON icinde park_giris noktasi bulunamadi: %r' % geojson_yolu)

    pg_x, pg_y = ll_to_xy(park_giris['lat'], park_giris['lon'], graf.proj_params)
    pg_yaw_deg = park_giris.get('yaw_enu_deg')
    bas_idx = graf.oturt(pg_x, pg_y, yaw_deg=pg_yaw_deg)

    giris_yol_x = float(graf.xy[bas_idx, 0])
    giris_yol_y = float(graf.xy[bas_idx, 1])

    levhalar = ['park'] * yer_sayisi
    if yer_sayisi >= 2:
        levhalar[1] = 'park_yasak'  # 2. yer park_yasak (secim testi icin)

    gerekli_uzunluk = (
        baslangic_ofset_m
        + yer_sayisi * yer_uzunluk_m
        + max(0, yer_sayisi - 1) * ara_bosluk_m
    )
    serit_kutulari = _graf_serit_kutulari(graf)

    # 1) Once park_giris ilerisinde gercek graf yolu yetiyor ve seritle kesismiyor mu bak
    cizgi_pg, len_pg = _ileri_serit_cizgisi_cikar(
        graf, bas_idx, max_uzunluk_m=gerekli_uzunluk + 1.0,
        max_adim_yaw_deg=15.0, max_ref_yaw_deg=20.0,
    )
    yerler = None
    yerlesim_bilgi = None
    if len_pg >= gerekli_uzunluk:
        yerler = _yerler_olustur_ve_dogrula(
            cizgi_pg, baslangic_ofset_m, yer_sayisi,
            yer_genislik_m, yer_uzunluk_m, ara_bosluk_m, sag_kenar_bosluk_m,
            serit_kutulari, graf, levhalar,
        )
        if yerler is not None:
            yerlesim_bilgi = {
                'kaynak': 'park_giris_ilerisi',
                'baslangic_dugum_id': int(cizgi_pg[0][4]),
                'bitis_dugum_id': int(cizgi_pg[-1][4]),
                'duz_uzunluk_m': round(len_pg, 2),
                'teget_uzatma': False,
            }

    # 2) park_giris ilerisi yetmiyorsa, park_giris oncesi rota haricinde park_giris civarindaki en uzun duz kisim
    if yerler is None:
        haric = _onceki_rota_dugumleri(graf, hedefler, bas_idx)
        en_iyi_aday = None
        for u in range(len(graf.dugumler)):
            # Zincir baslangic dugumlerini sec (onceki dugumu ayni dogrultuda olan ic dugumleri ele)
            cizgi, toplam_len = _ileri_serit_cizgisi_cikar(
                graf, u, max_uzunluk_m=None, max_adim_yaw_deg=10.0, max_ref_yaw_deg=15.0
            )
            if toplam_len < gerekli_uzunluk:
                continue
            d_pg = min(math.hypot(pt[0] - pg_x, pt[1] - pg_y) for pt in cizgi)
            if d_pg > 40.0:
                continue

            yerler_aday = _yerler_olustur_ve_dogrula(
                cizgi, baslangic_ofset_m, yer_sayisi,
                yer_genislik_m, yer_uzunluk_m, ara_bosluk_m, sag_kenar_bosluk_m,
                serit_kutulari, graf, levhalar,
            )
            if yerler_aday is None:
                continue

            # Rota oncesi dugumlerle ortusme sayisi
            kaplanan_dugumler = set()
            for y in yerler_aday:
                ym = y['yol_merkez']
                d_yol = np.hypot(graf.xy[:, 0] - ym['x'], graf.xy[:, 1] - ym['y'])
                for idx_y in np.where(d_yol <= 3.5)[0]:
                    kaplanan_dugumler.add(int(idx_y))
            rota_ortusme = len(kaplanan_dugumler & haric)

            # Oncelik: rota oncesi dugumlerle en az ortusme, en yakin civar, en uzun duz hat
            skor = (
                rota_ortusme > 0,
                rota_ortusme,
                round(d_pg, 1),
                -round(toplam_len, 2),
            )
            if en_iyi_aday is None or skor < en_iyi_aday[0]:
                en_iyi_aday = (
                    skor,
                    yerler_aday,
                    {
                        'kaynak': 'park_giris_civari_en_uzun_duz',
                        'baslangic_dugum_id': int(cizgi[0][4]),
                        'bitis_dugum_id': int(cizgi[-1][4]),
                        'duz_uzunluk_m': round(toplam_len, 2),
                        'park_giris_uzaklik_m': round(d_pg, 2),
                        'teget_uzatma': False,
                        'aciklama': (
                            'park_giris ilerisindeki gercek graf yolu (%.1f m) yetersiz; '
                            'park_giris civarinda %.1f m uzunlugundaki en uzun duz serit secildi'
                            % (len_pg, toplam_len)
                        ),
                    },
                )

        if en_iyi_aday is None:
            raise RuntimeError('Graf uzerinde serit disi ve kesismesiz park alani bulunamadi')
        yerler = en_iyi_aday[1]
        yerlesim_bilgi = en_iyi_aday[2]

    return {
        'surum': 2,
        'harita': 'gebze',
        'cerceve': 'enu',
        'georeference': graf.georeference,
        'datum': {
            'lat': float(graf.proj_params['lat0']),
            'lon': float(graf.proj_params['lon0']),
        },
        'park_giris': {
            'geojson_x': round(pg_x, 4),
            'geojson_y': round(pg_y, 4),
            'yol_x': round(giris_yol_x, 4),
            'yol_y': round(giris_yol_y, 4),
            'graf_dugum_id': int(bas_idx),
        },
        'yerlesim': yerlesim_bilgi,
        'yerler': yerler,
    }


def main():
    ap = argparse.ArgumentParser(description='Gebze ENU park alani JSON dosyasi uretir')
    ap.add_argument('--graf', default=VARSAYILAN_GRAF, help='Yol grafi JSON yolu')
    ap.add_argument('--geojson', default=VARSAYILAN_GEOJSON, help='park_giris iceren GEOJSON yolu')
    ap.add_argument('--cikti', default=VARSAYILAN_CIKTI, help='Cikti park alani JSON yolu')
    args = ap.parse_args()

    veri = park_alani_olustur(graf_yolu=args.graf, geojson_yolu=args.geojson)
    os.makedirs(os.path.dirname(os.path.abspath(args.cikti)), exist_ok=True)
    with open(args.cikti, 'w', encoding='utf-8') as f:
        json.dump(veri, f, ensure_ascii=False, indent=2)

    print(
        '[park_alani_uret] %d park yeri yazildi (%s) -> %s'
        % (len(veri['yerler']), veri['yerlesim']['kaynak'], args.cikti)
    )
    for y in veri['yerler']:
        print(
            '  #%d (%s): merkez=(%.4f, %.4f) yaw=%.2f deg, %.1fx%.1f m, levha=%s, kose_yol=%s'
            % (
                y['id'],
                y['ad'],
                y['merkez']['x'],
                y['merkez']['y'],
                y['yaw_deg'],
                y['genislik_m'],
                y['uzunluk_m'],
                y['levha'],
                y['kose_yol_mesafeleri_m'],
            )
        )


if __name__ == '__main__':
    main()

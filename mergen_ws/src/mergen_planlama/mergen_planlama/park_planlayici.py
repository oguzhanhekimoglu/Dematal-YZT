# -*- coding: utf-8 -*-
"""Ileri girisli paralel park yolu planlayicisi (ROS'tan bagimsiz).

Secilen park yerine mevcut arac konumundan smoothstep yanal kaydirma + hizalanma
ile yumusak yol uretir, yerel planlayicinin 2B ayak izi SAT kontroluyle
engellere karsi carpisma denetimi yapar ve egriligi <= 1/R_min sinirinda tutar.
"""
import json
import math

import numpy as np

from .geo_donusum import ll_to_xy, xy_to_ll
from .graf_planlayici import YolBulunamadiHatasi
from .yerel_kaydirma import (
    _kutu_koseleri,
    _noktayi_yola_izdus,
    _obb_carpisiyor_mu,
    _yol_yay_ve_yon,
    kaydirma_profili_degeri,
)


def _aci_sar(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def park_alani_yukle(dosya_yolu: str) -> dict:
    """Park alani JSON dosyasini yukler ve temel alanlari dogrular."""
    with open(dosya_yolu, encoding='utf-8') as f:
        veri = json.load(f)
    if not isinstance(veri, dict) or not veri.get('yerler'):
        raise ValueError('Gecersiz park alani JSON: yerler listesi bos/yok')
    return veri


def park_alani_map_donustur(veri_enu: dict, map_donusum) -> dict:
    """ENU park alani JSON yapisini MapDonusumu ile 'map' cercevesine donusturur."""
    yerler_map = []
    for y in veri_enu.get('yerler') or []:
        mx, my = map_donusum.enu_to_map(y['merkez']['x'], y['merkez']['y'])
        myaw_rad = map_donusum.yaw_enu_to_map(float(y['yaw_rad']))
        myaw_deg = math.degrees(myaw_rad)

        koseler_map = []
        for kx, ky in y.get('koseler') or []:
            mkx, mky = map_donusum.enu_to_map(kx, ky)
            koseler_map.append([round(mkx, 4), round(mky, 4)])

        ym = y.get('yol_merkez') or y['merkez']
        ymx, ymy = map_donusum.enu_to_map(ym['x'], ym['y'])
        yyaw_rad = map_donusum.yaw_enu_to_map(math.radians(float(y.get('yol_yaw_deg', y['yaw_deg']))))

        kopya = dict(y)
        kopya['merkez'] = {'x': round(mx, 4), 'y': round(my, 4)}
        kopya['yaw_rad'] = round(myaw_rad, 6)
        kopya['yaw_deg'] = round(((myaw_deg + 180.0) % 360.0) - 180.0, 2)
        kopya['koseler'] = koseler_map
        kopya['yol_merkez'] = {'x': round(ymx, 4), 'y': round(ymy, 4)}
        kopya['yol_yaw_deg'] = round(((math.degrees(yyaw_rad) + 180.0) % 360.0) - 180.0, 2)
        yerler_map.append(kopya)

    return {
        'surum': veri_enu.get('surum', 1),
        'harita': veri_enu.get('harita', 'gebze'),
        'cerceve': 'map',
        'yerler': yerler_map,
    }


def park_hedef_pozu(yer: dict, on_uc_m: float = 1.80, on_kenar_pay_m: float = 0.40):
    """Arka aks yerin icinde, on uc on kenara 0.4 m pay kalacak hedef (x, y, yaw_rad)."""
    cx = float(yer['merkez']['x'])
    cy = float(yer['merkez']['y'])
    yaw = float(yer['yaw_rad']) if 'yaw_rad' in yer else math.radians(float(yer['yaw_deg']))
    uzunluk = float(yer.get('uzunluk_m', 6.5))

    s_hedef = 0.5 * uzunluk - float(on_kenar_pay_m) - float(on_uc_m)
    s_hedef = max(-0.5 * uzunluk + 0.1, min(0.5 * uzunluk - 0.4, s_hedef))
    hx = cx + s_hedef * math.cos(yaw)
    hy = cy + s_hedef * math.sin(yaw)
    return hx, hy, _aci_sar(yaw)


def yol_egrilik_hesapla(xy: np.ndarray) -> np.ndarray:
    """Nx2 yol noktalari icin noktasal |egrilik| [1/m] dizisi dondurur."""
    n = len(xy)
    if n < 3:
        return np.zeros(n, dtype=float)
    d = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    yon = np.unwrap(np.arctan2(np.diff(xy[:, 1]), np.diff(xy[:, 0])))
    k = np.zeros(n, dtype=float)
    for i in range(1, n - 1):
        ds = 0.5 * (d[i - 1] + d[i])
        if ds > 1e-4:
            k[i] = abs(yon[i] - yon[i - 1]) / ds
    return k


def ayak_izi_carpisma_var_mi(
    xy: np.ndarray,
    yaw: np.ndarray,
    engeller,
    arac_uzunluk_m: float = 2.08,
    arac_genislik_m: float = 1.22,
    on_uc_m: float = 1.80,
    bitis_indeks: int = None,
    baslangic_indeks: int = 0,
    yan_pay_m: float = 0.0,
) -> bool:
    """Yol boyunca <= 0.35 m adimla 2B arac ayak izini engellere karsi SAT ile denetler."""
    if len(xy) < 2 or not engeller:
        return False
    engel_kutulari = [
        _kutu_koseleri(
            float(e['x']),
            float(e['y']),
            float(e.get('yaw', 0.0)),
            max(0.2, float(e.get('sx', 0.8))),
            max(0.2, float(e.get('sy', 0.8))),
        )
        for e in engeller
    ]
    bas_i = max(0, min(len(xy) - 2, int(baslangic_indeks)))
    son_i = len(xy) - 1 if bitis_indeks is None else max(bas_i, min(len(xy) - 1, int(bitis_indeks)))
    arka_cikinti = max(0.28, float(arac_uzunluk_m) - float(on_uc_m))
    merkez_ileri = 0.5 * (float(on_uc_m) - arka_cikinti)
    etkin_genislik = float(arac_genislik_m) + 2.0 * max(0.0, float(yan_pay_m))

    for i in range(bas_i, son_i):
        seg = xy[i + 1] - xy[i]
        seg_len = float(math.hypot(seg[0], seg[1]))
        adim = max(1, int(math.ceil(seg_len / 0.35)))
        syaw = float(yaw[i])
        c, s = math.cos(syaw), math.sin(syaw)
        for step in range(adim + 1):
            t = step / float(adim)
            px = float(xy[i, 0] + t * seg[0])
            py = float(xy[i, 1] + t * seg[1])
            mx = px + merkez_ileri * c
            my = py + merkez_ileri * s
            kutu = _kutu_koseleri(mx, my, syaw, arac_uzunluk_m, etkin_genislik)
            for ek in engel_kutulari:
                if _obb_carpisiyor_mu(kutu, ek):
                    return True
    return False


def _cift_yay_s_egri_uv(u0: float, v0: float, u1: float, v1: float, r_min: float, aralik_m: float):
    """Sinirli egrilikli (<= 1/R_min) C1 cift dairesel yay S-egrisi uretir."""
    dv = v1 - v0
    adv = abs(dv)
    if adv < 0.05 or u1 <= u0 + 0.4:
        return None
    R = max(float(r_min) / 0.92, 0.52 * adv + 0.1)
    cos_th = max(-0.99, min(0.99, 1.0 - adv / (2.0 * R)))
    th = math.acos(cos_th)
    l_arc = 2.0 * R * math.sin(th)
    if l_arc > (u1 - u0) + 1e-4:
        return None
    n_arc = max(6, int(math.ceil((R * th) / max(0.1, aralik_m))))
    sgn = 1.0 if dv >= 0.0 else -1.0
    a1 = np.linspace(0.0, th, n_arc)
    u_a1 = u0 + R * np.sin(a1)
    v_a1 = v0 + sgn * R * (1.0 - np.cos(a1))
    a2 = np.linspace(th, 0.0, n_arc)[1:]
    u_a2 = (u0 + l_arc) - R * np.sin(a2)
    v_a2 = v1 - sgn * R * (1.0 - np.cos(a2))
    us = np.concatenate([u_a1, u_a2])
    vs = np.concatenate([v_a1, v_a2])
    if u1 > u0 + l_arc + 0.05:
        n_d = max(1, int(math.ceil((u1 - (u0 + l_arc)) / max(0.1, aralik_m))))
        us_d = np.linspace(u0 + l_arc, u1, n_d + 1)[1:]
        us = np.concatenate([us, us_d])
        vs = np.concatenate([vs, np.full_like(us_d, v1)])
    return np.column_stack([us, vs])


def _hermite_uv(u0: float, v0: float, m0: float, u1: float, v1: float, m1: float, adim_m: float):
    du = max(0.2, u1 - u0)
    n = max(4, int(math.ceil(math.hypot(du, v1 - v0) / max(0.1, adim_m))))
    ts = np.linspace(0.0, 1.0, n)
    us = u0 + ts * du
    h00 = 2.0 * ts ** 3 - 3.0 * ts ** 2 + 1.0
    h10 = ts ** 3 - 2.0 * ts ** 2 + ts
    h01 = -2.0 * ts ** 3 + 3.0 * ts ** 2
    h11 = ts ** 3 - ts ** 2
    vs = h00 * v0 + h10 * (du * m0) + h01 * v1 + h11 * (du * m1)
    return np.column_stack([us, vs])


def _smoothstep_uv(u0: float, v0: float, u1: float, v1: float, adim_m: float):
    du = max(0.2, u1 - u0)
    n = max(4, int(math.ceil(math.hypot(du, v1 - v0) / max(0.1, adim_m))))
    ts = np.linspace(0.0, 1.0, n)
    us = u0 + ts * du
    w = 3.0 * ts ** 2 - 2.0 * ts ** 3
    vs = v0 + (v1 - v0) * w
    return np.column_stack([us, vs])


def _yeniden_ornekle(xy: np.ndarray, aralik_m: float = 0.4) -> np.ndarray:
    """Yolu esit yay uzunlugu adimiyla yeniden ornekler (kose/yogulma sicramalarini onler)."""
    if len(xy) < 2:
        return xy.copy()
    d = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(d)])
    toplam = float(s[-1])
    if toplam < 1e-4:
        return xy.copy()
    n = max(2, int(math.ceil(toplam / max(0.05, aralik_m))) + 1)
    s_yeni = np.linspace(0.0, toplam, n)
    return np.column_stack([
        np.interp(s_yeni, s, xy[:, 0]),
        np.interp(s_yeni, s, xy[:, 1]),
    ])


def _graf_yaklasim_hatti_cikar(baslangic_xy_yaw, yer: dict, graf, map_donusum, aralik_m: float):
    """Graftan arac konumundan hedef yerin onundeki yol_merkez'e serit merkezini uretir."""
    if graf is None or not isinstance(yer, dict):
        return None
    ym = yer.get('yol_merkez')
    if not isinstance(ym, dict) or 'x' not in ym or 'y' not in ym:
        return None

    x0, y0, yaw0 = float(baslangic_xy_yaw[0]), float(baslangic_xy_yaw[1]), float(baslangic_xy_yaw[2])
    ymx, ymy = float(ym['x']), float(ym['y'])
    yyaw_rad = math.radians(float(yer.get('yol_yaw_deg', yer.get('yaw_deg', math.degrees(yaw0)))))
    proj = graf.proj_params

    if map_donusum is not None:
        lat0, lon0 = map_donusum.map_to_ll(x0, y0)
        bx_g, by_g = ll_to_xy(lat0, lon0, proj)
        byaw_g = math.degrees(map_donusum.yaw_map_to_enu(yaw0))
        ym_lat, ym_lon = map_donusum.map_to_ll(ymx, ymy)
        yx_g, yy_g = ll_to_xy(ym_lat, ym_lon, proj)
        yyaw_g = math.degrees(map_donusum.yaw_map_to_enu(yyaw_rad))
    else:
        bx_g, by_g, byaw_g = x0, y0, math.degrees(yaw0)
        yx_g, yy_g, yyaw_g = ymx, ymy, math.degrees(yyaw_rad)

    try:
        xy_g, _yaw_g, _ = graf.rota(
            [('arac', bx_g, by_g, byaw_g), ('hedef_yol', yx_g, yy_g, yyaw_g)],
            uzatma_m=8.0,
            aralik_m=aralik_m,
        )
    except (YolBulunamadiHatasi, ValueError):
        return None

    if len(xy_g) < 2:
        return None
    if map_donusum is not None:
        pts = []
        for gx, gy in xy_g:
            lat, lon = xy_to_ll(float(gx), float(gy), proj)
            pts.append(map_donusum.ll_to_map(lat, lon))
        xy_serit = np.asarray(pts, dtype=float)
    else:
        xy_serit = np.asarray(xy_g, dtype=float)

    d_duz = max(1.0, math.hypot(ymx - x0, ymy - y0))
    s_serit, _ = _yol_yay_ve_yon(xy_serit)
    if float(s_serit[-1]) > max(20.0, 2.5 * d_duz + 12.0):
        return None
    return xy_serit


def _uzatma_ve_sonuc(xy_temel: np.ndarray, hyaw: float, uzatma_m: float, aralik_m: float):
    """Temel yola Pure Pursuit duz kuyruk uzatmasi ekler."""
    hedef_indeks = len(xy_temel) - 1
    if float(uzatma_m) > 0.05:
        n_ek = max(1, int(math.ceil(float(uzatma_m) / max(0.1, aralik_m))))
        ek = np.array([
            [
                float(xy_temel[-1, 0]) + (float(uzatma_m) * k / float(n_ek)) * math.cos(hyaw),
                float(xy_temel[-1, 1]) + (float(uzatma_m) * k / float(n_ek)) * math.sin(hyaw),
            ]
            for k in range(1, n_ek + 1)
        ], dtype=float)
        xy_tam = np.vstack([xy_temel, ek])
    else:
        xy_tam = xy_temel
    _, yaw_arr = _yol_yay_ve_yon(xy_tam)
    return xy_tam, yaw_arr, hedef_indeks


def park_yol_olustur(
    baslangic_xy_yaw,
    yer: dict,
    on_uc_m: float = 1.80,
    uzunluk_m: float = 2.08,
    genislik_m: float = 1.22,
    dingil_m: float = 1.50,
    max_steer_deg: float = 25.0,
    engeller=None,
    aralik_m: float = 0.4,
    uzatma_m: float = 1.0,
    graf=None,
    map_donusum=None,
    yan_pay_m: float = 0.30,
) -> dict:
    """Serit merkezinden yaklasimli, hedef yerin onunde saga girisli, carpisma kontrollu yol uretir."""
    x0, y0, yaw0 = float(baslangic_xy_yaw[0]), float(baslangic_xy_yaw[1]), float(baslangic_xy_yaw[2])
    cx = float(yer['merkez']['x'])
    cy = float(yer['merkez']['y'])
    byaw = float(yer['yaw_rad']) if 'yaw_rad' in yer else math.radians(float(yer['yaw_deg']))
    hx, hy, hyaw = park_hedef_pozu(yer, on_uc_m=on_uc_m)

    c, s = math.cos(byaw), math.sin(byaw)

    def dunyaya(uv_arr: np.ndarray) -> np.ndarray:
        return np.column_stack([
            cx + uv_arr[:, 0] * c - uv_arr[:, 1] * s,
            cy + uv_arr[:, 0] * s + uv_arr[:, 1] * c,
        ])

    dx0, dy0 = x0 - cx, y0 - cy
    u0 = dx0 * c + dy0 * s
    v0 = -dx0 * s + dy0 * c
    dyaw0 = _aci_sar(yaw0 - byaw)
    m0 = math.tan(max(-math.radians(35.0), min(math.radians(35.0), dyaw0)))

    u_hedef = (hx - cx) * c + (hy - cy) * s
    r_min = float(dingil_m) / max(1e-4, math.tan(math.radians(float(max_steer_deg))))
    k_limit = 0.95 / r_min
    v_serit_vars = float(yer.get('sag_ofset_m', 2.9))

    kalan_u = u_hedef - u0
    aday_xyler = []

    if kalan_u < 0.8:
        aday_xyler.append(_yeniden_ornekle(dunyaya(np.array([[u0, v0], [u_hedef, 0.0]], dtype=float)), aralik_m))
    else:
        l_hizalanma = min(1.5, max(0.4, 0.20 * kalan_u)) if kalan_u >= 2.5 else 0.0
        u_hiz_bas = u_hedef - l_hizalanma

        # 1) Graftan serit merkezi yaklasim adaylari (mevcut ise once bunlari dene)
        serit_xy = _graf_yaklasim_hatti_cikar(baslangic_xy_yaw, yer, graf, map_donusum, aralik_m)
        if serit_xy is not None and kalan_u >= 2.5:
            s_serit, yaw_serit = _yol_yay_ve_yon(serit_xy)
            s_hx, _, _, _, _ = _noktayi_yola_izdus(serit_xy, s_serit, hx, hy)
            l_gecis_sm = math.sqrt(6.0 * max(0.2, abs(v_serit_vars)) / max(1e-4, k_limit))
            R_c = max(float(r_min) / 0.92, 0.52 * max(0.2, abs(v_serit_vars)) + 0.1)
            th_c = math.acos(max(-0.99, min(0.99, 1.0 - min(2.0 * R_c - 0.02, abs(v_serit_vars)) / (2.0 * R_c))))
            l_gecis_cift = 2.0 * R_c * math.sin(th_c)

            for gecis_turu, l_tahmin in (('cift_yay', l_gecis_cift), ('hermite', l_gecis_sm)):
                s_anchor = s_hx - l_hizalanma - l_tahmin
                if s_anchor < 0.8:
                    continue
                idx_b = max(1, min(len(serit_xy) - 1, int(np.searchsorted(s_serit, s_anchor))))
                bx, by = float(serit_xy[idx_b, 0]), float(serit_xy[idx_b, 1])
                byaw_seg = float(yaw_serit[min(idx_b, len(yaw_serit) - 1)])
                dbx, dby = bx - cx, by - cy
                u_b = dbx * c + dby * s
                v_b = -dbx * s + dby * c
                dyaw_b = _aci_sar(byaw_seg - byaw)
                m_b = math.tan(max(-math.radians(35.0), min(math.radians(35.0), dyaw_b)))
                if u_hiz_bas - u_b < 2.0 or v_b < 0.2:
                    continue

                seg_g = None
                if gecis_turu == 'cift_yay' and abs(dyaw_b) < math.radians(8.0):
                    seg_g = _cift_yay_s_egri_uv(u_b, v_b, u_hiz_bas, 0.0, r_min, aralik_m)
                if seg_g is None:
                    seg_g = _hermite_uv(u_b, v_b, m_b, u_hiz_bas, 0.0, 0.0, aralik_m)

                parcalar = [serit_xy[:idx_b + 1], dunyaya(seg_g)[1:]]
                if u_hedef > u_hiz_bas + 0.1:
                    n_d = max(1, int(math.ceil((u_hedef - u_hiz_bas) / aralik_m)))
                    us_d = np.linspace(u_hiz_bas, u_hedef, n_d + 1)[1:]
                    parcalar.append(dunyaya(np.column_stack([us_d, np.zeros_like(us_d)])))
                aday_xyler.append(_yeniden_ornekle(np.vstack(parcalar), aralik_m=aralik_m))

        # 2) Yerel cercevede serit merkezi + hedef yer onunde kompakt cift yay / smoothstep
        v_yaklasim = v0
        if kalan_u > 6.5 and v0 < v_serit_vars - 0.3:
            v_yaklasim = max(v0, v_serit_vars)

        dv_gecis = abs(v_yaklasim)
        R_c = max(float(r_min) / 0.92, 0.52 * max(0.2, dv_gecis) + 0.1)
        th_c = math.acos(max(-0.99, min(0.99, 1.0 - min(2.0 * R_c - 0.02, dv_gecis) / (2.0 * R_c))))
        l_cift = 2.0 * R_c * math.sin(th_c)

        if dv_gecis >= 0.3 and kalan_u > l_cift + l_hizalanma + 0.5:
            u_gecis_bas = u_hedef - l_hizalanma - l_cift
            parcalar = []
            if u_gecis_bas > u0 + 0.3:
                parcalar.append(_hermite_uv(u0, v0, m0, u_gecis_bas, v_yaklasim, 0.0, aralik_m))
                seg_cift = _cift_yay_s_egri_uv(u_gecis_bas, v_yaklasim, u_hiz_bas, 0.0, r_min, aralik_m)
                if seg_cift is not None:
                    parcalar.append(seg_cift[1:])
            else:
                seg_cift = _cift_yay_s_egri_uv(u0, v0, u_hiz_bas, 0.0, r_min, aralik_m)
                if seg_cift is not None:
                    parcalar.append(seg_cift)
            if parcalar:
                if u_hedef > u_hiz_bas + 0.1:
                    n_d = max(1, int(math.ceil((u_hedef - u_hiz_bas) / aralik_m)))
                    us_d = np.linspace(u_hiz_bas, u_hedef, n_d + 1)[1:]
                    parcalar.append(np.column_stack([us_d, np.zeros_like(us_d)]))
                aday_xyler.append(_yeniden_ornekle(dunyaya(np.vstack(parcalar)), aralik_m=aralik_m))

        l_min_smooth = math.sqrt(6.0 * max(0.2, dv_gecis) / max(1e-4, k_limit))
        l_gecis = min(max(l_min_smooth, 4.0), max(2.0, kalan_u - l_hizalanma))
        if kalan_u <= l_gecis + l_hizalanma + 0.5:
            u_hb = max(u0 + 0.5, u_hedef - l_hizalanma)
            seg_g = _hermite_uv(u0, v0, m0, u_hb, 0.0, 0.0, aralik_m)
            if u_hedef > u_hb + 0.1:
                n_d = max(1, int(math.ceil((u_hedef - u_hb) / aralik_m)))
                uv_sm = np.vstack([
                    seg_g,
                    np.column_stack([np.linspace(u_hb, u_hedef, n_d + 1)[1:], np.zeros(n_d)]),
                ])
            else:
                uv_sm = seg_g
        else:
            u_gecis_bas = u_hedef - l_hizalanma - l_gecis
            parcalar = []
            if u_gecis_bas > u0 + 0.3:
                parcalar.append(_hermite_uv(u0, v0, m0, u_gecis_bas, v_yaklasim, 0.0, aralik_m))
                parcalar.append(_smoothstep_uv(u_gecis_bas, v_yaklasim, u_hiz_bas, 0.0, aralik_m)[1:])
            else:
                parcalar.append(_smoothstep_uv(u0, v0, u_hiz_bas, 0.0, aralik_m))
            if u_hedef > u_hiz_bas + 0.1:
                n_d = max(1, int(math.ceil((u_hedef - u_hiz_bas) / aralik_m)))
                us_d = np.linspace(u_hiz_bas, u_hedef, n_d + 1)[1:]
                parcalar.append(np.column_stack([us_d, np.zeros_like(us_d)]))
            uv_sm = np.vstack(parcalar)
        aday_xyler.append(_yeniden_ornekle(dunyaya(uv_sm), aralik_m=aralik_m))

    engeller_list = list(engeller or [])
    en_iyi_xy = None
    en_iyi_yaw = None
    hedef_indeks = 0
    carpisma = True

    yedek_xy = None
    yedek_yaw = None
    yedek_hi = 0
    yedek_carpisma = True

    for aday_temel in aday_xyler:
        xy_tam, yaw_arr, hi = _uzatma_ve_sonuc(aday_temel, hyaw, uzatma_m, aralik_m)
        k_aday = float(np.max(yol_egrilik_hesapla(xy_tam[:hi + 1])))
        c_aday = ayak_izi_carpisma_var_mi(
            xy_tam, yaw_arr, engeller_list,
            arac_uzunluk_m=uzunluk_m, arac_genislik_m=genislik_m, on_uc_m=on_uc_m,
            bitis_indeks=hi, yan_pay_m=yan_pay_m,
        )
        if yedek_xy is None:
            yedek_xy, yedek_yaw, yedek_hi, yedek_carpisma = xy_tam, yaw_arr, hi, c_aday
        if k_aday <= (1.0 / r_min) + 1e-3:
            if en_iyi_xy is None:
                en_iyi_xy, en_iyi_yaw, hedef_indeks, carpisma = xy_tam, yaw_arr, hi, c_aday
            if not c_aday:
                en_iyi_xy, en_iyi_yaw, hedef_indeks, carpisma = xy_tam, yaw_arr, hi, False
                break

    if en_iyi_xy is None:
        en_iyi_xy, en_iyi_yaw, hedef_indeks, carpisma = yedek_xy, yedek_yaw, yedek_hi, yedek_carpisma

    s_arr, _ = _yol_yay_ve_yon(en_iyi_xy)
    if carpisma and engeller_list and len(en_iyi_xy) > 4:
        # Yoldaki (hedef yer oncesindeki) engelleri sola yumusak kaydirma profiliyle as
        s_hedef_yol = float(s_arr[hedef_indeks])
        yer_kutu = np.array(yer['koseler'], dtype=float) if yer.get('koseler') else None
        engel_sler = []
        for e in engeller_list:
            ex, ey = float(e['x']), float(e['y'])
            if yer_kutu is not None:
                ek = _kutu_koseleri(
                    ex, ey, float(e.get('yaw', 0.0)),
                    max(0.2, float(e.get('sx', 0.8))), max(0.2, float(e.get('sy', 0.8))),
                )
                if _obb_carpisiyor_mu(yer_kutu, ek):
                    continue
            elif math.hypot(ex - cx, ey - cy) < 0.5 * float(yer.get('uzunluk_m', 6.5)):
                continue
            d_e = np.hypot(en_iyi_xy[:hedef_indeks + 1, 0] - ex, en_iyi_xy[:hedef_indeks + 1, 1] - ey)
            idx_e = int(np.argmin(d_e))
            if float(d_e[idx_e]) < 3.5:
                sx_e = max(0.4, float(e.get('sx', 1.0)))
                engel_sler.append((float(s_arr[idx_e]) - 0.5 * sx_e, float(s_arr[idx_e]) + 0.5 * sx_e))

        if engel_sler:
            s0_e = min(a for a, _ in engel_sler)
            s1_e = max(b for _, b in engel_sler)
            s_tam_bit = min(s_hedef_yol - 2.0, s1_e + float(uzunluk_m) + 0.5)
            s_cikis_bit = min(s_hedef_yol - 0.5, s_tam_bit + 5.0)
            bulundu = False
            for min_rampa in (3.0, 4.0):
                s_tam_bas = max(min_rampa, s0_e - 0.5)
                s_giris_bas = max(0.0, s_tam_bas - 4.0)
                if s_cikis_bit <= s_tam_bas:
                    continue
                for d_sol in (0.4, 0.6, 0.8, 1.0, 1.2, 1.5, 1.8):
                    aday = en_iyi_xy.copy()
                    for i in range(len(aday)):
                        w = kaydirma_profili_degeri(
                            float(s_arr[i]), s_giris_bas, s_tam_bas, s_tam_bit, s_cikis_bit
                        )
                        if w > 0.0:
                            nx = -math.sin(float(en_iyi_yaw[i]))
                            ny = math.cos(float(en_iyi_yaw[i]))
                            aday[i, 0] += d_sol * w * nx
                            aday[i, 1] += d_sol * w * ny
                    aday_r = _yeniden_ornekle(aday, aralik_m=aralik_m)
                    _, aday_yaw = _yol_yay_ve_yon(aday_r)
                    hedef_i_r = int(np.argmin(np.hypot(aday_r[:, 0] - hx, aday_r[:, 1] - hy)))
                    k_aday = float(np.max(yol_egrilik_hesapla(aday_r[:hedef_i_r + 1])))
                    if k_aday <= (1.0 / r_min) + 1e-4 and not ayak_izi_carpisma_var_mi(
                        aday_r, aday_yaw, engeller_list,
                        arac_uzunluk_m=uzunluk_m, arac_genislik_m=genislik_m, on_uc_m=on_uc_m,
                        bitis_indeks=hedef_i_r, yan_pay_m=yan_pay_m,
                    ):
                        en_iyi_xy = aday_r
                        en_iyi_yaw = aday_yaw
                        hedef_indeks = hedef_i_r
                        carpisma = False
                        bulundu = True
                        break
                if bulundu:
                    break

    k_son = float(np.max(yol_egrilik_hesapla(en_iyi_xy[:hedef_indeks + 1])))
    return {
        'basarili': not carpisma,
        'xy': en_iyi_xy,
        'yaw': en_iyi_yaw,
        'hedef_xy': (hx, hy),
        'hedef_yaw': hyaw,
        'hedef_indeks': int(hedef_indeks),
        'max_egrilik': round(k_son, 4),
        'r_min': round(r_min, 3),
        'carpisma': bool(carpisma),
        'neden': 'carpisma_var' if carpisma else 'hazir',
    }

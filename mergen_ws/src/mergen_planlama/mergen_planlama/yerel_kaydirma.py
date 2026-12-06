# -*- coding: utf-8 -*-
"""Rota kaydirma tabanli yerel yol planlama geometrisi (ROS'tan bagimsiz).

Sabit engeller icin /plan (map cercevesi) boyunca s koordinatinda yumusak yanal
kaydirma uygular, 2D ayak izi dikdortgeni ile tum engellere karsi carpisma
kontrolu yapar, engelleri 2 s hafizada tutar ve > 0.5 m hareket histerezisi
ile yol titremesini onler.
"""
import math
import re

import numpy as np


_V_RE = re.compile(r'(?:^|[|;,\s])v=([-+]?\d+(?:\.\d+)?)', re.IGNORECASE)
_VX_VY_RE = re.compile(
    r'vx=([-+]?\d+(?:\.\d+)?)\s*[,;\s]\s*vy=([-+]?\d+(?:\.\d+)?)',
    re.IGNORECASE,
)


def engel_hiz_coz(det_id: str):
    """Detection3D.id icinden istege bagli hiz alanini ('v=...' veya 'vx=...,vy=...') cozer."""
    metin = str(det_id or '').strip()
    if not metin:
        return None
    m_v = _V_RE.search(metin)
    if m_v:
        try:
            val = float(m_v.group(1))
            return val if math.isfinite(val) else None
        except ValueError:
            return None
    m_xy = _VX_VY_RE.search(metin)
    if m_xy:
        try:
            vx = float(m_xy.group(1))
            vy = float(m_xy.group(2))
            val = math.hypot(vx, vy)
            return val if math.isfinite(val) else None
        except ValueError:
            return None
    return None


def statik_engel_mi(class_id: str, hiz_ms=None, hiz_esik_ms: float = 0.3) -> bool:
    """Statik engel siniflandirmasi: 'statik'/'bilinmeyen' veya |v| < 0.3 m/s olan 'arac'."""
    cid = str(class_id or '').strip().lower()
    if cid in ('statik', 'bilinmeyen'):
        return True
    if cid == 'arac':
        if hiz_ms is not None and math.isfinite(float(hiz_ms)) and abs(float(hiz_ms)) < float(hiz_esik_ms):
            return True
        return False
    return False


def _aci_sar(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _yol_yay_ve_yon(xy: np.ndarray):
    """Nx2 yol noktalari icin birikimli s [N] ve teget yaw [N] dondurur."""
    n = len(xy)
    if n == 0:
        return np.zeros(0, dtype=float), np.zeros(0, dtype=float)
    if n == 1:
        return np.array([0.0], dtype=float), np.array([0.0], dtype=float)

    d = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(d)])

    yaw = np.zeros(n, dtype=float)
    for i in range(n):
        if i == 0:
            dx, dy = xy[1, 0] - xy[0, 0], xy[1, 1] - xy[0, 1]
        elif i == n - 1:
            dx, dy = xy[-1, 0] - xy[-2, 0], xy[-1, 1] - xy[-2, 1]
        else:
            dx, dy = xy[i + 1, 0] - xy[i - 1, 0], xy[i + 1, 1] - xy[i - 1, 1]
        if math.hypot(dx, dy) < 1e-9:
            yaw[i] = yaw[i - 1] if i > 0 else 0.0
        else:
            yaw[i] = math.atan2(dy, dx)
    return s, yaw


def _noktayi_yola_izdus(xy: np.ndarray, s_arr: np.ndarray, x: float, y: float,
                        yaw_rad=None, min_s: float = -1e9):
    """(x, y) noktasini yol parcalarina izdusur -> (s_proj, l_signed, px, py, seg_yaw)."""
    n = len(xy)
    if n == 0:
        return 0.0, 0.0, x, y, 0.0
    if n == 1:
        return 0.0, math.hypot(x - xy[0, 0], y - xy[0, 1]), float(xy[0, 0]), float(xy[0, 1]), 0.0

    en_iyi = None
    uyumlu = None
    for i in range(n - 1):
        if s_arr[i + 1] < min_s:
            continue
        ax, ay = float(xy[i, 0]), float(xy[i, 1])
        bx, by = float(xy[i + 1, 0]), float(xy[i + 1, 1])
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 > 1e-9:
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2))
            px, py = ax + t * dx, ay + t * dy
            seg_yaw = math.atan2(dy, dx)
            seg_len = math.sqrt(l2)
            s_p = float(s_arr[i]) + t * seg_len
        else:
            px, py = ax, ay
            seg_yaw = 0.0
            s_p = float(s_arr[i])

        dist = math.hypot(x - px, y - py)
        l_signed = -(x - px) * math.sin(seg_yaw) + (y - py) * math.cos(seg_yaw)
        kayit = (dist, s_p, l_signed, px, py, seg_yaw)
        if en_iyi is None or dist < en_iyi[0]:
            en_iyi = kayit
        if yaw_rad is not None and abs(_aci_sar(yaw_rad - seg_yaw)) <= math.pi * 0.5:
            if uyumlu is None or dist < uyumlu[0]:
                uyumlu = kayit

    if uyumlu is not None and uyumlu[0] <= 5.0:
        _, s_p, l_signed, px, py, seg_yaw = uyumlu
        return s_p, l_signed, px, py, seg_yaw
    if en_iyi is not None:
        _, s_p, l_signed, px, py, seg_yaw = en_iyi
        return s_p, l_signed, px, py, seg_yaw
    return _noktayi_yola_izdus(xy, s_arr, x, y, yaw_rad=yaw_rad, min_s=-1e9)


def _kutu_koseleri(cx: float, cy: float, yaw: float, sx: float, sy: float):
    hx, hy = 0.5 * float(sx), 0.5 * float(sy)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cx + c * dx - s * dy, cy + s * dx + c * dy]
        for dx, dy in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))
    ], dtype=float)


def _obb_carpisiyor_mu(kose_a: np.ndarray, kose_b: np.ndarray) -> bool:
    """Iki 2B yonlendirilmis dikdortgenin SAT ile kesisim kontrolu."""
    for koseler in (kose_a, kose_b):
        for i in range(2):
            e = koseler[(i + 1) % 4] - koseler[i]
            uzun = math.hypot(e[0], e[1])
            if uzun < 1e-9:
                continue
            ax = e / uzun
            pa = kose_a @ ax
            pb = kose_b @ ax
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def giris_mesafesi_hesapla(hiz_ms: float) -> float:
    """Giris mesafesi L_g = clamp(1.5 * |v| * 3.0, 6.0, 10.0) [m]."""
    return max(6.0, min(10.0, 1.5 * abs(float(hiz_ms)) * 3.0))


def _kosinus_profil(u: float) -> float:
    u_c = max(0.0, min(1.0, float(u)))
    return 0.5 * (1.0 - math.cos(math.pi * u_c))


def kaydirma_profili_degeri(s: float, s_giris_bas: float, s_tam_bas: float,
                            s_tam_bit: float, s_cikis_bit: float) -> float:
    """Verilen s koordinati icin [0, 1] yumusak kosinus kaydirma agirligi."""
    if s <= s_giris_bas or s >= s_cikis_bit:
        return 0.0
    if s_tam_bas <= s <= s_tam_bit:
        return 1.0
    if s < s_tam_bas:
        payda = max(1e-6, s_tam_bas - s_giris_bas)
        return _kosinus_profil((s - s_giris_bas) / payda)
    payda = max(1e-6, s_cikis_bit - s_tam_bit)
    return 1.0 - _kosinus_profil((s - s_tam_bit) / payda)


class YerelKaydirmaPlanlayici:
    """Statik engel hafizali, histerezisli ve carpisma kontrollu rota kaydirma planlayicisi."""

    def __init__(
        self,
        arac_genislik_m: float = 1.22,
        arac_uzunluk_m: float = 3.2,
        on_uc_m: float = 1.8,
        guvenlik_payi_m: float = 0.6,
        cikis_m: float = 8.0,
        engel_hafiza_s: float = 2.0,
        konum_histerezis_m: float = 0.5,
        eslesme_yaricap_m: float = 1.5,
        max_kaydirma_m: float = 5.0,
    ):
        self.arac_genislik_m = float(arac_genislik_m)
        self.arac_uzunluk_m = float(arac_uzunluk_m)
        self.on_uc_m = float(on_uc_m)
        self.guvenlik_payi_m = float(guvenlik_payi_m)
        self.cikis_m = float(cikis_m)
        self.engel_hafiza_s = float(engel_hafiza_s)
        self.konum_histerezis_m = float(konum_histerezis_m)
        self.eslesme_yaricap_m = float(eslesme_yaricap_m)
        self.max_kaydirma_m = float(max_kaydirma_m)

        self._izler = []
        self._sonraki_id = 1
        self._son_plan_imza = None
        self._onbellek = None  # (aktif_anahtar, sonuc_dict)

    def arac_olculeri_guncelle(self, uzunluk_m=None, on_uc_m=None, genislik_m=None):
        """/demetal/arac_olculeri uzerinden gelen arac olculerini gunceller."""
        degisti = False
        if uzunluk_m is not None and float(uzunluk_m) > 0.2:
            if abs(self.arac_uzunluk_m - float(uzunluk_m)) > 1e-3:
                self.arac_uzunluk_m = float(uzunluk_m)
                degisti = True
        if on_uc_m is not None and float(on_uc_m) > 0.1:
            if abs(self.on_uc_m - float(on_uc_m)) > 1e-3:
                self.on_uc_m = float(on_uc_m)
                degisti = True
        if genislik_m is not None and float(genislik_m) > 0.2:
            if abs(self.arac_genislik_m - float(genislik_m)) > 1e-3:
                self.arac_genislik_m = float(genislik_m)
                degisti = True
        if degisti:
            self._onbellek = None

    def hafiza_temizle(self):
        self._izler = []
        self._onbellek = None

    def _engelleri_guncelle(self, gozlemler, zaman_s: float) -> bool:
        """Hafizadaki statik engelleri gunceller; histerezis disi degisim varsa True dondurur."""
        yapi_degisti = False
        # Zaman asimi temizligi (saat geri sarilirsa son_gorulme zamanini guncelle)
        kalan = []
        for iz in self._izler:
            if zaman_s < iz['son_t']:
                iz['son_t'] = zaman_s
            if (zaman_s - iz['son_t']) <= self.engel_hafiza_s:
                kalan.append(iz)
            else:
                yapi_degisti = True
        self._izler = kalan

        eslesen_izler = set()
        for g in gozlemler:
            if not statik_engel_mi(g.get('class_id', 'statik'), g.get('hiz_ms')):
                continue
            gx, gy = float(g['x']), float(g['y'])
            gyaw = float(g.get('yaw', 0.0))
            gsx = max(0.2, float(g.get('sx', 0.8)))
            gsy = max(0.2, float(g.get('sy', 0.8)))

            en_yakin_idx = None
            en_yakin_d = self.eslesme_yaricap_m
            for idx, iz in enumerate(self._izler):
                if idx in eslesen_izler:
                    continue
                d = math.hypot(gx - iz['x'], gy - iz['y'])
                if d <= en_yakin_d:
                    en_yakin_d = d
                    en_yakin_idx = idx

            if en_yakin_idx is not None:
                eslesen_izler.add(en_yakin_idx)
                iz = self._izler[en_yakin_idx]
                iz['x'] = gx
                iz['y'] = gy
                iz['yaw'] = gyaw
                iz['sx'] = gsx
                iz['sy'] = gsy
                iz['son_t'] = zaman_s
                konum_fark = math.hypot(gx - iz['plan_x'], gy - iz['plan_y'])
                boyut_fark = max(abs(gsx - iz['plan_sx']), abs(gsy - iz['plan_sy']))
                if konum_fark > self.konum_histerezis_m or boyut_fark > 0.35:
                    iz['plan_x'] = gx
                    iz['plan_y'] = gy
                    iz['plan_yaw'] = gyaw
                    iz['plan_sx'] = gsx
                    iz['plan_sy'] = gsy
                    iz['rev'] += 1
                    yapi_degisti = True
            else:
                self._izler.append({
                    'id': self._sonraki_id,
                    'rev': 1,
                    'x': gx,
                    'y': gy,
                    'yaw': gyaw,
                    'sx': gsx,
                    'sy': gsy,
                    'plan_x': gx,
                    'plan_y': gy,
                    'plan_yaw': gyaw,
                    'plan_sx': gsx,
                    'plan_sy': gsy,
                    'son_t': zaman_s,
                })
                eslesen_izler.add(len(self._izler) - 1)
                self._sonraki_id += 1
                yapi_degisti = True

        return yapi_degisti

    def _carpisma_var_mi(self, aday_xy: np.ndarray, aday_yaw: np.ndarray,
                          s_bas: float, s_bit: float, engel_kutulari) -> bool:
        """Kaydirilmis yol uzerinde [s_bas, s_bit] araliginda tum engellere karsi ayak izi kontrolu."""
        if len(aday_xy) < 2 or not engel_kutulari:
            return False
        s_aday, _ = _yol_yay_ve_yon(aday_xy)
        arka_cikinti = max(0.3, self.arac_uzunluk_m - self.on_uc_m)
        merkez_ileri = 0.5 * (self.on_uc_m - arka_cikinti)

        # Yol boyunca <= 0.4 m araliklarla arac dikdortgenini ornekle
        ornekleme_noktalari = []
        for i in range(len(aday_xy) - 1):
            if s_aday[i + 1] < s_bas or s_aday[i] > s_bit:
                continue
            seg = aday_xy[i + 1] - aday_xy[i]
            seg_len = float(math.hypot(seg[0], seg[1]))
            adim_sayisi = max(1, int(math.ceil(seg_len / 0.4)))
            seg_yaw = float(aday_yaw[i])
            for k in range(adim_sayisi + 1):
                t = k / float(adim_sayisi)
                px = float(aday_xy[i, 0] + t * seg[0])
                py = float(aday_xy[i, 1] + t * seg[1])
                ornekleme_noktalari.append((px, py, seg_yaw))

        for px, py, pyaw in ornekleme_noktalari:
            mx = px + merkez_ileri * math.cos(pyaw)
            my = py + merkez_ileri * math.sin(pyaw)
            arac_kutu = _kutu_koseleri(mx, my, pyaw, self.arac_uzunluk_m, self.arac_genislik_m)
            for ek in engel_kutulari:
                if _obb_carpisiyor_mu(arac_kutu, ek):
                    return True
        return False

    def guncelle(self, plan_xy, arac_x: float, arac_y: float, arac_yaw: float,
                 arac_hiz_ms: float, gozlemler, zaman_s: float):
        """Yerel yolu ve durumu hesaplar.

        gozlemler: [{'class_id', 'x', 'y', 'yaw', 'sx', 'sy', 'hiz_ms' (opt)}] (map cercevesi)
        -> {'xy': Nx2, 'yaw': N, 'durum': 'serbest'|'sakiniyor'|'kapali',
            'taraf': 'yok'|'sol'|'sag', 'kaydirma_m': float, 'engel_s_m': float|None}
        """
        pts = np.asarray(plan_xy, dtype=float)
        if pts.ndim != 2 or len(pts) == 0:
            return {
                'xy': np.zeros((0, 2), dtype=float),
                'yaw': np.zeros(0, dtype=float),
                'durum': 'serbest',
                'taraf': 'yok',
                'kaydirma_m': 0.0,
                'engel_s_m': None,
            }
        pts = pts[:, :2]
        plan_imza = (len(pts), float(pts[0, 0]), float(pts[0, 1]), float(pts[-1, 0]), float(pts[-1, 1]))
        plan_degisti = plan_imza != self._son_plan_imza
        if plan_degisti:
            self._son_plan_imza = plan_imza
            self._onbellek = None

        s_arr, yaw_arr = _yol_yay_ve_yon(pts)
        if len(pts) < 2:
            return {
                'xy': pts.copy(),
                'yaw': yaw_arr,
                'durum': 'serbest',
                'taraf': 'yok',
                'kaydirma_m': 0.0,
                'engel_s_m': None,
            }

        s_arac, _, _, _, _ = _noktayi_yola_izdus(pts, s_arr, arac_x, arac_y, yaw_rad=arac_yaw)
        yapi_degisti = self._engelleri_guncelle(gozlemler, zaman_s)

        # Onbellek gecerli ve aktif manevra henuz gecilmediyse yol titremesini onle
        if not yapi_degisti and not plan_degisti and self._onbellek is not None:
            onb = self._onbellek
            if onb['durum'] == 'serbest':
                return dict(onb['sonuc'])
            if s_arac < onb['s_cikis_bit']:
                sonuc = dict(onb['sonuc'])
                sonuc['engel_s_m'] = round(max(0.0, onb['s0'] - s_arac), 2)
                return sonuc

        arac_yari = 0.5 * self.arac_genislik_m
        koridor_yari = arac_yari + self.guvenlik_payi_m

        engel_bilgileri = []
        engel_kutulari = []
        for iz in self._izler:
            ox, oy, oyaw = iz['plan_x'], iz['plan_y'], iz['plan_yaw']
            osx, osy = iz['plan_sx'], iz['plan_sy']
            kut = _kutu_koseleri(ox, oy, oyaw, osx, osy)
            engel_kutulari.append(kut)

            s_c, _, px_c, py_c, theta_c = _noktayi_yola_izdus(
                pts, s_arr, ox, oy, min_s=max(0.0, s_arac - 5.0)
            )
            if math.hypot(ox - px_c, oy - py_c) > 8.0:
                continue
            ct, st = math.cos(theta_c), math.sin(theta_c)
            dx = kut[:, 0] - px_c
            dy = kut[:, 1] - py_c
            s_k = s_c + dx * ct + dy * st
            l_k = -dx * st + dy * ct
            s0, s1 = float(np.min(s_k)), float(np.max(s_k))
            l_min, l_max = float(np.min(l_k)), float(np.max(l_k))
            s_tam_bit = s1 + self.arac_uzunluk_m + 1.0
            s_cikis_bit = s_tam_bit + self.cikis_m

            if s_cikis_bit <= s_arac:
                continue
            if l_min < koridor_yari and l_max > -koridor_yari:
                engel_bilgileri.append({
                    'iz': iz,
                    's0': s0,
                    's1': s1,
                    'l_min': l_min,
                    'l_max': l_max,
                    's_tam_bit': s_tam_bit,
                    's_cikis_bit': s_cikis_bit,
                })

        if not engel_bilgileri:
            sonuc = {
                'xy': pts.copy(),
                'yaw': yaw_arr,
                'durum': 'serbest',
                'taraf': 'yok',
                'kaydirma_m': 0.0,
                'engel_s_m': None,
            }
            self._onbellek = {'durum': 'serbest', 'sonuc': sonuc, 's0': 0.0, 's_cikis_bit': 0.0}
            return dict(sonuc)

        # En yakin (en kucuk s0) engeli sec; ayni yakinliktaki diger engelleri de birlestir
        engel_bilgileri.sort(key=lambda e: e['s0'])
        birincil = engel_bilgileri[0]
        s0 = birincil['s0']
        s1 = birincil['s1']
        l_min = birincil['l_min']
        l_max = birincil['l_max']
        s_tam_bit = birincil['s_tam_bit']
        s_cikis_bit = birincil['s_cikis_bit']

        l_g = giris_mesafesi_hesapla(arac_hiz_ms)
        s_tam_bas = s0 - 1.0
        s_giris_bas = s_tam_bas - l_g

        d_sol = max(0.0, l_max + arac_yari + self.guvenlik_payi_m)
        d_sag = min(0.0, l_min - arac_yari - self.guvenlik_payi_m)

        adaylar = [('sol', d_sol), ('sag', d_sag)]
        for taraf, d_imzali in adaylar:
            if abs(d_imzali) < 1e-3 or abs(d_imzali) > self.max_kaydirma_m:
                continue
            kaydirilmis = pts.copy()
            for i in range(len(pts)):
                w = kaydirma_profili_degeri(float(s_arr[i]), s_giris_bas, s_tam_bas, s_tam_bit, s_cikis_bit)
                if w > 0.0:
                    nx = -math.sin(float(yaw_arr[i]))
                    ny = math.cos(float(yaw_arr[i]))
                    kaydirilmis[i, 0] += d_imzali * w * nx
                    kaydirilmis[i, 1] += d_imzali * w * ny
            _, kay_yaw = _yol_yay_ve_yon(kaydirilmis)
            if not self._carpisma_var_mi(
                kaydirilmis, kay_yaw, max(0.0, s_giris_bas - 1.0), s_cikis_bit + 1.0, engel_kutulari
            ):
                sonuc = {
                    'xy': kaydirilmis,
                    'yaw': kay_yaw,
                    'durum': 'sakiniyor',
                    'taraf': taraf,
                    'kaydirma_m': round(abs(d_imzali), 3),
                    'engel_s_m': round(max(0.0, s0 - s_arac), 2),
                }
                self._onbellek = {
                    'durum': 'sakiniyor',
                    'sonuc': dict(sonuc),
                    's0': s0,
                    's_cikis_bit': s_cikis_bit,
                }
                return sonuc

        # Iki taraf da dolu -> kapali
        sonuc = {
            'xy': pts.copy(),
            'yaw': yaw_arr,
            'durum': 'kapali',
            'taraf': 'yok',
            'kaydirma_m': 0.0,
            'engel_s_m': round(max(0.0, s0 - s_arac), 2),
        }
        self._onbellek = {
            'durum': 'kapali',
            'sonuc': dict(sonuc),
            's0': s0,
            's_cikis_bit': s_cikis_bit,
        }
        return sonuc

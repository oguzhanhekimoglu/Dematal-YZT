# -*- coding: utf-8 -*-
"""Pure Pursuit + egrilik/fren hiz profili (ROS'tan bagimsiz, REP-103 sag-el).

carla/ros2_ws/src/demetal_lane/demetal_lane/waypoint_takip.py icindeki
algoritma ve varsayilan parametrelerin standart sag-el ROS koordinatlarina
(x ileri/dogu, y sol/kuzey, yaw saat yonu tersi radyan, direksiyon + sola)
birebir tasinmis halidir.
"""
import math

import numpy as np


class PurePursuitKontrolcu:
    """Arka aks (base_link) referansli Pure Pursuit yol takip kontrolcusu."""

    def __init__(
        self,
        dingil_m: float = 1.50,
        varsayilan_hiz: float = 3.0,
        wp_lookahead_min: float = 3.0,
        wp_lookahead_k: float = 0.8,
        wp_yanal_ivme: float = 1.5,
        wp_fren_ivme: float = 1.0,
        wp_min_hiz: float = 1.5,
        wp_bitis_m: float = 1.0,
    ):
        self.L = float(dingil_m)
        self.varsayilan_hiz = float(varsayilan_hiz)
        self.wp_lookahead_min = float(wp_lookahead_min)
        self.wp_lookahead_k = float(wp_lookahead_k)
        self.wp_yanal_ivme = float(wp_yanal_ivme)
        self.wp_fren_ivme = float(wp_fren_ivme)
        self.wp_min_hiz = float(wp_min_hiz)
        self.wp_bitis_m = float(wp_bitis_m)

        self.xy = np.zeros((0, 2), dtype=float)
        self.yaw = np.zeros(0, dtype=float)
        self.s = np.zeros(0, dtype=float)
        self.kappa = np.zeros(0, dtype=float)
        self.uzunluk = 0.0
        self.i = 0
        self.bitti = False
        self.hedef_xy = (0.0, 0.0)
        self.kalan = 0.0
        self.yanal_hata = 0.0

    def dingil_ayarla(self, dingil_m: float):
        """Arac dingil mesafesini (m) gunceller."""
        if dingil_m > 0.0:
            self.L = float(dingil_m)

    def rota_guncelle(self, xy, yaw=None, x=None, y=None, yaw_rad=None):
        """Yeni yol noktalarini yukler (xy: Nx2 metre, yaw: N radyan veya None).

        x, y (ve istege bagli yaw_rad) verilirse ilerleme indeksi self.i sifir yerine
        aracin konumundaki en yakin ileri noktaya oturtulur (kaydirilmis yolda titremeyi onler).
        """
        pts = np.asarray(xy, dtype=float)
        if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
            self.xy = np.zeros((0, 2), dtype=float)
            self.yaw = np.zeros(0, dtype=float)
            self.s = np.zeros(0, dtype=float)
            self.kappa = np.zeros(0, dtype=float)
            self.uzunluk = 0.0
            self.i = 0
            self.bitti = False
            self.hedef_xy = (0.0, 0.0)
            self.kalan = 0.0
            self.yanal_hata = 0.0
            return

        self.xy = pts[:, :2].copy()
        n = len(self.xy)
        if n == 1:
            self.s = np.array([0.0], dtype=float)
            self.uzunluk = 0.0
            self.yaw = np.array([0.0 if yaw is None else float(yaw[0])], dtype=float)
            self.kappa = np.array([0.0], dtype=float)
            self.i = 0
            self.bitti = True
            self.hedef_xy = (float(self.xy[0, 0]), float(self.xy[0, 1]))
            self.kalan = 0.0
            self.yanal_hata = 0.0
            return

        d = np.hypot(*np.diff(self.xy, axis=0).T)
        self.s = np.concatenate([[0.0], np.cumsum(d)])
        self.uzunluk = float(self.s[-1])

        if yaw is None:
            yon = np.arctan2(np.diff(self.xy[:, 1]), np.diff(self.xy[:, 0]))
            self.yaw = np.concatenate([yon, yon[-1:]])
        else:
            self.yaw = np.asarray(yaw, dtype=float).copy()

        self.kappa = self._egrilik()
        if x is not None and y is not None:
            self.i = self._en_yakin_ileri_indeks(float(x), float(y), yaw_rad)
        else:
            self.i = 0
        self.bitti = False
        self.hedef_xy = (float(self.xy[self.i, 0]), float(self.xy[self.i, 1]))
        self.kalan = self.uzunluk - float(self.s[self.i])
        self.yanal_hata = 0.0

    def _en_yakin_ileri_indeks(self, x: float, y: float, yaw_rad=None) -> int:
        """Aracin konumuna en yakin, yon uyumlu ileri nokta indeksini bulur."""
        dx = self.xy[:, 0] - x
        dy = self.xy[:, 1] - y
        d = np.hypot(dx, dy)
        if yaw_rad is None:
            return int(np.argmin(d))
        yr = float(yaw_rad)
        dyaw = np.abs(np.arctan2(np.sin(self.yaw - yr), np.cos(self.yaw - yr)))
        yon_uyumlu = dyaw <= math.radians(75.0)
        ileri_proj = dx * math.cos(yr) + dy * math.sin(yr)
        ileri_uyumlu = yon_uyumlu & (ileri_proj >= -0.5)
        if np.any(ileri_uyumlu):
            aday = np.where(ileri_uyumlu)[0]
            return int(aday[int(np.argmin(d[aday]))])
        if np.any(yon_uyumlu):
            aday = np.where(yon_uyumlu)[0]
            return int(aday[int(np.argmin(d[aday]))])
        return int(np.argmin(d))

    def _egrilik(self):
        """Her nokta icin |egrilik| (1/m), +-3 m'lik yonelim farkindan."""
        n = len(self.xy)
        if n < 3:
            return np.zeros(n, dtype=float)
        yon = np.unwrap(np.arctan2(*np.diff(self.xy, axis=0).T[::-1]))
        yon = np.concatenate([yon, yon[-1:]])
        k = np.zeros(n, dtype=float)
        for i in range(n):
            a = np.searchsorted(self.s, self.s[i] - 3.0)
            b = min(n - 1, np.searchsorted(self.s, self.s[i] + 3.0))
            ds = self.s[b] - self.s[a]
            if ds > 0.5:
                k[i] = abs(yon[b] - yon[a]) / ds
        return k

    def _durum(self, egrilik: float, hedef_hiz: float):
        return {
            'kalan_m': round(float(self.kalan), 2),
            'bakma_noktasi': [round(float(self.hedef_xy[0]), 3), round(float(self.hedef_xy[1]), 3)],
            'egrilik': round(float(egrilik), 4),
            'hedef_hiz': round(float(hedef_hiz), 2),
            'bitti': bool(self.bitti),
        }

    def adim(self, x: float, y: float, yaw_rad: float, hiz: float, hedef_hiz_ust=None, lookahead_ust=None):
        """Arka aks konumu (x, y), yaw (rad, + sol), hiz (m/s) ->
        (direksiyon acisi rad + = sol, hedef hiz m/s, durum dict).
        """
        if len(self.xy) == 0:
            self.kalan = 0.0
            self.bitti = False
            return 0.0, 0.0, self._durum(0.0, 0.0)

        # Ilerleme: yalniz ileride, sinirli pencerede ara (ust uste binen yollara atlamasin)
        son = min(len(self.xy), self.i + 40)
        d = np.hypot(self.xy[self.i:son, 0] - x, self.xy[self.i:son, 1] - y)
        self.i += int(np.argmin(d))
        self.kalan = self.uzunluk - float(self.s[self.i])

        # Yanal hata (ROS sol +)
        ps = float(self.yaw[self.i])
        self.yanal_hata = -(x - self.xy[self.i, 0]) * math.sin(ps) + (y - self.xy[self.i, 1]) * math.cos(ps)

        son_nokta = float(np.hypot(*(self.xy[-1] - (x, y))))
        if self.bitti or (self.kalan <= self.wp_bitis_m + 0.5 and son_nokta < self.wp_bitis_m + 1.5):
            self.bitti = True
            return 0.0, 0.0, self._durum(0.0, 0.0)

        Ld = self.wp_lookahead_min + self.wp_lookahead_k * float(hiz)
        if lookahead_ust is not None:
            Ld = max(1.2, min(Ld, float(lookahead_ust)))
        j = int(np.searchsorted(self.s, self.s[self.i] + Ld))
        if j >= len(self.xy):
            j = len(self.xy) - 1
            ek = Ld - (self.s[j] - self.s[self.i])
            r = float(self.yaw[j])
            hx = float(self.xy[j, 0]) + ek * math.cos(r)
            hy = float(self.xy[j, 1]) + ek * math.sin(r)
        else:
            hx = float(self.xy[j, 0])
            hy = float(self.xy[j, 1])
        self.hedef_xy = (hx, hy)

        dx, dy = hx - x, hy - y
        ileri = dx * math.cos(yaw_rad) + dy * math.sin(yaw_rad)
        sol = -dx * math.sin(yaw_rad) + dy * math.cos(yaw_rad)
        alfa = math.atan2(sol, ileri)
        mesafe = max(math.hypot(dx, dy), 1e-3)
        delta_rad = math.atan2(2.0 * self.L * math.sin(alfa), mesafe)

        # Hiz profili: onumuzdeki yavaslama mesafesi icindeki en buyuk egrilik + son fren profili
        v_tavan = self.varsayilan_hiz if hedef_hiz_ust is None else max(0.0, float(hedef_hiz_ust))
        v = v_tavan
        on = int(np.searchsorted(self.s, self.s[self.i] + max(Ld, v * 2.0)))
        k = float(np.max(self.kappa[self.i:max(on, self.i + 1)]))
        if k > 1e-3:
            v = min(v, math.sqrt(self.wp_yanal_ivme / k))
        v = min(v, math.sqrt(2.0 * self.wp_fren_ivme * max(0.0, self.kalan - self.wp_bitis_m)))
        if self.kalan > self.wp_bitis_m + 0.5:
            v = max(v, self.wp_min_hiz)
        if hedef_hiz_ust is not None:
            v = min(v, v_tavan)

        return delta_rad, v, self._durum(k, v)


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Quaternion (x, y, z, w) -> Z ekseni yaw (radyan)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def pose_donustur(
    px: float, py: float, pz: float,
    qx: float, qy: float, qz: float, qw: float,
    tx: float, ty: float, tz: float,
    tqx: float, tqy: float, tqz: float, tqw: float,
):
    """Pose'u (tx..tqw) TF donusumuyle hedef cerceveye cevirir -> (x, y, yaw_rad)."""
    ux = 2.0 * (tqy * pz - tqz * py)
    uy = 2.0 * (tqz * px - tqx * pz)
    uz = 2.0 * (tqx * py - tqy * px)
    nx = px + tqw * ux + (tqy * uz - tqz * uy) + tx
    ny = py + tqw * uy + (tqz * ux - tqx * uz) + ty

    nqx = tqw * qx + tqx * qw + tqy * qz - tqz * qy
    nqy = tqw * qy - tqx * qz + tqy * qw + tqz * qx
    nqz = tqw * qz + tqx * qy - tqy * qx + tqz * qw
    nqw = tqw * qw - tqx * qx - tqy * qy - tqz * qz
    return nx, ny, quat_to_yaw(nqx, nqy, nqz, nqw)


def geri_hizalama_acisi(yaw_rad: float, hedef_yaw_rad: float, kazanc: float = 1.5, max_steer_rad: float = 0.436) -> float:
    """Geri viteste hedef yone hizalanmak icin Ackermann on teker acisi (rad, + = sol).

    v < 0 iken yaw_dot = (v/L)*tan(delta) -> yaw'i artirmak (hedef_yaw > yaw) icin delta < 0 gerekir.
    """
    hata = math.atan2(math.sin(float(hedef_yaw_rad) - float(yaw_rad)),
                      math.cos(float(hedef_yaw_rad) - float(yaw_rad)))
    delta = -float(kazanc) * hata
    sinir = abs(float(max_steer_rad))
    return max(-sinir, min(sinir, delta))


def plan_yok_komutu(
    karar_alindi: bool,
    karar_bayat: bool,
    karar_mod: str,
    karar_hiz: float,
    max_hiz: float = 2.0,
):
    """/plan henuz yokken karar 'waypoint'/'hibrit' ise duz ileri surus komutu uretir.

    Datum kurulmadan onceki yon_arama asamasinda gps_heading 15 m duz surus ister.
    -> (aci_rad, hiz_ms, durum_etiketi | None)
    """
    if karar_alindi and not karar_bayat and karar_mod in ('waypoint', 'hibrit') and float(karar_hiz) > 0.0:
        v = min(float(max_hiz), max(0.0, float(karar_hiz)))
        return 0.0, v, 'plan_yok_duz_ilerle'
    return 0.0, 0.0, None

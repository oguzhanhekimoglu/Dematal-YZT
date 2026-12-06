# -*- coding: utf-8 -*-
"""Waypoint takibi (control:=waypoint): kamera/şerit yok, araç yalnız rotayı izler.

  * Rota: rotalar/<ad>.geojson görev noktaları (start -> gorev_* -> park_giris);
    ilk nokta aracın o anki konumu ile değiştirilir, aralar rota.py (A*) ile 1 m
    aralıklı şerit waypoint'leriyle doldurulur.
  * Direksiyon: pure pursuit, arka aks referanslı (delta = atan(2 L sin(a) / Ld)),
    Ld = lookahead_min + lookahead_k * hız.
  * Hız: hedef hız, ileri bakışlı eğrilik sınırı (v <= sqrt(a_yanal / k)) ve rota
    sonuna fren profili (v <= sqrt(2 a_fren kalan)); kalan < bitis_m -> dur.
ROS'tan bağımsız; koordinatlar CARLA (x ileri/doğu, y sağ/güney, yaw saat yönü).
"""
import math

import numpy as np

from .rota import RotaPlanlayici, geojson_oku


class WaypointTakip:
    def __init__(self, cmap, geojson, x, y, yaw, dingil_m, P):
        self.P = P
        self.L = float(dingil_m)
        self.uyarilar = []
        noktalar = geojson_oku(geojson, cmap=cmap, uyari=self.uyarilar.append)
        if not noktalar:
            raise RuntimeError('%s içinde nokta yok' % geojson)
        # aracın konumu rota başı; geojson'daki 'start' (araç orada değilse) atlanır
        if noktalar[0][0] == 'start':
            noktalar = noktalar[1:]
        noktalar = [('arac', x, y, yaw)] + noktalar
        self.planlayici = RotaPlanlayici(cmap)
        self.xy, self.yaw, self.hedefler = self.planlayici.rota(noktalar, uyari=self.uyarilar.append)
        d = np.hypot(*np.diff(self.xy, axis=0).T)
        self.s = np.concatenate([[0.0], np.cumsum(d)])
        self.uzunluk = float(self.s[-1])
        # Yalniz son nokta (orn. park_giris) arka aks yerine on uca gore bitsin:
        # rota sonunu on_uc_ofset_m kadar kisalt (aradaki gorev noktalari degismez).
        on_uc = float(P.get('on_uc_ofset_m', 0.0))
        if on_uc > 0.0 and self.uzunluk > on_uc + 1.0 and len(self.xy) >= 2:
            hedef_s = self.uzunluk - on_uc
            k = int(np.searchsorted(self.s, hedef_s, side='right')) - 1
            k = max(0, min(k, len(self.xy) - 2))
            ds = float(self.s[k + 1] - self.s[k])
            t = (hedef_s - float(self.s[k])) / ds if ds > 1e-6 else 0.0
            t = max(0.0, min(1.0, t))
            if t < 1e-4:
                self.xy = self.xy[:k + 1]
                self.yaw = self.yaw[:k + 1]
                self.s = self.s[:k + 1]
            else:
                dyaw = ((float(self.yaw[k + 1]) - float(self.yaw[k])) + 180.0) % 360.0 - 180.0
                son_yaw = float(self.yaw[k]) + t * dyaw
                son_xy = self.xy[k] + t * (self.xy[k + 1] - self.xy[k])
                self.xy = np.vstack([self.xy[:k + 1], son_xy.reshape(1, 2)])
                self.yaw = np.concatenate([self.yaw[:k + 1], [son_yaw]])
                self.s = np.concatenate([self.s[:k + 1], [hedef_s]])
            self.uzunluk = float(self.s[-1])
            son_i = len(self.xy) - 1
            self.hedefler = {ad: min(idx, son_i) for ad, idx in self.hedefler.items()}
        self.kappa = self._egrilik()
        self.i = 0                    # en yakın rota indeksi (yalnız ileri gider)
        self.bitti = False
        self.hedef_xy = self.xy[0]
        self.kalan = self.uzunluk
        self.yanal_hata = 0.0

    def _egrilik(self):
        """Her nokta için |eğrilik| (1/m), ±3 m'lik yönelim farkından."""
        n = len(self.xy)
        if n < 3:
            return np.zeros(n)
        yon = np.unwrap(np.arctan2(*np.diff(self.xy, axis=0).T[::-1]))
        yon = np.concatenate([yon, yon[-1:]])
        k = np.zeros(n)
        for i in range(n):
            a = np.searchsorted(self.s, self.s[i] - 3.0)
            b = min(n - 1, np.searchsorted(self.s, self.s[i] + 3.0))
            ds = self.s[b] - self.s[a]
            if ds > 0.5:
                k[i] = abs(yon[b] - yon[a]) / ds
        return k

    def adim(self, x, y, yaw_deg, hiz):
        """Arka aks konumu (x, y), yaw (derece), hız (m/s) ->
        (direksiyon açısı derece, + = sağ; hedef hız m/s). Rota bittiyse (0, 0)."""
        P = self.P
        # ilerleme: yalnız ileride, sınırlı pencerede ara (üst üste binen yollara atlamasın)
        son = min(len(self.xy), self.i + 40)
        d = np.hypot(self.xy[self.i:son, 0] - x, self.xy[self.i:son, 1] - y)
        self.i += int(np.argmin(d))
        self.kalan = self.uzunluk - float(self.s[self.i])
        # yanal hata (sağ +)
        ps = math.radians(self.yaw[self.i])
        self.yanal_hata = -(x - self.xy[self.i, 0]) * math.sin(ps) + (y - self.xy[self.i, 1]) * math.cos(ps)
        son_nokta = np.hypot(*(self.xy[-1] - (x, y)))
        # rota noktaları 1 m aralıklı: kalan bu çözünürlükle ölçülür (+0.5 m pay)
        if self.bitti or (self.kalan <= float(P['wp_bitis_m']) + 0.5 and son_nokta < float(P['wp_bitis_m']) + 1.5):
            self.bitti = True
            return 0.0, 0.0

        Ld = float(P['wp_lookahead_min']) + float(P['wp_lookahead_k']) * hiz
        j = int(np.searchsorted(self.s, self.s[self.i] + Ld))
        if j >= len(self.xy):      # rota sonu yakın: doğrultusunda uzat
            j = len(self.xy) - 1
            ek = Ld - (self.s[j] - self.s[self.i])
            r = math.radians(self.yaw[j])
            hx, hy = self.xy[j, 0] + ek * math.cos(r), self.xy[j, 1] + ek * math.sin(r)
        else:
            hx, hy = self.xy[j]
        self.hedef_xy = (hx, hy)
        r = math.radians(yaw_deg)
        dx, dy = hx - x, hy - y
        ileri = dx * math.cos(r) + dy * math.sin(r)
        sag = -dx * math.sin(r) + dy * math.cos(r)
        alfa = math.atan2(sag, ileri)
        mesafe = max(math.hypot(dx, dy), 1e-3)
        delta = math.degrees(math.atan2(2.0 * self.L * math.sin(alfa), mesafe))

        # hız: önümüzdeki yavaşlama mesafesi içindeki en büyük eğrilik
        v = float(P['target_speed'])
        on = int(np.searchsorted(self.s, self.s[self.i] + max(Ld, v * 2.0)))
        k = float(np.max(self.kappa[self.i:max(on, self.i + 1)]))
        if k > 1e-3:
            v = min(v, math.sqrt(float(P['wp_yanal_ivme']) / k))
        v = min(v, math.sqrt(2.0 * float(P['wp_fren_ivme']) * max(0.0, self.kalan - float(P['wp_bitis_m']))))
        v = max(v, float(P['wp_min_hiz'])) if self.kalan > float(P['wp_bitis_m']) + 0.5 else v
        return delta, v

    def gorev_durumu(self):
        """Sıradaki görev noktası adı ve ona kalan mesafe (m)."""
        for ad, idx in sorted(self.hedefler.items(), key=lambda t: t[1]):
            if idx > self.i:
                return ad, float(self.s[idx] - self.s[self.i])
        return None, 0.0

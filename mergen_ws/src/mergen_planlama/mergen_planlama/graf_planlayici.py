# -*- coding: utf-8 -*-
"""CARLA'dan bagimsiz yol grafi planlayicisi (saf Python Dijkstra, ENU koordinatlari).

carla/ros2_ws/src/demetal_lane/demetal_lane/rota.py icindeki RotaPlanlayici mantigini
(Dijkstra, eksik kavsak baglantilari, _atlamali kopukluk atlama, oturtma, yon cezasi)
calisma aninda CARLA API'sine ve networkx'e ihtiyac duymadan disariya aktarilmis
yol grafi JSON dosyasi uzerinde calistirir.
"""
import heapq
import json
import math

import numpy as np

from .geo_donusum import VARSAYILAN_GEOREF, tmerc_parametreleri


class YolBulunamadiHatasi(RuntimeError):
    """Graf uzerinde hedefe ulasan yol bulunamadiginda firlatilir."""


def yaw_fark(a_deg: float, b_deg: float) -> float:
    """Iki aci (derece) arasindaki en kucuk mutlak fark [0, 180]."""
    return abs(((float(a_deg) - float(b_deg)) + 180.0) % 360.0 - 180.0)


def _dijkstra(adj, baslangic: int, hedefler=None):
    """Saf Python heapq Dijkstra: baslangictan erisilen (mesafe, onceki) sozluklerini dondurur."""
    dist = {baslangic: 0.0}
    onceki = {}
    pq = [(0.0, baslangic)]
    kalan = set(hedefler) if hedefler is not None else None

    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, float('inf')):
            continue
        if kalan is not None and u in kalan:
            kalan.remove(u)
            if not kalan:
                break
        for v, w, _atl in adj[u]:
            nd = d + w
            if nd < dist.get(v, float('inf')):
                dist[v] = nd
                onceki[v] = u
                heapq.heappush(pq, (nd, v))
    return dist, onceki


def _yol_cikar(onceki: dict, baslangic: int, hedef: int):
    yol = [hedef]
    cur = hedef
    while cur != baslangic:
        cur = onceki[cur]
        yol.append(cur)
    yol.reverse()
    return yol


class GrafPlanlayici:
    """Disa aktarilmis yol grafi JSON uzerinde kuresel rota planlayici (ENU)."""

    def __init__(
        self,
        veri: dict,
        kopru_m: float = 2.0,
        kopru_yaw: float = 60.0,
        atlama_m: float = 15.0,
        atlama_yaw: float = 45.0,
    ):
        dugumler = veri.get('dugumler') or []
        if not dugumler:
            raise ValueError('Yol grafi bos: dugumler listesi bulunamadi')

        self.kopru_m = float(kopru_m)
        self.kopru_yaw = float(kopru_yaw)
        self.atlama_m = float(atlama_m)
        self.atlama_yaw = float(atlama_yaw)

        georef_str = veri.get('georeference') or VARSAYILAN_GEOREF
        self.georeference = georef_str
        self.proj_params = tmerc_parametreleri(georef_str)
        datum = veri.get('datum')
        if isinstance(datum, dict) and 'lat' in datum and 'lon' in datum:
            self.proj_params['lat0'] = float(datum['lat'])
            self.proj_params['lon0'] = float(datum['lon'])

        cerceve = str(veri.get('cerceve', 'enu')).strip().lower()
        carla_mi = cerceve == 'carla'

        n = len(dugumler)
        xy = np.empty((n, 2), dtype=float)
        yaw_deg = np.empty(n, dtype=float)
        for i, d in enumerate(dugumler):
            x = float(d['x'])
            y = float(d['y'])
            yw = float(d['yaw'])
            if carla_mi:
                y = -y
                yw = -yw
            xy[i, 0] = x
            xy[i, 1] = y
            yaw_deg[i] = ((yw + 180.0) % 360.0) - 180.0

        self.xy = xy
        self.yaw_deg = yaw_deg
        self.dugumler = dugumler

        adj = [[] for _ in range(n)]
        komsu_setleri = [set() for _ in range(n)]
        for i, d in enumerate(dugumler):
            for j in d.get('sonraki') or []:
                j = int(j)
                if 0 <= j < n and j != i and j not in komsu_setleri[i]:
                    w = float(math.hypot(xy[i, 0] - xy[j, 0], xy[i, 1] - xy[j, 1]))
                    adj[i].append((j, w, False))
                    komsu_setleri[i].add(j)

        # Eksik kavsak baglantilari: cikisi olmayan serit uclarindan yakin ve
        # benzer yondeki waypoint'lere kopru kenari ekle (rota.py ile ayni kural)
        uc_dugumler = [i for i in range(n) if len(adj[i]) == 0]
        for i in uc_dugumler:
            d = np.hypot(xy[:, 0] - xy[i, 0], xy[:, 1] - xy[i, 1])
            rad = math.radians(yaw_deg[i])
            ileri = np.array([math.cos(rad), math.sin(rad)])
            for j in np.where((d < self.kopru_m) & (d > 0.01))[0]:
                ji = int(j)
                if ji in komsu_setleri[i]:
                    continue
                if yaw_fark(yaw_deg[i], yaw_deg[ji]) < self.kopru_yaw and float(np.dot(xy[ji] - xy[i], ileri)) > -0.3:
                    adj[i].append((ji, float(d[ji]) + 0.5, False))
                    komsu_setleri[i].add(ji)

        self.adj = adj
        self._adj2 = None

    @classmethod
    def dosyadan(cls, dosya_yolu: str, **kwargs):
        """JSON dosyasindan GrafPlanlayici olusturur."""
        with open(dosya_yolu, encoding='utf-8') as f:
            veri = json.load(f)
        return cls(veri, **kwargs)

    def _atlamali(self):
        """Haritadaki gercek kopukluklar icin agir cezali atlama kenarlari eklenmis graf."""
        if self._adj2 is None:
            n = len(self.xy)
            adj2 = [list(komsular) for komsular in self.adj]
            mevcut = [{v for v, _, _ in komsular} for komsular in adj2]
            for i in range(n):
                if len(self.adj[i]) != 0:
                    continue
                d = np.hypot(self.xy[:, 0] - self.xy[i, 0], self.xy[:, 1] - self.xy[i, 1])
                rad = math.radians(self.yaw_deg[i])
                ileri = np.array([math.cos(rad), math.sin(rad)])
                for j in np.where((d < self.atlama_m) & (d > 0.01))[0]:
                    ji = int(j)
                    if ji in mevcut[i]:
                        continue
                    if (
                        yaw_fark(self.yaw_deg[i], self.yaw_deg[ji]) < self.atlama_yaw
                        and float(np.dot(self.xy[ji] - self.xy[i], ileri)) > 0.5
                    ):
                        adj2[i].append((ji, 3.0 * float(d[ji]) + 10.0, True))
                        mevcut[i].add(ji)
            self._adj2 = adj2
        return self._adj2

    def oturt(self, x: float, y: float, yaw_deg=None, yaricap: float = 4.0) -> int:
        """(x, y, yaw_deg) icin en yakin, yonu uyumlu dugum indeksi."""
        d = np.hypot(self.xy[:, 0] - float(x), self.xy[:, 1] - float(y))
        if yaw_deg is None:
            return int(np.argmin(d))
        aday = [int(i) for i in np.where(d < yaricap)[0] if yaw_fark(self.yaw_deg[i], yaw_deg) < 30.0]
        if not aday:
            aday = [int(np.argmin(d))]
        return int(min(aday, key=lambda i: d[i]))

    def _bacak(self, a: int, x: float, y: float, yaw_deg=None, yaricap: float = 4.0, yon_cezasi: float = 40.0):
        """a dugumunden (x, y, yaw_deg) noktasina en ucuz yol -> (dugum listesi, not)."""
        d = np.hypot(self.xy[:, 0] - float(x), self.xy[:, 1] - float(y))
        yakin = [int(i) for i in np.where(d < yaricap)[0]] or [int(np.argmin(d))]
        hedef_yaw = float(self.yaw_deg[int(np.argmin(d))]) if yaw_deg is None else float(yaw_deg)
        uyan = [i for i in yakin if yaw_fark(self.yaw_deg[i], hedef_yaw) < 30.0]
        diger = [i for i in yakin if i not in uyan]

        for adj, ad in ((self.adj, ''), (self._atlamali(), 'atlamali')):
            for adaylar, ceza, yon in ((uyan, 0.0, ''), (diger, yon_cezasi, 'yon farkli')):
                if not adaylar:
                    continue
                mesafe, onceki = _dijkstra(adj, a, hedefler=adaylar)
                ulasan = [b for b in adaylar if b in mesafe]
                if ulasan:
                    b = min(ulasan, key=lambda b: mesafe[b] + 2.0 * float(d[b]) + ceza)
                    yol_b = _yol_cikar(onceki, a, b)
                    atla = 0
                    for u, v in zip(yol_b[:-1], yol_b[1:]):
                        for komsu, _w, atl in adj[u]:
                            if komsu == v:
                                if atl:
                                    atla += 1
                                break
                    notlar = [n for n in (ad, yon) if n]
                    if atla:
                        notlar.append('%d atlama' % atla)
                    return yol_b, ', '.join(notlar)

        raise YolBulunamadiHatasi('(%.1f, %.1f) noktasina yol yok' % (x, y))

    def _uzat_yol(self, yol_indeksler, uzatma_m: float, aralik_m: float = 0.5):
        """Son dugumden baslayarak yol boyunca (yoksa duz teget) uzatma_m kadar uzatir."""
        xy_out = [(float(self.xy[idx, 0]), float(self.xy[idx, 1])) for idx in yol_indeksler]
        yaw_out = [float(self.yaw_deg[idx]) for idx in yol_indeksler]

        if float(uzatma_m) <= 0.0 or not yol_indeksler:
            return xy_out, yaw_out

        eklenen = 0.0
        cur = yol_indeksler[-1]
        gorulen = set(yol_indeksler)
        kalan_hedef = float(uzatma_m)

        # Once graf uzerindeki normal giden kenarlari takip et (viraj varsa seritte kalsin)
        while eklenen < kalan_hedef - 1e-6:
            cur_yaw = yaw_out[-1]
            adaylar = [
                (v, w, yaw_fark(cur_yaw, self.yaw_deg[v]))
                for (v, w, atl) in self.adj[cur]
                if not atl and v not in gorulen and w > 1e-4 and yaw_fark(cur_yaw, self.yaw_deg[v]) < 25.0
            ]
            if not adaylar:
                break
            v, w, _ = min(adaylar, key=lambda item: (item[2], item[1]))
            if eklenen + w <= kalan_hedef + 1e-6:
                xy_out.append((float(self.xy[v, 0]), float(self.xy[v, 1])))
                yaw_out.append(float(self.yaw_deg[v]))
                eklenen += w
                gorulen.add(v)
                cur = v
            else:
                t = (kalan_hedef - eklenen) / w
                x0, y0 = xy_out[-1]
                x1 = float(self.xy[v, 0])
                y1 = float(self.xy[v, 1])
                xy_out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
                dyaw = ((float(self.yaw_deg[v]) - cur_yaw) + 180.0) % 360.0 - 180.0
                yaw_out.append(cur_yaw + t * dyaw)
                eklenen = kalan_hedef
                break

        # Graf bittiyse kalan mesafeyi son yon dogrultusunda duz uzat
        kalan = kalan_hedef - eklenen
        if kalan > 1e-6:
            x_son, y_son = xy_out[-1]
            son_yaw = yaw_out[-1]
            rad = math.radians(son_yaw)
            c, s = math.cos(rad), math.sin(rad)
            adim = max(0.05, float(aralik_m))
            n_parca = max(1, int(math.ceil(kalan / adim)))
            for k in range(1, n_parca + 1):
                d = kalan * (k / float(n_parca))
                xy_out.append((x_son + d * c, y_son + d * s))
                yaw_out.append(son_yaw)

        return xy_out, yaw_out

    def rota(self, noktalar, uyari=None, uzatma_m: float = 0.0, aralik_m: float = 0.5):
        """[(ad, x, y, yaw_deg|None), ...] -> (xy [N,2], yaw_rad [N], {ad: idx})."""
        if not noktalar:
            raise ValueError('Rota icin en az bir nokta gereklidir')

        a = self.oturt(*noktalar[0][1:])
        yol = [a]
        hedefler = {noktalar[0][0]: 0}
        onceki = noktalar[0][0]
        for ad, x, y, yaw in noktalar[1:]:
            parca, notu = self._bacak(yol[-1], x, y, yaw)
            if notu and uyari:
                uyari('%s -> %s: %s' % (onceki, ad, notu))
            yol += parca[1:]
            hedefler[ad] = len(yol) - 1
            onceki = ad

        xy_out, yaw_deg_out = self._uzat_yol(yol, uzatma_m=uzatma_m, aralik_m=aralik_m)
        xy_arr = np.asarray(xy_out, dtype=float)
        yaw_rad_arr = np.arctan2(
            np.sin(np.radians(yaw_deg_out)),
            np.cos(np.radians(yaw_deg_out)),
        )
        return xy_arr, yaw_rad_arr, hedefler

# -*- coding: utf-8 -*-
"""Gebze haritası için rota planlama (ROS'tan bağımsız, test edilebilir).

CARLA'nın GlobalRoutePlanner'ı Gebze xodr'unda kullanılamıyor: 454 yolun çoğu
OpenDRIVE'da birbirine bağlı değil (get_topology yalnız 194 segment veriyor;
start yolu 67 ve gorev_1 yolu 275 grafikte yok). Bunun yerine:
  * 1 m aralıklı sürüş şeridi waypoint'leri düğüm,
  * aynı şeritte wp.next() kenar,
  * ek olarak <köprü_m mesafede, ileride, yönü <30° farklı her waypoint'e kenar
    (bağlantısı eksik yol uçlarını birleştirir; ters yönlü üst üste yollar 180°
    farkla asla birleşmez),
  * networkx A*.
"""
import json
import math

import networkx as nx
import numpy as np


def yaw_fark(a, b):
    return abs(((a - b) + 180.0) % 360.0 - 180.0)


def geojson_oku(yol):
    """[(ad, x, y, yaw)] CARLA koordinatlarında. Haritanın geoReference'ı geojson
    datumuyla aynı (tmerc, lat_0=40.7903314 lon_0=29.50896659):
    CARLA x = local_x (doğu), y = -local_y (kuzey), yaw = pusula_heading - 90."""
    d = json.load(open(yol))
    out = []
    for f in d['features']:
        p = f['properties']
        if p.get('name') == 'datum':
            continue
        out.append((p['name'], float(p['local_x']), -float(p['local_y']), float(p['heading']) - 90.0))
    return out


class RotaPlanlayici:
    def __init__(self, cmap, aralik=1.0, kopru_m=2.0, kopru_yaw=60.0):
        import carla
        self.carla = carla
        self.m = cmap
        self.wps = [w for w in cmap.generate_waypoints(aralik)]
        self.xy = np.array([[w.transform.location.x, w.transform.location.y] for w in self.wps])
        self.yaw = np.array([w.transform.rotation.yaw for w in self.wps])
        self.idx = {self._k(w): i for i, w in enumerate(self.wps)}
        g = nx.DiGraph()
        for i, w in enumerate(self.wps):
            g.add_node(i)
            for n in w.next(aralik):
                j = self._bul(n)
                if j is not None and j != i:
                    g.add_edge(i, j, weight=self._d(i, j))
        # eksik bağlantılar: yalnız çıkışı olmayan şerit uçlarından, yakın ve
        # benzer yöndeki waypoint'lere (kavşak bağlantı yolları 20-40° açıyla ve
        # bazen birkaç cm geriden başlıyor)
        for i in [n for n in g.nodes if g.out_degree(n) == 0]:
            d = np.hypot(*(self.xy - self.xy[i]).T)
            ileri = np.array([math.cos(math.radians(self.yaw[i])), math.sin(math.radians(self.yaw[i]))])
            for j in np.where((d < kopru_m) & (d > 0.01))[0]:
                if yaw_fark(self.yaw[i], self.yaw[j]) < kopru_yaw and np.dot(self.xy[j] - self.xy[i], ileri) > -0.3:
                    g.add_edge(i, int(j), weight=float(d[j]) + 0.5)
        self.g = g

    def _k(self, w):
        return (w.road_id, w.section_id, w.lane_id, round(w.s, 1))

    def _bul(self, w):
        i = self.idx.get(self._k(w))
        if i is not None:
            return i
        l = w.transform.location
        d = np.hypot(self.xy[:, 0] - l.x, self.xy[:, 1] - l.y)
        d[np.array([yaw_fark(y, w.transform.rotation.yaw) > 30 for y in self.yaw])] = 1e9
        j = int(np.argmin(d))
        return j if d[j] < 0.8 else None

    def _d(self, i, j):
        return float(np.hypot(*(self.xy[i] - self.xy[j])))

    def oturt(self, x, y, yaw, yaricap=4.0):
        """(x, y, yaw) için en yakın, yönü uyumlu waypoint indeksi."""
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        aday = [i for i in np.where(d < yaricap)[0] if yaw_fark(self.yaw[i], yaw) < 30]
        if not aday:
            aday = list(np.argsort(d)[:1])
        return int(min(aday, key=lambda i: d[i]))

    def _atlamali(self, atlama_m=15.0, atlama_yaw=45.0):
        """Haritadaki gerçek kopukluklar için (ör. yol 98 sonu ~10 m boşluk): çıkışsız şerit
        uçlarından atlama_m içindeki, ileride, yönü atlama_yaw'dan az farklı waypoint'lere ağır
        cezalı kenar. Yalnız normal grafikte yol yoksa kullanılır."""
        if getattr(self, 'g2', None) is None:
            g2 = self.g.copy()
            for i in [n for n in self.g.nodes if self.g.out_degree(n) == 0]:
                d = np.hypot(*(self.xy - self.xy[i]).T)
                ileri = np.array([math.cos(math.radians(self.yaw[i])), math.sin(math.radians(self.yaw[i]))])
                for j in np.where((d < atlama_m) & (d > 0.01))[0]:
                    if yaw_fark(self.yaw[i], self.yaw[j]) < atlama_yaw and np.dot(self.xy[j] - self.xy[i], ileri) > 0.5:
                        g2.add_edge(i, int(j), weight=3.0 * float(d[j]) + 10.0, atlama=True)
            self.g2 = g2
        return self.g2

    def _bacak(self, a, x, y, yaw, yaricap=4.0, yon_cezasi=40.0):
        """a düğümünden (x, y, yaw) noktasına en ucuz yol. Sıra: yönü uyan hedef / normal grafik,
        yönü uymayan yakın hedef (+yon_cezasi m) / normal grafik, aynısı atlamalı grafikte.
        -> (düğüm listesi, not)"""
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        yakin = list(np.where(d < yaricap)[0]) or list(np.argsort(d)[:1])
        uyan = [int(i) for i in yakin if yaw_fark(self.yaw[i], yaw) < 30]
        diger = [int(i) for i in yakin if int(i) not in uyan]
        h = lambda u, v: self._d(u, v)
        for g, ad in ((self.g, ''), (self._atlamali(), 'atlamalı')):
            for adaylar, ceza, yon in ((uyan, 0.0, ''), (diger, yon_cezasi, 'yön farklı')):
                if not adaylar:
                    continue
                mesafe, yollar = nx.single_source_dijkstra(g, a, weight='weight')
                ulasan = [b for b in adaylar if b in mesafe]
                if ulasan:
                    b = min(ulasan, key=lambda b: mesafe[b] + 2.0 * d[b] + ceza)
                    notlar = [n for n in (ad, yon) if n]
                    atla = sum(1 for u, v in zip(yollar[b], yollar[b][1:]) if g[u][v].get('atlama'))
                    if atla:
                        notlar.append('%d atlama' % atla)
                    return yollar[b], ', '.join(notlar)
        raise nx.NetworkXNoPath('(%.1f, %.1f) noktasına yol yok' % (x, y))

    def rota(self, noktalar, uyari=None):
        """noktalar: [(ad, x, y, yaw)] -> (xy dizisi [N,2], yaw [N], hedef indeksleri {ad: rota_idx}).
        uyari(str): normal grafikle/geojson yönüyle varılamayan bacaklar için çağrılır."""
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
        return self.xy[yol], self.yaw[yol], hedefler

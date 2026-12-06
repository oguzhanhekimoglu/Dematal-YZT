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
  * networkx Dijkstra.
"""
import argparse
import json
import math
import os
import sys

try:
    import networkx as nx
except ImportError:
    nx = None

try:
    import numpy as np
except ImportError:
    np = None


# CARLA Gebze haritasi datumu (tmerc, carla/README.md ve ayarlar.json ile uyumlu)
VARSAYILAN_DATUM = (40.7903314, 29.50896659)

# Kaynak: CARLA LibCarla/source/carla/geom/GeoLocation.cpp
#   (LatLonToMercator ve GeoLocation::Transform tersi)
# CARLA'nin /gnss ve map.transform_to_geolocation() ile birebir ayni kuresel Mercator projeksiyonu:
#   scale = cos(radians(lat0))
#   mx(lon) = scale * radians(lon) * EARTH_RADIUS_EQUA
#   my(lat) = scale * EARTH_RADIUS_EQUA * ln(tan(radians(90 + lat) / 2))
# CARLA dunya koordinatlari (sol el: x = dogu, y = guney = -kuzey):
#   x = mx(lon) - mx(lon0)
#   y = my(lat0) - my(lat)
CARLA_EARTH_RADIUS_M = 6378137.0  # EARTH_RADIUS_EQUA


def _mercator(lat_deg, lon_deg, scale):
    mx = scale * math.radians(lon_deg) * CARLA_EARTH_RADIUS_M
    my = scale * CARLA_EARTH_RADIUS_M * math.log(math.tan(math.radians(90.0 + lat_deg) / 2.0))
    return mx, my


def ll_to_carla_xy(lat, lon, lat0, lon0):
    """Enlem/boylam -> CARLA dunya koordinatlari (x=Dogu, y=-Kuzey) [m]."""
    scale = math.cos(math.radians(lat0))
    mx0, my0 = _mercator(lat0, lon0, scale)
    mx, my = _mercator(lat, lon, scale)
    return mx - mx0, my0 - my


def ll_to_enu(lat, lon, lat0, lon0):
    """Enlem/boylam -> datum'a gore (Dogu, Kuzey) [m] (CARLA kuresel Mercator)."""
    x, y = ll_to_carla_xy(lat, lon, lat0, lon0)
    return x, -y


def _ayarlar_datumu():
    """carla/sim/ayarlar.json icinde georeference varsa (lat0, lon0) dondurur."""
    ayar_yolu = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.realpath(__file__)))))),
        'sim', 'ayarlar.json',
    )
    try:
        with open(ayar_yolu, encoding='utf-8') as f:
            d = json.load(f)
        g = d.get('georeference')
        if isinstance(g, dict) and 'lat' in g and 'lon' in g:
            return float(g['lat']), float(g['lon'])
        if isinstance(g, (list, tuple)) and len(g) >= 2:
            return float(g[0]), float(g[1])
        if isinstance(g, str) and ',' in g:
            parca = [float(x) for x in g.split(',')[:2]]
            return parca[0], parca[1]
    except (OSError, ValueError, TypeError):
        pass
    return VARSAYILAN_DATUM


def _datum_bul(features, cmap=None):
    if cmap is not None:
        try:
            import carla
            g = cmap.transform_to_geolocation(carla.Location(0.0, 0.0, 0.0))
            return float(g.latitude), float(g.longitude)
        except Exception:
            pass
    for f in features:
        p = f.get('properties') or {}
        geom = f.get('geometry') or {}
        coords = geom.get('coordinates') or []
        if p.get('name') == 'datum' and geom.get('type') == 'Point' and len(coords) >= 2:
            return float(coords[1]), float(coords[0])
    return _ayarlar_datumu()


def yaw_fark(a, b):
    return abs(((a - b) + 180.0) % 360.0 - 180.0)


def geojson_oku(yol, cmap=None, uyari=None):
    """[(ad, x, y, yaw)] CARLA koordinatlarinda (yaw yoksa None).

    Noktalar HER ZAMAN geometry.coordinates [boylam, enlem] uzerinden CARLA
    georeference datumuna gore (x=dogu, y=-kuzey) hesaplanir; local_x/local_y
    kullanilmaz, yalniz varsa karsilastirilip > 0.3 m farkta UYARI uretilir.
    """
    with open(yol, encoding='utf-8') as f:
        d = json.load(f)
    features = d.get('features', []) if d.get('type') == 'FeatureCollection' else [d]
    lat0, lon0 = _datum_bul(features, cmap=cmap)
    out = []
    for i, ft in enumerate(features):
        geom = ft.get('geometry') or {}
        if geom.get('type') != 'Point':
            continue
        p = ft.get('properties') or {}
        ad = p.get('name') or ('hedef_%d' % (i + 1))
        if ad == 'datum':
            continue
        coords = geom.get('coordinates') or []
        if len(coords) < 2:
            continue
        lon, lat = float(coords[0]), float(coords[1])
        x, y = ll_to_carla_xy(lat, lon, lat0, lon0)
        if p.get('local_x') is not None and p.get('local_y') is not None:
            lx, ly = float(p['local_x']), -float(p['local_y'])
            fark = math.hypot(x - lx, y - ly)
            if fark > 0.3:
                msg = (
                    '%s: coordinates (%.2f, %.2f) ile local_x/local_y (%.2f, %.2f) '
                    '%.2f m farkli (coordinates kullaniliyor)'
                    % (ad, x, -y, lx, -ly, fark)
                )
                if uyari is not None:
                    uyari(msg)
                else:
                    print('UYARI: ' + msg, file=sys.stderr)
        heading = p.get('heading')
        yaw = (float(heading) - 90.0) if heading is not None else None
        out.append((ad, x, y, yaw))
    return out


class RotaPlanlayici:
    def __init__(self, cmap, aralik=1.0, kopru_m=2.0, kopru_yaw=60.0):
        if nx is None or np is None:
            raise RuntimeError('RotaPlanlayici icin networkx ve numpy gereklidir')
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
        """(x, y, yaw) için en yakın, yönü uyumlu waypoint indeksi (yaw=None ise en yakın)."""
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        if yaw is None:
            return int(np.argmin(d))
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
        heading yoksa (yaw=None) bacağın yönü en yakın waypoint yaw'ından alınır.
        -> (düğüm listesi, not)"""
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        yakin = list(np.where(d < yaricap)[0]) or list(np.argsort(d)[:1])
        hedef_yaw = float(self.yaw[int(np.argmin(d))]) if yaw is None else yaw
        uyan = [int(i) for i in yakin if yaw_fark(self.yaw[i], hedef_yaw) < 30]
        diger = [int(i) for i in yakin if int(i) not in uyan]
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


def _dene(dosya, ref=None):
    """CARLA/ROS olmadan GEOJSON ayristirma ve local_x/local_y fark denetimi."""
    uyarilar = []
    noktalar = geojson_oku(dosya, uyari=uyarilar.append)
    print('%s (%d nokta):' % (dosya, len(noktalar)))
    for ad, x, y, yaw in noktalar:
        yaw_s = '%.1f' % yaw if yaw is not None else 'None (yol grafiginden)'
        print('  %-12s  enu_x=%9.3f  enu_y=%9.3f  yaw=%s' % (ad, x, -y, yaw_s))
    for u in uyarilar:
        print('  UYARI: ' + u)
    if not ref:
        ref = os.path.join(
            os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
            'rotalar', 'ucuncutur.geojson',
        )
    if not os.path.isfile(ref):
        return 0
    ref_map = {ad: (x, y) for ad, x, y, _ in geojson_oku(ref, uyari=lambda _m: None)}
    maks = 0.0
    print('Referans (%s, coordinates) ile fark:' % ref)
    for ad, x, y, _ in noktalar:
        if ad not in ref_map:
            print('  %-12s  referansta yok' % ad)
            continue
        rx, ry = ref_map[ad]
        dx, dy = x - rx, (-y) - (-ry)
        fark = math.hypot(dx, dy)
        maks = max(maks, fark)
        print('  %-12s  d_enu_x=%+.4f  d_enu_y=%+.4f  fark=%.4f m' % (ad, dx, dy, fark))
    print('Maks fark: %.4f m (%s)' % (maks, 'OK < 0.5 m' if maks < 0.5 else 'UYARI >= 0.5 m'))
    return 0 if maks < 0.5 else 1


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description='GEOJSON rota ayristirma ve cevrimdisi denetim')
    ap.add_argument('--dene', metavar='DOSYA', required=True, help='Ayrıştırılacak GEOJSON dosyası')
    ap.add_argument('--ref', metavar='REF_DOSYA', default=None, help='Karşılaştırma GEOJSON (varsayılan: ucuncutur.geojson)')
    args = ap.parse_args()
    sys.exit(_dene(args.dene, args.ref))

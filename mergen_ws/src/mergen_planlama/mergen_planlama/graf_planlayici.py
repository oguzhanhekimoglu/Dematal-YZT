# -*- coding: utf-8 -*-
"""CARLA'dan bagimsiz yol grafi planlayicisi (saf Python Dijkstra, ENU koordinatlari).

carla/ros2_ws/src/demetal_lane/demetal_lane/rota.py icindeki RotaPlanlayici mantigini
(Dijkstra, eksik kavsak baglantilari, _atlamali kopukluk atlama, oturtma, yon cezasi)
calisma aninda CARLA API'sine ve networkx'e ihtiyac duymadan disariya aktarilmis
yol grafi JSON dosyasi uzerinde calistirir.
"""
from collections import deque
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


def yaw_fark_isaretli(hedef_deg: float, referans_deg: float) -> float:
    """hedef - referans farkini [-180, 180) derece dondurur (+ sol, - sag REP-103)."""
    return ((float(hedef_deg) - float(referans_deg) + 180.0) % 360.0) - 180.0


def _dijkstra(adj, baslangic: int, hedefler=None, yasak_kenarlar=None):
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
            if yasak_kenarlar and (u, v) in yasak_kenarlar:
                continue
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
        self.yasak_kenarlar = set()
        self.yasak_girilmez_dugumler = set()
        self.yasak_kayitlari = []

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

    def oturt(
        self,
        x: float,
        y: float,
        yaw_deg=None,
        yaricap=4.0,
        uyari=None,
        yon_tolerans_deg: float = 45.0,
    ) -> int:
        """(x, y, yaw_deg) icin en yakin, yonu uyumlu dugum indeksi.

        yaricap icinde yon_tolerans_deg (<45 deg) uyumlu dugum yoksa yaricapi
        4 -> 8 -> 15 m buyutur; hicbiri yoksa son care argmin + uyari doner.
        """
        d = np.hypot(self.xy[:, 0] - float(x), self.xy[:, 1] - float(y))
        if yaw_deg is None:
            return int(np.argmin(d))

        if isinstance(yaricap, (tuple, list)):
            yaricaplar = sorted({float(r) for r in yaricap if float(r) > 0.0})
        else:
            bas_r = float(yaricap)
            yaricaplar = [bas_r] + [r for r in (8.0, 15.0) if r > bas_r]

        for r in yaricaplar:
            aday = [
                int(i) for i in np.where(d <= r)[0]
                if yaw_fark(self.yaw_deg[i], yaw_deg) < float(yon_tolerans_deg)
            ]
            if aday:
                return int(min(aday, key=lambda i: d[i]))

        en_yakin = int(np.argmin(d))
        if uyari is not None:
            uyari(
                'oturt: (%.1f, %.1f) konumunda %.0f m icinde yon uyumlu (<%.0f deg) dugum yok; '
                'son care argmin=%d (mesafe=%.1f m, yaw_fark=%.1f deg)'
                % (
                    float(x),
                    float(y),
                    yaricaplar[-1] if yaricaplar else 0.0,
                    float(yon_tolerans_deg),
                    en_yakin,
                    float(d[en_yakin]),
                    yaw_fark(self.yaw_deg[en_yakin], yaw_deg),
                )
            )
        return en_yakin

    def _dal_donus_acisi(self, u: int, v: int, ref_yaw_deg: float, max_adim: int = 8) -> float:
        """u -> v dalini kavsak boyunca takip ederek toplam isaretli donus acisini dondurur."""
        cur = v
        ziyaret = {u, v}
        son_yaw = float(self.yaw_deg[v])
        for _ in range(max_adim):
            adaylar = [
                (nxt, yaw_fark(self.yaw_deg[cur], self.yaw_deg[nxt]))
                for nxt, _w, atl in self.adj[cur]
                if not atl and nxt not in ziyaret and yaw_fark(self.yaw_deg[cur], self.yaw_deg[nxt]) < 45.0
            ]
            if not adaylar:
                break
            cur_rid = self.dugumler[cur].get('road_id')
            ayni_yol = [item for item in adaylar if self.dugumler[item[0]].get('road_id') == cur_rid]
            havuz = ayni_yol if (cur_rid is not None and ayni_yol) else adaylar
            nxt = min(havuz, key=lambda item: item[1])[0]
            ziyaret.add(nxt)
            son_yaw = float(self.yaw_deg[nxt])
            cur = nxt
        return yaw_fark_isaretli(son_yaw, ref_yaw_deg)

    def _donus_yonu_uygun_mu(self, tur: str, dy0: float, dyd: float) -> bool:
        if tur == 'sola_donulmez':
            return dy0 >= 15.0 or (dy0 >= 8.0 and dyd >= 25.0)
        if tur == 'saga_donulmez':
            return dy0 <= -15.0 or (dy0 <= -8.0 and dyd <= -25.0)
        return False

    def yasak_ekle(
        self,
        tur: str,
        x: float,
        y: float,
        arac_yaw_deg=None,
        arac_xy=None,
        uyari=None,
    ):
        """Levha turune gore ilgili kavsak donus veya girilmez yol kenarlarini yasaklar.

        tur: 'sola_donulmez' | 'saga_donulmez' | 'girilmez'
        Donus: yeni yasaklanan [(u, v), ...] listesi.
        """
        tur_norm = str(tur).strip().lower()
        if tur_norm not in ('sola_donulmez', 'saga_donulmez', 'girilmez'):
            raise ValueError('Gecersiz yasak turu: %r' % tur)

        sx, sy = float(x), float(y)
        if arac_yaw_deg is None:
            ref_x, ref_y = (float(arac_xy[0]), float(arac_xy[1])) if arac_xy is not None else (sx, sy)
            ref_idx = self.oturt(ref_x, ref_y, yaw_deg=None)
            arac_yaw = float(self.yaw_deg[ref_idx])
        else:
            arac_yaw = float(arac_yaw_deg)

        yeni_kenarlar = []

        if tur_norm in ('sola_donulmez', 'saga_donulmez'):
            bas_node = self.oturt(sx, sy, yaw_deg=arac_yaw, uyari=uyari)
            giris_yaw_ref = float(self.yaw_deg[bas_node])
            dist = {bas_node: 0.0}
            q = deque([bas_node])
            kavsak_aday = []
            max_arama_m = 30.0

            while q:
                u = q.popleft()
                if dist[u] > max_arama_m:
                    continue
                if len(self.adj[u]) >= 2:
                    y0 = float(self.yaw_deg[u])
                    donen = []
                    for v, _w, atl in self.adj[u]:
                        if atl:
                            continue
                        dy0 = yaw_fark_isaretli(self.yaw_deg[v], y0)
                        dyd = self._dal_donus_acisi(u, v, y0)
                        if self._donus_yonu_uygun_mu(tur_norm, dy0, dyd):
                            donen.append(v)
                    if donen:
                        kavsak_aday.append((dist[u], u, donen))

                for v, w, _atl in self.adj[u]:
                    if (u, v) in self.yasak_kenarlar:
                        continue
                    if yaw_fark(self.yaw_deg[v], giris_yaw_ref) < 75.0:
                        nd = dist[u] + w
                        if nd <= max_arama_m and nd < dist.get(v, float('inf')):
                            dist[v] = nd
                            q.append(v)

            if kavsak_aday:
                kavsak_aday.sort(key=lambda item: item[0])
                d_k0, k0, donen_k0 = kavsak_aday[0]
                yasak_ridler = {
                    self.dugumler[v].get('road_id')
                    for v in donen_k0
                    if self.dugumler[v].get('road_id') is not None
                }
                for v in donen_k0:
                    if (k0, v) not in self.yasak_kenarlar:
                        self.yasak_kenarlar.add((k0, v))
                        yeni_kenarlar.append((k0, v))

                for d_u, u, donen_u in kavsak_aday[1:]:
                    if d_u > d_k0 + 6.0:
                        break
                    if math.hypot(self.xy[u, 0] - self.xy[k0, 0], self.xy[u, 1] - self.xy[k0, 1]) > 8.0:
                        continue
                    if yaw_fark(self.yaw_deg[u], self.yaw_deg[k0]) >= 35.0:
                        continue
                    for v in donen_u:
                        rid = self.dugumler[v].get('road_id')
                        if (rid is not None and rid in yasak_ridler) or (d_u <= d_k0 + 3.0):
                            if (u, v) not in self.yasak_kenarlar:
                                self.yasak_kenarlar.add((u, v))
                                yeni_kenarlar.append((u, v))
        else:
            # girilmez: levhanin arkasindaki yol parcasina giren kenarlari yasakla
            rad = math.radians(arac_yaw)
            ileri = np.array([math.cos(rad), math.sin(rad)])
            px = sx + 1.5 * float(ileri[0])
            py = sy + 1.5 * float(ileri[1])
            hedef_v = self.oturt(px, py, yaw_deg=arac_yaw, uyari=uyari)
            hedef_rid = self.dugumler[hedef_v].get('road_id')

            yasak_v = {hedef_v}
            if hedef_rid is not None:
                rel = self.xy - np.array([sx, sy])
                proj = rel @ ileri
                dist_s = np.hypot(rel[:, 0], rel[:, 1])
                for i in range(len(self.xy)):
                    if (
                        self.dugumler[i].get('road_id') == hedef_rid
                        and dist_s[i] <= 8.0
                        and proj[i] >= 0.0
                        and yaw_fark(self.yaw_deg[i], arac_yaw) < 60.0
                    ):
                        yasak_v.add(int(i))

            # Ayrica hedef_v'den ileri dogru en fazla 6 m takip et (sentetik graflar dahil)
            q_g = deque([(hedef_v, 0.0)])
            gorulen_g = {hedef_v}
            while q_g:
                cur, d_cur = q_g.popleft()
                for nxt, w, atl in self.adj[cur]:
                    if atl or nxt in gorulen_g:
                        continue
                    if hedef_rid is not None and self.dugumler[nxt].get('road_id') != hedef_rid:
                        continue
                    if d_cur + w <= 6.0 and yaw_fark(self.yaw_deg[nxt], self.yaw_deg[hedef_v]) < 35.0:
                        gorulen_g.add(nxt)
                        yasak_v.add(nxt)
                        q_g.append((nxt, d_cur + w))

            self.yasak_girilmez_dugumler.update(yasak_v)
            for adj_list in (self.adj, self._atlamali()):
                for u in range(len(adj_list)):
                    for v, _w, _atl in adj_list[u]:
                        if v in yasak_v:
                            ileri_giris = float(np.dot(self.xy[v] - self.xy[u], ileri)) > 0.0
                            if (u not in yasak_v or ileri_giris) and (u, v) not in self.yasak_kenarlar:
                                self.yasak_kenarlar.add((u, v))
                                yeni_kenarlar.append((u, v))

        self.yasak_kayitlari.append({
            'tur': tur_norm,
            'x': sx,
            'y': sy,
            'arac_yaw_deg': arac_yaw,
            'kenar_sayisi': len(yeni_kenarlar),
        })
        return yeni_kenarlar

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
                mesafe, onceki = _dijkstra(
                    adj, a, hedefler=adaylar, yasak_kenarlar=self.yasak_kenarlar
                )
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
                if not atl
                and (cur, v) not in self.yasak_kenarlar
                and v not in gorulen
                and w > 1e-4
                and yaw_fark(cur_yaw, self.yaw_deg[v]) < 25.0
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

        a = self.oturt(*noktalar[0][1:], uyari=uyari)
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

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CARLA GT serit ihlali olcer dugumu (/demetal/serit_gt -> /degerlendirme/serit_ihlal).

Sartname kurallari (2026 Robotaksi):
  - Iki teker ayni anda kendi seridinin disinda (cizgiye degmeden diger seride veya yol disina) -> ihlal
  - Ilk ihlal + kesintisiz her 10 s hareket halinde +1 ihlal
  - Serit disinda durarak bekleme tek ihlal; duraklayip tekrar harekete gecerse duraklanan sure dahildir
  - Engeldan sakinma (/planlama/yerel_durum == "sakiniyor") ve kavsak donusleri (is_junction) muaf
  - Yeni bir seride kurallara uygun hareket etmek ihlal degildir
"""
from collections import Counter
import csv
import json
import math
import os
import time

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    _ROS_MEVCUT = True
except ImportError:
    rclpy = None
    ExternalShutdownException = Exception
    Node = object
    _ROS_MEVCUT = False


class SeritIhlalOlcer:
    """Saf Python serit ihlali durum makinesi (birim testleri icin ROS bagimsiz)."""

    def __init__(self,
                 cizgi_payi_m: float = 0.15,
                 ihlal_periyot_s: float = 10.0,
                 durma_hiz_esigi_ms: float = 0.10):
        self.cizgi_payi_m = float(cizgi_payi_m)
        self.ihlal_periyot_s = float(ihlal_periyot_s)
        self.durma_hiz_esigi_ms = float(durma_hiz_esigi_ms)

        self.sayi = 0
        self.son_ihlal_s = None
        self.aktif = False
        self.toplam_ihlal_suresi_s = 0.0

        self._epizot_baslangic_s = None
        self._epizot_ihlal = 0
        self._son_guncelle_s = None
        self._son_olay = ''

    @staticmethod
    def _referans_serit(arac: dict, tekerler: list):
        if arac.get('road_id') is not None and arac.get('lane_id') is not None:
            return int(arac['road_id']), int(arac['lane_id'])
        sayac = Counter()
        for t in tekerler:
            if not t.get('yol_disi') and t.get('road_id') is not None and t.get('lane_id') is not None:
                sayac[(int(t['road_id']), int(t['lane_id']))] += 1
        if not sayac:
            return None, None
        return sayac.most_common(1)[0][0]

    def _teker_disarida_mi(self, t: dict, ref_road_id, ref_lane_id) -> bool:
        if t.get('yol_disi') or t.get('lane_id') is None or t.get('road_id') is None:
            return True

        kendi_seridi = t.get('kendi_seridi')
        if kendi_seridi is None:
            if ref_road_id is not None and ref_lane_id is not None:
                kendi_seridi = (int(t['road_id']) == ref_road_id and int(t['lane_id']) == ref_lane_id)
            else:
                kendi_seridi = True

        yanal = t.get('yanal_uzaklik_m')
        yari = t.get('yari_genislik_m')
        if not kendi_seridi:
            # Diger seride cizgiye degmeden iceride mi? (yari_genislik - yanal > cizgi_payi_m)
            if yanal is not None and yari is not None:
                return (float(yari) - float(yanal)) > self.cizgi_payi_m
            return True

        if yanal is not None and yari is not None:
            return float(yanal) > (float(yari) + self.cizgi_payi_m)
        return False

    def _epizodu_kapat(self, t: float):
        if self.aktif and self._son_guncelle_s is not None and t > self._son_guncelle_s:
            self.toplam_ihlal_suresi_s += (t - self._son_guncelle_s)
        self.aktif = False
        self._epizot_baslangic_s = None
        self._epizot_ihlal = 0
        self._son_guncelle_s = t

    def guncelle(self, gt_veri: dict, yerel_durum: str = 'serbest', sim_zaman_s=None, karar_neden: str = '') -> dict:
        """Yeni /demetal/serit_gt verisiyle ihlal durumunu gunceller ve cikti sozlugu dondurur."""
        zaman_ham = gt_veri.get('zaman_s', sim_zaman_s)
        t = float(zaman_ham) if zaman_ham is not None else 0.0
        arac = gt_veri.get('arac') or {}
        tekerler = gt_veri.get('tekerler') or []

        hiz_ham = gt_veri.get('hiz_ms', arac.get('hiz_ms'))
        hiz_ms = None if hiz_ham is None else float(hiz_ham)
        hareketli = True if hiz_ms is None else (abs(hiz_ms) >= self.durma_hiz_esigi_ms)

        muaf_neden = ''
        if str(yerel_durum or '').strip().lower() == 'sakiniyor':
            muaf_neden = 'sakinma'
        elif str(karar_neden or '').startswith('park'):
            muaf_neden = 'park'  # park manevrasi serit disina cikmayi gerektirir (sartname: park ayri puanlanir)
        elif bool(arac.get('kavsak')) or any(bool(tk.get('kavsak')) for tk in tekerler):
            muaf_neden = 'kavsak'

        if muaf_neden:
            onceki_aktif = self.aktif
            self._epizodu_kapat(t)
            olay = 'muaf_' + muaf_neden if onceki_aktif else ''
            self._son_olay = olay
            return {
                'sayi': int(self.sayi),
                'son_ihlal_s': self.son_ihlal_s,
                'aktif': False,
                'disari_teker': 0,
                'muaf_neden': muaf_neden,
                'hiz_ms': hiz_ms,
                'yol_disi_tekerler': [],
                'olay': olay,
                'zaman_s': round(t, 3),
            }

        ref_road_id, ref_lane_id = self._referans_serit(arac, tekerler)
        disari_adlar = []
        # Not (07.12): arac.yon_uygun'a gore 'karsi seritte' kurali denendi; gebze'de bazi kisa yol parcalarinda
        # waypoint yonu ters geldigi icin duz giden araci ihlalde sayiyordu -> kaldirildi. Bilinen sinir: karsi
        # seride GECIS yakalanir (tekerler cizgiyi asar), orada uzun sure surmek tek ihlal sayilir.
        for idx, tk in enumerate(tekerler):
            if self._teker_disarida_mi(tk, ref_road_id, ref_lane_id):
                disari_adlar.append(str(tk.get('ad') or ('teker_%d' % (idx + 1))))

        disari_teker = len(disari_adlar)
        ihlal_var = disari_teker >= 2
        olay = ''

        if not ihlal_var:
            if self.aktif:
                olay = 'ihlal_bitti'
            self._epizodu_kapat(t)
        else:
            if not self.aktif:
                self.aktif = True
                self._epizot_baslangic_s = t
                self._epizot_ihlal = 1
                self._son_guncelle_s = t
                self.sayi += 1
                self.son_ihlal_s = round(t, 3)
                olay = 'ihlal_basladi'
            else:
                if self._son_guncelle_s is not None and t > self._son_guncelle_s:
                    self.toplam_ihlal_suresi_s += (t - self._son_guncelle_s)
                self._son_guncelle_s = t
                if hareketli and self._epizot_baslangic_s is not None:
                    gecen = max(0.0, t - self._epizot_baslangic_s)
                    beklenen = 1 + int(math.floor((gecen + 1e-9) / self.ihlal_periyot_s))
                    if beklenen > self._epizot_ihlal:
                        ek = beklenen - self._epizot_ihlal
                        self._epizot_ihlal = beklenen
                        self.sayi += ek
                        self.son_ihlal_s = round(t, 3)
                        olay = 'ihlal_periyot'

        self._son_olay = olay
        return {
            'sayi': int(self.sayi),
            'son_ihlal_s': self.son_ihlal_s,
            'aktif': bool(self.aktif),
            'disari_teker': int(disari_teker),
            'muaf_neden': '',
            'hiz_ms': hiz_ms,
            'yol_disi_tekerler': disari_adlar,
            'olay': olay,
            'zaman_s': round(t, 3),
        }


if _ROS_MEVCUT:
    LATCHED = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )

    class SeritIhlalOlcerDugumu(Node):
        """/demetal/serit_gt ve /planlama/yerel_durum'u dinleyip /degerlendirme/serit_ihlal yayinlar."""

        def __init__(self):
            super().__init__('serit_ihlal_olcer')
            self.declare_parameter('gt_topic', '/demetal/serit_gt')
            self.declare_parameter('yerel_durum_topic', '/planlama/yerel_durum')
            self.declare_parameter('cikti_topic', '/degerlendirme/serit_ihlal')
            self.declare_parameter('cizgi_payi_m', 0.15)
            self.declare_parameter('ihlal_periyot_s', 10.0)
            self.declare_parameter('durma_hiz_esigi_ms', 0.10)
            self.declare_parameter('yerel_durum_zaman_asimi_s', 2.0)
            self.declare_parameter('csv_dosyasi', 'auto')

            p = lambda ad: self.get_parameter(ad).value
            self.olcer = SeritIhlalOlcer(
                cizgi_payi_m=float(p('cizgi_payi_m')),
                ihlal_periyot_s=float(p('ihlal_periyot_s')),
                durma_hiz_esigi_ms=float(p('durma_hiz_esigi_ms')),
            )
            self.yerel_durum = 'serbest'
            self.yerel_durum_wall_t = -1e9
            self.yerel_zaman_asimi_s = float(p('yerel_durum_zaman_asimi_s'))
            self._son_muaf = ''
            self._son_csv_aktif_t = -1e9
            self._ozet_yazildi = False

            csv_yol = str(p('csv_dosyasi') or '').strip()
            if csv_yol in ('', 'auto'):
                kayit_dir = os.path.expanduser('~/Desktop/Dematal-YZT-arsiv/kayitlar')
                csv_yol = os.path.join(kayit_dir, 'serit_ihlal_%s.csv' % time.strftime('%Y%m%d_%H%M%S'))
            elif csv_yol.lower() in ('none', 'yok'):
                csv_yol = ''
            else:
                csv_yol = os.path.expanduser(csv_yol)

            self.csv_yol = csv_yol
            self._csv_fp = None
            self._csv_writer = None
            if self.csv_yol:
                os.makedirs(os.path.dirname(os.path.abspath(self.csv_yol)), exist_ok=True)
                self._csv_fp = open(self.csv_yol, 'w', newline='', encoding='utf-8')
                self._csv_writer = csv.writer(self._csv_fp)
                self._csv_writer.writerow([
                    'zaman_s', 'olay', 'sayi', 'aktif', 'disari_teker',
                    'hiz_ms', 'muaf_neden', 'yol_disi_tekerler',
                ])
                self._csv_fp.flush()

            self.pub = self.create_publisher(String, str(p('cikti_topic')), LATCHED)
            self.create_subscription(String, str(p('gt_topic')), self.on_serit_gt, 10)
            self.create_subscription(String, str(p('yerel_durum_topic')), self.on_yerel_durum, 10)
            self.karar_neden = ''
            self.create_subscription(String, '/karar/durum', self.on_karar, 10)

            self._yayinla({'sayi': 0, 'son_ihlal_s': None, 'aktif': False, 'disari_teker': 0, 'muaf_neden': '', 'zaman_s': 0.0})
            self.get_logger().info(
                'serit_ihlal_olcer hazir: gt=%s -> %s (csv=%s)'
                % (p('gt_topic'), p('cikti_topic'), self.csv_yol or 'kapali')
            )

        def on_yerel_durum(self, msg: String):
            try:
                d = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(d, dict):
                self.yerel_durum = str(d.get('durum') or 'serbest').strip().lower()
                self.yerel_durum_wall_t = time.monotonic()

        def on_karar(self, msg: String):
            try:
                d = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(d, dict):
                self.karar_neden = str(d.get('neden') or '')

        def _yayinla(self, sonuc: dict):
            msg_dict = {
                'sayi': int(sonuc['sayi']),
                'son_ihlal_s': sonuc['son_ihlal_s'],
                'aktif': bool(sonuc['aktif']),
                'disari_teker': int(sonuc.get('disari_teker', 0)),
                'muaf_neden': str(sonuc.get('muaf_neden', '')),
                'zaman_s': float(sonuc.get('zaman_s', 0.0)),
            }
            self.pub.publish(String(data=json.dumps(msg_dict, ensure_ascii=False)))

        def _csv_satir_yaz(self, sonuc: dict, olay: str):
            if self._csv_writer is None:
                return
            self._csv_writer.writerow([
                '%.3f' % float(sonuc.get('zaman_s', 0.0)),
                olay,
                int(sonuc['sayi']),
                int(bool(sonuc['aktif'])),
                int(sonuc.get('disari_teker', 0)),
                '' if sonuc.get('hiz_ms') is None else ('%.2f' % float(sonuc['hiz_ms'])),
                sonuc.get('muaf_neden', ''),
                ';'.join(sonuc.get('yol_disi_tekerler') or []),
            ])
            self._csv_fp.flush()

        def on_serit_gt(self, msg: String):
            try:
                gt = json.loads(msg.data)
            except ValueError:
                return
            if not isinstance(gt, dict):
                return

            yerel = self.yerel_durum
            if time.monotonic() - self.yerel_durum_wall_t > self.yerel_zaman_asimi_s:
                yerel = 'serbest'
            now_s = self.get_clock().now().nanoseconds * 1e-9
            sonuc = self.olcer.guncelle(gt, yerel_durum=yerel, sim_zaman_s=now_s, karar_neden=self.karar_neden)
            self._yayinla(sonuc)

            olay = sonuc.get('olay', '')
            if olay in ('ihlal_basladi', 'ihlal_periyot'):
                self.get_logger().warn(
                    'Serit ihlali! sayi=%d | zaman=%.2f s | disari_teker=%d (%s)'
                    % (sonuc['sayi'], sonuc['zaman_s'], sonuc['disari_teker'],
                       ','.join(sonuc.get('yol_disi_tekerler') or []))
                )
            elif olay == 'ihlal_bitti':
                self.get_logger().info(
                    'Serit ihlali sona erdi: toplam=%d | zaman=%.2f s' % (sonuc['sayi'], sonuc['zaman_s'])
                )

            muaf = sonuc.get('muaf_neden', '')
            if muaf != self._son_muaf:
                self._son_muaf = muaf
                if not olay and muaf:
                    olay = 'muaf_' + muaf

            if olay:
                self._csv_satir_yaz(sonuc, olay)
                self._son_csv_aktif_t = sonuc['zaman_s']
            elif sonuc['aktif'] and (sonuc['zaman_s'] - self._son_csv_aktif_t >= 1.0):
                self._csv_satir_yaz(sonuc, 'ihlal_suruyor')
                self._son_csv_aktif_t = sonuc['zaman_s']

        def ozet_yaz(self):
            if self._ozet_yazildi:
                return
            self._ozet_yazildi = True
            ozet = (
                'Serit ihlali ozeti: sayi=%d | sure=%.2f s | son_ihlal_s=%s | csv=%s'
                % (
                    self.olcer.sayi,
                    self.olcer.toplam_ihlal_suresi_s,
                    'yok' if self.olcer.son_ihlal_s is None else ('%.2f' % self.olcer.son_ihlal_s),
                    self.csv_yol or 'kapali',
                )
            )
            if self._csv_writer is not None:
                self._csv_writer.writerow([
                    '%.3f' % (self.olcer._son_guncelle_s or 0.0),
                    'ozet',
                    self.olcer.sayi,
                    int(self.olcer.aktif),
                    0,
                    '',
                    '',
                    'sure=%.2f' % self.olcer.toplam_ihlal_suresi_s,
                ])
                self._csv_fp.close()
                self._csv_writer = None
                self._csv_fp = None
            if rclpy.ok():
                self.get_logger().info(ozet)
            else:
                print('[serit_ihlal_olcer] ' + ozet, flush=True)


def main(args=None):
    if not _ROS_MEVCUT:
        raise RuntimeError('rclpy bulunamadi')
    rclpy.init(args=args)
    node = SeritIhlalOlcerDugumu()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.ozet_yaz()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()

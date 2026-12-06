#!/usr/bin/env python3
"""Davranis agacini test etmek icin sahte algi yayinlayici (/algi/*).

Kullanim ornekleri:
  ros2 run mergen_davranis sahte_algi.py                        # etkilesimli tus modu
  ros2 run mergen_davranis sahte_algi.py isik kirmizi           # surekli 5 Hz yayinlar
  ros2 run mergen_davranis sahte_algi.py levha dur 4.5          # dur levhasi 4.5 m
  ros2 run mergen_davranis sahte_algi.py engel 3.0              # engel 3.0 m
  ros2 run mergen_davranis sahte_algi.py yaya true              # yaya var
  ros2 run mergen_davranis sahte_algi.py sifirla                # her seyi temizle
  ... --ros-args -p use_sim_time:=true                          # sim saati ile
"""
import argparse
import json
import math
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, Float32, String


GECERLI_LEVHALAR = (
    'yok', 'dur', 'yaya_gecidi', 'hiz_sinir_20', 'hiz_sinir_30',
    'park_yasak', 'park', 'durak', 'girilmez', 'sola_donulmez', 'saga_donulmez',
)
GECERLI_ISIKLAR = ('yok', 'kirmizi', 'sari', 'yesil')


class SahteAlgi(Node):
    def __init__(self, durum, sadece_alanlar=None):
        super().__init__('sahte_algi')
        self.durum = durum
        self.sadece_alanlar = set(sadece_alanlar) if sadece_alanlar else None
        self.pub_levha = self.create_publisher(String, '/algi/levha', 10)
        self.pub_levha_m = self.create_publisher(Float32, '/algi/levha_mesafe', 10)
        self.pub_isik = self.create_publisher(String, '/algi/isik', 10)
        self.pub_engel = self.create_publisher(Float32, '/algi/engel_mesafe', 10)
        self.pub_yaya = self.create_publisher(Bool, '/algi/yaya', 10)

        self.son_karar = ''
        self.create_subscription(String, '/karar/durum', self._on_karar, 10)

    def _on_karar(self, msg):
        try:
            d = json.loads(msg.data)
            komut = d.get('komut', {})
            self.son_karar = (
                f"{d.get('etkin_eylem', '?')} -> mod={komut.get('mod', '?')} "
                f"v={komut.get('hedef_hiz', '?')} ({d.get('neden', '')})"
            )
        except ValueError:
            self.son_karar = msg.data[:80]

    def yayinla(self):
        alanlar = self.sadece_alanlar
        if alanlar is None or 'levha' in alanlar:
            self.pub_levha.publish(String(data=self.durum['levha']))
            self.pub_levha_m.publish(Float32(data=float(self.durum['levha_mesafe'])))
        if alanlar is None or 'isik' in alanlar:
            self.pub_isik.publish(String(data=self.durum['isik']))
        if alanlar is None or 'engel' in alanlar:
            self.pub_engel.publish(Float32(data=float(self.durum['engel_mesafe'])))
        if alanlar is None or 'yaya' in alanlar:
            self.pub_yaya.publish(Bool(data=bool(self.durum['yaya'])))


def _varsayilan_durum():
    return {
        'levha': 'yok',
        'levha_mesafe': math.inf,
        'isik': 'yok',
        'engel_mesafe': math.inf,
        'yaya': False,
    }


def _durum_satiri(durum, karar):
    lm = 'inf' if not math.isfinite(durum['levha_mesafe']) else f"{durum['levha_mesafe']:.1f}m"
    em = 'inf' if not math.isfinite(durum['engel_mesafe']) else f"{durum['engel_mesafe']:.1f}m"
    return (
        f"levha={durum['levha']}({lm}) | isik={durum['isik']} | "
        f"engel={em} | yaya={durum['yaya']} || karar: {karar or '-'}"
    )


def _etkilesimli_dongu(node):
    print(
        '\n=== Sahte Algi (5 Hz, etkilesimli) ===\n'
        '  Isik   : [1] kirmizi  [2] sari  [3] yesil  [0] yok\n'
        '  Levha  : [d] dur (4m)  [y] yaya_gecidi (8m)  [h] hiz_sinir_20 (10m)\n'
        '           [g] girilmez (4m)  [k] durak (8m)  [x] levha yok\n'
        '  Engel  : [e] 4.0m / inf ac-kapa   [+]/[-] mesafeyi +-1m degistir\n'
        '  Yaya   : [p] true / false ac-kapa\n'
        '  Genel  : [r] hepsini sifirla      [q] cikis\n'
    )
    fd = sys.stdin.fileno()
    eski_ayar = termios.tcgetattr(fd)
    onceki_yazi = ''
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.yayinla()

            if select.select([sys.stdin], [], [], 0.15)[0]:
                tus = sys.stdin.read(1)
                d = node.durum
                if tus == 'q':
                    break
                elif tus == '1':
                    d['isik'] = 'kirmizi'
                elif tus == '2':
                    d['isik'] = 'sari'
                elif tus == '3':
                    d['isik'] = 'yesil'
                elif tus == '0':
                    d['isik'] = 'yok'
                elif tus == 'd':
                    d['levha'], d['levha_mesafe'] = 'dur', 4.0
                elif tus == 'y':
                    d['levha'], d['levha_mesafe'] = 'yaya_gecidi', 8.0
                elif tus == 'h':
                    d['levha'], d['levha_mesafe'] = 'hiz_sinir_20', 10.0
                elif tus == 'g':
                    d['levha'], d['levha_mesafe'] = 'girilmez', 4.0
                elif tus == 'k':
                    d['levha'], d['levha_mesafe'] = 'durak', 8.0
                elif tus == 'x':
                    d['levha'], d['levha_mesafe'] = 'yok', math.inf
                elif tus == 'e':
                    d['engel_mesafe'] = 4.0 if not math.isfinite(d['engel_mesafe']) else math.inf
                elif tus in ('+', '='):
                    if math.isfinite(d['engel_mesafe']):
                        d['engel_mesafe'] = min(50.0, d['engel_mesafe'] + 1.0)
                    elif math.isfinite(d['levha_mesafe']):
                        d['levha_mesafe'] = min(50.0, d['levha_mesafe'] + 1.0)
                elif tus == '-':
                    if math.isfinite(d['engel_mesafe']):
                        d['engel_mesafe'] = max(0.5, d['engel_mesafe'] - 1.0)
                    elif math.isfinite(d['levha_mesafe']):
                        d['levha_mesafe'] = max(0.5, d['levha_mesafe'] - 1.0)
                elif tus == 'p':
                    d['yaya'] = not d['yaya']
                elif tus == 'r':
                    node.durum.update(_varsayilan_durum())

            satir = _durum_satiri(node.durum, node.son_karar)
            if satir != onceki_yazi:
                print(f'\r{satir:<110}', end='', flush=True)
                onceki_yazi = satir
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, eski_ayar)
        print()


def _argumanlari_coz(argv):
    p = argparse.ArgumentParser(description='Sahte algi yayinlayici (/algi/*)')
    p.add_argument('--tek', action='store_true', help='Yalniz bir kez yayinla ve cik')
    sub = p.add_subparsers(dest='komut')

    sub.add_parser('etkilesimli', help='Klavye ile etkilesimli mod')
    sub.add_parser('sifirla', help='Tum algi topiclerini yok/inf/false yap')

    pi = sub.add_parser('isik', help='Trafik isigi yayinla')
    pi.add_argument('deger', choices=GECERLI_ISIKLAR)

    pl = sub.add_parser('levha', help='Trafik levhasi ve mesafesi yayinla')
    pl.add_argument('tur', choices=GECERLI_LEVHALAR)
    pl.add_argument('mesafe', nargs='?', default='5.0', help='Metre (yok icin inf)')

    pe = sub.add_parser('engel', help='Engel mesafesi yayinla')
    pe.add_argument('mesafe', help='Metre veya yok/inf')

    py = sub.add_parser('yaya', help='Yaya durumu yayinla')
    py.add_argument('deger', choices=('true', 'false', '1', '0', 'var', 'yok'))

    return p.parse_args(argv)


def main():
    temiz_argv = remove_ros_args(sys.argv)[1:]
    args = _argumanlari_coz(temiz_argv)

    rclpy.init(args=sys.argv)
    durum = _varsayilan_durum()
    alanlar = None

    if args.komut is None or args.komut == 'etkilesimli':
        node = SahteAlgi(durum, sadece_alanlar=None)
        try:
            _etkilesimli_dongu(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return

    if args.komut == 'isik':
        durum['isik'] = args.deger
        alanlar = ['isik']
    elif args.komut == 'levha':
        durum['levha'] = args.tur
        durum['levha_mesafe'] = math.inf if args.tur == 'yok' or args.mesafe in ('yok', 'inf') else float(args.mesafe)
        alanlar = ['levha']
    elif args.komut == 'engel':
        durum['engel_mesafe'] = math.inf if args.mesafe in ('yok', 'inf') else float(args.mesafe)
        alanlar = ['engel']
    elif args.komut == 'yaya':
        durum['yaya'] = args.deger in ('true', '1', 'var')
        alanlar = ['yaya']
    elif args.komut == 'sifirla':
        alanlar = None

    node = SahteAlgi(durum, sadece_alanlar=alanlar)
    try:
        if args.tek:
            node.yayinla()
            rclpy.spin_once(node, timeout_sec=0.05)
        else:
            node.get_logger().info(f'5 Hz yayinlaniyor (Ctrl-C ile durdur): {_durum_satiri(durum, "")}')
            timer = node.create_timer(0.2, node.yayinla)
            _ = timer
            node.yayinla()
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Davranis agacini test etmek icin vision_msgs tabanli sahte algi yayinlayici.

Yayinlanan konular (vision_msgs/Detection3DArray, base_link cercevesi):
  /algi/isiklar   (class_id: kirmizi|sari|yesil)
  /algi/levhalar  (class_id: dur|yaya_gecidi|hiz_sinir_20|hiz_sinir_30|...)
  /algi/engeller  (class_id: statik|arac|yaya|bilinmeyen)

Kullanim ornekleri:
  ros2 run mergen_davranis sahte_algi.py
  ros2 run mergen_davranis sahte_algi.py isik kirmizi 15.0
  ros2 run mergen_davranis sahte_algi.py levha dur 4.5
  ros2 run mergen_davranis sahte_algi.py engel 6.0 0.0 --tur arac
  ros2 run mergen_davranis sahte_algi.py yaya true 5.0 0.0
  ros2 run mergen_davranis sahte_algi.py sifirla
  ... --ros-args -p use_sim_time:=true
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose


GECERLI_LEVHALAR = (
    'yok', 'dur', 'yaya_gecidi', 'hiz_sinir_20', 'hiz_sinir_30',
    'park_yasak', 'park', 'durak', 'girilmez', 'sola_donulmez', 'saga_donulmez',
)
GECERLI_ISIKLAR = ('yok', 'kirmizi', 'sari', 'yesil')
GECERLI_ENGEL_TURLERI = ('statik', 'arac', 'yaya', 'bilinmeyen')
VARSAYILAN_BOYUTLAR = {
    'statik': (0.8, 0.8, 1.0),
    'arac': (4.0, 1.8, 1.5),
    'yaya': (0.6, 0.6, 1.7),
    'bilinmeyen': (1.0, 1.0, 1.0),
    'isik': (0.4, 0.4, 0.8),
    'levha': (0.6, 0.1, 0.8),
}


def mesafe_konum_coz(mesafe_m, y_m=0.0, on_uc_m=2.10, x_dogrudan=None, boyut_x=0.0):
    """On uca olan ileri mesafe + yanal y -> base_link (x, y) konumu."""
    if x_dogrudan is not None:
        return float(x_dogrudan), float(y_m)
    return float(on_uc_m) + float(mesafe_m) + 0.5 * float(boyut_x), float(y_m)


def detection3d_olustur(class_id, x, y, z=0.0, boyut=(0.5, 0.5, 0.5), score=1.0, stamp=None, det_id=''):
    """Tek bir vision_msgs/Detection3D nesnesi olusturur (base_link cercevesi)."""
    det = Detection3D()
    det.header.frame_id = 'base_link'
    if stamp is not None:
        det.header.stamp = stamp
    det.id = str(det_id)

    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id = str(class_id)
    hyp.hypothesis.score = float(score)
    hyp.pose.pose.position.x = float(x)
    hyp.pose.pose.position.y = float(y)
    hyp.pose.pose.position.z = float(z)
    hyp.pose.pose.orientation.w = 1.0
    det.results.append(hyp)

    det.bbox.center.position.x = float(x)
    det.bbox.center.position.y = float(y)
    det.bbox.center.position.z = float(z)
    det.bbox.center.orientation.w = 1.0
    det.bbox.size.x = float(boyut[0])
    det.bbox.size.y = float(boyut[1])
    det.bbox.size.z = float(boyut[2])
    return det


def detection3d_array_olustur(ogeler, stamp, frame_id='base_link'):
    """Verilen ogelerden vision_msgs/Detection3DArray mesaji uretir."""
    arr = Detection3DArray()
    arr.header.frame_id = frame_id
    arr.header.stamp = stamp
    for oge in ogeler:
        arr.detections.append(
            detection3d_olustur(
                class_id=oge['class_id'],
                x=oge['x'],
                y=oge['y'],
                z=oge.get('z', 0.0),
                boyut=oge.get('boyut', (0.5, 0.5, 0.5)),
                score=oge.get('score', 1.0),
                stamp=stamp,
                det_id=oge.get('id', ''),
            )
        )
    return arr


class SahteAlgi(Node):
    def __init__(self, durum, sadece_alanlar=None):
        super().__init__('sahte_algi')
        self.durum = durum
        self.sadece_alanlar = set(sadece_alanlar) if sadece_alanlar else None
        self.on_uc_m = 2.10

        self.pub_isiklar = self.create_publisher(Detection3DArray, '/algi/isiklar', 10)
        self.pub_levhalar = self.create_publisher(Detection3DArray, '/algi/levhalar', 10)
        self.pub_engeller = self.create_publisher(Detection3DArray, '/algi/engeller', 10)

        olcu_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, '/demetal/arac_olculeri', self._on_olculer, olcu_qos)
        self.son_karar = ''
        self.create_subscription(String, '/karar/durum', self._on_karar, 10)

    def _on_olculer(self, msg):
        try:
            d = json.loads(msg.data)
            val = float(d.get('on_uc_m', 0.0))
            if val > 0.0:
                self.on_uc_m = val
        except (ValueError, TypeError):
            pass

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

    def mesajlari_olustur(self, stamp=None):
        """Mevcut durumdan (isiklar_msg, levhalar_msg, engeller_msg) uretir."""
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        d = self.durum
        sc = float(d.get('score', 1.0))

        isik_ogeler = []
        if d['isik'] != 'yok' and (d.get('isik_x') is not None or math.isfinite(d['isik_mesafe'])):
            ix, iy = mesafe_konum_coz(
                d['isik_mesafe'], d.get('isik_y', 0.0), self.on_uc_m, d.get('isik_x')
            )
            isik_ogeler.append({
                'class_id': d['isik'],
                'x': ix,
                'y': iy,
                'z': 0.5,
                'boyut': VARSAYILAN_BOYUTLAR['isik'],
                'score': sc,
                'id': 'sahte_isik',
            })

        levha_ogeler = []
        if d['levha'] != 'yok' and (d.get('levha_x') is not None or math.isfinite(d['levha_mesafe'])):
            lx, ly = mesafe_konum_coz(
                d['levha_mesafe'], d.get('levha_y', 0.0), self.on_uc_m, d.get('levha_x')
            )
            levha_ogeler.append({
                'class_id': d['levha'],
                'x': lx,
                'y': ly,
                'z': 1.2,
                'boyut': VARSAYILAN_BOYUTLAR['levha'],
                'score': sc,
                'id': 'sahte_levha',
            })

        engel_ogeler = []
        if d.get('engel_x') is not None or math.isfinite(d['engel_mesafe']):
            tur = d.get('engel_tur', 'statik')
            boyut = tuple(d.get('engel_boyut') or VARSAYILAN_BOYUTLAR.get(tur, (0.8, 0.8, 1.0)))
            ex, ey = mesafe_konum_coz(
                d['engel_mesafe'], d.get('engel_y', 0.0), self.on_uc_m, d.get('engel_x'), boyut[0]
            )
            engel_ogeler.append({
                'class_id': tur,
                'x': ex,
                'y': ey,
                'z': boyut[2] * 0.5,
                'boyut': boyut,
                'score': sc,
                'id': 'sahte_engel',
            })
        if d.get('yaya'):
            boyut = VARSAYILAN_BOYUTLAR['yaya']
            ym = float(d.get('yaya_mesafe', 4.0))
            yx, yy = mesafe_konum_coz(ym, d.get('yaya_y', 0.0), self.on_uc_m, d.get('yaya_x'), boyut[0])
            engel_ogeler.append({
                'class_id': 'yaya',
                'x': yx,
                'y': yy,
                'z': boyut[2] * 0.5,
                'boyut': boyut,
                'score': sc,
                'id': 'sahte_yaya',
            })

        return (
            detection3d_array_olustur(isik_ogeler, stamp),
            detection3d_array_olustur(levha_ogeler, stamp),
            detection3d_array_olustur(engel_ogeler, stamp),
        )

    def yayinla(self):
        stamp = self.get_clock().now().to_msg()
        if stamp.sec == 0 and stamp.nanosec == 0:
            return
        isik_msg, levha_msg, engel_msg = self.mesajlari_olustur(stamp)
        alanlar = self.sadece_alanlar
        if alanlar is None or 'isik' in alanlar:
            self.pub_isiklar.publish(isik_msg)
        if alanlar is None or 'levha' in alanlar:
            self.pub_levhalar.publish(levha_msg)
        if alanlar is None or 'engel' in alanlar or 'yaya' in alanlar:
            self.pub_engeller.publish(engel_msg)


def _varsayilan_durum():
    return {
        'isik': 'yok',
        'isik_mesafe': 12.0,
        'isik_y': 0.0,
        'isik_x': None,
        'levha': 'yok',
        'levha_mesafe': math.inf,
        'levha_y': 0.0,
        'levha_x': None,
        'engel_tur': 'statik',
        'engel_mesafe': math.inf,
        'engel_y': 0.0,
        'engel_x': None,
        'engel_boyut': None,
        'yaya': False,
        'yaya_mesafe': 4.0,
        'yaya_y': 0.0,
        'yaya_x': None,
        'score': 1.0,
    }


def _durum_satiri(durum, karar):
    im = 'inf' if not math.isfinite(durum['isik_mesafe']) else f"{durum['isik_mesafe']:.1f}m"
    lm = 'inf' if not math.isfinite(durum['levha_mesafe']) else f"{durum['levha_mesafe']:.1f}m"
    em = 'inf' if not math.isfinite(durum['engel_mesafe']) else f"{durum['engel_mesafe']:.1f}m"
    yy = f"var({durum['yaya_mesafe']:.1f}m,y={durum['yaya_y']:.1f})" if durum['yaya'] else 'yok'
    return (
        f"isik={durum['isik']}({im},y={durum['isik_y']:.1f}) | "
        f"levha={durum['levha']}({lm}) | "
        f"engel={durum['engel_tur']}:{em}(y={durum['engel_y']:.1f}) | "
        f"yaya={yy} || karar: {karar or '-'}"
    )


def _etkilesimli_dongu(node):
    print(
        '\n=== Sahte Algi (vision_msgs, 5 Hz, etkilesimli) ===\n'
        '  Isik   : [1] kirmizi (12m)  [2] sari (12m)  [3] yesil (12m)  [0] yok\n'
        '  Levha  : [d] dur (4m)  [y] yaya_gecidi (8m)  [h] hiz_sinir_20 (10m)\n'
        '           [g] girilmez (4m)  [k] durak (8m)  [x] levha yok\n'
        '  Engel  : [e] statik 4m/inf  [a] arac 8m/inf  [+]/[-] mesafe +-1m  [[]/[]] y +-0.5m\n'
        '  Yaya   : [p] true / false (4m)\n'
        '  Genel  : [r] hepsini sifirla  [q] cikis\n'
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
                    d['engel_tur'] = 'statik'
                    d['engel_mesafe'] = 4.0 if not math.isfinite(d['engel_mesafe']) else math.inf
                elif tus == 'a':
                    d['engel_tur'] = 'arac'
                    d['engel_mesafe'] = 8.0 if not math.isfinite(d['engel_mesafe']) else math.inf
                elif tus in ('+', '='):
                    if math.isfinite(d['engel_mesafe']):
                        d['engel_mesafe'] = min(50.0, d['engel_mesafe'] + 1.0)
                    elif d['isik'] != 'yok' and math.isfinite(d['isik_mesafe']):
                        d['isik_mesafe'] = min(50.0, d['isik_mesafe'] + 1.0)
                    elif math.isfinite(d['levha_mesafe']):
                        d['levha_mesafe'] = min(50.0, d['levha_mesafe'] + 1.0)
                elif tus == '-':
                    if math.isfinite(d['engel_mesafe']):
                        d['engel_mesafe'] = max(0.5, d['engel_mesafe'] - 1.0)
                    elif d['isik'] != 'yok' and math.isfinite(d['isik_mesafe']):
                        d['isik_mesafe'] = max(0.5, d['isik_mesafe'] - 1.0)
                    elif math.isfinite(d['levha_mesafe']):
                        d['levha_mesafe'] = max(0.5, d['levha_mesafe'] - 1.0)
                elif tus == '[':
                    d['engel_y'] = round(d['engel_y'] + 0.5, 2)
                elif tus == ']':
                    d['engel_y'] = round(d['engel_y'] - 0.5, 2)
                elif tus == 'p':
                    d['yaya'] = not d['yaya']
                elif tus == 'r':
                    node.durum.update(_varsayilan_durum())

            satir = _durum_satiri(node.durum, node.son_karar)
            if satir != onceki_yazi:
                print(f'\r{satir:<120}', end='', flush=True)
                onceki_yazi = satir
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, eski_ayar)
        print()


def _argumanlari_coz(argv):
    p = argparse.ArgumentParser(description='Sahte algi yayinlayici (vision_msgs, /algi/*)')
    p.add_argument('--tek', action='store_true', help='Yalniz bir kez yayinla ve cik')
    sub = p.add_subparsers(dest='komut')

    sub.add_parser('etkilesimli', help='Klavye ile etkilesimli mod')
    sub.add_parser('sifirla', help='Tum algi topiclerini bosalt')

    pi = sub.add_parser('isik', help='Trafik isigi yayinla (/algi/isiklar)')
    pi.add_argument('deger', choices=GECERLI_ISIKLAR)
    pi.add_argument('mesafe', nargs='?', default='12.0', help='On uctan mesafe m (yok icin inf)')
    pi.add_argument('y', nargs='?', type=float, default=0.0, help='Yanal konum y (m, +sol)')
    pi.add_argument('--x', type=float, default=None, help='Dogrudan base_link x (m)')
    pi.add_argument('--score', type=float, default=1.0, help='Guven skoru [0..1]')

    pl = sub.add_parser('levha', help='Trafik levhasi yayinla (/algi/levhalar)')
    pl.add_argument('tur', choices=GECERLI_LEVHALAR)
    pl.add_argument('mesafe', nargs='?', default='5.0', help='On uctan mesafe m (yok icin inf)')
    pl.add_argument('y', nargs='?', type=float, default=-1.5, help='Yanal konum y (m, +sol)')
    pl.add_argument('--x', type=float, default=None, help='Dogrudan base_link x (m)')
    pl.add_argument('--score', type=float, default=1.0, help='Guven skoru [0..1]')

    pe = sub.add_parser('engel', help='Engel yayinla (/algi/engeller)')
    pe.add_argument('mesafe', help='On uctan mesafe m veya yok/inf')
    pe.add_argument('y', nargs='?', type=float, default=0.0, help='Yanal konum y (m, +sol)')
    pe.add_argument('--tur', choices=GECERLI_ENGEL_TURLERI, default='statik', help='Engel sinifi')
    pe.add_argument('--x', type=float, default=None, help='Dogrudan base_link x (m)')
    pe.add_argument('--boyut', default='', help='x,y,z boyut (m)')
    pe.add_argument('--score', type=float, default=1.0, help='Guven skoru [0..1]')

    py = sub.add_parser('yaya', help='Yaya engeli yayinla (/algi/engeller)')
    py.add_argument('deger', choices=('true', 'false', '1', '0', 'var', 'yok'))
    py.add_argument('mesafe', nargs='?', type=float, default=4.0, help='On uctan mesafe m')
    py.add_argument('y', nargs='?', type=float, default=0.0, help='Yanal konum y (m, +sol)')
    py.add_argument('--x', type=float, default=None, help='Dogrudan base_link x (m)')
    py.add_argument('--score', type=float, default=1.0, help='Guven skoru [0..1]')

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
        durum['isik_mesafe'] = math.inf if args.deger == 'yok' or args.mesafe in ('yok', 'inf') else float(args.mesafe)
        durum['isik_y'] = float(args.y)
        durum['isik_x'] = args.x
        durum['score'] = float(args.score)
        alanlar = ['isik']
    elif args.komut == 'levha':
        durum['levha'] = args.tur
        durum['levha_mesafe'] = math.inf if args.tur == 'yok' or args.mesafe in ('yok', 'inf') else float(args.mesafe)
        durum['levha_y'] = float(args.y)
        durum['levha_x'] = args.x
        durum['score'] = float(args.score)
        alanlar = ['levha']
    elif args.komut == 'engel':
        durum['engel_tur'] = args.tur
        durum['engel_mesafe'] = math.inf if args.mesafe in ('yok', 'inf') else float(args.mesafe)
        durum['engel_y'] = float(args.y)
        durum['engel_x'] = args.x
        if args.boyut:
            durum['engel_boyut'] = tuple(float(p) for p in args.boyut.split(','))
        durum['score'] = float(args.score)
        alanlar = ['engel']
    elif args.komut == 'yaya':
        durum['yaya'] = args.deger in ('true', '1', 'var')
        durum['yaya_mesafe'] = float(args.mesafe)
        durum['yaya_y'] = float(args.y)
        durum['yaya_x'] = args.x
        durum['score'] = float(args.score)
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

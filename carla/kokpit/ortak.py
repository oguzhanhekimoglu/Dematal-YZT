# -*- coding: utf-8 -*-
"""(Arkadasin panelinden, carla/panel -> carla/kokpit 06.12.2026) Ortak sabitler ve yardımcıları (yollar, ayarlar, araçlar, senaryo şablonu)."""
import json
import os

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PANEL = os.path.join(KOK, 'kokpit')        # 06.12.2026: arkadasin panelinden kokpite tasindi
SENARYOLAR = os.path.join(KOK, 'senaryolar')
KAYITLAR = os.path.join(KOK, 'veri', 'kayitlar')
ONBELLEK = os.path.join(PANEL, 'onbellek')
GORSELLER = os.path.join(PANEL, 'gorseller')
ROTALAR = os.path.join(KOK, 'ros2_ws', 'src', 'demetal_lane', 'rotalar')
AYARLAR = json.load(open(os.path.join(KOK, 'sim', 'ayarlar.json'), encoding='utf-8'))

ARACLAR = {
    'demetal': ('Demetal Robotaksi', 'vehicle.demetal.robotaksi'),
    'beemobs': ('Beemobs Bee1', 'vehicle.beemobs.bee1'),
}
ROL = 'panel_engel'                  # panelin oluşturduğu aktörlerin role_name'i
SIK_ENGELLER = [
    'static.prop.sm_engel_duba', 'static.prop.sm_duba', 'static.prop.trafficcone01',
    'static.prop.constructioncone', 'static.prop.streetbarrier', 'static.prop.sm_engel_subariyeri_kirmizi',
    'static.prop.sm_engel_subariyeri_beyaz', 'static.prop.warningconstruction', 'static.prop.trafficwarning',
    'static.prop.barrel', 'static.prop.box01', 'static.prop.ironplank',
]
VARSAYILAN_BOYUT = {'static': (0.6, 0.6), 'vehicle': (4.5, 2.0), 'walker': (0.6, 0.6)}  # uzunluk, genişlik (m)


def yeni_senaryo():
    x, y, yaw = [float(v) for v in AYARLAR['surus_baslangic'].split(',')]
    yaw = 139.0     # start yönü (v3 OKU.md'deki -41'in 180° tersi; 29.11.2026 kullanıcı isteği)
    return {'surum': 1, 'ad': 'yeni_senaryo', 'aciklama': '', 'arac': 'demetal', 'harita': AYARLAR['harita'],
            'hava': AYARLAR['hava'], 'hedef_hiz': 3.0, 'baslangic': [x, y, yaw], 'engeller': []}


def sunucu_durumu():
    """Çalışan CARLA sunucusu: None | 'pencereli' | 'ekransız'."""
    satirlar = []
    for d in os.listdir('/proc'):           # pgrep -f çağıran kabukla da eşleşir; argv[0]'a bak
        if not d.isdigit():
            continue
        try:
            argv = open('/proc/%s/cmdline' % d, 'rb').read().split(b'\0')
        except OSError:
            continue
        if os.path.basename(argv[0].decode('utf-8', 'replace')) == 'CarlaUE4-Linux-Shipping':
            satirlar.append(b' '.join(argv).decode('utf-8', 'replace'))
    if not satirlar:
        return None
    return 'ekransız' if any('-RenderOffScreen' in l for l in satirlar) else 'pencereli'


def yaw_norm(a):
    return (a + 180.0) % 360.0 - 180.0

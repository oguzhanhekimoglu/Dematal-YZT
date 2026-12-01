#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GebzeSim Linux başlatıcısı (Windows gebze_baslatici.py'nin sunucu kısmının karşılığı).

  python3 sim_baslat.py                  # ayarlar.json'daki kalite (Yuksek = Epic'in bir altı)
  python3 sim_baslat.py --kalite Orta    # Dusuk | Orta | Yuksek | Epic
  python3 sim_baslat.py --durdur

Yaptıkları (Windows başlatıcısıyla aynı sırada):
  1) Kalite ön ayarının cvar'ları + t.MaxFPS -> kullanıcı Engine.ini [SystemSettings]
     (~/.config/Epic/CarlaUE4/Saved/Config/LinuxNoEditor/Engine.ini; bu bölüm betiğe
     aittir, diğer bölümlere dokunulmaz, ilk hali Engine.ini.orijinal)
  2) CarlaUE4.sh -quality-level=<Low|Epic> -ResX -ResY -windowed -nosound
  3) Port açılınca gebze haritası (yüklü değilse) ve hava ön ayarı
Sunucu çıktısı: carla/veri/loglar/carla_<saat>.log (repo icinde, git'e girmez)
"""
import argparse
import json
import os
import re
import socket
import subprocess
import sys
import time

BURASI = os.path.dirname(os.path.abspath(__file__))
CARLA = os.environ.get('CARLA_ROOT', os.path.expanduser('~/carla'))
ENGINE_INI = os.path.expanduser('~/.config/Epic/CarlaUE4/Saved/Config/LinuxNoEditor/Engine.ini')
LOGLAR = os.path.join(os.path.dirname(BURASI), 'veri', 'loglar')


def log(s):
    print('[sim] ' + s, flush=True)


def port_acik(port):
    s = socket.socket()
    s.settimeout(1)
    try:
        s.connect(('127.0.0.1', port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def sunucu_pid():
    """Yalnız çalıştırılabilir dosyası CarlaUE4-Linux-Shipping olan süreçler. `pgrep -f` KULLANMA:
    komut satırında bu metni içeren çağıran kabuk da eşleşip öldürülüyordu."""
    pidler = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            argv0 = open('/proc/%s/cmdline' % d, 'rb').read().split(b'\0')[0].decode('utf-8', 'replace')
        except OSError:
            continue
        if os.path.basename(argv0) == 'CarlaUE4-Linux-Shipping':
            pidler.append(int(d))
    return pidler


def engine_ini_yaz(cvar):
    """[SystemSettings] bölümü bu betiğe aittir ve her açılışta baştan yazılır (UE kapanırken
    dosyayı yeniden yazıp yorumları sildiği için işaret satırı kullanılamıyor). Dosyanın
    ilk hali bir kez Engine.ini.orijinal olarak yedeklenir; diğer bölümlere dokunulmaz."""
    os.makedirs(os.path.dirname(ENGINE_INI), exist_ok=True)
    eski = open(ENGINE_INI, encoding='utf-8', errors='replace').read() if os.path.isfile(ENGINE_INI) else ''
    if eski and not os.path.isfile(ENGINE_INI + '.orijinal'):
        open(ENGINE_INI + '.orijinal', 'w', encoding='utf-8').write(eski)
    eski = re.sub(r'(?ms)^\[SystemSettings\]\n.*?(?=^\[|\Z)', '', eski)
    blok = ['[SystemSettings]'] + ['%s=%s' % kv for kv in sorted(cvar.items())]
    open(ENGINE_INI, 'w', encoding='utf-8').write(eski.rstrip('\n') + '\n\n' + '\n'.join(blok) + '\n')
    log('Engine.ini [SystemSettings]: ' + ', '.join('%s=%s' % kv for kv in sorted(cvar.items())))


def harita_ve_hava(a, port):
    import carla
    c = carla.Client('127.0.0.1', port)
    c.set_timeout(120.0)
    w = c.get_world()
    if a['harita'].lower() not in w.get_map().name.lower():
        hedef = [m for m in c.get_available_maps() if a['harita'].lower() in m.lower()]
        if not hedef:
            sys.exit('"%s" haritası yok: %s' % (a['harita'], c.get_available_maps()))
        log('harita yükleniyor: ' + hedef[0])
        w = c.load_world(hedef[0])
    log('harita: ' + w.get_map().name)
    on = a['hava_on_ayarlari'].get(a['hava'], {})
    if 'carla' in on:
        wp = getattr(carla.WeatherParameters, on['carla'])
    else:
        wp = w.get_weather()
        for k, v in on.get('parametreler', {}).items():
            if hasattr(wp, k):
                setattr(wp, k, float(v))
    w.set_weather(wp)
    log('hava: %s (%s)' % (a['hava'], on.get('aciklama', '')))


def main():
    a = json.load(open(os.path.join(BURASI, 'ayarlar.json'), encoding='utf-8'))
    ap = argparse.ArgumentParser()
    ap.add_argument('--kalite', default=a['kalite'], choices=list(a['kalite_on_ayarlari']))
    ap.add_argument('--hava', default=a['hava'], choices=list(a['hava_on_ayarlari']))
    ap.add_argument('--fps', type=int, default=a['fps_siniri'])
    ap.add_argument('--cozunurluk', default='1280x720')
    ap.add_argument('--ekransiz', action='store_true')
    ap.add_argument('--port', type=int, default=a['port'])
    ap.add_argument('--durdur', action='store_true')
    o = ap.parse_args()
    a['hava'] = o.hava

    if o.durdur:
        for p in sunucu_pid():
            os.kill(p, 15)
        log('sunucu durduruldu')
        return
    if sunucu_pid() or port_acik(o.port):
        sys.exit('Sunucu zaten çalışıyor; önce: python3 %s --durdur' % sys.argv[0])

    on = a['kalite_on_ayarlari'][o.kalite]
    cvar = dict(on.get('cvar', {}))
    if o.fps:
        cvar['t.MaxFPS'] = o.fps
    engine_ini_yaz(cvar)

    w, h = o.cozunurluk.lower().split('x')
    arg = [os.path.join(CARLA, 'CarlaUE4.sh'), '-carla-rpc-port=%d' % o.port,
           '-quality-level=' + on['quality_level'], '-ResX=' + w, '-ResY=' + h, '-nosound',
           '-RenderOffScreen' if o.ekransiz else '-windowed',
           # aynı cvar'lar komut satırından da (hangisinin okunduğu bu derlemede doğrulanamadı).
           # NOT: t.MaxFPS bu Linux derlemesinde etkisiz (ölçüldü: ~250-340 FPS); kararlı
           # simülasyon için köprü senkron modda çalışır.
           '-ExecCmds=' + ', '.join('%s %s' % kv for kv in sorted(cvar.items()))]
    os.makedirs(LOGLAR, exist_ok=True)
    yol = os.path.join(LOGLAR, 'carla_%s.log' % time.strftime('%Y%m%d_%H%M%S'))
    log('kalite %s (%s), %s, log: %s' % (o.kalite, on['quality_level'], ' '.join(arg[1:]), yol))
    # [Demetal-YZT, 01.12.2026] Hibrit grafikli laptop (prime on-demand): pencereli sunucu Vulkan Intel surucusunu de
    # yukleyince VK_ERROR_DEVICE_LOST ile 2 kez coktu (ekransizda hic). Vulkan'a yalniz NVIDIA'yi goster.
    env = os.environ.copy()
    nv = '/usr/share/vulkan/icd.d/nvidia_icd.json'
    if os.path.exists(nv):
        env.setdefault('VK_ICD_FILENAMES', nv)
        env.setdefault('__NV_PRIME_RENDER_OFFLOAD', '1')
    proc = subprocess.Popen(arg, stdout=open(yol, 'w'), stderr=subprocess.STDOUT, cwd=CARLA, start_new_session=True,
                            env=env)

    t0 = time.time()
    while not port_acik(o.port):
        if time.time() - t0 > a['sunucu_bekleme_sn']:
            sys.exit('port %d açılmadı, log: %s' % (o.port, yol))
        if proc.poll() is not None:   # CarlaUE4.sh motor kapanınca çıkar
            sys.exit('sunucu kapandı (çıkış kodu %s), log: %s' % (proc.returncode, yol))
        time.sleep(2)
    log('port açık (%.0f sn)' % (time.time() - t0))
    harita_ve_hava(a, o.port)
    log('hazır')


if __name__ == '__main__':
    main()

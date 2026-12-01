#!/usr/bin/env python3
"""CARLA Bilisim Vadisi: aracimizi GEOJSON rotasinda otonom surer (ROS'suz, ogrenme amacli).

  ~/.venvs/carla/bin/python otonom_surus.py [--rota birincitur] [--hiz 3.0] [--ld_min 3.0] [--ld_k 0.8]

Zincir (her 50 ms):
  1. KONUM   : CARLA'dan aracin GERCEK konumu (kusursuz lokalizasyon = "hile"; sonra bizim EKF gelecek)
  2. ROTA    : arkadasin rota.py'si (GEOJSON gorev noktalari -> A* -> 1 m aralikli waypoint)
  3. DIREKSIYON: arkadasin waypoint_takip.py'si (Pure Pursuit: delta = atan(2 L sin a / Ld), Ld = ld_min + ld_k * hiz)
  4. GAZ/FREN: PI hiz kontrolu (hedef hiz - gercek hiz)
Ciktilar: ekranda her saniye durum; sonda yanal hata ozeti; --kayit ile CSV.
Sunucu acik olmali: sim/sim_baslat.py
"""
import argparse
import csv
import math
import os
import sys
import time

import carla

PAKET = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'ros2_ws', 'src', 'demetal_lane')
sys.path.insert(0, PAKET)
from demetal_lane.waypoint_takip import WaypointTakip  # noqa: E402  (arkadasin kodu, ROS'suz)

START = (-0.31, 1.24, 139.0)   # Gebze start: x, y (CARLA m), yaw (derece). README: 139 dogru yon


def arka_aks_yerel(arac):
    """Arka aks ortasi, aracin kendi cercevesinde (bizim base_link'imizin karsiligi)."""
    M = arac.get_transform().get_inverse_matrix()
    tek = []
    for w in arac.get_physics_control().wheels:          # teker konumlari dunya cercevesinde, cm
        p = [w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0]
        tek.append([sum(M[r][c] * p[c] for c in range(4)) for r in range(3)])
    tek.sort(key=lambda t: t[0])                         # en geride kalan iki teker = arka
    arka, on = tek[:2], tek[2:]
    ax = (arka[0][0] + arka[1][0]) / 2.0
    L = (on[0][0] + on[1][0]) / 2.0 - ax                 # dingil mesafesi
    return ax, (arka[0][1] + arka[1][1]) / 2.0, L


def start_noktasi(cmap):
    """START'a en yakin, yonu uyan serit noktasi (ayni yerde ters yonlu yol da var)."""
    loc = carla.Location(x=START[0], y=START[1])
    aday = [w for w in cmap.generate_waypoints(0.5) if w.transform.location.distance(loc) < 2.0]
    fark = lambda w: abs((w.transform.rotation.yaw - START[2] + 180) % 360 - 180)  # noqa: E731
    wp = min(aday, key=lambda w: (fark(w) > 30, w.transform.location.distance(loc)))
    t = wp.transform
    t.location.z += 0.5
    return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rota', default='birincitur', help='birincitur | ikincitur | ucuncutur')
    ap.add_argument('--hiz', type=float, default=3.0, help='hedef hiz m/s (3 = ~11 km/h)')
    ap.add_argument('--ld_min', type=float, default=3.0, help='Pure Pursuit en kisa bakma mesafesi (m)')
    ap.add_argument('--ld_k', type=float, default=0.8, help='bakma mesafesinin hiza bagli kismi (s)')
    ap.add_argument('--kayit', default='', help='CSV dosyasi (bos = kaydetme)')
    ap.add_argument('--sure', type=float, default=600.0, help='en fazla bu kadar sim saniyesi')
    a = ap.parse_args()

    istemci = carla.Client('127.0.0.1', 2000)
    istemci.set_timeout(30.0)
    dunya = istemci.get_world()
    cmap = dunya.get_map()
    eski = dunya.get_settings()
    arac = sensor = None
    kayit, takip, sim_t = [], None, 0.0
    try:
        # SENKRON MOD: sunucu biz "tick" deyince 50 ms ilerler -> her adimda kontrol tam bir kez calisir
        ayar = dunya.get_settings()
        ayar.synchronous_mode, ayar.fixed_delta_seconds = True, 0.05
        dunya.apply_settings(ayar)

        bp = dunya.get_blueprint_library().find('vehicle.demetal.robotaksi')
        bp.set_attribute('role_name', 'otonom')
        arac = dunya.spawn_actor(bp, start_noktasi(cmap))
        carpisma = []                                     # carpisma sensoru: neye, ne zaman
        sensor = dunya.spawn_actor(dunya.get_blueprint_library().find('sensor.other.collision'),
                                   carla.Transform(), attach_to=arac)
        sensor.listen(lambda e: carpisma.append(e.other_actor.type_id))
        for _ in range(20):                               # araç yere otursun
            dunya.tick()

        ax, ay, L = arka_aks_yerel(arac)
        max_steer = max(w.max_steer_angle for w in arac.get_physics_control().wheels)

        def arka_aks():
            t = arac.get_transform()
            p = t.transform(carla.Location(x=ax, y=ay))
            return p.x, p.y, t.rotation.yaw

        # ROTA: arkadasin planlayicisi (GEOJSON -> A* -> waypoint'ler)
        P = {'target_speed': a.hiz, 'wp_lookahead_min': a.ld_min, 'wp_lookahead_k': a.ld_k,
             'wp_yanal_ivme': 1.5, 'wp_fren_ivme': 1.0, 'wp_min_hiz': 0.8, 'wp_bitis_m': 1.0}
        x, y, yaw = arka_aks()
        t0 = time.time()
        takip = WaypointTakip(cmap, os.path.join(PAKET, 'rotalar', a.rota + '.geojson'), x, y, yaw, L, P)
        print('rota %s: %d nokta, %.0f m, dingil %.2f m, max direksiyon %.0f deg (plan %.1f s)'
              % (a.rota, len(takip.xy), takip.uzunluk, L, max_steer, time.time() - t0))
        for u in takip.uyarilar:
            print('  uyari:', u)
        for i in range(0, len(takip.xy), 3):              # rotayi sunucu penceresine ciz (yesil noktalar)
            dunya.debug.draw_point(carla.Location(x=float(takip.xy[i][0]), y=float(takip.xy[i][1]), z=0.3),
                                   0.08, carla.Color(0, 200, 0), life_time=0.0)

        izleyici = dunya.get_spectator()
        steer, integral, dt = 0.0, 0.0, 0.05
        kayit = []
        sim_t, durgun = 0.0, 0.0
        if a.kayit:                                       # rotanin kendisi (ciz/karsilastir icin)
            with open(a.kayit.replace('.csv', '_rota.csv'), 'w', newline='') as f:
                csv.writer(f).writerows([['x', 'y']] + [[float(px), float(py)] for px, py in takip.xy])
        while sim_t < a.sure:
            dunya.tick()
            sim_t += dt
            # 1. KONUM (kusursuz)
            x, y, yaw = arka_aks()
            vv = arac.get_velocity()
            hiz = math.hypot(vv.x, vv.y)
            # 2-3. ROTA + PURE PURSUIT -> direksiyon acisi (derece, + sag) ve hedef hiz
            delta, v_hedef = takip.adim(x, y, yaw, hiz)
            if carpisma:
                print('t=%.1f s CARPISMA: %s (yanal hata %+.2f m) -> durduruldu' % (sim_t, carpisma[0], takip.yanal_hata))
                break
            durgun = durgun + dt if (hiz < 0.1 and sim_t > 5 and not takip.bitti) else 0.0
            if durgun > 5.0:
                print('t=%.1f s TAKILDI: 5 s hareket yok -> durduruldu' % sim_t)
                break
            c = carla.VehicleControl()
            if takip.bitti:
                c.brake, c.hand_brake = 1.0, hiz < 0.1
                arac.apply_control(c)
                if hiz < 0.05:
                    break
                continue
            # direksiyon: aciyi [-1, 1] komutuna cevir, saniyede en fazla 1.5 birim donsun (gercek motor gibi)
            hedef = max(-1.0, min(1.0, delta / max_steer))
            steer += max(-1.5 * dt, min(1.5 * dt, hedef - steer))
            # 4. HIZ: PI kontrol
            hata = v_hedef - hiz
            integral = max(-5.0, min(5.0, integral + hata * dt))
            u = 0.25 * hata + 0.05 * integral
            c.steer = steer
            c.throttle, c.brake = (min(u, 0.6), 0.0) if u >= 0 else (0.0, min(-u, 1.0))
            arac.apply_control(c)

            hx, hy = takip.hedef_xy                       # Pure Pursuit'in baktigi nokta (kirmizi)
            dunya.debug.draw_point(carla.Location(x=float(hx), y=float(hy), z=0.6), 0.15,
                                   carla.Color(255, 0, 0), life_time=0.1)
            t = arac.get_transform()                      # kamera araci arkadan izlesin
            r = math.radians(t.rotation.yaw)
            izleyici.set_transform(carla.Transform(
                carla.Location(x=t.location.x - 10 * math.cos(r), y=t.location.y - 10 * math.sin(r), z=6),
                carla.Rotation(pitch=-20, yaw=t.rotation.yaw)))
            kayit.append((round(sim_t, 2), x, y, yaw, hiz, v_hedef, delta, takip.yanal_hata, takip.kalan))
            if int(sim_t / dt) % 20 == 0:
                gorev, kalan_g = takip.gorev_durumu()
                print('t=%5.1f s  hiz %.1f/%.1f m/s  direksiyon %+5.1f deg  yanal hata %+.2f m  kalan %4.0f m  sonraki %s (%.0f m)'
                      % (sim_t, hiz, v_hedef, delta, takip.yanal_hata, takip.kalan, gorev, kalan_g))

    finally:
        if kayit:
            yh = [abs(k[7]) for k in kayit]
            if yh:
                print('\nOZET: %.0f s, rota %s, yanal hata ort %.2f m, max %.2f m, %%95 %.2f m, bitti=%s'
                      % (sim_t, 'tamam' if takip.bitti else 'YARIM', sum(yh) / len(yh), max(yh),
                         sorted(yh)[int(0.95 * (len(yh) - 1))], takip.bitti))
            if a.kayit:
                with open(a.kayit, 'w', newline='') as f:
                    w = csv.writer(f)
                    w.writerow(['t', 'x', 'y', 'yaw', 'hiz', 'v_hedef', 'direksiyon_deg', 'yanal_hata', 'kalan'])
                    w.writerows(kayit)
                print('kayit:', a.kayit)
        # senkron modu MUTLAKA geri al: yoksa sunucu donmus kalir
        try:
            dunya.apply_settings(eski)
            if sensor is not None:
                sensor.destroy()
            if arac is not None:
                arac.destroy()
        except RuntimeError as e:
            print('sunucuya ulasilamadi (kapanmis olabilir):', e)


if __name__ == '__main__':
    main()

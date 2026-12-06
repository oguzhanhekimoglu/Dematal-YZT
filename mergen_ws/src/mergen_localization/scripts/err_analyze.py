#!/usr/bin/env python3
"""err_record.py kaydindan hata zaman serisi analizi (SIM; GT var).

  ros2 run mergen_localization err_analyze.py <kayit.csv[.gz]> [--csv cikti.csv]

Sorular:
 1) Yayin hizlari ve iletim gecikmesi (recv - stamp) her topic icin.
 2) Hata GOVDE CERCEVESINDE: ileri/geri (along) ve yanal (lateral), + yon hatasi.
    map ile Gazebo dunyasi arasindaki sabit fark, tum kosu uzerinden rijit 2D hizalama ile atilir.
 3) GECIKME testi: tahmin(t) en cok GT(t - dt) ile mi ortusuyor? Along hatasi ~ hiz * dt mi?
 4) GPS fazi: hata son GPS guncellemesinden beri gecen sureye gore buyuyor mu (testere disi)?
 5) Yanal hata: yon hatasindan mi (front_tip'te L * dpsi) yoksa konum kaymasindan mi?
"""
import argparse
import csv
import gzip
import math
from collections import defaultdict

import numpy as np


def load(path):
    d = defaultdict(list)
    with (gzip.open(path, 'rt') if path.endswith('.gz') else open(path)) as f:
        for r in csv.DictReader(f):
            t = r['topic']
            if t == '/gps/fix':
                d[t].append((float(r['stamp']), float(r['recv'])))
            else:
                d[t].append(tuple(float(r[k]) for k in ('stamp', 'recv', 'x', 'y', 'yaw', 'vx', 'wz')))
    out = {}
    for k, v in d.items():
        a = np.array(v)
        out[k] = a[np.argsort(a[:, 0])]
    return out


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def gt_interp(gt, t):
    """GT'yi t anlarina interpolasyon: x, y, yaw, hiz, yaw hizi."""
    ts = gt[:, 0]
    x = np.interp(t, ts, gt[:, 2])
    y = np.interp(t, ts, gt[:, 3])
    yaw_u = np.unwrap(gt[:, 4])
    yaw = wrap(np.interp(t, ts, yaw_u))
    dt = np.gradient(ts)
    dt[dt <= 0] = 1e-3
    spd = np.hypot(np.gradient(gt[:, 2]) / dt, np.gradient(gt[:, 3]) / dt)
    wz = np.gradient(yaw_u) / dt
    return x, y, yaw, np.interp(t, ts, spd), np.interp(t, ts, wz)


def rigid_fit(src, dst):
    """dst ~ R src + t (2D Kabsch). Donus: (R, t, aci_deg)."""
    ms, md = src.mean(0), dst.mean(0)
    h = (src - ms).T @ (dst - md)
    u, _, vt = np.linalg.svd(h)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[1] *= -1
        r = vt.T @ u.T
    return r, md - r @ ms, math.degrees(math.atan2(r[1, 0], r[0, 0]))


def body_err(est, gt_xy, gt_yaw, r, tr):
    """Tahmini dunyaya tasi, GT govde cercevesinde hata (along, lateral) ve yon hatasi."""
    p = (r @ est[:, 2:4].T).T + tr
    rot = math.atan2(r[1, 0], r[0, 0])
    dx, dy = p[:, 0] - gt_xy[:, 0], p[:, 1] - gt_xy[:, 1]
    c, s = np.cos(gt_yaw), np.sin(gt_yaw)
    return c * dx + s * dy, -s * dx + c * dy, wrap(est[:, 4] + rot - gt_yaw)


def rates(d):
    print('\n== 1) Yayin hizi ve iletim gecikmesi (sim saati) ==')
    print(f"{'topic':26} {'n':>6} {'Hz':>6} {'dt med':>8} {'dt max':>8} {'recv-stamp med/max [ms]':>24}")
    for k in sorted(d):
        a = d[k]
        if len(a) < 2:
            print(f'{k:26} {len(a):6d} (yetersiz ornek)')
            continue
        dts = np.diff(a[:, 0])
        dts = dts[dts > 0]
        lat = (a[:, 1] - a[:, 0]) * 1000
        span = a[-1, 0] - a[0, 0]
        if span <= 0 or not len(dts):
            print(f'{k:26} {len(a):6d} (zaman araligi 0)')
            continue
        print(f'{k:26} {len(a):6d} {len(a) / span:6.1f} {np.median(dts) * 1000:6.1f}ms {dts.max() * 1000:6.0f}ms'
              f' {np.median(lat):11.1f} / {lat.max():6.1f}')


def best_lag(est, gt, r, tr, mask):
    """Tahmin(t) ile GT(t - dt) arasindaki konum hatasini en kucukleyen dt."""
    p = (r @ est[mask, 2:4].T).T + tr
    t = est[mask, 0]
    res = []
    for dt in np.arange(-0.3, 0.3001, 0.005):
        gx = np.interp(t - dt, gt[:, 0], gt[:, 2])
        gy = np.interp(t - dt, gt[:, 0], gt[:, 3])
        res.append((dt, float(np.sqrt(np.mean((p[:, 0] - gx) ** 2 + (p[:, 1] - gy) ** 2)))))
    return min(res, key=lambda x: x[1]), res


def analyze(d, csv_out, front):
    if '/base_pose_ground_truth' not in d or len(d['/base_pose_ground_truth']) < 2:
        print('HATA: /base_pose_ground_truth verisi yok, analiz yapilamadi.')
        return
    gt = d['/base_pose_ground_truth']
    rates(d)
    r = tr = None
    if '/odometry/global' in d and len(d['/odometry/global']) >= 3:
        ref = d['/odometry/global']
        gx, gy, _, _, _ = gt_interp(gt, ref[:, 0])
        r, tr, ang = rigid_fit(ref[:, 2:4], np.c_[gx, gy])
        print(f'\nmap -> dunya hizalamasi (global EKF ile): donme {ang:+.3f} deg, oteleme ({tr[0]:+.3f}, {tr[1]:+.3f}) m')
    else:
        print('\nNot: /odometry/global verisi yok (gps:=false?): map hizalamasi ve global analiz atlandi.')

    rows = {}
    print('\n== 2-3) Govde cercevesinde hata ve gecikme (hareket halinde, hiz > 1 m/s) ==')
    print(f"{'kaynak':18} {'along ort/std/max':>22} {'lateral ort/std/max':>22} {'yon ort/std':>14}"
          f" {'along~hiz egim':>15} {'en iyi dt':>10} {'rmse dt=0 -> dt*':>18}")
    for k in ('/odometry/global', '/odometry/gps', '/odometry/local'):
        if k not in d or len(d[k]) < 2:
            continue
        if k != '/odometry/local' and r is None:
            continue
        e = d[k]
        x, y, yaw, spd, wz = gt_interp(gt, e[:, 0])
        if k == '/odometry/local':   # odom cercevesi baslangic pozunda dogar: ona hizala (kayma = hata)
            a0 = yaw[0] - e[0, 4]
            rr = np.array([[math.cos(a0), -math.sin(a0)], [math.sin(a0), math.cos(a0)]])
            tt = np.array([x[0], y[0]]) - rr @ e[0, 2:4]
        else:
            rr, tt = r, tr
        al, la, ye = body_err(e, np.c_[x, y], yaw, rr, tt)
        mv = spd > 1.0
        if mv.sum() == 0:
            print(f'{k:18} (hareketli ornek yok, hiz > 1 m/s)')
            rows[k] = (e[:, 0], al, la, ye, spd, wz)
            continue
        # along = -spd * dt modeli: tahmin geride kaliyorsa along < 0
        slope = np.polyfit(spd[mv], al[mv], 1)[0] if mv.sum() > 10 else float('nan')
        (dt_b, rm_b), res = best_lag(e, gt, rr, tt, mv)
        rm0 = [v for t_, v in res if abs(t_) < 1e-9][0]
        yd = np.degrees(ye[mv]) if k != '/odometry/gps' else np.full(mv.sum(), np.nan)
        print(f'{k:18} {al[mv].mean():+7.3f}/{al[mv].std():.3f}/{np.abs(al[mv]).max():.3f}'
              f'   {la[mv].mean():+7.3f}/{la[mv].std():.3f}/{np.abs(la[mv]).max():.3f}'
              f'   {yd.mean():+5.2f}/{yd.std():.2f}d'
              f'   {slope * 1000:+7.1f} ms     {dt_b * 1000:+5.0f} ms   {rm0:.3f} -> {rm_b:.3f}')
        rows[k] = (e[:, 0], al, la, ye, spd, wz)

    if '/odometry/global' not in rows:
        return

    # 4) GPS fazi: global hatanin, son /odometry/gps olcumunden beri gecen sureyle iliskisi
    t_g, al, la, ye, spd, wz = rows['/odometry/global']
    if '/odometry/gps' in d and len(d['/odometry/gps']):
        gps_t = d['/odometry/gps'][:, 0]
        idx = np.searchsorted(gps_t, t_g, side='right') - 1
        since = np.where(idx >= 0, t_g - gps_t[np.clip(idx, 0, None)], np.nan)
        mv = spd > 1.0
        print('\n== 4) GPS fazi (global EKF, hareket halinde) ==')
        print(f"{'son GPS olcumunden beri':>24} {'n':>5} {'|hata| ort':>11} {'along ort':>10} {'lateral ort':>12}")
        for lo, hi in ((0, 0.02), (0.02, 0.06), (0.06, 0.1), (0.1, 0.15), (0.15, 0.3), (0.3, 9)):
            m = mv & (since >= lo) & (since < hi)
            if m.sum():
                print(f'{lo * 1000:9.0f} - {hi * 1000:5.0f} ms  {m.sum():5d} {np.hypot(al[m], la[m]).mean():10.3f} m'
                      f' {al[m].mean():+9.3f} {la[m].mean():+11.3f}')
    else:
        since = np.full(len(t_g), np.nan)
        mv = spd > 1.0
        print('\n== 4) GPS fazi ==\n/odometry/gps verisi yok, atlandi.')

    # 5) Yanal hata: konum mu, yon mu? front_tip yanal hatasi = la + L*sin(dpsi)
    print('\n== 5) Yanal hatanin kaynagi (global EKF, hareket halinde) ==')
    ft_la = la + front * np.sin(ye)
    turn = np.abs(wz) > 0.05
    for name, m in (('duz', mv & ~turn), ('viraj', mv & turn)):
        if m.sum():
            print(f'{name:6} n={m.sum():4d}  base_link yanal std {la[m].std():.3f} m | yon hatasi std '
                  f'{np.degrees(ye[m]).std():.2f} deg | front_tip yanal std {ft_la[m].std():.3f} m '
                  f'| |along| ort {np.abs(al[m]).mean():.3f} m')
    # hedef vektoru d metre ileride ise yon hatasi o vektoru d*dpsi kadar yana kaydirir
    print(f'Not: hedefe d m kala yon hatasi dpsi, govde cercevesindeki hedef vektorunu ~ d*dpsi yana kaydirir '
          f'(5 m, 1 deg -> {5 * math.radians(1):.3f} m). Bu konum hatasi degildir; hedefe vardikca sifira iner.')

    # Buyuk sapma anlari: en buyuk 5 |hata| ani
    print('\n== En buyuk anlik hatalar (global EKF) ==')
    tot = np.hypot(al, la)
    t0 = gt[0, 0]
    for i in np.argsort(tot)[::-1][:8]:
        print(f't={t_g[i] - t0:6.2f}s |e|={tot[i]:.3f} along {al[i]:+.3f} lat {la[i]:+.3f} yon {math.degrees(ye[i]):+.2f}d'
              f' hiz {spd[i]:.2f} m/s yawrate {math.degrees(wz[i]):+6.1f} d/s, son GPS {since[i] * 1000:.0f} ms once')

    if csv_out:
        with open(csv_out, 'w') as f:
            f.write('t,along_m,lateral_m,yaw_err_deg,speed_mps,yawrate_dps,since_gps_s\n')
            for i in range(len(t_g)):
                f.write(f'{t_g[i] - t0:.3f},{al[i]:.4f},{la[i]:.4f},{math.degrees(ye[i]):.3f},'
                        f'{spd[i]:.3f},{math.degrees(wz[i]):.2f},{since[i]:.3f}\n')
        print(f'\nzaman serisi: {csv_out}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--csv', dest='out', default='')
    ap.add_argument('--front', type=float, default=2.082, help='base_link -> front_tip [m]')
    a = ap.parse_args()
    analyze(load(a.csv), a.out, a.front)


if __name__ == '__main__':
    main()

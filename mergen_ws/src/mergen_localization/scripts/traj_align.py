#!/usr/bin/env python3
"""odom_eval.py'nin kaydettigi TUM yorungelerini 2D rijit hizalama (Umeyama/Kabsch) ile karsilastirir.

  ros2 run mergen_localization traj_align.py <sonuc_klasoru> [etiket=global] [atla_m=20]

Neden: odom_eval yorungeleri EN BASTA hizalar. Global EKF'in harita cercevesi ise GPS yonu
bulundugu anda (birkac saniye sonra) kurulur ve o ana kadarki kucuk yaw kaymasini icerir.
Bu, "hata" gibi gorunen ama kendi icinde tutarli bir cerceve donuklugudur.
Bu arac iki yorungeyi en iyi ust uste getirir (evo_ape -a ile ayni fikir) ve
  - hizalama donmesi (cerceve donuklugu),
  - hizalamasiz ve hizalamali hata (ortalama / RMSE / max)
yazar. Ilk <atla_m> metre (GPS oncesi) disarida birakilir.
"""
import math
import os
import sys

import numpy as np


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    d = sys.argv[1]
    lbl = sys.argv[2] if len(sys.argv) > 2 else 'global'
    skip = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
    g = np.atleast_2d(np.loadtxt(os.path.join(d, f'gt_{lbl}.tum')))
    e = np.atleast_2d(np.loadtxt(os.path.join(d, f'{lbl}.tum')))
    if g.size == 0 or e.size == 0 or g.shape[1] < 3 or e.shape[1] < 3:
        print(f'HATA: [{lbl}] bos veya eksik TUM dosyasi ({d})')
        sys.exit(1)
    n = min(len(g), len(e))
    g, e = g[:n], e[:n]          # odom_eval her satiri ayni anda yaziyor
    if n < 3:
        print(f'HATA: [{lbl}] hizalama icin en az 3 ornek gerekli (bulunan {n})')
        sys.exit(1)
    dist = np.r_[0, np.cumsum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))]
    m = dist > skip
    if int(m.sum()) < 3:
        print(f'HATA: [{lbl}] ilk {skip:.0f} m atlandiktan sonra yeterli ornek yok '
              f'(kalan {int(m.sum())} < 3, toplam yol {dist[-1]:.1f} m)')
        sys.exit(1)
    P, Q = e[m, 1:3], g[m, 1:3]
    mp, mq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    t = mq - R @ mp
    raw = np.hypot(*(P - Q).T)
    al = np.hypot(*((P @ R.T + t) - Q).T)
    rmse = lambda x: float(np.sqrt((x ** 2).mean()))
    print(f'[{lbl}] {m.sum()} ornek, {dist[-1]:.0f} m yol (ilk {skip:.0f} m atlandi)')
    print(f'  cerceve donuklugu : {math.degrees(math.atan2(R[1, 0], R[0, 0])):+.2f} deg, '
          f'kayma ({t[0]:+.2f}, {t[1]:+.2f}) m')
    print(f'  hizalamasiz       : ort {raw.mean():.3f}  rmse {rmse(raw):.3f}  max {raw.max():.3f} m')
    print(f'  hizalamali        : ort {al.mean():.3f}  rmse {rmse(al):.3f}  max {al.max():.3f} m')
    k = int(np.argmax(al))
    print(f'  en kotu an        : yolun {dist[m][k]:.0f}. metresi')


if __name__ == '__main__':
    main()

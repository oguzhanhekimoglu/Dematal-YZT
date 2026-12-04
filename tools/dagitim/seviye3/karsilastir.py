#!/usr/bin/env python3
"""SEVIYE 3 ozeti: her dagitimin her kosusu icin
  (1) yer gercegine gore hata (hizalamasiz; global EKF icin anlamli olan bu),
  (2) referans kosuya (humble_1) gore yolun ne kadar farkli oldugu (ayni girdi -> fark = dagitim farki).
      %95'lik deger raporlanir: datum anindaki sicrama kosudan kosuya 20 ms kayabiliyor ve tek ornekte
      ~0,3 m 'en buyuk' fark gosteriyor (ayni dagitimda bile); parantez icindeki en buyuk deger budur.
Kullanim:  python3 tools/dagitim/seviye3/karsilastir.py   -> tablo stdout + sonuc/ozet.md
"""
import glob
import os
import numpy as np

S = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sonuc')
REF = 'humble_1'


def yukle(d, lbl):
    p = os.path.join(S, d, f'{lbl}.tum')
    return np.loadtxt(p) if os.path.exists(p) and os.path.getsize(p) > 0 else None


def gt_hata(d, lbl):
    g, e = yukle(d, f'gt_{lbl}'), yukle(d, lbl)
    if g is None or e is None:
        return None
    n = min(len(g), len(e))
    h = np.hypot(*(g[:n, 1:3] - e[:n, 1:3]).T)
    return h.mean(), h.max()


def ref_fark(d, lbl):
    r, e = yukle(REF, lbl), yukle(d, lbl)
    if r is None or e is None:
        return None
    t0, t1 = max(r[0, 0], e[0, 0]), min(r[-1, 0], e[-1, 0])
    t = r[(r[:, 0] >= t0) & (r[:, 0] <= t1), 0]
    x = np.interp(t, e[:, 0], e[:, 1]) - np.interp(t, r[:, 0], r[:, 1])
    y = np.interp(t, e[:, 0], e[:, 2]) - np.interp(t, r[:, 0], r[:, 2])
    h = np.hypot(x, y)
    return np.percentile(h, 95), h.max()


def surum(d):
    p = os.path.join(S, d, 'surum.txt')
    return open(p).read().split()[-1] if os.path.exists(p) else '?'


satirlar = ['| Kosu | robot_localization | Global EKF ort / max (m) | Yerel EKF ort / max (m) | humble_1\'e gore fark, %95 (en buyuk): global / yerel (m) |',
            '|---|---|---|---|---|']
sira = ['humble', 'iron', 'jazzy', 'kilted']
for d in sorted((os.path.basename(p) for p in glob.glob(os.path.join(S, '*_*')) if os.path.isdir(p)),
                key=lambda k: (sira.index(k.split('_')[0]) if k.split('_')[0] in sira else 9, k)):
    g, l = gt_hata(d, 'global'), gt_hata(d, 'local')
    fg, fl = ref_fark(d, 'global'), ref_fark(d, 'local')
    f = lambda v: f'{v[0]:.3f} / {v[1]:.3f}' if v else 'veri yok'
    r = lambda v: f'{v[0]:.3f} ({v[1]:.2f})' if v is not None else '-'
    satirlar.append(f'| `{d}` | {surum(d)} | {f(g)} | {f(l)} | {r(fg)} / {r(fl)} |')
metin = '\n'.join(satirlar)
print(metin)
open(os.path.join(S, 'ozet.md'), 'w').write('# Seviye 3: ayni kayit, dort dagitim\n\n' + metin + '\n')

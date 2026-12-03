"""CARLA lokalizasyon kosulari: kalibrasyonlu/kalibrasyonsuz, MUTLAK (hizalamasiz) konum hatasi tablosu.
  python3 tools/carla/kal_analiz.py <sonuc_klasoru>   (icinde kaltrue_sN / kalfalse_sN / mutlak.csv[.gz])"""
import csv, gzip, math, bisect, statistics as st, sys, os
D = sys.argv[1]
def analiz(d):
    f = os.path.join(D, d, 'mutlak.csv')
    if not os.path.exists(f): f += '.gz'
    if not os.path.exists(f): return None
    r = list(csv.DictReader(gzip.open(f, 'rt') if f.endswith('.gz') else open(f)))
    gt = sorted((float(x['t']), float(x['dogu']), float(x['kuzey'])) for x in r if x['kaynak'] == 'gt')
    if len(gt) < 10: return None
    T = [g[0] for g in gt]
    v0 = next((g[0] for g, h in zip(gt, gt[1:]) if math.hypot(h[1]-g[1], h[2]-g[2]) > 0.02), None)
    def at(t):
        i = bisect.bisect_left(T, t)
        if i <= 0 or i >= len(gt): return None
        a, b = gt[i-1], gt[i]; f = (t-a[0])/(b[0]-a[0]); return a[1]+f*(b[1]-a[1]), a[2]+f*(b[2]-a[2])
    out = {}
    for k in ('gps', 'ekf'):
        e = []; de = []; dn = []
        for x in r:
            if x['kaynak'] != k: continue
            t = float(x['t']); p = at(t)
            if p is None or v0 is None or t < v0: continue
            a, b = float(x['dogu'])-p[0], float(x['kuzey'])-p[1]; e.append(math.hypot(a, b)); de.append(a); dn.append(b)
        if e:
            es = sorted(e)
            out[k] = (st.mean(e), es[int(.95*(len(es)-1))], max(e), math.hypot(st.mean(de), st.mean(dn)), len(e),
                      sum(1 for x in e if x <= 1.0) / len(e))
    return out
print('%-14s | %-26s | %-44s' % ('kosu', 'ham GPS ort / %95', 'GLOBAL EKF ort / %95 / max / kayma / <=1m'))
ozet = {}
for s in (1, 2, 3):
    for k in ('false', 'true'):
        d = 'kal%s_s%d' % (k, s); a = analiz(d)
        if not a or 'ekf' not in a: print('%-14s | veri yok' % d); continue
        g, e = a.get('gps', (0,)*6), a['ekf']
        print('%-14s | %.2f / %.2f m             | %.2f / %.2f / %.2f / %.2f m / %%%.0f' % (d, g[0], g[1], e[0], e[1], e[2], e[3], 100*e[5]))
        ozet.setdefault(k, []).append(e)
for k, ad in (('false', 'KALIBRASYONSUZ'), ('true', 'KALIBRASYONLU')):
    v = ozet.get(k, [])
    if v: print('%-15s ort %.2f m, %%95 %.2f m, max %.2f m, <=1 m: %%%.0f  (%d kosu)' % (ad, st.mean(x[0] for x in v), st.mean(x[1] for x in v), max(x[2] for x in v), 100*st.mean(x[5] for x in v), len(v)))

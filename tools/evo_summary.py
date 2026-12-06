#!/usr/bin/env python3
"""evo_report.sh'in tablolarini (tablo_<olcu>_<kaynak>.csv) kosular arasi ozet haline getirir.

  python3 tools/evo_summary.py <klasor>/evo

Her kaynak icin: kosu sayisi, RMSE / ortalama / max -> kosular arasi ortalama +- std ve en kotu kosu.
"""
import csv
import glob
import os
import statistics as st
import sys

LABEL = {'global': 'global EKF (GPS)', 'gps': 'ham GPS olcumu', 'local': 'yerel EKF (teker+IMU)',
         'wheel': 'sadece teker'}
METRIC = {'ape': 'APE: mutlak konum hatasi [m]', 'rpe10m': 'RPE: 10 m basina goreli hata [m]'}


def ms(v):
    return f'{st.mean(v):.3f} ± {st.stdev(v):.3f}' if len(v) > 1 else f'{v[0]:.3f}'


def main():
    if len(sys.argv) < 2:
        print('Kullanim: python3 tools/evo_summary.py <klasor>/evo')
        sys.exit(1)
    d = sys.argv[1]
    if not os.path.isdir(d):
        print(f'HATA: klasor bulunamadi: {d}')
        sys.exit(1)
    for m, title in METRIC.items():
        print(f'\n== {title} ==')
        print(f"{'kaynak':24} {'n':>2} {'RMSE ort ± std':>16} {'ortalama':>16} {'max':>16} {'en kotu kosu max':>17}")
        for s in ('global', 'gps', 'local', 'wheel'):
            p = os.path.join(d, f'tablo_{m}_{s}.csv')
            if not os.path.exists(p):
                continue
            with open(p) as f:
                rows = list(csv.DictReader(f))
            if not rows:
                continue
            col = lambda k: [float(r[k]) for r in rows]  # noqa: E731
            print(f'{LABEL[s]:24} {len(rows):2d} {ms(col("rmse")):>16} {ms(col("mean")):>16} {ms(col("max")):>16}'
                  f' {max(col("max")):17.3f}')
    print(f'\ngrafikler: {", ".join(sorted(os.path.basename(x) for x in glob.glob(os.path.join(d, "*.png"))))}')


if __name__ == '__main__':
    main()

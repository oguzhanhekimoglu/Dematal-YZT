#!/usr/bin/env python3
"""err_record.py kaydini (kayit.csv[.gz]) evo'nun okudugu TUM dosyalarina cevirir.

  ros2 run mergen_localization rec_to_tum.py <kayit.csv.gz> <cikti_klasoru>

Cikti: gt.tum, global.tum, local.tum, wheel.tum, gps.tum
TUM satiri: zaman x y z qx qy qz qw   (2D: z=0, sadece yaw)
Not: /odometry/gps olcumunde yon yok (birim kuaterniyon); onu sadece konum (APE) icin kullan.
"""
import csv
import gzip
import math
import os
import sys

NAMES = {'/base_pose_ground_truth': 'gt', '/odometry/global': 'global', '/odometry/local': 'local',
         '/wheel/odometry': 'wheel', '/odometry/gps': 'gps'}


def main():
    src, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    rows = {v: [] for v in NAMES.values()}
    with (gzip.open(src, 'rt') if src.endswith('.gz') else open(src)) as f:
        for r in csv.DictReader(f):
            name = NAMES.get(r['topic'])
            if name is None:
                continue
            yaw = 0.0 if name == 'gps' else float(r['yaw'])
            rows[name].append((float(r['stamp']), float(r['x']), float(r['y']), yaw))
    for name, rs in rows.items():
        rs.sort()
        seen = set()
        with open(os.path.join(out, f'{name}.tum'), 'w') as f:
            for t, x, y, yaw in rs:
                if t in seen:           # ayni zaman damgasi iki kez gelirse evo hata verir
                    continue
                seen.add(t)
                f.write(f'{t:.4f} {x:.4f} {y:.4f} 0 0 0 {math.sin(yaw / 2):.6f} {math.cos(yaw / 2):.6f}\n')
        print(f'{name:7} {len(seen):6d} poz -> {out}/{name}.tum')


if __name__ == '__main__':
    main()

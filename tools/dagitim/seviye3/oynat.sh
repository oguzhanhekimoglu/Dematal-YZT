#!/bin/bash
# SEVIYE 3, adim 2: kaydi (kaydet.sh) secilen dagitimin Docker konteynerinde lokalizasyon zincirine oynatir.
#   tools/dagitim/seviye3/oynat.sh <humble|iron|jazzy|kilted> [kosu_no]
# Cikti: tools/dagitim/seviye3/sonuc/<dagitim>_<kosu>/ (TUM dosyalari, log, traj_align ozeti)
# Konteyner agsiz (--network none): bilgisayardaki ROS ile karismaz, kendi icinde konusur.
set -u
D=${1:?dagitim}; K=${2:-1}
S=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$S/../../.." && pwd)
IMAJ=seviye3-$D
docker image inspect "$IMAJ" >/dev/null 2>&1 || docker build -q --build-arg DAGITIM="$D" -t "$IMAJ" "$S/docker" >/dev/null
OUT="$S/sonuc/${D}_$K"; rm -rf "$OUT"; mkdir -p "$OUT"
docker run --rm --network none --user 1000:1000 -e HOME=/tmp \
  -v "$REPO/mergen_ws/src/mergen_localization":/src/mergen_localization:ro \
  -v "$S":/s3:ro -v "$OUT":/sonuc "$IMAJ" bash -c '
  source /opt/ros/$DAGITIM/setup.bash
  cd /tmp && colcon build --base-paths /src --build-base /tmp/b --install-base /tmp/i \
     --packages-select mergen_localization > /sonuc/derleme.log 2>&1 || { echo DERLEME HATASI; tail /sonuc/derleme.log; exit 1; }
  source /tmp/i/setup.bash
  echo "robot_localization $(ros2 pkg xml robot_localization -t version 2>/dev/null || grep -m1 -o "<version>[^<]*" /opt/ros/$DAGITIM/share/robot_localization/package.xml | cut -d\> -f2)" > /sonuc/surum.txt
  # Not: betikte arka plana atilan surec SIGINT sinyalini yok sayar -> TERM ile kapatilir
  ros2 launch /s3/oynat.launch.py out_dir:=/sonuc > /sonuc/launch.log 2>&1 & LP=$!
  sleep 5
  timeout -s INT 100 ros2 bag play /s3/kayit --qos-profile-overrides-path /s3/qos_tf_static.yaml < /dev/null > /sonuc/play.log 2>&1
  sleep 3; kill -TERM $LP; for _ in $(seq 1 20); do kill -0 $LP 2>/dev/null || break; sleep 0.5; done; kill -KILL $LP 2>/dev/null
  for l in wheel local global; do sed "s/\x1b\[[0-9;]*m//g" /sonuc/launch.log | grep -E "\[ *$l\]" | tail -1 | sed "s/.*\]: //"; done
  sed "s/\x1b\[[0-9;]*m//g" /sonuc/launch.log | grep -E "Yon bulundu|Datum gonderildi|ERROR|Traceback" | sed "s/.*\]: //" | head -4
  for l in global local; do python3 /src/mergen_localization/scripts/traj_align.py /sonuc $l; done
' 2>&1 | tee "$OUT/ozet.txt"

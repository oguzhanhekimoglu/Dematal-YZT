#!/bin/bash
# Kullanim: tools/carla/lok_toplu.sh <cikti_klasoru, MUTLAK yol> true_1 false_1 ...   (her kosu: temiz CARLA sunucusu, ucuncutur, RTK siz GPS)
BURASI="$(cd "$(dirname "$0")" && pwd)"
# her kosu: temiz sunucu -> kosu -> sunucuyu kapat (uzun acik kalan sunucu segfault ile coktu)
D=$1; shift
cd /home/th3g3ntl3man/Desktop/Dematal-YZT/carla
for is in "$@"; do
  k=${is%_*}; s=${is#*_}
  ~/.venvs/carla/bin/python sim/sim_baslat.py --ekransiz --kalite Dusuk > /dev/null 2>&1
  $BURASI/lok_kosu.sh $D kal${k}_s$s seed:=$s gps_kalibrasyon:=$k > /dev/null 2>&1
  ~/.venvs/carla/bin/python sim/sim_baslat.py --durdur > /dev/null 2>&1
  for i in $(seq 30); do ss -ltn | grep -q ":2000 " || break; sleep 1; done
  echo "bitti kal${k}_s$s $(date +%H:%M:%S)"
done
echo HEPSI_BITTI

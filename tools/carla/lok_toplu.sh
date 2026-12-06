#!/bin/bash
# Kullanim: tools/carla/lok_toplu.sh <cikti_klasoru, MUTLAK yol> <kal_seed>... (orn: true_1 false_1)
# Her kosuda temiz CARLA sunucusu baslatir, ucuncutur rotasinda RTK'siz GPS ile lok_kosu.sh calistirir
# ve sunucuyu kapatir (uzun acik kalan CARLA sunucusunda segfault'u onlemek icin).
BURASI="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$BURASI/../.." && pwd)"
D=$1; shift
cd "$REPO/carla"
for is in "$@"; do
  k=${is%_*}; s=${is#*_}
  ~/.venvs/carla/bin/python sim/sim_baslat.py --ekransiz --kalite Dusuk > /dev/null 2>&1
  "$BURASI/lok_kosu.sh" "$D" "kal${k}_s$s" seed:=$s gps_kalibrasyon:=$k > /dev/null 2>&1
  ~/.venvs/carla/bin/python sim/sim_baslat.py --durdur > /dev/null 2>&1
  for i in $(seq 30); do ss -ltn | grep -q ":2000 " || break; sleep 1; done
  echo "bitti kal${k}_s$s $(date +%H:%M:%S)"
done
echo HEPSI_BITTI

#!/bin/bash
# Kullanim: tools/carla/lok_kosu.sh <cikti_klasoru> <etiket> [carla_lokalizasyon.launch.py argumanlari]
# CARLA sunucusu acik olmalidir. Ortak modul mimarisinde kopru (control:=dur), lokalizasyon,
# geojson_goals, ortak_kontrol ve davranis_agaci baslatilir; ~30 s baslangic + ~60 s ucuncutur
# surusu boyunca (~120 s toplam pencere) err_record.py ve mutlak_kayit.py ile kayit alinir.
BURASI="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$BURASI/../.." && pwd)"
ROTA="$REPO/carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson"
set -m
D=$1; ETIKET=$2; shift 2
mkdir -p "$D/$ETIKET"
cd "$REPO"
source /opt/ros/humble/setup.bash
source "$REPO/mergen_ws/install/setup.bash"

timeout --foreground -k 15 -s INT 140 ros2 launch mergen_localization carla_lokalizasyon.launch.py "$@" \
  > "$D/$ETIKET/lok.log" 2>&1 &
sleep 4

timeout --foreground -k 15 -s INT 136 ros2 run mergen_localization geojson_goals.py --ros-args \
  -p geojson_file:="$ROTA" -p use_sim_time:=true > "$D/$ETIKET/goals.log" 2>&1 &
timeout --foreground -k 15 -s INT 136 ros2 launch mergen_kontrol ortak_kontrol.launch.py \
  sim:=carla geojson:="$ROTA" > "$D/$ETIKET/kontrol.log" 2>&1 &
timeout --foreground -k 15 -s INT 136 ros2 launch mergen_davranis davranis_agaci.launch.py \
  sim:=carla geojson:="$ROTA" uygulayici:=ortak tum_gorevler_gecis:=true > "$D/$ETIKET/agac.log" 2>&1 &
sleep 2

timeout --foreground -k 15 -s INT 134 ros2 run mergen_localization err_record.py --ros-args -p use_sim_time:=true \
  -p out:="$D/$ETIKET/kayit.csv" -p duration:=110.0 -r /base_pose_ground_truth:=/demetal/odom \
  > "$D/$ETIKET/kayit.log" 2>&1 &
timeout -k 5 134 python3 "$BURASI/mutlak_kayit.py" "$D/$ETIKET/mutlak.csv" 120 > "$D/$ETIKET/mutlak.log" 2>&1 &
sleep 2

timeout --foreground -k 15 -s INT 125 "$REPO/carla/calistir.sh" control:=dur lane:=false sensors:=bee1 \
  publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0 > "$D/$ETIKET/kopru.log" 2>&1
wait
echo BITTI

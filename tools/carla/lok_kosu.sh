#!/bin/bash
# Kullanim: tools/carla/lok_kosu.sh <cikti_klasoru> <etiket> [carla_lokalizasyon.launch argumanlari]  (CARLA sunucusu acik olmali)
BURASI="$(cd "$(dirname "$0")" && pwd)"
set -m
D=$1; ETIKET=$2; shift 2
mkdir -p $D/$ETIKET
cd /home/th3g3ntl3man/Desktop/Dematal-YZT
source /opt/ros/humble/setup.bash; source mergen_ws/install/setup.bash
timeout --foreground -s INT 125 ros2 launch mergen_localization carla_lokalizasyon.launch.py "$@" > $D/$ETIKET/lok.log 2>&1 &
sleep 4
timeout --foreground -s INT 115 ros2 run mergen_localization err_record.py --ros-args -p use_sim_time:=true \
   -p out:=$D/$ETIKET/kayit.csv -p duration:=85.0 -r /base_pose_ground_truth:=/demetal/odom > $D/$ETIKET/kayit.log 2>&1 &
timeout 115 python3 $BURASI/mutlak_kayit.py $D/$ETIKET/mutlak.csv 105 > $D/$ETIKET/mutlak.log 2>&1 &
sleep 2
timeout --foreground -s INT 110 carla/calistir.sh control:=waypoint lane:=false rota:=ucuncutur sensors:=bee1 \
   publish_tf:=false baslangic_bekleme_s:=12.0 gnss_sigma:=0.0 gnss_hz:=10.0 > $D/$ETIKET/kopru.log 2>&1
wait
echo BITTI

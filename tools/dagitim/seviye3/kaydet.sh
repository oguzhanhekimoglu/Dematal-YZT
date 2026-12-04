#!/bin/bash
# SEVIYE 3, adim 1 (bilgisayarda, Humble): cart_sim'de gercekci sensorlerle (RTK'siz GPS) bir surus
# kaydeder. Bu kayit (rosbag) her dagitimda AYNI girdi olarak lokalizasyon zincirine oynatilir.
# Kullanim:  tools/clean_sim.sh   (once, ayri komut)
#            tools/dagitim/seviye3/kaydet.sh [seed]
# Cikti: tools/dagitim/seviye3/kayit/  (sqlite3: her dagitim okuyabilsin diye)
SEED=${1:-1}
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
H=$REPO/tools/dagitim/seviye3
LOG=${TMPDIR:-/tmp}/seviye3_kaydet.log
cd "$REPO/mergen_ws" && source install/setup.bash
rm -rf "$H/kayit"
timeout 115 ros2 launch mergen_localization gps_test.launch.py gui:=false realistic:=true \
  gps_schedule:=0:NORTK seed:=$SEED > "$LOG" 2>&1 &
sleep 20
pgrep -x gzserver >/dev/null || { echo "HATA: sim baslamadi, log: $LOG"; tail -5 "$LOG"; exit 1; }
# Ham (gercekci) sensorler + yer gercegi + saat + statik TF. EKF ciktilari KAYDEDILMEZ.
timeout --foreground -s INT 82 ros2 bag record -s sqlite3 -o "$H/kayit" \
  /clock /real/imu /real/joint_states /real/gps/fix /base_pose_ground_truth /tf_static \
  > "${TMPDIR:-/tmp}/seviye3_bag.log" 2>&1 &
sleep 2
timeout 75 ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true > /dev/null 2>&1
sleep 6
for l in wheel local global; do sed 's/\x1b\[[0-9;]*m//g' "$LOG" | grep -E "\[ *$l\]" | tail -1 | sed 's/.*\]: //'; done
wait
ros2 bag info "$H/kayit" | grep -E "Duration|Messages|Topic:"

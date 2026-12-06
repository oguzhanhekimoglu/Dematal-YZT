#!/bin/bash
# GPS'li Dual-EKF testini arayuzsuz kosar, sonucu mergen_ws/results/<etiket>/ altina koyar.
# Varsayilan GPS RTK'siz (0:NORTK, ~0,8 m). RTK karsilastirmasi icin sonuna gps_schedule:=0:FIX verilebilir.
# Kullanim:  tools/clean_sim.sh   (once, ayri komut olarak)
#            tools/run_gps_test.sh [baslangic_yaw_rad] [etiket] [ek launch argumanlari]
#            ornek: tools/run_gps_test.sh 2.0 gps_yaw2 realistic:=true
# (set -u kullanma: ROS setup.bash tanimsiz degiskenlerle calisiyor)
YAW=0.0; LABEL=gps_test
if [ $# -ge 1 ]; then YAW=$1; shift; fi
if [ $# -ge 1 ]; then LABEL=$1; shift; fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
WS=$REPO/mergen_ws
LOG=${TMPDIR:-/tmp}/mergen_gps_${LABEL//\//_}.log   # etiketteki / log adinda alt klasor sanilmasin
cd "$WS" && source install/setup.bash
mkdir -p results; BEFORE=$(ls -d results/eval_* 2>/dev/null)
timeout --foreground -s INT 115 ros2 launch mergen_localization gps_test.launch.py gui:=false yaw:=$YAW "$@" > "$LOG" 2>&1 &
sleep 22
pgrep -x gzserver >/dev/null || { echo "HATA: sim baslamadi, log: $LOG"; tail -5 "$LOG"; exit 1; }
timeout --foreground -s INT 75 ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true > /dev/null 2>&1
sleep 3
sed 's/\x1b\[[0-9;]*m//g' "$LOG" | grep -E "Yon bulundu|Datum gonderildi|Baslangic konumu|ERROR" | sed 's/.*\]: //' | head -6
for l in wheel local global; do grep -E "\[ *$l\]" "$LOG" | tail -1 | sed 's/.*\]: //'; done
wait
# Sadece BU kosunun olusturdugu eval_ klasor(ler)ini tasi (onceden kalanlara dokunma)
mkdir -p "results/$LABEL"
for d in $(ls -d results/eval_* 2>/dev/null); do
  echo "$BEFORE" | grep -qx "$d" && continue
  mv "$d"/* "results/$LABEL/" && rmdir "$d"
done
cp "$LOG" "results/$LABEL/launch.log"
ros2 run mergen_localization traj_align.py "results/$LABEL" global

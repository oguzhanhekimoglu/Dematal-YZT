#!/bin/bash
# Yaw hizi teshisi: ekf_test (duz dunya) + 15 s bekleme + drive_pattern, yaw_rate_check raporu.
# Kullanim:  tools/clean_sim.sh   (once, ayri komut)
#            tools/run_yaw_check.sh [etiket] [ek launch argumanlari]
LABEL=${1:-yaw_check}; [ $# -gt 0 ] && shift
REPO=$(cd "$(dirname "$0")/.." && pwd)
cd "$REPO/mergen_ws" && source install/setup.bash
mkdir -p results; BEFORE=$(ls -d results/eval_* results/yaw_check_*.csv 2>/dev/null)
LOG=${TMPDIR:-/tmp}/mergen_yaw_${LABEL//\//_}.log   # etiketteki / log adinda alt klasor sanilmasin
timeout --foreground -s INT 130 ros2 launch mergen_localization ekf_test.launch.py gui:=false "$@" > "$LOG" 2>&1 &
sleep 18
pgrep -x gzserver >/dev/null || { echo "HATA: sim baslamadi, log: $LOG"; tail -5 "$LOG"; exit 1; }
ros2 run mergen_localization yaw_rate_check.py --ros-args -p use_sim_time:=true -p duration:=80.0 > "$LOG.check" 2>&1 &
CHECK=$!
sleep 15
timeout --foreground -s INT 75 ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true > /dev/null 2>&1
wait $CHECK
sed 's/.*\]: //' "$LOG.check" | grep -v "kayit (sim" | tee "$LOG.report"
wait
# Sadece BU kosunun ciktilarini results/<etiket>/ altina topla
mkdir -p "results/$LABEL"
for d in $(ls -d results/eval_* results/yaw_check_*.csv 2>/dev/null); do
  echo "$BEFORE" | grep -qx "$d" && continue
  if [ -d "$d" ]; then mv "$d"/* "results/$LABEL/" && rmdir "$d"; else mv "$d" "results/$LABEL/yaw.csv"; fi
done
cp "$LOG.report" "results/$LABEL/yaw_rapor.txt"
echo "Sonuclar: results/$LABEL/"

#!/bin/bash
# Hata zaman serisi testi: goals_test + err_record (tam hiz) + drive_pattern, sonra err_analyze.
# Varsayilan GPS RTK'siz (0:NORTK). RTK karsilastirmasi icin ek arguman olarak gps_schedule:=0:FIX verilebilir.
# Kullanim:  tools/clean_sim.sh   (once, ayri komut olarak)
#            tools/run_err_test.sh [etiket] [ek launch argumanlari]
#            ornek: tools/run_err_test.sh gercekci/kosu1 realistic:=true gps_schedule:=0:NORTK,60:NONE,70:NORTK
#            tools/run_err_test.sh <etiket>      -> mergen_ws/results/<etiket>/{kayit.csv.gz,analiz.txt,seri.csv,goal_eval.csv}
REPO=$(cd "$(dirname "$0")/.." && pwd)
WS=$REPO/mergen_ws
LABEL=${1:-err_test}; [ $# -gt 0 ] && shift
OUT=results/$LABEL
LOG=${TMPDIR:-/tmp}/mergen_err_${LABEL//\//_}.log
cd "$WS" && source install/setup.bash && mkdir -p "$OUT"
BEFORE=$(ls -d results/goal_eval_*.csv results/eval_* 2>/dev/null)
timeout --foreground -s INT 120 ros2 launch mergen_localization goals_test.launch.py gui:=false eval_duration:=88.0 "$@" > "$LOG" 2>&1 &
sleep 20
pgrep -x gzserver >/dev/null || { echo "HATA: sim baslamadi, log: $LOG"; tail -5 "$LOG"; exit 1; }
timeout --foreground -s INT 100 ros2 run mergen_localization err_record.py --ros-args -p use_sim_time:=true \
    -p out:="$OUT/kayit.csv" -p duration:=90.0 > /dev/null 2>&1 &
sleep 2
timeout --foreground -s INT 75 ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true > /dev/null 2>&1
wait
for f in $(ls results/goal_eval_*.csv 2>/dev/null); do echo "$BEFORE" | grep -qx "$f" || mv "$f" "$OUT/goal_eval.csv"; done
for d in $(ls -d results/eval_* 2>/dev/null); do echo "$BEFORE" | grep -qx "$d" || rm -rf "$d"; done   # odom_eval: kayit.csv ayni bilgiyi tasiyor
cp "$LOG" "$OUT/launch.log"
sed 's/\x1b\[[0-9;]*m//g' "$LOG" | grep goal_eval | grep -E "hedef" | tail -6 | sed 's/.*\]: //'
python3 src/mergen_localization/scripts/err_analyze.py "$OUT/kayit.csv" --csv "$OUT/seri.csv" | tee "$OUT/analiz.txt"
gzip -f "$OUT/kayit.csv"   # ~4 MB -> ~1 MB; err_analyze.py .gz okur

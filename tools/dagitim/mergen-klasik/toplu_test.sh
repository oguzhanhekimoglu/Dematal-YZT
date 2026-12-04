#!/usr/bin/env bash
# 9 senaryonun hepsini penceresiz kosturur, ozet tabloyu sonuclar/toplu_<zaman>.md'ye yazar.
#   DAGITIM=humble ./toplu_test.sh   (ya da iron; Docker grubunda degilsen: sg docker -c ...)
set -u
AD_ONEK="${AD_ONEK:-mergen-klasik}"
DAGITIM="${DAGITIM:-humble}"; export DAGITIM
AD="$AD_ONEK-$DAGITIM"
cd "$(dirname "$(readlink -f "$0")")"
DUNYALAR=(w1_empty w2_cone_slalom w3_corridor w4_lane_block w5_dead_end w6_dense_clutter w7_trap_pocket w8_pedestrian w9_parkur)
Z=$(date +%Y%m%d_%H%M); OUT="sonuclar/toplu_${DAGITIM}_$Z.md"; mkdir -p sonuclar/log/$DAGITIM
{ echo "# $DAGITIM toplu test ($Z)"; echo
  echo "| Dunya | Sonuc | Temas | En yakin | Yol | Sure |"; echo "|---|---|---|---|---|---|"; } > "$OUT"
for w in "${DUNYALAR[@]}"; do
  while docker ps -aq -f name="^$AD\$" | grep -q .; do sleep 1; done
  echo "==> $w"
  L="sonuclar/log/$DAGITIM/$w.log"
  timeout --foreground -s INT 130 ./calistir.sh "$w" headless > "$L" 2>&1
  T=$(sed 's/\x1b\[[0-9;]*m//g' "$L")
  g(){ echo "$T" | grep "$1" | tail -1 | sed 's/.*: *//' | awk '{print $1" "$2}'; }
  tamam=$(echo "$T" | grep -q "GOREV TAMAMLANDI" && echo "hedefe vardi" || echo "**hedefe varmadi**")
  echo "| \`$w\` | $tamam | $(g 'temas sayisi' | awk '{print $1}') | $(g 'en yakin yaklasma') | $(g 'kat edilen yol') | $(g ' sure  ') |" >> "$OUT"
done
cat "$OUT"

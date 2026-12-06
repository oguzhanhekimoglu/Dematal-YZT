#!/bin/bash
# evo raporu: <klasor>/kosu*/kayit.csv.gz -> TUM -> APE/RPE (her kosu) + kosular arasi tablo + grafikler.
# Kullanim:  tools/evo_report.sh mergen_ws/results/<klasor>   (ornek evo_20261127 06.12'de silindi)
# evo ayri bir virtualenv'de (sistem numpy'ini bozmasin):  ~/.venvs/evo  (kurulum: setup/install_ubuntu.sh)
#   APE  = mutlak konum hatasi (her an, GT'ye gore)
#   RPE  = 10 m'lik parca basina goreli hata (kayma hizi)
#   global/gps: map ile Gazebo dunyasi farkli cerceve -> SE(3) Umeyama hizalama (-a)
#   local/wheel: odom baslangic pozunda dogar -> sadece baslangica hizalama (--align_origin), kayma = hata
E=${EVO_BIN:-$HOME/.venvs/evo/bin}
[ -x "$E/evo_ape" ] || { echo "evo yok: $E (setup/install_ubuntu.sh)"; exit 1; }
REPO=$(cd "$(dirname "$0")/.." && pwd)
DIR=$(realpath "${1:?klasor ver}")
export MPLBACKEND=Agg
# Kullanicinin global ~/.evo/settings.json dosyasini bozmadan gecici HOME icinde evo ayarla
EVO_HOME=$(mktemp -d)
trap 'rm -rf "$EVO_HOME"' EXIT
[ -d "$HOME/.evo" ] && cp -r "$HOME/.evo" "$EVO_HOME/"
HOME="$EVO_HOME" "$E/evo_config" set plot_backend Agg plot_export_format png plot_seaborn_style whitegrid > /dev/null
OUT=$DIR/evo; mkdir -p "$OUT"; rm -f "$OUT"/*.zip
for K in "$DIR"/kosu*/; do
  k=$(basename "$K"); T=$K/tum
  python3 "$REPO/mergen_ws/src/mergen_localization/scripts/rec_to_tum.py" "$K/kayit.csv.gz" "$T" > /dev/null
  for s in global gps; do
    HOME="$EVO_HOME" "$E/evo_ape" tum "$T/gt.tum" "$T/$s.tum" -a --save_results "$OUT/ape_${s}_$k.zip" > /dev/null
  done
  for s in local wheel; do
    HOME="$EVO_HOME" "$E/evo_ape" tum "$T/gt.tum" "$T/$s.tum" --align_origin --save_results "$OUT/ape_${s}_$k.zip" > /dev/null
  done
  for s in global local wheel; do
    A=$([ $s = global ] && echo -a || echo --align_origin)
    HOME="$EVO_HOME" "$E/evo_rpe" tum "$T/gt.tum" "$T/$s.tum" $A --delta 10 --delta_unit m --save_results "$OUT/rpe10m_${s}_$k.zip" > /dev/null
  done
  echo "$k islendi"
done
# Kosular arasi tablolar (her satir bir kosu)
for m in ape rpe10m; do
  for s in global gps local wheel; do
    ls "$OUT"/${m}_${s}_kosu*.zip > /dev/null 2>&1 || continue
    HOME="$EVO_HOME" "$E/evo_res" "$OUT"/${m}_${s}_kosu*.zip --use_filenames --save_table "$OUT/tablo_${m}_${s}.csv" > /dev/null
  done
done
# Grafikler: ilk kosu
K1=$(ls -d "$DIR"/kosu*/ | head -1)/tum
HOME="$EVO_HOME" "$E/evo_traj" tum "$K1/global.tum" "$K1/local.tum" "$K1/wheel.tum" --ref "$K1/gt.tum" --align_origin \
   --plot_mode xy --save_plot "$OUT/yorunge.png" > /dev/null
HOME="$EVO_HOME" "$E/evo_ape" tum "$K1/gt.tum" "$K1/global.tum" -a --plot_mode xy --save_plot "$OUT/ape_global.png" > /dev/null
HOME="$EVO_HOME" "$E/evo_ape" tum "$K1/gt.tum" "$K1/local.tum" --align_origin --plot_mode xy --save_plot "$OUT/ape_local.png" > /dev/null
rm -rf "$DIR"/kosu*/tum   # kayit.csv.gz'dan yeniden uretilir, repoyu sisirmesin
python3 "$REPO/tools/evo_summary.py" "$OUT" | tee "$OUT/ozet.txt"

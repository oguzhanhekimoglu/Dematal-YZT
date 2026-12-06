#!/usr/bin/env bash
# ROS 2 dagitim secimi, SEVIYE 1: bizim ihtiyac duydugumuz paketler her dagitimda apt'te var mi?
# Hicbir sey KURMAZ; resmi ros:<dagitim> Docker imajinda apt listesine bakar.
#
# Kullanim:  bash tools/dagitim/paket_kontrol.sh [humble jazzy lyrical ...]
# (docker grubunda degilsen: sg docker -c "bash tools/dagitim/paket_kontrol.sh")
# Cikti: her paket icin surum ya da "YOK". Sonuc tablosu tools/dagitim/sonuc_seviye1.md'ye yazilir
# (CIKTI_ADI ortam degiskeniyle degistirilebilir).
set -u
if [ $# -gt 0 ]; then DAGITIMLAR=("$@"); else DAGITIMLAR=(humble jazzy lyrical); fi

# paket (ros-<dagitim>- on eki olmadan)  |  neden lazim
PAKETLER=(
  "robot-localization|EKF, navsat_transform (lokalizasyonun cekirdegi)"
  "rtabmap-ros|gorsel SLAM / lokalizasyon"
  "navigation2|Nav2: planlama + davranis agaci ornegi"
  "behaviortree-cpp|davranis agaci kutuphanesi (v4)"
  "behaviortree-cpp-v3|davranis agaci v3 (KTR bunu yaziyor)"
  "turtlebot3|test robotu"
  "turtlebot3-gazebo|test robotunun simu"
  "gazebo-ros-pkgs|Gazebo Classic 11 baglantisi (bizim cart_sim)"
  "ros-gz|yeni Gazebo (Harmonic+) baglantisi"
  "imu-tools|IMU filtreleri"
  "vision-opencv|cv_bridge (kamera -> OpenCV)"
  "image-pipeline|kamera kalibrasyon / stereo isleme"
  "nmea-navsat-driver|GPS surucusu"
  "ublox|u-blox GPS surucusu"
  "slam-toolbox|2B SLAM (lidar)"
  "cartographer-ros|SLAM (TurtleBot3 ornekleri)"
  "nav2-bringup|Nav2 hazir baslatma"
  "ros2-control|donanim arayuzu (motor/aktuator)"
  "foxglove-bridge|uzaktan izleme"
)

CIKTI="$(dirname "$0")/${CIKTI_ADI:-sonuc_seviye1.md}"
{
  echo "# Seviye 1: paket kontrolu ($(date +%d.%m.%Y))"
  echo
  printf '| Paket | Neden |'; for d in "${DAGITIMLAR[@]}"; do printf ' %s |' "$d"; done; echo
  printf '|---|---|'; for d in "${DAGITIMLAR[@]}"; do printf -- '---|'; done; echo
} > "$CIKTI.tmp"

declare -A SONUC
for d in "${DAGITIMLAR[@]}"; do
  echo "==> ros:$d imaji (ilk seferde indirilir, ~1 GB)"
  if ! docker pull -q "ros:$d" >/dev/null 2>&1; then
    echo "    ros:$d imaji YOK (bu dagitim icin resmi imaj bulunamadi)"
    for p in "${PAKETLER[@]}"; do SONUC["$d|${p%%|*}"]="imaj yok"; done
    continue
  fi
  isimler=""; for p in "${PAKETLER[@]}"; do isimler+=" ros-$d-${p%%|*}"; done
  # apt listesini guncelle, her paketin aday surumunu yaz
  cikti=$(docker run --rm "ros:$d" bash -c "
    . /etc/os-release; echo UBUNTU \$VERSION_ID
    apt-get update -qq >/dev/null 2>&1
    for p in $isimler; do
      v=\$(apt-cache policy \$p 2>/dev/null | awk '/Candidate:/{print \$2}')
      echo \"\$p \${v:-YOK}\"
    done")
  echo "    $(echo "$cikti" | head -1)"
  for p in "${PAKETLER[@]}"; do
    ad="${p%%|*}"
    v=$(echo "$cikti" | awk -v k="ros-$d-$ad" '$1==k{print $2}')
    [ "$v" = "(none)" ] && v="YOK"
    SONUC["$d|$ad"]="${v:-YOK}"
    printf '    %-28s %s\n' "$ad" "${v:-YOK}"
  done
  SONUC["$d|ubuntu"]=$(echo "$cikti" | head -1 | awk '{print $2}')
done

{
  for p in "${PAKETLER[@]}"; do
    ad="${p%%|*}"; neden="${p#*|}"
    printf '| `%s` | %s |' "$ad" "$neden"
    for d in "${DAGITIMLAR[@]}"; do
      v="${SONUC[$d|$ad]}"; [ "$v" = "YOK" ] && v="**YOK**"
      printf ' %s |' "$v"
    done; echo
  done
  echo
  printf 'Ubuntu:'; for d in "${DAGITIMLAR[@]}"; do printf ' %s=%s' "$d" "${SONUC[$d|ubuntu]:-?}"; done; echo
  echo
  echo 'Not: ZED kamera surucusu (zed-ros2-wrapper) ve Isaac ROS (cuVSLAM) apt'"'"'te degil; kaynaktan / NVIDIA deposundan kurulur, ayrica bakilmali.'
} >> "$CIKTI.tmp"
mv "$CIKTI.tmp" "$CIKTI"
echo "Tablo: $CIKTI"

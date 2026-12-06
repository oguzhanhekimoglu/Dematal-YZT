#!/bin/bash
# Arkadasin calistir.sh'sinin ROS 2 Humble surumu (Ubuntu 22.04). Kokpit (repo kokundeki kokpit.sh) bunu cagirir; elle de calisir.
# CARLA sunucusu acikken:
#   carla/calistir.sh                                          kopru adaptoru (control:=ortak, lane:=false)
#   carla/calistir.sh control:=dur sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0
#   carla/calistir.sh lane:=true detector:=osm                 kopru + serit algilama (/serit/durum)
#   carla/calistir.sh rviz                                     RViz2 (demetal.rviz)
#   secenekler: host:= port:= vehicle:= spawn:=x,y,yaw lane:= detector:=osm|cv|yolo kp:= show:= control:=
# Not: planlama (mergen_planlama) ve kontrol (mergen_kontrol) bu betikle OTOMATIK ACILMAZ;
#      ayri olarak `ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla` ile baslatilir.
# Kapatma: on planda TEK Ctrl-C (kopru senkron modu geri alir). Betikten: timeout --foreground -s INT <sn> ...
#   Arka planda (&) baslatilirsa SIGINT yok sayilir; kill -9 ile oldurulurse sunucu senkron modda kalir.
# carla Python paketi ~/.venvs/carla'da (sistem pip'ine kurulmaz: ROS 2 Humble'in numpy/opencv'ini bozar).
# Foxy surumundaki 'env -i' temiz ortamina gerek yok: bu makinede ROS 1 (Noetic) yok.
BURASI="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
MERGEN_SETUP="$(dirname "$BURASI")/mergen_ws/install/local_setup.bash"
if [ -f "$MERGEN_SETUP" ]; then
  source "$MERGEN_SETUP"
fi
source "$BURASI/ros2_ws/install/local_setup.bash" || { echo "once derle: cd $BURASI/ros2_ws && colcon build --symlink-install"; exit 1; }
export PYTHONPATH="$HOME/.venvs/carla/lib/python3.10/site-packages:$PYTHONPATH" PYTHONUNBUFFERED=1
export LC_NUMERIC=C    # Turkce yerel ayarda ondalik virgul OpenDRIVE ayristirmasini bozar (arkadasin KURULUM_NOTLARI'ndan)
if [ "$1" = "rviz" ]; then
  shift; exec rviz2 -d "$(ros2 pkg prefix demetal_lane)/share/demetal_lane/rviz/demetal.rviz" "$@"
fi
case "$1" in
  engel|can)
    echo "Bee1 '$1' zinciri (LiDAR engel / CAN emulatoru) Humble'a uyarlanmadi: bizim aracta LiDAR yok, CAN Bee1'e ozel."
    echo "Orijinali: ~/demetal_carla/demetal_sim_kurulum_v1/ros2_ws/src (Foxy)."
    exit 1 ;;
esac
# lane_follow her kareyi calisma klasorune lane_log.txt olarak yazar -> repo kokune degil carla/veri/'e
mkdir -p "$BURASI/veri" && cd "$BURASI/veri"
exec ros2 launch demetal_lane lane_follow.launch.py "$@"

#!/bin/bash
# Arkadasin calistir.sh'sinin ROS 2 Humble surumu (Ubuntu 22.04). CARLA sunucusu acikken:
#   carla/calistir_humble.sh control:=waypoint lane:=false [rota:=birincitur] [target_speed:=3.0]
#   carla/calistir_humble.sh rviz
# Kapatma: on planda TEK Ctrl-C (koprü senkron modu geri alir). Betikten: timeout --foreground -s INT <sn> ...
#   Arka planda (&) baslatilirsa SIGINT yok sayilir; kill -9 ile oldurulurse sunucu senkron modda kalir.
# carla Python paketi ~/.venvs/carla'da (sistem pip'ine kurulmaz: ROS 2 Humble'in numpy/opencv'ini bozar).
BURASI="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
source "$BURASI/ros2_ws/install/local_setup.bash" || { echo "once derle: cd $BURASI/ros2_ws && colcon build --symlink-install"; exit 1; }
export PYTHONPATH="$HOME/.venvs/carla/lib/python3.10/site-packages:$PYTHONPATH" PYTHONUNBUFFERED=1
export LC_NUMERIC=C    # Turkce yerel ayarda ondalik virgul OpenDRIVE ayristirmasini bozar (KURULUM_NOTLARI)
if [ "$1" = "rviz" ]; then
  shift; exec rviz2 -d "$(ros2 pkg prefix demetal_lane)/share/demetal_lane/rviz/demetal.rviz" "$@"
fi
exec ros2 launch demetal_lane lane_follow.launch.py "$@"

#!/bin/bash
# Bos bir Ubuntu 22.04'u bu projeyi calistirabilecek hale getirir.
# ROS 2 Humble + Gazebo 11 (Classic) + projenin kullandigi paketler.
#
# Kullanim (repo kokunden):   bash setup/install_ubuntu.sh
# Sonra:                       cd mergen_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
#
# Paket listesi 27.11.2026'da calisan makineden (Ubuntu 22.04, RTX 4070) cikarildi.
# NOT: Sifirdan bir makinede henuz denenmedi. Hata verirse adimi elle calistir.
set -e

if [ "$(lsb_release -cs)" != "jammy" ]; then
  echo "Bu script Ubuntu 22.04 (jammy) icin. Bulunan: $(lsb_release -ds)"; exit 1
fi

echo ">>> 1/4 Locale ve temel araclar"
sudo apt update
sudo apt install -y locales curl gnupg lsb-release software-properties-common git
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe

echo ">>> 2/4 ROS 2 apt deposu"
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update

echo ">>> 3/4 ROS 2 Humble + Gazebo 11 + proje paketleri"
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-robot-localization \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-tf2-tools \
  ros-humble-ackermann-msgs \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  python3-colcon-common-extensions python3-rosdep python3-numpy

# Opsiyonel: sadece LiDAR'li sim (use_lidar:=true) icin
sudo apt install -y ros-humble-velodyne-description ros-humble-velodyne-gazebo-plugins || \
  echo "(velodyne paketleri kurulamadi; LiDAR'siz sim yine calisir)"

echo ">>> 4/4 rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update

echo ">>> evo (yorunge degerlendirme) - ayri virtualenv, sistem numpy'ina (ROS) dokunmaz"
pip3 install --user -q virtualenv
[ -x ~/.venvs/evo/bin/evo_ape ] || { python3 -m virtualenv -q ~/.venvs/evo && ~/.venvs/evo/bin/pip install -q evo; }

cat <<'EOF'

Kurulum bitti. Simdi:
  cd mergen_ws
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install
  source install/setup.bash
  ros2 launch cart_sim cart_sim.launch.py

Her yeni terminalde:  source /opt/ros/humble/setup.bash && source <repo>/mergen_ws/install/setup.bash
EOF

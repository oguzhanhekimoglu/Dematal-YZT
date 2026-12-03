# ROS 2 Jazzy (Ubuntu 24.04) + TurtleBot3 + yeni Gazebo (Harmonic, ros_gz)
# Kurulum:  docker build -t mergen-jazzy docker/
FROM ros:jazzy

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-turtlebot3-gazebo \
      ros-jazzy-turtlebot3-description \
      ros-jazzy-ros-gz \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-rviz2 \
      ros-jazzy-xacro \
      python3-numpy python3-matplotlib python3-pytest \
      mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Konteyner, masaustu kullanicisiyla (uid 1000 = imajdaki 'ubuntu') calisir; dosyalar root'a ait olmaz.
ENV TURTLEBOT3_MODEL=waffle \
    ROS_DOMAIN_ID=42 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
RUN echo 'source /opt/ros/jazzy/setup.bash; [ -f /ws/ros2_ws/install/setup.bash ] && source /ws/ros2_ws/install/setup.bash' >> /home/ubuntu/.bashrc

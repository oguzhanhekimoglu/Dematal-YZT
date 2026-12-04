# ROS 2 + TurtleBot3 + Gazebo Classic 11 (Humble ya da Iron, Ubuntu 22.04)
# Kurulum:  docker build --build-arg DAGITIM=humble -t mergen-klasik-humble docker/
ARG DAGITIM=humble
FROM ros:${DAGITIM}
ARG DAGITIM

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${DAGITIM}-turtlebot3-gazebo \
      ros-${DAGITIM}-turtlebot3-description \
      ros-${DAGITIM}-gazebo-ros-pkgs \
      ros-${DAGITIM}-robot-state-publisher \
      ros-${DAGITIM}-rviz2 \
      ros-${DAGITIM}-xacro \
      python3-numpy python3-matplotlib python3-pytest \
      mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# 22.04 imajlarinda uid 1000 yok (24.04'te 'ubuntu' var): masaustu kullanicisiyla ayni uid'li kullanici
RUN useradd -m -u 1000 -s /bin/bash ubuntu
ENV TURTLEBOT3_MODEL=waffle \
    ROS_DOMAIN_ID=42 \
    ROS_LOCALHOST_ONLY=1 \
    DAGITIM=${DAGITIM}
RUN echo "source /opt/ros/${DAGITIM}/setup.bash; [ -f /ws/ros2_ws/install/setup.bash ] && source /ws/ros2_ws/install/setup.bash" >> /home/ubuntu/.bashrc

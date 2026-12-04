# ROS 2 Jazzy ya da Kilted (Ubuntu 24.04) + TurtleBot3 + yeni Gazebo (Jazzy: Harmonic, Kilted: Ionic; ros_gz)
# Kurulum:  docker build -t mergen-jazzy docker/   |   docker build --build-arg DAGITIM=kilted -t mergen-kilted docker/
ARG DAGITIM=jazzy
FROM ros:${DAGITIM}
ARG DAGITIM

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${DAGITIM}-turtlebot3-gazebo \
      ros-${DAGITIM}-turtlebot3-description \
      ros-${DAGITIM}-ros-gz \
      ros-${DAGITIM}-robot-state-publisher \
      ros-${DAGITIM}-rviz2 \
      ros-${DAGITIM}-xacro \
      python3-numpy python3-matplotlib python3-pytest \
      mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Konteyner, masaustu kullanicisiyla (uid 1000 = imajdaki 'ubuntu') calisir; dosyalar root'a ait olmaz.
ENV TURTLEBOT3_MODEL=waffle \
    ROS_DOMAIN_ID=42 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    DAGITIM=${DAGITIM}
RUN echo "source /opt/ros/${DAGITIM}/setup.bash; [ -f /ws/ros2_ws/install/setup.bash ] && source /ws/ros2_ws/install/setup.bash" >> /home/ubuntu/.bashrc

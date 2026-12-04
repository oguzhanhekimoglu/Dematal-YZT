# SEVIYE 3: lokalizasyon zinciri (robot_localization + bizim Python dugumleri), Gazebo'suz.
#   docker build --build-arg DAGITIM=jazzy -t seviye3-jazzy docker/
ARG DAGITIM=humble
FROM ros:${DAGITIM}
ARG DAGITIM
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${DAGITIM}-robot-localization python3-numpy \
    && rm -rf /var/lib/apt/lists/*
# 22.04 imajlarinda uid 1000 yok; 24.04'te 'ubuntu' var
RUN getent passwd 1000 >/dev/null || useradd -m -u 1000 -s /bin/bash ubuntu
ENV DAGITIM=${DAGITIM}

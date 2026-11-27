#!/bin/bash
# Acik kalan Gazebo / ROS 2 sim sureclerini kapatir.
# DIKKAT: Bunu tek basina calistir. Metninde "ros2 launch" gecen bir komutla ayni satira
# koyma: pkill -f o komutun kabugunu da oldurur.
pkill -x gzserver; pkill -x gzclient; pkill -x rviz2; pkill -x robot_state_pub; pkill -x static_transfor
pkill -f "ros2 launch"; pkill -f "lib/cart_sim/"; pkill -f "lib/mergen_localization/"
pkill -x ekf_node; pkill -x navsat_transfor
sleep 3
pgrep -x gzserver >/dev/null && echo "gzserver hala acik" || echo "temiz"

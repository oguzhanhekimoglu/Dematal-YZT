cmake_minimum_required(VERSION 3.8)
project(mergen_localization)
find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/wheel_odometry.py
  scripts/odom_eval.py
  scripts/drive_pattern.py
  scripts/gps_heading.py
  scripts/traj_align.py
  scripts/gps_fit.py
  scripts/yaw_rate_check.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()

cmake_minimum_required(VERSION 3.8)
project(cart_sim)
cmake_policy(SET CMP0100 NEW)  # Q_OBJECT iceren .hh dosyalari MOC'lansin

set(CMAKE_AUTOMOC ON)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(cart_sim_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

# --- Arac fizik/kontrol plugin'i (ModelPlugin) ---
add_library(cartplugin SHARED plugins/CartPlugin.cc)
ament_target_dependencies(cartplugin rclcpp gazebo_dev gazebo_ros cart_sim_msgs)
target_link_libraries(cartplugin ${GAZEBO_LIBRARIES})

# --- gzclient klavye plugin'i (GUIPlugin, ROS'suz) ---
add_library(kbplug SHARED plugins/KeyboardGUIPlugin.cc plugins/KeyboardGUIPlugin.hh)
target_link_libraries(kbplug ${GAZEBO_LIBRARIES} Qt5::Core Qt5::Widgets)

install(TARGETS cartplugin kbplug
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/odom_tf_broadcaster.py
  scripts/cart_teleop_key.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch urdf worlds rviz models config
  DESTINATION share/${PROJECT_NAME})

ament_package()

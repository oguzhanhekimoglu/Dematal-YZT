cmake_minimum_required(VERSION 3.8)
project(mergen_davranis)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

# BT dugumleri ve kayit kutuphanesi (ROS'tan bagimsiz -> GTest dogrudan baglayabilir)
add_library(mergen_davranis_dugumler STATIC
  src/dugumler/kosullar.cpp
  src/dugumler/eylemler.cpp
  src/dugumler/dugum_kayit.cpp
  src/algi_isleyici.cpp
  src/hedef_takibi.cpp
  src/gorev_turu.cpp
  src/lokalizasyon_asama.cpp
  src/basit_json.cpp
  src/arac_olculeri.cpp
  src/plan_takibi.cpp
  src/park_geometri.cpp
)
ament_target_dependencies(mergen_davranis_dugumler
  behaviortree_cpp
  vision_msgs
)

# Ana ROS 2 dugumu
add_executable(davranis_agaci_node
  src/davranis_agaci_node.cpp
  src/dunya_durumu.cpp
)
set_target_properties(davranis_agaci_node PROPERTIES OUTPUT_NAME davranis_agaci)
target_link_libraries(davranis_agaci_node mergen_davranis_dugumler)
ament_target_dependencies(davranis_agaci_node
  ament_index_cpp
  rclcpp
  behaviortree_cpp
  std_msgs
  std_srvs
  nav_msgs
  geometry_msgs
  vision_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS davranis_agaci_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY agaclar launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/sahte_algi.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_agac test/test_agac.cpp)
  if(TARGET test_agac)
    target_link_libraries(test_agac mergen_davranis_dugumler)
    ament_target_dependencies(test_agac behaviortree_cpp vision_msgs)
    target_compile_definitions(test_agac PRIVATE
      YARISMA_XML_YOLU="${CMAKE_CURRENT_SOURCE_DIR}/agaclar/yarisma.xml"
    )
  endif()
endif()

ament_package()

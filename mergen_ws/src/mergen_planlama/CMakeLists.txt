cmake_minimum_required(VERSION 3.8)
project(mergen_planlama)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/planlayici.py
  scripts/yerel_planlayici.py
  araclar/carla_graf_aktar.py
  araclar/park_alani_uret.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY haritalar
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_geo_donusum test/test_geo_donusum.py)
  ament_add_pytest_test(test_graf_planlayici test/test_graf_planlayici.py)
  ament_add_pytest_test(test_duz_planlayici test/test_duz_planlayici.py)
  ament_add_pytest_test(test_yerel_planlayici test/test_yerel_planlayici.py)
  ament_add_pytest_test(test_park_planlayici test/test_park_planlayici.py)
endif()

ament_package()

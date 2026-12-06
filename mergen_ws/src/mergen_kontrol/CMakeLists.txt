cmake_minimum_required(VERSION 3.8)
project(mergen_kontrol)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/yol_takip.py
  scripts/gazebo_adaptor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_pure_pursuit test/test_pure_pursuit.py)
  ament_add_pytest_test(test_hiz_pid test/test_hiz_pid.py)
  ament_add_pytest_test(test_adaptor_donusum test/test_adaptor_donusum.py)
  ament_add_pytest_test(test_kaynak_secimi test/test_kaynak_secimi.py)
endif()

ament_package()

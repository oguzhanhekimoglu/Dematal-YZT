cmake_minimum_required(VERSION 3.8)
project(mergen_localization)
find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/wheel_odometry.py
  scripts/odom_eval.py
  scripts/drive_pattern.py
  scripts/gps_heading.py
  scripts/traj_align.py
  scripts/yaw_rate_check.py
  scripts/make_test_geojson.py
  scripts/geojson_goals.py
  scripts/goal_eval.py
  scripts/err_record.py
  scripts/err_analyze.py
  scripts/rec_to_tum.py
  scripts/sensor_model.py
  scripts/imu_bias.py
  scripts/gps_stamp_fix.py
  scripts/feature_count.py
  scripts/stereo_check.py
  scripts/carla_adaptor.py
  scripts/gps_ofset_kalibrasyon.py
  scripts/stereo_info_fix.py
  scripts/serit_ihlal_olcer.py
  DESTINATION lib/${PROJECT_NAME})
# geo_utils.py: scriptlerin ortak modulu (calistirilabilir degil, yanlarina kurulur)
install(FILES scripts/geo_utils.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_serit_ihlal_olcer test/test_serit_ihlal_olcer.py)
endif()

ament_package()

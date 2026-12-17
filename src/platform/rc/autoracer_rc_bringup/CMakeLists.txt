cmake_minimum_required(VERSION 3.8)
project(autoracer_rc_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch udev
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    autoracer_rc_avoidance_launch
    test/test_avoidance_launch.py
  )
  ament_add_pytest_test(
    autoracer_rc_mapping_recording_contract
    test/test_mapping_recording_contract.py
  )
  ament_add_pytest_test(
    autoracer_rc_gnss_ndt_field_test
    test/test_gnss_ndt_field_test.py
  )
  ament_add_pytest_test(
    autoracer_rc_sensing_boundary
    test/test_sensing_boundary.py
  )
  ament_add_pytest_test(
    autoracer_rc_vehicle_boundary
    test/test_vehicle_boundary.py
  )
  ament_add_pytest_test(
    autoracer_rc_localization_bench_boundary
    test/test_localization_bench_boundary.py
  )
  ament_add_pytest_test(
    autoracer_rc_runtime_speed_profile
    test/test_runtime_speed_profile.py
  )
  ament_add_pytest_test(
    autoracer_rc_vehicle_dynamics_contract
    test/test_vehicle_dynamics_contract.py
  )
  ament_add_pytest_test(
    autoracer_rc_manual_model_contract
    test/test_manual_model_contract.py
  )
endif()

ament_package()

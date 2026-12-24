cmake_minimum_required(VERSION 3.14)
project(autoracer_control)

find_package(ament_cmake REQUIRED)
find_package(autoracer_localization REQUIRED)

install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(autoracer_localization)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tracking test/test_tracking.cpp)
  target_compile_features(test_tracking PRIVATE cxx_std_17)
  target_include_directories(test_tracking PRIVATE include)
  ament_target_dependencies(test_tracking autoracer_localization)
endif()

ament_package()

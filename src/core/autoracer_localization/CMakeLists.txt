cmake_minimum_required(VERSION 3.8)
project(autoracer_localization)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    autoracer_localization_platform_boundary
    test/test_localization_platform_boundary.py
  )
  ament_add_pytest_test(
    autoracer_localization_online
    test/test_online.py
  )
  ament_add_pytest_test(
    autoracer_localization_initialization
    test/test_initialization.py
  )
endif()

ament_package()

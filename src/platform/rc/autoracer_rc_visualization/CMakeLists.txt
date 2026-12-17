cmake_minimum_required(VERSION 3.8)
project(autoracer_rc_visualization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(autoware_adapi_v1_msgs REQUIRED)
find_package(autoware_control_msgs REQUIRED)
find_package(autoware_planning_msgs REQUIRED)
find_package(autoware_vehicle_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

add_library(${PROJECT_NAME}_plugins SHARED
  include/${PROJECT_NAME}/rc_runtime_panel.hpp
  include/${PROJECT_NAME}/trajectory_display.hpp
  src/rc_runtime_panel.cpp
  src/runtime_monitor.cpp
  src/trajectory_display.cpp
)
target_include_directories(${PROJECT_NAME}_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_plugins
  autoware_adapi_v1_msgs
  autoware_control_msgs
  autoware_planning_msgs
  autoware_vehicle_msgs
  diagnostic_msgs
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  rviz_common
  rviz_ogre_vendor
  rviz_rendering
  std_msgs
)
target_link_libraries(${PROJECT_NAME}_plugins
  Qt5::Core
  Qt5::Widgets
)

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)
install(
  TARGETS ${PROJECT_NAME}_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_runtime_monitor
    test/test_runtime_monitor.cpp
  )
  target_link_libraries(test_runtime_monitor ${PROJECT_NAME}_plugins)
  ament_target_dependencies(test_runtime_monitor
    autoware_adapi_v1_msgs
    autoware_control_msgs
    autoware_planning_msgs
    autoware_vehicle_msgs
    diagnostic_msgs
    nav_msgs
    rclcpp
    std_msgs
  )
  set_tests_properties(test_runtime_monitor PROPERTIES
    ENVIRONMENT
      "ROS_DOMAIN_ID=214;FASTDDS_BUILTIN_TRANSPORTS=SHM;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log"
  )

  ament_add_gtest(test_trajectory_display
    test/test_trajectory_display.cpp
  )
  target_link_libraries(test_trajectory_display ${PROJECT_NAME}_plugins)
  ament_target_dependencies(test_trajectory_display
    autoware_planning_msgs
    pluginlib
    rviz_common
  )
  set_tests_properties(test_trajectory_display PROPERTIES
    ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
  )

  ament_add_pytest_test(test_visualization_contract
    test/test_visualization_contract.py
  )
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()

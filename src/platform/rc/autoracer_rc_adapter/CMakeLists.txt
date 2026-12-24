cmake_minimum_required(VERSION 3.8)
project(autoracer_rc_adapter)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(autoware_control_msgs REQUIRED)
find_package(autoware_vehicle_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tier4_vehicle_msgs REQUIRED)
find_package(OpenMP REQUIRED)
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED)
find_package(PCL REQUIRED COMPONENTS sample_consensus)

ament_python_install_package(autoracer_rc_adapter)

add_library(indoor_geometry SHARED src/indoor_grid_kernel.cpp src/indoor_algorithms.cpp)
target_link_libraries(indoor_geometry PRIVATE OpenMP::OpenMP_CXX osqp::osqp pcl_sample_consensus)

add_library(c32_pointcloud_adapter SHARED
  src/c32_pointcloud_adapter.cpp
)
target_include_directories(c32_pointcloud_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(c32_pointcloud_adapter sensor_msgs)

add_executable(c32_pointcloud_adapter_node
  src/c32_pointcloud_adapter_node.cpp
)
target_link_libraries(c32_pointcloud_adapter_node c32_pointcloud_adapter)
ament_target_dependencies(c32_pointcloud_adapter_node rclcpp sensor_msgs)

add_executable(imu_qos_adapter_node
  src/imu_qos_adapter_node.cpp
)
ament_target_dependencies(imu_qos_adapter_node rclcpp sensor_msgs)

add_library(rc_vehicle_support SHARED
  src/rc_serial_protocol.cpp
  src/rc_vehicle_kinematics.cpp
  src/rc_vehicle_state.cpp
)
target_include_directories(rc_vehicle_support PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(rc_vehicle_interface_node
  src/rc_vehicle_interface_node.cpp
)
target_link_libraries(rc_vehicle_interface_node rc_vehicle_support)
ament_target_dependencies(
  rc_vehicle_interface_node
  diagnostic_msgs
  autoware_control_msgs
  autoware_vehicle_msgs
  rclcpp
  sensor_msgs
  tier4_vehicle_msgs
)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  PROGRAMS
    scripts/g90_nmea_adapter
    scripts/g90_ntrip_relay
    scripts/manual_initial_pose_bridge
    scripts/rc_obstacle_avoidance
    scripts/rc_indoor_perception
  DESTINATION lib/${PROJECT_NAME}
)
install(
  TARGETS
    indoor_geometry
    c32_pointcloud_adapter
    c32_pointcloud_adapter_node
    imu_qos_adapter_node
    rc_vehicle_support
    rc_vehicle_interface_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(test_indoor_runtime
    test/test_indoor_runtime.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ENV OPENBLAS_NUM_THREADS=1
      ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log
      INDOOR_GEOMETRY_LIBRARY=$<TARGET_FILE:indoor_geometry>
  )

  ament_add_pytest_test(test_avoidance
    test/test_avoidance.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ENV OPENBLAS_NUM_THREADS=1
  )
  ament_add_pytest_test(test_avoidance_node
    test/test_avoidance_node.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ENV OPENBLAS_NUM_THREADS=1
      ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log
  )

  ament_add_pytest_test(test_nmea_gnss
    test/test_nmea_gnss.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  ament_add_pytest_test(test_g90_adapter_node
    test/test_g90_adapter_node.py
    APPEND_ENV
      PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log
  )
  ament_add_pytest_test(test_g90_ntrip_relay_node
    test/test_g90_ntrip_relay_node.py
    APPEND_ENV
      PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log
  )
  ament_add_pytest_test(test_manual_initial_pose_bridge
    test/test_manual_initial_pose_bridge.py
    APPEND_ENV
      PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log
  )

  ament_add_gtest(test_c32_pointcloud_adapter
    test/test_c32_pointcloud_adapter.cpp
  )
  target_link_libraries(test_c32_pointcloud_adapter c32_pointcloud_adapter)
  ament_target_dependencies(test_c32_pointcloud_adapter sensor_msgs)

  ament_add_gtest(test_rc_serial_protocol
    test/test_rc_serial_protocol.cpp
  )
  target_link_libraries(test_rc_serial_protocol rc_vehicle_support)

  ament_add_gtest(test_rc_vehicle_kinematics
    test/test_rc_vehicle_kinematics.cpp
  )
  target_link_libraries(test_rc_vehicle_kinematics rc_vehicle_support)

  ament_add_gtest(test_rc_vehicle_state
    test/test_rc_vehicle_state.cpp
  )
  target_link_libraries(test_rc_vehicle_state rc_vehicle_support)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  autoware_control_msgs
  autoware_vehicle_msgs
  sensor_msgs
  tier4_vehicle_msgs
)
ament_package()

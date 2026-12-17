#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include "autoracer_rc_visualization/runtime_monitor.hpp"

namespace autoracer_rc_visualization
{
namespace
{

using namespace std::chrono_literals;

diagnostic_msgs::msg::KeyValue key_value(
  const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue result;
  result.key = key;
  result.value = value;
  return result;
}

class RuntimeMonitorTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(RuntimeMonitorTest, ReceivesFormalTopicsAndExpiresOnlyDynamicData)
{
  auto subscriber_node = std::make_shared<rclcpp::Node>("rc_visualization_monitor_test");
  auto publisher_node = std::make_shared<rclcpp::Node>("rc_visualization_fixture_test");
  auto monitor = RuntimeMonitor::create(subscriber_node);

  const auto dynamic_qos =
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
  const auto state_qos =
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  const auto diagnostic_qos =
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();

  const auto target_pub = publisher_node->create_publisher<autoware_control_msgs::msg::Control>(
    "/control/command/control_cmd", dynamic_qos);
  const auto velocity_pub =
    publisher_node->create_publisher<autoware_vehicle_msgs::msg::VelocityReport>(
    "/vehicle/status/velocity_status", dynamic_qos);
  const auto steering_pub =
    publisher_node->create_publisher<autoware_vehicle_msgs::msg::SteeringReport>(
    "/vehicle/status/steering_status", dynamic_qos);
  const auto odometry_pub = publisher_node->create_publisher<nav_msgs::msg::Odometry>(
    "/localization/kinematic_state", dynamic_qos);
  const auto localization_pub = publisher_node->create_publisher<
    autoware_adapi_v1_msgs::msg::LocalizationInitializationState>(
    "/api/localization/initialization_state", state_qos);
  const auto route_pub = publisher_node->create_publisher<autoware_planning_msgs::msg::RouteState>(
    "/planning/route_state", state_qos);
  const auto runtime_pub = publisher_node->create_publisher<std_msgs::msg::String>(
    "/system/race_runtime/state", state_qos);
  const auto mode_pub =
    publisher_node->create_publisher<autoware_vehicle_msgs::msg::ControlModeReport>(
    "/vehicle/status/control_mode", dynamic_qos);
  const auto gear_pub = publisher_node->create_publisher<autoware_vehicle_msgs::msg::GearReport>(
    "/vehicle/status/gear_status", dynamic_qos);
  const auto diagnostics_pub =
    publisher_node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", diagnostic_qos);

  autoware_control_msgs::msg::Control target;
  target.longitudinal.velocity = 1.0F;
  target.lateral.steering_tire_angle = 0.12F;
  autoware_vehicle_msgs::msg::VelocityReport velocity;
  velocity.longitudinal_velocity = 0.82F;
  autoware_vehicle_msgs::msg::SteeringReport steering;
  steering.steering_tire_angle = 0.10F;
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.position.x = 12.5;
  odometry.pose.pose.position.y = -3.25;
  odometry.pose.pose.orientation.w = std::cos(0.25);
  odometry.pose.pose.orientation.z = std::sin(0.25);
  autoware_adapi_v1_msgs::msg::LocalizationInitializationState localization;
  localization.state =
    autoware_adapi_v1_msgs::msg::LocalizationInitializationState::INITIALIZED;
  autoware_planning_msgs::msg::RouteState route;
  route.state = autoware_planning_msgs::msg::RouteState::SET;
  std_msgs::msg::String runtime;
  runtime.data =
    R"({"state":"READY","reason":"READY","ready":true,"control_enabled":false})";
  autoware_vehicle_msgs::msg::ControlModeReport mode;
  mode.mode = autoware_vehicle_msgs::msg::ControlModeReport::MANUAL;
  autoware_vehicle_msgs::msg::GearReport gear;
  gear.report = autoware_vehicle_msgs::msg::GearReport::PARK;
  diagnostic_msgs::msg::DiagnosticArray diagnostics;
  diagnostic_msgs::msg::DiagnosticStatus g90;
  g90.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  g90.hardware_id = "G90";
  g90.message = "RTK Float accepted by the Core GNSS boundary";
  g90.values = {
    key_value("receiver_rtk_state", "float"),
    key_value("core_gnss_usable", "true"),
    key_value("gga_quality", "5"),
    key_value("heading_mode", "A"),
    key_value("last_gga_age_sec", "0.10"),
    key_value("heading_age_sec", "0.08"),
    key_value("gst_age_sec", "0.12"),
    key_value("runtime_prerequisite", "ready"),
  };
  diagnostics.status.push_back(g90);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(subscriber_node);
  executor.add_node(publisher_node);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  RuntimeSnapshot snapshot;
  while (std::chrono::steady_clock::now() < deadline) {
    target_pub->publish(target);
    velocity_pub->publish(velocity);
    steering_pub->publish(steering);
    odometry_pub->publish(odometry);
    localization_pub->publish(localization);
    route_pub->publish(route);
    runtime_pub->publish(runtime);
    mode_pub->publish(mode);
    gear_pub->publish(gear);
    diagnostics_pub->publish(diagnostics);
    executor.spin_some();
    snapshot = monitor->snapshot();
    if (snapshot.gnss.state == DataState::Fresh &&
      snapshot.actual_speed_mps.state == DataState::Fresh &&
      snapshot.runtime.state == DataState::Fresh)
    {
      break;
    }
    std::this_thread::sleep_for(10ms);
  }

  EXPECT_EQ(snapshot.actual_speed_mps.state, DataState::Fresh);
  EXPECT_NEAR(snapshot.actual_speed_mps.value, 0.82, 1.0e-5);
  EXPECT_EQ(snapshot.target_speed_mps.state, DataState::Fresh);
  EXPECT_NEAR(snapshot.target_speed_mps.value, 1.0, 1.0e-5);
  EXPECT_NEAR(snapshot.actual_steering_rad.value, 0.10, 1.0e-5);
  EXPECT_NEAR(snapshot.target_steering_rad.value, 0.12, 1.0e-5);
  ASSERT_EQ(snapshot.pose.state, DataState::Fresh);
  EXPECT_DOUBLE_EQ(snapshot.pose.value.x_m, 12.5);
  EXPECT_DOUBLE_EQ(snapshot.pose.value.y_m, -3.25);
  EXPECT_NEAR(snapshot.pose.value.yaw_deg, 28.6478898, 1.0e-5);
  EXPECT_EQ(snapshot.localization_state.value, localization.state);
  EXPECT_EQ(snapshot.route_state.value, route.state);
  ASSERT_EQ(snapshot.runtime.state, DataState::Fresh);
  EXPECT_EQ(snapshot.runtime.value.state, "READY");
  EXPECT_TRUE(snapshot.runtime.value.ready);
  EXPECT_EQ(snapshot.control_mode.value, mode.mode);
  EXPECT_EQ(snapshot.gear.value, gear.report);
  ASSERT_EQ(snapshot.gnss.state, DataState::Fresh);
  EXPECT_EQ(snapshot.gnss.value.receiver_rtk_state, "float");
  EXPECT_EQ(snapshot.gnss.value.core_gnss_usable, "true");
  EXPECT_EQ(snapshot.gnss.value.heading_mode, "A");

  const auto future = std::chrono::steady_clock::now() + 3s;
  const RuntimeSnapshot stale = monitor->snapshot(future);
  EXPECT_EQ(stale.actual_speed_mps.state, DataState::Stale);
  EXPECT_EQ(stale.target_speed_mps.state, DataState::Stale);
  EXPECT_EQ(stale.pose.state, DataState::Stale);
  EXPECT_EQ(stale.runtime.state, DataState::Stale);
  EXPECT_EQ(stale.control_mode.state, DataState::Stale);
  EXPECT_EQ(stale.gear.state, DataState::Stale);
  EXPECT_EQ(stale.gnss.state, DataState::Stale);
  EXPECT_EQ(stale.localization_state.state, DataState::Fresh);
  EXPECT_EQ(stale.route_state.state, DataState::Fresh);

  executor.remove_node(publisher_node);
  executor.remove_node(subscriber_node);
}

TEST_F(RuntimeMonitorTest, RejectsMalformedRuntimeAndQuaternion)
{
  RuntimeInfo runtime;
  EXPECT_FALSE(parse_runtime_info("not-json", runtime));
  EXPECT_FALSE(parse_runtime_info(R"({"state":"READY","reason":"READY"})", runtime));
  EXPECT_TRUE(parse_runtime_info(
    R"({"state":"ACTIVE","reason":"RUNNING","ready":true,"control_enabled":true})",
    runtime));
  EXPECT_EQ(runtime.state, "ACTIVE");
  EXPECT_TRUE(runtime.ready);
  EXPECT_TRUE(runtime.control_enabled);

  geometry_msgs::msg::Quaternion quaternion;
  quaternion.w = 0.0;
  double yaw_deg = 0.0;
  EXPECT_FALSE(quaternion_yaw_degrees(quaternion, yaw_deg));
  quaternion.w = std::cos(0.5);
  quaternion.z = std::sin(0.5);
  EXPECT_TRUE(quaternion_yaw_degrees(quaternion, yaw_deg));
  EXPECT_NEAR(yaw_deg, 57.2957795, 1.0e-5);
}

TEST_F(RuntimeMonitorTest, MapsOnlyDeclaredMessageEnums)
{
  EXPECT_EQ(localization_state_name(
    autoware_adapi_v1_msgs::msg::LocalizationInitializationState::INITIALIZED),
    "INITIALIZED");
  EXPECT_EQ(route_state_name(autoware_planning_msgs::msg::RouteState::ARRIVED), "ARRIVED");
  EXPECT_EQ(control_mode_name(
    autoware_vehicle_msgs::msg::ControlModeReport::AUTONOMOUS), "AUTONOMOUS");
  EXPECT_EQ(gear_name(autoware_vehicle_msgs::msg::GearReport::DRIVE), "DRIVE");
  EXPECT_EQ(gear_name(255U), "UNKNOWN(255)");
}

}  // namespace
}  // namespace autoracer_rc_visualization

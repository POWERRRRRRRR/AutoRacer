#ifndef AUTORACER_RC_VISUALIZATION__RUNTIME_MONITOR_HPP_
#define AUTORACER_RC_VISUALIZATION__RUNTIME_MONITOR_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp"
#include "autoware_control_msgs/msg/control.hpp"
#include "autoware_planning_msgs/msg/route_state.hpp"
#include "autoware_vehicle_msgs/msg/control_mode_report.hpp"
#include "autoware_vehicle_msgs/msg/gear_report.hpp"
#include "autoware_vehicle_msgs/msg/steering_report.hpp"
#include "autoware_vehicle_msgs/msg/velocity_report.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace autoracer_rc_visualization
{

enum class DataState
{
  Missing,
  Fresh,
  Stale,
  Invalid,
};

template<typename T>
struct Reading
{
  DataState state{DataState::Missing};
  T value{};
  double age_sec{0.0};
};

struct Pose2d
{
  double x_m{0.0};
  double y_m{0.0};
  double yaw_deg{0.0};
};

struct RuntimeInfo
{
  std::string state;
  std::string reason;
  bool ready{false};
  bool control_enabled{false};
};

struct GnssInfo
{
  std::uint8_t level{diagnostic_msgs::msg::DiagnosticStatus::STALE};
  std::string message;
  std::string receiver_rtk_state{"unknown"};
  std::string core_gnss_usable{"unknown"};
  std::string gga_quality{"unknown"};
  std::string heading_mode{"unknown"};
  std::string last_gga_age_sec{"unknown"};
  std::string heading_age_sec{"unknown"};
  std::string gst_age_sec{"unknown"};
  std::string runtime_prerequisite{"unknown"};
};

struct RuntimeSnapshot
{
  Reading<double> actual_speed_mps;
  Reading<double> target_speed_mps;
  Reading<double> actual_steering_rad;
  Reading<double> target_steering_rad;
  Reading<Pose2d> pose;
  Reading<std::uint16_t> localization_state;
  Reading<std::uint8_t> route_state;
  Reading<RuntimeInfo> runtime;
  Reading<std::uint8_t> control_mode;
  Reading<std::uint8_t> gear;
  Reading<GnssInfo> gnss;
};

bool parse_runtime_info(const std::string & json, RuntimeInfo & output);
bool extract_g90_info(const diagnostic_msgs::msg::DiagnosticArray & message, GnssInfo & output);
bool quaternion_yaw_degrees(
  const geometry_msgs::msg::Quaternion & quaternion, double & yaw_deg);

std::string localization_state_name(std::uint16_t state);
std::string route_state_name(std::uint8_t state);
std::string control_mode_name(std::uint8_t mode);
std::string gear_name(std::uint8_t gear);

class RuntimeMonitor : public std::enable_shared_from_this<RuntimeMonitor>
{
public:
  using SteadyTime = std::chrono::steady_clock::time_point;

  static std::shared_ptr<RuntimeMonitor> create(const rclcpp::Node::SharedPtr & node);
  ~RuntimeMonitor() = default;

  RuntimeSnapshot snapshot(
    SteadyTime now = std::chrono::steady_clock::now()) const;

private:
  template<typename T>
  struct TimedValue
  {
    bool received{false};
    bool valid{false};
    T value{};
    SteadyTime received_at{};
  };

  explicit RuntimeMonitor(rclcpp::Node::SharedPtr node);
  void initialize_subscriptions();

  template<typename T>
  static Reading<T> observe(
    const TimedValue<T> & timed, SteadyTime now,
    std::optional<double> timeout_sec);

  template<typename T>
  void update(TimedValue<T> & target, const T & value, bool valid);

  void on_target_command(const autoware_control_msgs::msg::Control & message);
  void on_velocity(const autoware_vehicle_msgs::msg::VelocityReport & message);
  void on_steering(const autoware_vehicle_msgs::msg::SteeringReport & message);
  void on_odometry(const nav_msgs::msg::Odometry & message);
  void on_localization_state(
    const autoware_adapi_v1_msgs::msg::LocalizationInitializationState & message);
  void on_route_state(const autoware_planning_msgs::msg::RouteState & message);
  void on_runtime_state(const std_msgs::msg::String & message);
  void on_control_mode(const autoware_vehicle_msgs::msg::ControlModeReport & message);
  void on_gear(const autoware_vehicle_msgs::msg::GearReport & message);
  void on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & message);

  rclcpp::Node::SharedPtr node_;
  mutable std::mutex mutex_;

  TimedValue<double> actual_speed_mps_;
  TimedValue<double> target_speed_mps_;
  TimedValue<double> actual_steering_rad_;
  TimedValue<double> target_steering_rad_;
  TimedValue<Pose2d> pose_;
  TimedValue<std::uint16_t> localization_state_;
  TimedValue<std::uint8_t> route_state_;
  TimedValue<RuntimeInfo> runtime_;
  TimedValue<std::uint8_t> control_mode_;
  TimedValue<std::uint8_t> gear_;
  TimedValue<GnssInfo> gnss_;

  rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr target_command_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr velocity_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr steering_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<
    autoware_adapi_v1_msgs::msg::LocalizationInitializationState>::SharedPtr
  localization_state_sub_;
  rclcpp::Subscription<autoware_planning_msgs::msg::RouteState>::SharedPtr route_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr runtime_state_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr
  control_mode_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::GearReport>::SharedPtr gear_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
};

}  // namespace autoracer_rc_visualization

#endif  // AUTORACER_RC_VISUALIZATION__RUNTIME_MONITOR_HPP_

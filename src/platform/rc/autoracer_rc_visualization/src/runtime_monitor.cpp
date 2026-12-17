#include "autoracer_rc_visualization/runtime_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QString>

namespace autoracer_rc_visualization
{
namespace
{

constexpr double kDynamicTimeoutSec = 0.75;
constexpr double kRuntimeTimeoutSec = 0.50;
constexpr double kGnssTimeoutSec = 2.50;
constexpr double kRadiansToDegrees = 57.2957795130823208768;

std::string diagnostic_value(
  const diagnostic_msgs::msg::DiagnosticStatus & status,
  const std::string & key)
{
  for (const auto & value : status.values) {
    if (value.key == key) {
      return value.value;
    }
  }
  return "unknown";
}

template<typename Callback>
auto lock_and_call(
  const std::weak_ptr<RuntimeMonitor> & weak_monitor,
  Callback && callback)
{
  if (const auto monitor = weak_monitor.lock()) {
    callback(*monitor);
  }
}

}  // namespace

bool parse_runtime_info(const std::string & json, RuntimeInfo & output)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(
    QByteArray::fromStdString(json), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    return false;
  }

  const auto object = document.object();
  const auto state = object.value(QStringLiteral("state"));
  const auto reason = object.value(QStringLiteral("reason"));
  const auto ready = object.value(QStringLiteral("ready"));
  if (!state.isString() || !reason.isString() || !ready.isBool()) {
    return false;
  }

  output.state = state.toString().toStdString();
  output.reason = reason.toString().toStdString();
  output.ready = ready.toBool();
  const auto control_enabled = object.value(QStringLiteral("control_enabled"));
  output.control_enabled = control_enabled.isBool() && control_enabled.toBool();
  return !output.state.empty();
}

bool extract_g90_info(
  const diagnostic_msgs::msg::DiagnosticArray & message,
  GnssInfo & output)
{
  for (const auto & status : message.status) {
    if (status.hardware_id != "G90") {
      continue;
    }

    output.level = status.level;
    output.message = status.message;
    output.receiver_rtk_state = diagnostic_value(status, "receiver_rtk_state");
    output.core_gnss_usable = diagnostic_value(status, "core_gnss_usable");
    output.gga_quality = diagnostic_value(status, "gga_quality");
    output.heading_mode = diagnostic_value(status, "heading_mode");
    output.last_gga_age_sec = diagnostic_value(status, "last_gga_age_sec");
    output.heading_age_sec = diagnostic_value(status, "heading_age_sec");
    output.gst_age_sec = diagnostic_value(status, "gst_age_sec");
    output.runtime_prerequisite = diagnostic_value(status, "runtime_prerequisite");
    return true;
  }
  return false;
}

bool quaternion_yaw_degrees(
  const geometry_msgs::msg::Quaternion & quaternion,
  double & yaw_deg)
{
  if (!std::isfinite(quaternion.x) || !std::isfinite(quaternion.y) ||
    !std::isfinite(quaternion.z) || !std::isfinite(quaternion.w))
  {
    return false;
  }

  const double norm = std::sqrt(
    quaternion.x * quaternion.x + quaternion.y * quaternion.y +
    quaternion.z * quaternion.z + quaternion.w * quaternion.w);
  if (!std::isfinite(norm) || norm < 1.0e-9) {
    return false;
  }

  const double x = quaternion.x / norm;
  const double y = quaternion.y / norm;
  const double z = quaternion.z / norm;
  const double w = quaternion.w / norm;
  const double sin_yaw = 2.0 * (w * z + x * y);
  const double cos_yaw = 1.0 - 2.0 * (y * y + z * z);
  yaw_deg = std::atan2(sin_yaw, cos_yaw) * kRadiansToDegrees;
  return std::isfinite(yaw_deg);
}

std::string localization_state_name(const std::uint16_t state)
{
  using State = autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
  switch (state) {
    case State::UNKNOWN:
      return "UNKNOWN";
    case State::UNINITIALIZED:
      return "UNINITIALIZED";
    case State::INITIALIZING:
      return "INITIALIZING";
    case State::INITIALIZED:
      return "INITIALIZED";
    default:
      return "UNKNOWN(" + std::to_string(state) + ")";
  }
}

std::string route_state_name(const std::uint8_t state)
{
  using State = autoware_planning_msgs::msg::RouteState;
  switch (state) {
    case State::UNKNOWN:
      return "UNKNOWN";
    case State::INITIALIZING:
      return "INITIALIZING";
    case State::UNSET:
      return "UNSET";
    case State::ROUTING:
      return "ROUTING";
    case State::SET:
      return "SET";
    case State::REROUTING:
      return "REROUTING";
    case State::ARRIVED:
      return "ARRIVED";
    case State::ABORTED:
      return "ABORTED";
    case State::INTERRUPTED:
      return "INTERRUPTED";
    default:
      return "UNKNOWN(" + std::to_string(state) + ")";
  }
}

std::string control_mode_name(const std::uint8_t mode)
{
  using Mode = autoware_vehicle_msgs::msg::ControlModeReport;
  switch (mode) {
    case Mode::NO_COMMAND:
      return "NO_COMMAND";
    case Mode::AUTONOMOUS:
      return "AUTONOMOUS";
    case Mode::AUTONOMOUS_STEER_ONLY:
      return "AUTO_STEER_ONLY";
    case Mode::AUTONOMOUS_VELOCITY_ONLY:
      return "AUTO_VELOCITY_ONLY";
    case Mode::MANUAL:
      return "MANUAL";
    case Mode::DISENGAGED:
      return "DISENGAGED";
    case Mode::NOT_READY:
      return "NOT_READY";
    default:
      return "UNKNOWN(" + std::to_string(mode) + ")";
  }
}

std::string gear_name(const std::uint8_t gear)
{
  using Gear = autoware_vehicle_msgs::msg::GearReport;
  if (gear >= Gear::DRIVE && gear <= Gear::DRIVE_18) {
    if (gear == Gear::DRIVE) {
      return "DRIVE";
    }
    return "DRIVE_" + std::to_string(gear - Gear::DRIVE + 1U);
  }
  switch (gear) {
    case Gear::NONE:
      return "NONE";
    case Gear::NEUTRAL:
      return "NEUTRAL";
    case Gear::REVERSE:
      return "REVERSE";
    case Gear::REVERSE_2:
      return "REVERSE_2";
    case Gear::PARK:
      return "PARK";
    case Gear::LOW:
      return "LOW";
    case Gear::LOW_2:
      return "LOW_2";
    default:
      return "UNKNOWN(" + std::to_string(gear) + ")";
  }
}

std::shared_ptr<RuntimeMonitor> RuntimeMonitor::create(
  const rclcpp::Node::SharedPtr & node)
{
  if (!node) {
    throw std::invalid_argument("RuntimeMonitor requires a ROS node");
  }
  auto monitor = std::shared_ptr<RuntimeMonitor>(new RuntimeMonitor(node));
  monitor->initialize_subscriptions();
  return monitor;
}

RuntimeMonitor::RuntimeMonitor(rclcpp::Node::SharedPtr node)
: node_(std::move(node))
{
}

void RuntimeMonitor::initialize_subscriptions()
{
  const auto dynamic_qos =
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
  const auto state_qos =
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  const auto diagnostic_qos =
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  const std::weak_ptr<RuntimeMonitor> weak_monitor = shared_from_this();

  target_command_sub_ = node_->create_subscription<autoware_control_msgs::msg::Control>(
    "/control/command/control_cmd", dynamic_qos,
    [weak_monitor](const autoware_control_msgs::msg::Control::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_target_command(*message);
      });
    });
  velocity_sub_ = node_->create_subscription<autoware_vehicle_msgs::msg::VelocityReport>(
    "/vehicle/status/velocity_status", dynamic_qos,
    [weak_monitor](const autoware_vehicle_msgs::msg::VelocityReport::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_velocity(*message);
      });
    });
  steering_sub_ = node_->create_subscription<autoware_vehicle_msgs::msg::SteeringReport>(
    "/vehicle/status/steering_status", dynamic_qos,
    [weak_monitor](const autoware_vehicle_msgs::msg::SteeringReport::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_steering(*message);
      });
    });
  odometry_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/localization/kinematic_state", dynamic_qos,
    [weak_monitor](const nav_msgs::msg::Odometry::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_odometry(*message);
      });
    });
  localization_state_sub_ = node_->create_subscription<
    autoware_adapi_v1_msgs::msg::LocalizationInitializationState>(
    "/api/localization/initialization_state", state_qos,
    [weak_monitor](
      const autoware_adapi_v1_msgs::msg::LocalizationInitializationState::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_localization_state(*message);
      });
    });
  route_state_sub_ = node_->create_subscription<autoware_planning_msgs::msg::RouteState>(
    "/planning/route_state", state_qos,
    [weak_monitor](const autoware_planning_msgs::msg::RouteState::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_route_state(*message);
      });
    });
  runtime_state_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/system/race_runtime/state", state_qos,
    [weak_monitor](const std_msgs::msg::String::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_runtime_state(*message);
      });
    });
  control_mode_sub_ =
    node_->create_subscription<autoware_vehicle_msgs::msg::ControlModeReport>(
    "/vehicle/status/control_mode", dynamic_qos,
    [weak_monitor](
      const autoware_vehicle_msgs::msg::ControlModeReport::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_control_mode(*message);
      });
    });
  gear_sub_ = node_->create_subscription<autoware_vehicle_msgs::msg::GearReport>(
    "/vehicle/status/gear_status", dynamic_qos,
    [weak_monitor](const autoware_vehicle_msgs::msg::GearReport::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_gear(*message);
      });
    });
  diagnostics_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", diagnostic_qos,
    [weak_monitor](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      lock_and_call(weak_monitor, [&message](RuntimeMonitor & monitor) {
        monitor.on_diagnostics(*message);
      });
    });
}

template<typename T>
void RuntimeMonitor::update(TimedValue<T> & target, const T & value, const bool valid)
{
  target.received = true;
  target.valid = valid;
  target.value = value;
  target.received_at = std::chrono::steady_clock::now();
}

void RuntimeMonitor::on_target_command(const autoware_control_msgs::msg::Control & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(
    target_speed_mps_, static_cast<double>(message.longitudinal.velocity),
    std::isfinite(message.longitudinal.velocity));
  update(
    target_steering_rad_, static_cast<double>(message.lateral.steering_tire_angle),
    std::isfinite(message.lateral.steering_tire_angle));
}

void RuntimeMonitor::on_velocity(const autoware_vehicle_msgs::msg::VelocityReport & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(
    actual_speed_mps_, static_cast<double>(message.longitudinal_velocity),
    std::isfinite(message.longitudinal_velocity));
}

void RuntimeMonitor::on_steering(const autoware_vehicle_msgs::msg::SteeringReport & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(
    actual_steering_rad_, static_cast<double>(message.steering_tire_angle),
    std::isfinite(message.steering_tire_angle));
}

void RuntimeMonitor::on_odometry(const nav_msgs::msg::Odometry & message)
{
  Pose2d pose;
  pose.x_m = message.pose.pose.position.x;
  pose.y_m = message.pose.pose.position.y;
  const bool valid =
    std::isfinite(pose.x_m) && std::isfinite(pose.y_m) &&
    quaternion_yaw_degrees(message.pose.pose.orientation, pose.yaw_deg);
  std::lock_guard<std::mutex> lock(mutex_);
  update(pose_, pose, valid);
}

void RuntimeMonitor::on_localization_state(
  const autoware_adapi_v1_msgs::msg::LocalizationInitializationState & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(localization_state_, message.state, true);
}

void RuntimeMonitor::on_route_state(const autoware_planning_msgs::msg::RouteState & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(route_state_, message.state, true);
}

void RuntimeMonitor::on_runtime_state(const std_msgs::msg::String & message)
{
  RuntimeInfo info;
  const bool valid = parse_runtime_info(message.data, info);
  std::lock_guard<std::mutex> lock(mutex_);
  update(runtime_, info, valid);
}

void RuntimeMonitor::on_control_mode(
  const autoware_vehicle_msgs::msg::ControlModeReport & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(control_mode_, message.mode, true);
}

void RuntimeMonitor::on_gear(const autoware_vehicle_msgs::msg::GearReport & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  update(gear_, message.report, true);
}

void RuntimeMonitor::on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & message)
{
  GnssInfo info;
  if (!extract_g90_info(message, info)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  update(gnss_, info, true);
}

template<typename T>
Reading<T> RuntimeMonitor::observe(
  const TimedValue<T> & timed,
  const SteadyTime now,
  const std::optional<double> timeout_sec)
{
  Reading<T> reading;
  if (!timed.received) {
    return reading;
  }

  reading.value = timed.value;
  reading.age_sec = std::max(
    0.0, std::chrono::duration<double>(now - timed.received_at).count());
  if (timeout_sec && reading.age_sec > *timeout_sec) {
    reading.state = DataState::Stale;
  } else if (!timed.valid) {
    reading.state = DataState::Invalid;
  } else {
    reading.state = DataState::Fresh;
  }
  return reading;
}

RuntimeSnapshot RuntimeMonitor::snapshot(const SteadyTime now) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  RuntimeSnapshot result;
  result.actual_speed_mps = observe(actual_speed_mps_, now, kDynamicTimeoutSec);
  result.target_speed_mps = observe(target_speed_mps_, now, kDynamicTimeoutSec);
  result.actual_steering_rad = observe(actual_steering_rad_, now, kDynamicTimeoutSec);
  result.target_steering_rad = observe(target_steering_rad_, now, kDynamicTimeoutSec);
  result.pose = observe(pose_, now, kDynamicTimeoutSec);
  result.localization_state = observe(localization_state_, now, std::nullopt);
  result.route_state = observe(route_state_, now, std::nullopt);
  result.runtime = observe(runtime_, now, kRuntimeTimeoutSec);
  result.control_mode = observe(control_mode_, now, kDynamicTimeoutSec);
  result.gear = observe(gear_, now, kDynamicTimeoutSec);
  result.gnss = observe(gnss_, now, kGnssTimeoutSec);
  return result;
}

}  // namespace autoracer_rc_visualization

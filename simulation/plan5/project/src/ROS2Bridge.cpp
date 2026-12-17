#include "ROS2Bridge.h"
#include "LocalizationVizMath.h"
#include "TM99GnssProfile.h"

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <autoware_sensing_msgs/msg/gnss_ins_orientation_stamped.hpp>
#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_planning_msgs/msg/route_state.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/msg/engage.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <autoware_vehicle_msgs/srv/control_mode_command.hpp>
#include <tier4_vehicle_msgs/msg/vehicle_emergency_stamped.hpp>
#include <fixposition_driver_msgs/msg/fpa_odomstatus.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <GeographicLib/LocalCartesian.hpp>

#include <memory>
#include <array>
#include <limits>
#include <map>
#include <mutex>
#include <vector>
#include <cmath>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <atomic>
#include <optional>

namespace {

const char *kRosPrefixPath =
    "/opt/ros/humble:"
    "/opt/ipg/carmaker/linux64-15.1/autoracer_hooke/install";

void SetEnvDefault(const char *name, const char *value)
{
    const char *current = std::getenv(name);
    if (current == nullptr || current[0] == '\0') {
        setenv(name, value, 0);
    }
}

void EnsureROS2Environment()
{
    SetEnvDefault("ROS_DISTRO", "humble");
    SetEnvDefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp");
    SetEnvDefault("AMENT_PREFIX_PATH", kRosPrefixPath);
    SetEnvDefault("COLCON_PREFIX_PATH", kRosPrefixPath);
}

double TimeMsgToSec(const builtin_interfaces::msg::Time &stamp)
{
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

builtin_interfaces::msg::Time stampFromSec(double timestamp_sec)
{
    const int64_t total_nanoseconds =
        std::max<int64_t>(0, static_cast<int64_t>(std::llround(timestamp_sec * 1e9)));
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(total_nanoseconds / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(total_nanoseconds % 1000000000LL);
    return stamp;
}

constexpr double kBaseToGnss[3] = {1.90, 0.0, 1.037};
constexpr double kBaseToGnssRPY[3] = {0.0, 0.0, -1.57079632679};
constexpr double kBaseToImu[3] = {1.90, 0.0, 1.037};
constexpr double kBaseToImuRPY[3] = {0.0, 0.0, -1.57079632679};
constexpr double kFixpositionXySigmaM = 3.0;
constexpr double kFixpositionPilotLikeXSigmaM = 0.04133470640981919;  // sqrt(real whale cov x p50)
constexpr double kFixpositionPilotLikeYSigmaM = 0.05684751874344688;  // sqrt(real whale cov y p50)
constexpr double kFixpositionPilotLikeXyWhiteSigmaM = 0.0001;
constexpr double kFixpositionPilotLikeXyBiasSigmaM = 0.060;
constexpr double kFixpositionPilotLikeGaussMarkovTauSec = 3600.0;
constexpr double kFixpositionXyWhiteSigmaM = 0.3;
constexpr double kFixpositionXyBiasSigmaM = 1.5;
constexpr double kFixpositionGaussMarkovTauSec = 45.0;
constexpr double kFixpositionZSigmaM = 4.5;
constexpr double kFixpositionZWhiteSigmaM = 0.5;
constexpr double kFixpositionZBiasSigmaM = 2.0;
constexpr double kFixpositionYawSigmaRad = 10.0 * M_PI / 180.0;
constexpr double kFixpositionPilotLikeYawSigmaRad = 0.09000000357627869;  // sqrt(real whale cov yaw p50)
constexpr double kFixpositionPilotLikeYawWhiteSigmaRad = 0.00005;
constexpr double kFixpositionPilotLikeYawBiasSigmaRad = 0.012;
constexpr double kFixpositionYawWhiteSigmaRad = 0.5 * M_PI / 180.0;
constexpr double kFixpositionYawBiasSigmaRad = 5.0 * M_PI / 180.0;
constexpr double kFixpositionVelocitySigmaMps = 0.1;
constexpr double kFixpositionOrientationPrimeDelaySec = 0.02;
constexpr double kFixpositionPublishPeriodSec = 0.01;
constexpr double kVehicleStatusPublishPeriodSec = 0.05;
constexpr double kFixpositionInitialBiasXM = 2.1;
constexpr double kFixpositionInitialBiasYM = -1.6;
constexpr double kFixpositionInitialBiasZM = 0.0;
constexpr double kFixpositionInitialBiasYawRad = 0.0;
constexpr double kLidarRangeNoiseSigmaM = 0.02;
constexpr double kLidarLateralNoiseSigmaM = 0.01;
constexpr double kLidarIntensityNoiseSigma = 0.5;
constexpr double kLidarIntensityScale = 0.03125;  // Driver-level scale: old sim p50 32 -> real p50 ~1.
constexpr uint32_t kFixpositionNoiseSeed = 20260606U;
constexpr uint32_t kLidarNoiseSeed = 20260607U;
constexpr double kRCLidarRangeAccuracyBoundM = 0.03;
constexpr double kRCImuGyroStdRadps[3] = {
    0.00046478999, 0.00044571148, 0.00039798910};
constexpr double kRCImuAccelStdMps2[3] = {
    0.00339587946, 0.00338778449, 0.00382375327};
constexpr double kRCImuPublishPeriodSec = 0.01;
constexpr double kRCImuGyroCovarianceFloor = 0.0004;
constexpr double kRCG90PositionStdM[3] = {0.200, 0.055, 0.249};
constexpr double kRCG90PositionRunBiasStdM[3] = {
    0.1999311680, 0.0549170349, 0.2489021085};
constexpr double kRCG90PositionWhiteStdM[3] = {
    0.00524671827, 0.00301981491, 0.00698143173};
constexpr double kRCG90HeadingWhiteStdRad = 0.221810822 * M_PI / 180.0;
constexpr double kRCG90PublishedYawStdRad = 10.0 * M_PI / 180.0;
constexpr double kRCG90PublishedRollPitchStdRad = M_PI;
constexpr double kRCG90PublishPeriodSec = 0.1;
constexpr uint32_t kRCImuNoiseSeed = 20260817U;
constexpr uint32_t kRCG90NoiseSeed = 20260818U;
constexpr uint32_t kRCLidarNoiseSeed = 20260819U;
constexpr const char *kTm99GnssProfileDefaultPath =
    "/opt/ipg/carmaker/linux64-15.1/SimProject_TianmenRace/docs/evidence/"
    "tm99_plan5_gnss_ndt_fusion_v1/tm99_gnss_quality_profile_10m.json";

struct FixpositionNoiseConfig {
    std::string profile;
    double x_sigma_m;
    double y_sigma_m;
    double xy_white_sigma_m;
    double xy_bias_sigma_m;
    double gauss_markov_tau_sec;
    double z_sigma_m;
    double z_white_sigma_m;
    double z_bias_sigma_m;
    double yaw_sigma_rad;
    double yaw_white_sigma_rad;
    double yaw_bias_sigma_rad;
    double initial_bias_x_m;
    double initial_bias_y_m;
    double initial_bias_z_m;
    double initial_bias_yaw_rad;
    double publish_period_sec;
};

struct FixpositionNoiseSample {
    double x_m;
    double y_m;
    double z_m;
    double yaw_rad;
};

struct FixpositionRuntimeParameters {
    tm99::GnssQualityState state;
    bool position_update_available;
    double x_sigma_m;
    double y_sigma_m;
    double z_sigma_m;
    double yaw_sigma_rad;
    double x_white_sigma_m;
    double y_white_sigma_m;
    double z_white_sigma_m;
    double yaw_white_sigma_rad;
    double x_bias_sigma_m;
    double y_bias_sigma_m;
    double z_bias_sigma_m;
    double yaw_bias_sigma_rad;
    double gauss_markov_tau_sec;
    double timestamp_delay_sec;
};

struct FixpositionFaultConfig {
    std::string mode;
    double start_progress_m;
    double end_progress_m;
    double offset_x_m;
    double offset_y_m;
    double offset_z_m;
    double height_sigma_scale;
    double delay_sec;
};

struct PendingFixpositionPacket {
    autoware_sensing_msgs::msg::GnssInsOrientationStamped orientation;
    sensor_msgs::msg::NavSatFix compatibility_fix;
    sensor_msgs::msg::NavSatFix receiver_fix;
    nav_msgs::msg::Odometry odometry;
    tm99::GnssQualityState state;
    bool position_update_available;
    bool publish_position;
};

int8_t NavSatStatusFromQualityState(tm99::GnssQualityState state)
{
    switch (state) {
    case tm99::GnssQualityState::Fix:
        return sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    case tm99::GnssQualityState::Float:
    case tm99::GnssQualityState::PsrDiff:
        return sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    case tm99::GnssQualityState::Propagated:
    case tm99::GnssQualityState::NoFix:
        return sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    }
    return sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
}

struct LidarFaultConfig {
    std::string mode;
    std::string trigger;
    double start_sec;
    double end_sec;
    double start_progress_m;
    double end_progress_m;
};

struct LidarNoiseSample {
    double x_m;
    double y_m;
    double z_m;
    double intensity;
};

struct SensorExtrinsicsConfig {
    double gnss_pos_base_m[3];
    double gnss_rpy_base_rad[3];
    double imu_pos_base_m[3];
    double imu_rpy_base_rad[3];
};

std::string EnvStringOrDefault(const char *name, const char *default_value)
{
    const char *value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') {
        return default_value;
    }
    return value;
}

double EnvDoubleOrDefault(
    const char *name, double default_value, double min_value, double max_value)
{
    const char *value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') {
        return default_value;
    }

    char *end = nullptr;
    errno = 0;
    const double parsed = std::strtod(value, &end);
    if (end == value || errno == ERANGE || !std::isfinite(parsed)) {
        return default_value;
    }
    return std::clamp(parsed, min_value, max_value);
}

bool ParseEnvironmentVector3(const char *name, double result[3])
{
    const char *value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') {
        return false;
    }

    std::string normalized(value);
    std::replace(normalized.begin(), normalized.end(), ',', ' ');
    std::istringstream stream(normalized);
    double parsed[3];
    if (!(stream >> parsed[0] >> parsed[1] >> parsed[2])) {
        std::fprintf(
            stderr,
            "Invalid %s=%s; expected three comma/space separated numbers\n",
            name,
            value);
        return false;
    }
    std::string extra;
    if (stream >> extra) {
        std::fprintf(stderr, "Invalid %s=%s; expected exactly three numbers\n", name, value);
        return false;
    }
    for (double component : parsed) {
        if (!std::isfinite(component)) {
            std::fprintf(stderr, "Invalid %s=%s; vector values must be finite\n", name, value);
            return false;
        }
    }
    std::copy(parsed, parsed + 3, result);
    return true;
}

SensorExtrinsicsConfig LoadSensorExtrinsicsConfig()
{
    SensorExtrinsicsConfig config{
        {kBaseToGnss[0], kBaseToGnss[1], kBaseToGnss[2]},
        {kBaseToGnssRPY[0], kBaseToGnssRPY[1], kBaseToGnssRPY[2]},
        {kBaseToImu[0], kBaseToImu[1], kBaseToImu[2]},
        {kBaseToImuRPY[0], kBaseToImuRPY[1], kBaseToImuRPY[2]},
    };
    ParseEnvironmentVector3("CM_GNSS_POS_BASE_M", config.gnss_pos_base_m);
    ParseEnvironmentVector3("CM_IMU_POS_BASE_M", config.imu_pos_base_m);

    double rpy_deg[3];
    if (ParseEnvironmentVector3("CM_GNSS_RPY_BASE_DEG", rpy_deg)) {
        for (int axis = 0; axis < 3; ++axis) {
            config.gnss_rpy_base_rad[axis] = rpy_deg[axis] * M_PI / 180.0;
        }
    }
    if (ParseEnvironmentVector3("CM_IMU_RPY_BASE_DEG", rpy_deg)) {
        for (int axis = 0; axis < 3; ++axis) {
            config.imu_rpy_base_rad[axis] = rpy_deg[axis] * M_PI / 180.0;
        }
    }
    return config;
}

uint32_t EnvUint32OrDefault(const char *name, uint32_t default_value)
{
    const char *value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') {
        return default_value;
    }
    char *end = nullptr;
    errno = 0;
    const unsigned long parsed = std::strtoul(value, &end, 10);
    if (end == value || *end != '\0' || errno == ERANGE ||
        parsed > std::numeric_limits<uint32_t>::max()) {
        return default_value;
    }
    return static_cast<uint32_t>(parsed);
}

FixpositionFaultConfig LoadFixpositionFaultConfig()
{
    FixpositionFaultConfig config{
        EnvStringOrDefault("CM_FIXPOSITION_FAULT_MODE", "none"),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_START_M", 3000.0, 0.0, 10638.0),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_END_M", 3250.0, 0.0, 10638.0),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_OFFSET_X_M", 5.0, -100.0, 100.0),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_OFFSET_Y_M", -5.0, -100.0, 100.0),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_OFFSET_Z_M", 0.0, -100.0, 100.0),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_HEIGHT_SIGMA_SCALE", 1.0, 0.001, 100.0),
        EnvDoubleOrDefault("CM_FIXPOSITION_FAULT_DELAY_SEC", 1.5, 0.0, 30.0),
    };
    if (config.end_progress_m < config.start_progress_m) {
        throw std::runtime_error("Fixposition fault interval end is before start");
    }
    if (
        config.mode != "none" &&
        config.mode != "false_fix" &&
        config.mode != "slow_bias" &&
        config.mode != "height_step" &&
        config.mode != "height_slow_bias" &&
        config.mode != "height_underreported_covariance" &&
        config.mode != "state_degradation" &&
        config.mode != "message_drop" &&
        config.mode != "delay") {
        throw std::runtime_error("unsupported CM_FIXPOSITION_FAULT_MODE: " + config.mode);
    }
    return config;
}

LidarFaultConfig LoadLidarFaultConfig()
{
    LidarFaultConfig config{
        EnvStringOrDefault("CM_LIDAR_FAULT_MODE", "none"),
        EnvStringOrDefault("CM_LIDAR_FAULT_TRIGGER", "sim_time"),
        EnvDoubleOrDefault("CM_LIDAR_FAULT_START_SEC", 60.0, 0.0, 10000.0),
        EnvDoubleOrDefault("CM_LIDAR_FAULT_END_SEC", 75.0, 0.0, 10000.0),
        EnvDoubleOrDefault("CM_LIDAR_FAULT_START_M", 150.0, 0.0, 10638.0),
        EnvDoubleOrDefault("CM_LIDAR_FAULT_END_M", 200.0, 0.0, 10638.0),
    };
    if (config.end_sec < config.start_sec) {
        throw std::runtime_error("LiDAR fault interval end is before start");
    }
    if (config.mode != "none" && config.mode != "message_drop") {
        throw std::runtime_error("unsupported CM_LIDAR_FAULT_MODE: " + config.mode);
    }
    if (config.trigger != "sim_time" && config.trigger != "route_progress") {
        throw std::runtime_error("unsupported CM_LIDAR_FAULT_TRIGGER: " + config.trigger);
    }
    if (config.end_progress_m < config.start_progress_m) {
        throw std::runtime_error("LiDAR fault progress interval end is before start");
    }
    return config;
}

bool LidarFaultIsActive(
    const LidarFaultConfig &config,
    double timestamp_sec,
    double route_progress_m)
{
    if (config.mode == "none") {
        return false;
    }
    if (config.trigger == "route_progress") {
        return route_progress_m >= config.start_progress_m &&
               route_progress_m < config.end_progress_m;
    }
    return timestamp_sec >= config.start_sec && timestamp_sec < config.end_sec;
}

FixpositionNoiseConfig LoadFixpositionNoiseConfig()
{
    FixpositionNoiseConfig cfg{
        "non_rtk",
        kFixpositionXySigmaM,
        kFixpositionXySigmaM,
        kFixpositionXyWhiteSigmaM,
        kFixpositionXyBiasSigmaM,
        kFixpositionGaussMarkovTauSec,
        kFixpositionZSigmaM,
        kFixpositionZWhiteSigmaM,
        kFixpositionZBiasSigmaM,
        kFixpositionYawSigmaRad,
        kFixpositionYawWhiteSigmaRad,
        kFixpositionYawBiasSigmaRad,
        kFixpositionInitialBiasXM,
        kFixpositionInitialBiasYM,
        kFixpositionInitialBiasZM,
        kFixpositionInitialBiasYawRad,
        0.0,
    };

    const std::string profile = EnvStringOrDefault("CM_FIXPOSITION_PROFILE", "non_rtk");
    if (profile == "pilot_like" || profile == "rtk_like") {
        cfg = {
            profile,
            kFixpositionPilotLikeXSigmaM,
            kFixpositionPilotLikeYSigmaM,
            kFixpositionPilotLikeXyWhiteSigmaM,
            kFixpositionPilotLikeXyBiasSigmaM,
            kFixpositionPilotLikeGaussMarkovTauSec,
            0.05,
            0.0,
            0.0,
            kFixpositionPilotLikeYawSigmaRad,
            kFixpositionPilotLikeYawWhiteSigmaRad,
            kFixpositionPilotLikeYawBiasSigmaRad,
            0.0,
            0.0,
            0.0,
            0.0,
            kFixpositionPublishPeriodSec,
        };
    } else if (profile == "gnss_aided") {
        cfg = {
            "gnss_aided",
            0.30,
            0.30,
            0.05,
            0.08,
            20.0,
            0.60,
            0.10,
            0.20,
            1.0 * M_PI / 180.0,
            0.10 * M_PI / 180.0,
            0.30 * M_PI / 180.0,
            0.08,
            -0.06,
            0.0,
            0.0,
            0.0,
        };
    } else if (profile == "gnss_weak_5m") {
        cfg = {
            "gnss_weak_5m",
            5.0,
            5.0,
            0.8,
            2.8,
            60.0,
            7.5,
            1.0,
            3.5,
            20.0 * M_PI / 180.0,
            1.0 * M_PI / 180.0,
            10.0 * M_PI / 180.0,
            2.5,
            -2.0,
            0.0,
            0.0,
            0.0,
        };
    } else if (profile == "tm99_dynamic") {
        cfg = {
            "tm99_dynamic",
            1.0,
            1.0,
            0.0,
            0.0,
            45.0,
            1.0,
            0.0,
            0.0,
            1.0 * M_PI / 180.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            kFixpositionPublishPeriodSec,
        };
    }

    cfg.profile = profile.empty() ? cfg.profile : profile;
    const double xy_sigma_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_XY_SIGMA_M", -1.0, -1.0, 20.0);
    if (xy_sigma_m >= 0.0) {
        cfg.x_sigma_m = xy_sigma_m;
        cfg.y_sigma_m = xy_sigma_m;
    }
    cfg.x_sigma_m = EnvDoubleOrDefault("CM_FIXPOSITION_X_SIGMA_M", cfg.x_sigma_m, 0.0, 20.0);
    cfg.y_sigma_m = EnvDoubleOrDefault("CM_FIXPOSITION_Y_SIGMA_M", cfg.y_sigma_m, 0.0, 20.0);
    cfg.xy_white_sigma_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_XY_WHITE_SIGMA_M", cfg.xy_white_sigma_m, 0.0, 20.0);
    cfg.xy_bias_sigma_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_XY_BIAS_SIGMA_M", cfg.xy_bias_sigma_m, 0.0, 20.0);
    cfg.gauss_markov_tau_sec = EnvDoubleOrDefault(
        "CM_FIXPOSITION_GAUSS_MARKOV_TAU_SEC", cfg.gauss_markov_tau_sec, 0.001, 3600.0);
    cfg.z_sigma_m = EnvDoubleOrDefault("CM_FIXPOSITION_Z_SIGMA_M", cfg.z_sigma_m, 0.01, 50.0);
    cfg.z_white_sigma_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_Z_WHITE_SIGMA_M", cfg.z_white_sigma_m, 0.0, 50.0);
    cfg.z_bias_sigma_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_Z_BIAS_SIGMA_M", cfg.z_bias_sigma_m, 0.0, 50.0);
    cfg.yaw_sigma_rad =
        EnvDoubleOrDefault("CM_FIXPOSITION_YAW_SIGMA_RAD", cfg.yaw_sigma_rad, 0.0, M_PI);
    cfg.yaw_white_sigma_rad = EnvDoubleOrDefault(
        "CM_FIXPOSITION_YAW_WHITE_SIGMA_RAD", cfg.yaw_white_sigma_rad, 0.0, M_PI);
    cfg.yaw_bias_sigma_rad = EnvDoubleOrDefault(
        "CM_FIXPOSITION_YAW_BIAS_SIGMA_RAD", cfg.yaw_bias_sigma_rad, 0.0, M_PI);
    cfg.initial_bias_x_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_INITIAL_BIAS_X_M", cfg.initial_bias_x_m, -20.0, 20.0);
    cfg.initial_bias_y_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_INITIAL_BIAS_Y_M", cfg.initial_bias_y_m, -20.0, 20.0);
    cfg.initial_bias_z_m =
        EnvDoubleOrDefault("CM_FIXPOSITION_INITIAL_BIAS_Z_M", cfg.initial_bias_z_m, -50.0, 50.0);
    cfg.initial_bias_yaw_rad = EnvDoubleOrDefault(
        "CM_FIXPOSITION_INITIAL_BIAS_YAW_RAD", cfg.initial_bias_yaw_rad, -M_PI, M_PI);
    cfg.publish_period_sec = EnvDoubleOrDefault(
        "CM_FIXPOSITION_PUBLISH_PERIOD_SEC", cfg.publish_period_sec, 0.0, 1.0);

    return cfg;
}

FixpositionRuntimeParameters RuntimeParametersFromConfig(
    const FixpositionNoiseConfig &config)
{
    return {
        tm99::GnssQualityState::PsrDiff,
        true,
        config.x_sigma_m,
        config.y_sigma_m,
        config.z_sigma_m,
        config.yaw_sigma_rad,
        config.xy_white_sigma_m,
        config.xy_white_sigma_m,
        config.z_white_sigma_m,
        config.yaw_white_sigma_rad,
        config.xy_bias_sigma_m,
        config.xy_bias_sigma_m,
        config.z_bias_sigma_m,
        config.yaw_bias_sigma_rad,
        config.gauss_markov_tau_sec,
        0.0,
    };
}

FixpositionRuntimeParameters RuntimeParametersFromBin(
    const tm99::GnssProfileBin &bin)
{
    return {
        bin.state,
        bin.position_update_available,
        bin.sigma_x_m,
        bin.sigma_y_m,
        bin.sigma_z_m,
        bin.sigma_yaw_rad,
        bin.white_sigma_x_m,
        bin.white_sigma_y_m,
        bin.white_sigma_z_m,
        bin.white_sigma_yaw_rad,
        bin.bias_sigma_x_m,
        bin.bias_sigma_y_m,
        bin.bias_sigma_z_m,
        bin.bias_sigma_yaw_rad,
        bin.bias_tau_sec,
        bin.timestamp_delay_sec,
    };
}

bool FaultIsActive(const FixpositionFaultConfig &fault, double route_progress_m)
{
    return fault.mode != "none" &&
           route_progress_m >= fault.start_progress_m &&
           route_progress_m < fault.end_progress_m;
}

void ApplyStateCovarianceFloor(
    FixpositionRuntimeParameters &parameters,
    double sigma_xy_m,
    double sigma_z_m,
    double sigma_yaw_rad)
{
    parameters.x_sigma_m = std::max(parameters.x_sigma_m, sigma_xy_m);
    parameters.y_sigma_m = std::max(parameters.y_sigma_m, sigma_xy_m);
    parameters.z_sigma_m = std::max(parameters.z_sigma_m, sigma_z_m);
    parameters.yaw_sigma_rad = std::max(parameters.yaw_sigma_rad, sigma_yaw_rad);
    constexpr double white_fraction = 0.35;
    constexpr double bias_fraction = 0.9367496997597597;  // sqrt(1 - 0.35^2)
    parameters.x_white_sigma_m = white_fraction * parameters.x_sigma_m;
    parameters.y_white_sigma_m = white_fraction * parameters.y_sigma_m;
    parameters.z_white_sigma_m = white_fraction * parameters.z_sigma_m;
    parameters.yaw_white_sigma_rad = white_fraction * parameters.yaw_sigma_rad;
    parameters.x_bias_sigma_m = bias_fraction * parameters.x_sigma_m;
    parameters.y_bias_sigma_m = bias_fraction * parameters.y_sigma_m;
    parameters.z_bias_sigma_m = bias_fraction * parameters.z_sigma_m;
    parameters.yaw_bias_sigma_rad = bias_fraction * parameters.yaw_sigma_rad;
}

tf2::Quaternion QuaternionFromRPY(double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    return q;
}

tf2::Vector3 RotateMapFromBase(double x, double y, double z,
                               double roll, double pitch, double yaw)
{
    tf2::Matrix3x3 rotation(QuaternionFromRPY(roll, pitch, yaw));
    return rotation * tf2::Vector3(x, y, z);
}

tf2::Vector3 RotateChildFromBase(double x, double y, double z,
                                 double child_roll, double child_pitch, double child_yaw)
{
    tf2::Matrix3x3 base_to_child(QuaternionFromRPY(child_roll, child_pitch, child_yaw));
    return base_to_child.transpose() * tf2::Vector3(x, y, z);
}

}  // namespace

class CarMakerROSBridge : public rclcpp::Node
{
public:
    CarMakerROSBridge()
        : Node("carmaker_ros_bridge"),
          sensor_suite_(EnvStringOrDefault("CM_SENSOR_SUITE", "hooke")),
          fixposition_noise_config_(LoadFixpositionNoiseConfig()),
          fixposition_fault_config_(LoadFixpositionFaultConfig()),
          lidar_fault_config_(LoadLidarFaultConfig()),
          sensor_extrinsics_(LoadSensorExtrinsicsConfig()),
          fixposition_noise_seed_(
              EnvUint32OrDefault("CM_FIXPOSITION_NOISE_SEED", kFixpositionNoiseSeed)),
          fixposition_position_publish_period_sec_(EnvDoubleOrDefault(
              "CM_FIXPOSITION_POSITION_PUBLISH_PERIOD_SEC",
              0.0,
              0.0,
              1.0)),
          vehicle_status_publish_period_sec_(EnvDoubleOrDefault(
              "CM_VEHICLE_STATUS_PUBLISH_PERIOD_SEC",
              kVehicleStatusPublishPeriodSec,
              0.0,
              1.0)),
          ground_truth_publish_period_sec_(EnvDoubleOrDefault(
              "CM_GROUND_TRUTH_PUBLISH_PERIOD_SEC",
              0.0,
              0.0,
              1.0)),
          lidar_intensity_scale_(EnvDoubleOrDefault(
              "CM_LIDAR_INTENSITY_SCALE",
              kLidarIntensityScale,
              0.0,
              100.0)),
          autoracer_mode_(EnvStringOrDefault("CM_AUTORACER_MODE", "localization")),
          fixposition_noise_rng_(fixposition_noise_seed_),
          lidar_noise_rng_(kLidarNoiseSeed),
          rc_imu_noise_rng_(
              EnvUint32OrDefault("CM_RC_IMU_NOISE_SEED", kRCImuNoiseSeed)),
          rc_g90_noise_rng_(
              EnvUint32OrDefault("CM_RC_G90_NOISE_SEED", kRCG90NoiseSeed)),
          rc_lidar_noise_rng_(
              EnvUint32OrDefault("CM_RC_LIDAR_NOISE_SEED", kRCLidarNoiseSeed)),
          fixposition_unit_normal_(0.0, 1.0),
          lidar_unit_normal_(0.0, 1.0),
          rc_imu_unit_normal_(0.0, 1.0),
          rc_g90_unit_normal_(0.0, 1.0),
          rc_lidar_range_noise_(
              -kRCLidarRangeAccuracyBoundM, kRCLidarRangeAccuracyBoundM)
    {
        if (sensor_suite_ != "hooke" && sensor_suite_ != "rc") {
            throw std::runtime_error(
                "unsupported CM_SENSOR_SUITE: " + sensor_suite_ +
                " (expected hooke or rc)");
        }
        if (autoracer_mode_ != "localization" &&
            autoracer_mode_ != "planning_shadow" &&
            autoracer_mode_ != "race") {
            RCLCPP_WARN(
                this->get_logger(), "Unknown CM_AUTORACER_MODE='%s'; using localization",
                autoracer_mode_.c_str());
            autoracer_mode_ = "localization";
        }
        if (fixposition_noise_config_.profile == "tm99_dynamic") {
            fixposition_quality_profile_path_ = EnvStringOrDefault(
                "CM_FIXPOSITION_QUALITY_PROFILE_JSON", kTm99GnssProfileDefaultPath);
            fixposition_quality_profile_.emplace(
                tm99::GnssQualityProfile::Load(fixposition_quality_profile_path_));
        }
        clock_pub_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
        if (sensor_suite_ == "rc") {
            rc_imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
                "/sensing/imu/imu_data", rclcpp::QoS(10).reliable());
            rc_g90_pose_pub_ =
                this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
                    "/sensing/gnss/pose_with_covariance",
                    rclcpp::QoS(10).reliable());
        } else {
            fixposition_fix_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(
                "/fixposition/fix", rclcpp::QoS(10));
            fixposition_gnss1_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(
                "/fixposition/gnss1", rclcpp::QoS(10));
            fixposition_rawimu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
                "/fixposition/rawimu", rclcpp::QoS(10));
            fixposition_orientation_pub_ =
                this->create_publisher<autoware_sensing_msgs::msg::GnssInsOrientationStamped>(
                    "/fixposition/autoware_orientation", rclcpp::QoS(10));
            fixposition_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
                "/fixposition/odometry_enu", rclcpp::SensorDataQoS());
            fixposition_status_pub_ =
                this->create_publisher<fixposition_driver_msgs::msg::FpaOdomstatus>(
                    "/fixposition/fpa/odomstatus", 10);
        }

        ground_truth_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/carmaker/ground_truth/pose", 10);
        velocity_pub_ = this->create_publisher<autoware_vehicle_msgs::msg::VelocityReport>(
            "/vehicle/status/velocity_status", 10);
        steering_pub_ = this->create_publisher<autoware_vehicle_msgs::msg::SteeringReport>(
            "/vehicle/status/steering_status", 10);
        if (autoracer_mode_ == "localization") {
            road_centerline_pub_ = this->create_publisher<nav_msgs::msg::Path>(
                "/carmaker/road/centerline", 1);
        }
        std::string lidar_qos_reliability =
            EnvStringOrDefault("CM_LIDAR_QOS_RELIABILITY", "best_effort");
        if (lidar_qos_reliability != "best_effort" &&
            lidar_qos_reliability != "reliable") {
            RCLCPP_WARN(
                this->get_logger(),
                "Unknown CM_LIDAR_QOS_RELIABILITY='%s'; using best_effort",
                lidar_qos_reliability.c_str());
            lidar_qos_reliability = "best_effort";
        }
        auto lidar_qos = rclcpp::SensorDataQoS();
        if (lidar_qos_reliability == "reliable") {
            lidar_qos.reliable().keep_last(10);
        }
        lidar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/sensing/lidar/concatenated/pointcloud", lidar_qos);
        lidar_extrinsic_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/carmaker/sensor/lidar_extrinsic", 1);

        // ENU origin shared by CarMaker's simulated Fixposition topics and Autoware's map
        // projector.  Keep the historic UrbanRoad values as defaults, but allow each map to
        // supply its own geodetic anchor without rebuilding this bridge.
        ref_latitude_ = EnvDoubleOrDefault(
            "CM_MAP_PROJECTOR_ORIGIN_LATITUDE_DEG", 29.05466832, -90.0, 90.0);
        ref_longitude_ = EnvDoubleOrDefault(
            "CM_MAP_PROJECTOR_ORIGIN_LONGITUDE_DEG", 110.47991599, -180.0, 180.0);
        // This Autoware release intentionally forces LocalCartesian map_origin.altitude to 0.0
        // in map_projection_loader. Use the same default here so gnss_poser reconstructs the
        // CarMaker/PCD local z. The override is only for a projector implementation that
        // explicitly supports a non-zero origin altitude.
        ref_altitude_ = EnvDoubleOrDefault(
            "CM_MAP_PROJECTOR_ORIGIN_ALTITUDE_M", 0.0, -10000.0, 100000.0);

        // 初始化坐标转换器
        local_cartesian_ = std::make_unique<GeographicLib::LocalCartesian>(
            ref_latitude_, ref_longitude_, ref_altitude_);

        if (autoracer_mode_ == "race") {
            const auto command_qos = rclcpp::QoS(1).reliable().durability_volatile();
            control_sub_ = this->create_subscription<autoware_control_msgs::msg::Control>(
                "/control/command/control_cmd", command_qos,
                std::bind(&CarMakerROSBridge::controlCallback, this, std::placeholders::_1));
            gear_sub_ = this->create_subscription<autoware_vehicle_msgs::msg::GearCommand>(
                "/control/command/gear_cmd", command_qos,
                std::bind(&CarMakerROSBridge::gearCallback, this, std::placeholders::_1));
            emergency_sub_ =
                this->create_subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>(
                    "/control/command/emergency_cmd", command_qos,
                    std::bind(
                        &CarMakerROSBridge::emergencyCallback, this, std::placeholders::_1));
            engage_sub_ = this->create_subscription<autoware_vehicle_msgs::msg::Engage>(
                "/api/autoware/get/engage", rclcpp::QoS(1).reliable().transient_local(),
                std::bind(&CarMakerROSBridge::engageCallback, this, std::placeholders::_1));
            operation_mode_sub_ =
                this->create_subscription<autoware_adapi_v1_msgs::msg::OperationModeState>(
                    "/system/operation_mode/state",
                    rclcpp::QoS(1).reliable().transient_local(),
                    std::bind(
                        &CarMakerROSBridge::operationModeCallback,
                        this,
                        std::placeholders::_1));
            mrm_state_sub_ = this->create_subscription<autoware_adapi_v1_msgs::msg::MrmState>(
                "/system/fail_safe/mrm_state", command_qos,
                std::bind(&CarMakerROSBridge::mrmStateCallback, this, std::placeholders::_1));
            gear_report_pub_ =
                this->create_publisher<autoware_vehicle_msgs::msg::GearReport>(
                    "/vehicle/status/gear_status", command_qos);
            control_mode_report_pub_ =
                this->create_publisher<autoware_vehicle_msgs::msg::ControlModeReport>(
                    "/vehicle/status/control_mode", command_qos);
            control_mode_service_ =
                this->create_service<autoware_vehicle_msgs::srv::ControlModeCommand>(
                    "/control/control_mode_request",
                    std::bind(
                        &CarMakerROSBridge::controlModeRequestCallback,
                        this,
                        std::placeholders::_1,
                        std::placeholders::_2));
        }
        localization_state_sub_ =
            this->create_subscription<autoware_adapi_v1_msgs::msg::LocalizationInitializationState>(
                "/api/localization/initialization_state",
                rclcpp::QoS(1).reliable().transient_local(),
                std::bind(&CarMakerROSBridge::localizationStateCallback, this, std::placeholders::_1));
        localization_pose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/localization/kinematic_state", rclcpp::QoS(1).reliable().durability_volatile(),
                std::bind(&CarMakerROSBridge::localizationPoseCallback, this, std::placeholders::_1));
        if (autoracer_mode_ == "planning_shadow" || autoracer_mode_ == "race") {
            planning_trajectory_sub_ =
                this->create_subscription<autoware_planning_msgs::msg::Trajectory>(
                    "/planning/trajectory", rclcpp::QoS(1).reliable().durability_volatile(),
                    std::bind(
                        &CarMakerROSBridge::planningTrajectoryCallback,
                        this,
                        std::placeholders::_1));
            planning_route_state_sub_ =
                this->create_subscription<autoware_planning_msgs::msg::RouteState>(
                    "/planning/route_state",
                    rclcpp::QoS(1).reliable().transient_local(),
                    std::bind(
                        &CarMakerROSBridge::planningRouteStateCallback,
                        this,
                        std::placeholders::_1));
        }

        latest_control_snapshot_ = {};
        latest_control_snapshot_.gear_command =
            autoware_vehicle_msgs::msg::GearCommand::NEUTRAL;
        requested_control_mode_ =
            autoware_vehicle_msgs::srv::ControlModeCommand::Request::NO_COMMAND;

        RCLCPP_INFO(
            this->get_logger(), "CarMaker ROS Bridge initialized mode=%s sensor_suite=%s",
            autoracer_mode_.c_str(), sensor_suite_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Publishing: /clock (CarMaker SimCore.Time)");
        if (sensor_suite_ == "rc") {
            RCLCPP_INFO(this->get_logger(),
                        "  Publishing: /sensing/imu/imu_data (N300 Pro canonical, 100 Hz)");
            RCLCPP_INFO(this->get_logger(),
                        "  Publishing: /sensing/gnss/pose_with_covariance (G90 canonical, 10 Hz)");
        } else {
            RCLCPP_INFO(this->get_logger(), "  Publishing: /fixposition/fix (native Fixposition NavSatFix)");
            RCLCPP_INFO(this->get_logger(),
                        "  Publishing: /fixposition/gnss1 (primary receiver BESTGNSSPOS contract)");
            RCLCPP_INFO(this->get_logger(), "  Publishing: /fixposition/rawimu (native Fixposition IMU)");
            RCLCPP_INFO(this->get_logger(), "  Publishing: /fixposition/autoware_orientation");
            RCLCPP_INFO(this->get_logger(), "  Publishing: /fixposition/odometry_enu");
            RCLCPP_INFO(this->get_logger(), "  Publishing: /fixposition/fpa/odomstatus");
        }
        RCLCPP_INFO(this->get_logger(),
                    "  Publishing: /carmaker/ground_truth/pose (diagnostic frame=map, SI units, period=%.3fs; 0=every cycle)",
                    ground_truth_publish_period_sec_);
        RCLCPP_INFO(this->get_logger(), "  Publishing: /vehicle/status/velocity_status (frame=base_link, m/s, rad/s, period=%.3fs)",
                    vehicle_status_publish_period_sec_);
        RCLCPP_INFO(this->get_logger(), "  Publishing: /vehicle/status/steering_status (front tire rad, period=%.3fs)",
                    vehicle_status_publish_period_sec_);
        if (road_centerline_pub_) {
            RCLCPP_INFO(
                this->get_logger(),
                "  Publishing: /carmaker/road/centerline (RoadEval rolling centerline)");
        } else {
            RCLCPP_INFO(this->get_logger(), "  Online RoadEval publishers: disabled");
        }
        RCLCPP_INFO(
            this->get_logger(),
            "  Publishing: /sensing/lidar/concatenated/pointcloud "
            "(frame=%s, XYZIRC, qos=%s)",
            sensor_suite_ == "rc" ? "lidar_top" : "base_link",
            lidar_qos_reliability.c_str());
        RCLCPP_INFO(this->get_logger(), "  Publishing: /carmaker/sensor/lidar_extrinsic (base_link -> lidar_top)");
        RCLCPP_INFO(this->get_logger(), "  LiDAR driver intensity scale: %.6f", lidar_intensity_scale_);
        RCLCPP_INFO(
            this->get_logger(),
            "  Sensor extrinsics: GNSS pos=(%.3f, %.3f, %.3f)m rpy=(%.3f, %.3f, %.3f)rad; IMU pos=(%.3f, %.3f, %.3f)m rpy=(%.3f, %.3f, %.3f)rad",
            sensor_extrinsics_.gnss_pos_base_m[0],
            sensor_extrinsics_.gnss_pos_base_m[1],
            sensor_extrinsics_.gnss_pos_base_m[2],
            sensor_extrinsics_.gnss_rpy_base_rad[0],
            sensor_extrinsics_.gnss_rpy_base_rad[1],
            sensor_extrinsics_.gnss_rpy_base_rad[2],
            sensor_extrinsics_.imu_pos_base_m[0],
            sensor_extrinsics_.imu_pos_base_m[1],
            sensor_extrinsics_.imu_pos_base_m[2],
            sensor_extrinsics_.imu_rpy_base_rad[0],
            sensor_extrinsics_.imu_rpy_base_rad[1],
            sensor_extrinsics_.imu_rpy_base_rad[2]);
        if (autoracer_mode_ == "race") {
            RCLCPP_INFO(
                this->get_logger(),
                "  Race adapter: final control/gear/emergency + engage subscriptions");
            RCLCPP_INFO(
                this->get_logger(),
                "  Race adapter: actual gear/control-mode status + request service");
        } else {
            RCLCPP_INFO(this->get_logger(), "  Vehicle control subscriptions: disabled");
        }
        RCLCPP_INFO(this->get_logger(), "  Subscribing: /api/localization/initialization_state (vehicle hold gate)");
        RCLCPP_INFO(this->get_logger(), "  Subscribing: /localization/kinematic_state (IPGMovie-only diagnostics)");
        if (planning_trajectory_sub_) {
            RCLCPP_INFO(this->get_logger(), "  Subscribing: /planning/trajectory (IPGMovie-only diagnostics)");
            RCLCPP_INFO(this->get_logger(), "  Subscribing: /planning/route_state");
        }
        if (sensor_suite_ == "rc") {
            RCLCPP_INFO(
                this->get_logger(),
                "  RC sensor noise: C32 bounded_range=+/-%.3fm; N300 measured white noise; "
                "G90 Float run-constant position bias plus per-sample white noise",
                kRCLidarRangeAccuracyBoundM);
        } else {
            RCLCPP_INFO(this->get_logger(),
                        "  Fixposition sim mode=%s x_sigma=%.4fm y_sigma=%.4fm z_sigma=%.2fm yaw_sigma=%.3frad period=%.3fs gnss_status=SPP",
                        fixposition_noise_config_.profile.c_str(),
                        fixposition_noise_config_.x_sigma_m,
                        fixposition_noise_config_.y_sigma_m,
                        fixposition_noise_config_.z_sigma_m,
                        fixposition_noise_config_.yaw_sigma_rad,
                        fixposition_noise_config_.publish_period_sec);
            RCLCPP_INFO(
                this->get_logger(),
                "  GNSS position period: %.3fs (IMU/status retain %.3fs sensor period)",
                fixposition_position_publish_period_sec_,
                fixposition_noise_config_.publish_period_sec);
            RCLCPP_INFO(this->get_logger(),
                        "  Noise: Fixposition GM tau=%.1fs white_xy=%.2fm bias_xy=%.2fm initial_bias_xy=(%.2f, %.2f) lidar_range=%.2fm lidar_lateral=%.2fm",
                        fixposition_noise_config_.gauss_markov_tau_sec,
                        fixposition_noise_config_.xy_white_sigma_m,
                        fixposition_noise_config_.xy_bias_sigma_m,
                        fixposition_noise_config_.initial_bias_x_m,
                        fixposition_noise_config_.initial_bias_y_m,
                        kLidarRangeNoiseSigmaM, kLidarLateralNoiseSigmaM);
            RCLCPP_INFO(this->get_logger(),
                        "  Noise RNG streams: fixposition_seed=%u lidar_seed=%u (independent)",
                        fixposition_noise_seed_, kLidarNoiseSeed);
        }
        if (fixposition_quality_profile_) {
            RCLCPP_INFO(
                this->get_logger(),
                "  Dynamic GNSS profile: path=%s bins=%zu length=%.3fm ledger_sha256=%s",
                fixposition_quality_profile_path_.c_str(),
                fixposition_quality_profile_->binCount(),
                fixposition_quality_profile_->routeLengthM(),
                fixposition_quality_profile_->sourceSha256().c_str());
        }
        RCLCPP_INFO(
            this->get_logger(),
            "  GNSS fault contract: mode=%s interval=[%.1f, %.1f)m offset=(%.2f, %.2f, %.2f)m height_sigma_scale=%.3f delay=%.2fs",
            fixposition_fault_config_.mode.c_str(),
            fixposition_fault_config_.start_progress_m,
            fixposition_fault_config_.end_progress_m,
            fixposition_fault_config_.offset_x_m,
            fixposition_fault_config_.offset_y_m,
            fixposition_fault_config_.offset_z_m,
            fixposition_fault_config_.height_sigma_scale,
            fixposition_fault_config_.delay_sec);
        RCLCPP_INFO(
            this->get_logger(),
            "  LiDAR fault contract: mode=%s trigger=%s time=[%.1f, %.1f)s progress=[%.1f, %.1f)m",
            lidar_fault_config_.mode.c_str(),
            lidar_fault_config_.trigger.c_str(),
            lidar_fault_config_.start_sec,
            lidar_fault_config_.end_sec,
            lidar_fault_config_.start_progress_m,
            lidar_fault_config_.end_progress_m);
        RCLCPP_INFO(this->get_logger(), "  Reference LLA: [%.8f, %.8f, %.3f]",
                    ref_latitude_, ref_longitude_, ref_altitude_);
    }

    void publishFixpositionData(double x, double y, double z,
                                double roll, double pitch, double yaw,
                                double vx, double vy, double vz,
                                double omega_x, double omega_y, double omega_z,
                                double vx_body, double vy_body, double vz_body,
                                double ax_body, double ay_body, double az_body,
                                double route_progress_m,
                                double timestamp_sec);
    bool useRCSensorSuite() const { return sensor_suite_ == "rc"; }
    void publishRCImuData(double roll, double pitch, double yaw,
                          double angular_velocity_x,
                          double angular_velocity_y,
                          double angular_velocity_z,
                          double linear_acceleration_x,
                          double linear_acceleration_y,
                          double linear_acceleration_z,
                          double timestamp_sec);
    void publishRCG90Data(double base_x, double base_y, double base_z,
                          double roll, double pitch, double yaw,
                          double timestamp_sec);

    bool tryTakeLatestControlSnapshot(tROS2ControlSnapshot *snapshot);
    int getRequestedControlMode(uint64_t *sequence);
    void publishVehicleInterfaceStatus(
        int control_mode_report, int gear_report, double timestamp_sec);
    bool getRaceSystemState(tROS2RaceSystemState *state);
    void resetControlState();
    bool isLocalizationInitialized() const;
    bool getLatestLocalizationPose(tROS2LocalizationPose *pose);
    void resetLocalizationPose();
    bool getLatestPlanningVisualizationSample(tROS2PlanningVisualizationSample *sample);
    void resetPlanningVisualizationSample();
    void publishGroundTruthState(double x, double y, double z,
                                 double roll, double pitch, double yaw,
                                 double vx_body, double vy_body, double yaw_rate,
                                 double steering_tire_angle,
                                 double timestamp_sec);
    void publishRoadCenterline(const tRoadCenterlinePoint *points,
                               int count,
                               double timestamp_sec);
    void publishLidarPointCloud(const tLidarPoint *points,
                                int count,
                                double timestamp_sec,
                                double route_progress_m,
                                const double lidar_pos_base[3],
                                const double lidar_rot_base_rpy[3]);
    bool getLatestLidarVisualizationSample(tROS2LidarVisualizationSample *sample);
    void resetLidarVisualizationSample();
    void publishClock(double timestamp_sec);
    void setSimulationTime(double timestamp_sec);

private:
    void controlCallback(autoware_control_msgs::msg::Control::ConstSharedPtr msg);
    void gearCallback(autoware_vehicle_msgs::msg::GearCommand::ConstSharedPtr msg);
    void emergencyCallback(
        tier4_vehicle_msgs::msg::VehicleEmergencyStamped::ConstSharedPtr msg);
    void engageCallback(autoware_vehicle_msgs::msg::Engage::ConstSharedPtr msg);
    void operationModeCallback(
        autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr msg);
    void mrmStateCallback(autoware_adapi_v1_msgs::msg::MrmState::ConstSharedPtr msg);
    void controlModeRequestCallback(
        autoware_vehicle_msgs::srv::ControlModeCommand::Request::SharedPtr request,
        autoware_vehicle_msgs::srv::ControlModeCommand::Response::SharedPtr response);
    void localizationStateCallback(
        autoware_adapi_v1_msgs::msg::LocalizationInitializationState::ConstSharedPtr msg);
    void localizationPoseCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg);
    void planningTrajectoryCallback(
        autoware_planning_msgs::msg::Trajectory::ConstSharedPtr msg);
    void planningRouteStateCallback(
        autoware_planning_msgs::msg::RouteState::ConstSharedPtr msg);
    double drawFixpositionGaussian(double stddev);
    double drawLidarGaussian(double stddev);
    FixpositionRuntimeParameters fixpositionRuntimeParameters(
        double route_progress_m) const;
    FixpositionNoiseSample sampleFixpositionNoise(
        double timestamp_sec, const FixpositionRuntimeParameters &parameters);
    void publishFixpositionStatus(
        const rclcpp::Time &stamp,
        tm99::GnssQualityState state,
        bool position_update_available);
    void flushPendingFixpositionPackets(double timestamp_sec);
    LidarNoiseSample sampleLidarNoise(double x, double y, double z, double intensity);

    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fixposition_fix_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fixposition_gnss1_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr fixposition_rawimu_pub_;
    rclcpp::Publisher<autoware_sensing_msgs::msg::GnssInsOrientationStamped>::SharedPtr fixposition_orientation_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr fixposition_odom_pub_;
    rclcpp::Publisher<fixposition_driver_msgs::msg::FpaOdomstatus>::SharedPtr fixposition_status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr rc_imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
        rc_g90_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr ground_truth_pose_pub_;
    rclcpp::Publisher<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr velocity_pub_;
    rclcpp::Publisher<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr steering_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr road_centerline_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr lidar_extrinsic_pub_;

    std::unique_ptr<GeographicLib::LocalCartesian> local_cartesian_;
    std::string sensor_suite_;
    FixpositionNoiseConfig fixposition_noise_config_;
    FixpositionFaultConfig fixposition_fault_config_;
    LidarFaultConfig lidar_fault_config_;
    SensorExtrinsicsConfig sensor_extrinsics_;
    bool lidar_fault_was_active_ = false;
    double lidar_fault_last_suppressed_route_m_ = 0.0;
    uint32_t fixposition_noise_seed_ = kFixpositionNoiseSeed;
    double fixposition_position_publish_period_sec_ = 0.0;
    std::optional<tm99::GnssQualityProfile> fixposition_quality_profile_;
    std::string fixposition_quality_profile_path_;
    double vehicle_status_publish_period_sec_ = kVehicleStatusPublishPeriodSec;
    double ground_truth_publish_period_sec_ = 0.0;
    double lidar_intensity_scale_ = kLidarIntensityScale;
    std::string autoracer_mode_;
    std::mt19937 fixposition_noise_rng_;
    std::mt19937 lidar_noise_rng_;
    std::mt19937 rc_imu_noise_rng_;
    std::mt19937 rc_g90_noise_rng_;
    std::mt19937 rc_lidar_noise_rng_;
    std::normal_distribution<double> fixposition_unit_normal_;
    std::normal_distribution<double> lidar_unit_normal_;
    std::normal_distribution<double> rc_imu_unit_normal_;
    std::normal_distribution<double> rc_g90_unit_normal_;
    std::uniform_real_distribution<double> rc_lidar_range_noise_;
    bool rc_imu_publish_time_seen_ = false;
    double last_rc_imu_publish_time_sec_ = 0.0;
    bool rc_g90_publish_time_seen_ = false;
    double last_rc_g90_publish_time_sec_ = 0.0;
    bool rc_g90_run_bias_initialized_ = false;
    std::array<double, 3> rc_g90_run_bias_m_{{0.0, 0.0, 0.0}};
    bool fixposition_noise_initialized_ = false;
    double last_fixposition_noise_time_sec_ = 0.0;
    double fixposition_bias_x_m_ = 0.0;
    double fixposition_bias_y_m_ = 0.0;
    double fixposition_bias_z_m_ = 0.0;
    double fixposition_bias_yaw_rad_ = 0.0;
    bool fixposition_orientation_prime_seen_ = false;
    double fixposition_orientation_prime_time_sec_ = 0.0;
    bool fixposition_publish_time_seen_ = false;
    double last_fixposition_publish_time_sec_ = 0.0;
    bool fixposition_position_publish_time_seen_ = false;
    double last_fixposition_position_publish_time_sec_ = 0.0;
    std::multimap<double, PendingFixpositionPacket> pending_fixposition_packets_;
    bool vehicle_status_publish_time_seen_ = false;
    double last_vehicle_status_publish_time_sec_ = 0.0;
    bool ground_truth_publish_time_seen_ = false;
    double last_ground_truth_publish_time_sec_ = 0.0;
    double ref_latitude_;
    double ref_longitude_;
    double ref_altitude_;

    rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr control_sub_;
    rclcpp::Subscription<autoware_vehicle_msgs::msg::GearCommand>::SharedPtr gear_sub_;
    rclcpp::Subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>::SharedPtr
        emergency_sub_;
    rclcpp::Subscription<autoware_vehicle_msgs::msg::Engage>::SharedPtr engage_sub_;
    rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr
        operation_mode_sub_;
    rclcpp::Subscription<autoware_adapi_v1_msgs::msg::MrmState>::SharedPtr mrm_state_sub_;
    rclcpp::Publisher<autoware_vehicle_msgs::msg::GearReport>::SharedPtr gear_report_pub_;
    rclcpp::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr
        control_mode_report_pub_;
    rclcpp::Service<autoware_vehicle_msgs::srv::ControlModeCommand>::SharedPtr
        control_mode_service_;
    rclcpp::Subscription<autoware_adapi_v1_msgs::msg::LocalizationInitializationState>::SharedPtr
        localization_state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr localization_pose_sub_;
    rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr
        planning_trajectory_sub_;
    rclcpp::Subscription<autoware_planning_msgs::msg::RouteState>::SharedPtr
        planning_route_state_sub_;
    std::mutex control_mutex_;
    tROS2ControlSnapshot latest_control_snapshot_{};
    uint64_t control_sequence_ = 0;
    uint64_t gear_sequence_ = 0;
    uint64_t emergency_sequence_ = 0;
    uint64_t engage_sequence_ = 0;
    uint64_t control_snapshot_sequence_ = 0;
    int requested_control_mode_ = 0;
    uint64_t requested_control_mode_sequence_ = 0;
    std::atomic<double> simulation_time_sec_{0.0};
    std::atomic<int> race_operation_mode_{0};
    std::atomic<int> race_control_enabled_{0};
    std::atomic<int> race_mrm_state_{0};
    std::atomic<int> race_mrm_behavior_{0};
    std::atomic<int> localization_state_{
        autoware_adapi_v1_msgs::msg::LocalizationInitializationState::UNKNOWN};
    std::atomic<bool> localization_session_saw_not_initialized_{false};
    std::mutex localization_pose_mutex_;
    tROS2LocalizationPose latest_localization_pose_{};
    uint64_t localization_pose_sequence_ = 0;
    std::mutex lidar_viz_mutex_;
    tROS2LidarVisualizationSample latest_lidar_viz_sample_{};
    uint64_t lidar_viz_sequence_ = 0;
    std::mutex planning_viz_mutex_;
    tROS2PlanningVisualizationSample latest_planning_viz_sample_{};
    uint64_t planning_viz_sequence_ = 0;
    std::atomic<int> planning_route_state_{
        autoware_planning_msgs::msg::RouteState::UNKNOWN};
};

void CarMakerROSBridge::publishClock(double timestamp_sec)
{
    rosgraph_msgs::msg::Clock clock;
    clock.clock = stampFromSec(timestamp_sec);
    clock_pub_->publish(clock);
}

void CarMakerROSBridge::setSimulationTime(double timestamp_sec)
{
    if (std::isfinite(timestamp_sec) && timestamp_sec >= 0.0) {
        simulation_time_sec_.store(timestamp_sec, std::memory_order_relaxed);
    }
}

void CarMakerROSBridge::publishRCImuData(
    double roll, double pitch, double yaw,
    double angular_velocity_x, double angular_velocity_y, double angular_velocity_z,
    double linear_acceleration_x,
    double linear_acceleration_y,
    double linear_acceleration_z,
    double timestamp_sec)
{
    if (!rc_imu_pub_ || !std::isfinite(timestamp_sec)) {
        return;
    }
    if (rc_imu_publish_time_seen_ && timestamp_sec < last_rc_imu_publish_time_sec_) {
        rc_imu_publish_time_seen_ = false;
    }
    if (rc_imu_publish_time_seen_ &&
        timestamp_sec + 1e-9 < last_rc_imu_publish_time_sec_ + kRCImuPublishPeriodSec) {
        return;
    }
    rc_imu_publish_time_seen_ = true;
    last_rc_imu_publish_time_sec_ = timestamp_sec;

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stampFromSec(timestamp_sec);
    imu.header.frame_id = "imu_link";
    imu.orientation = tf2::toMsg(QuaternionFromRPY(roll, pitch, yaw));
    imu.angular_velocity.x = angular_velocity_x +
        kRCImuGyroStdRadps[0] * rc_imu_unit_normal_(rc_imu_noise_rng_);
    imu.angular_velocity.y = angular_velocity_y +
        kRCImuGyroStdRadps[1] * rc_imu_unit_normal_(rc_imu_noise_rng_);
    imu.angular_velocity.z = angular_velocity_z +
        kRCImuGyroStdRadps[2] * rc_imu_unit_normal_(rc_imu_noise_rng_);
    imu.linear_acceleration.x = linear_acceleration_x +
        kRCImuAccelStdMps2[0] * rc_imu_unit_normal_(rc_imu_noise_rng_);
    imu.linear_acceleration.y = linear_acceleration_y +
        kRCImuAccelStdMps2[1] * rc_imu_unit_normal_(rc_imu_noise_rng_);
    imu.linear_acceleration.z = linear_acceleration_z +
        kRCImuAccelStdMps2[2] * rc_imu_unit_normal_(rc_imu_noise_rng_);
    imu.angular_velocity_covariance[0] = kRCImuGyroCovarianceFloor;
    imu.angular_velocity_covariance[4] = kRCImuGyroCovarianceFloor;
    imu.angular_velocity_covariance[8] = kRCImuGyroCovarianceFloor;
    // The physical N300 Pro driver reports zero orientation and acceleration
    // covariance; the RC adapter only applies the gyro covariance floor above.
    rc_imu_pub_->publish(imu);
}

void CarMakerROSBridge::publishRCG90Data(
    double base_x, double base_y, double base_z,
    double roll, double pitch, double yaw,
    double timestamp_sec)
{
    if (!rc_g90_pose_pub_ || !std::isfinite(timestamp_sec)) {
        return;
    }
    if (rc_g90_publish_time_seen_ && timestamp_sec < last_rc_g90_publish_time_sec_) {
        rc_g90_publish_time_seen_ = false;
        rc_g90_run_bias_initialized_ = false;
    }
    if (rc_g90_publish_time_seen_ &&
        timestamp_sec + 1e-9 < last_rc_g90_publish_time_sec_ + kRCG90PublishPeriodSec) {
        return;
    }
    rc_g90_publish_time_seen_ = true;
    last_rc_g90_publish_time_sec_ = timestamp_sec;
    if (!rc_g90_run_bias_initialized_) {
        rc_g90_run_bias_m_[0] = kRCG90PositionRunBiasStdM[0] *
            rc_g90_unit_normal_(rc_g90_noise_rng_);
        rc_g90_run_bias_m_[1] = kRCG90PositionRunBiasStdM[1] *
            rc_g90_unit_normal_(rc_g90_noise_rng_);
        rc_g90_run_bias_m_[2] = kRCG90PositionRunBiasStdM[2] *
            rc_g90_unit_normal_(rc_g90_noise_rng_);
        rc_g90_run_bias_initialized_ = true;
    }

    const tf2::Vector3 antenna_offset_map = RotateMapFromBase(
        sensor_extrinsics_.gnss_pos_base_m[0],
        sensor_extrinsics_.gnss_pos_base_m[1],
        sensor_extrinsics_.gnss_pos_base_m[2],
        roll, pitch, yaw);
    const tf2::Vector3 noisy_antenna_map(
        base_x + antenna_offset_map.x() +
            rc_g90_run_bias_m_[0] + kRCG90PositionWhiteStdM[0] *
                rc_g90_unit_normal_(rc_g90_noise_rng_),
        base_y + antenna_offset_map.y() +
            rc_g90_run_bias_m_[1] + kRCG90PositionWhiteStdM[1] *
                rc_g90_unit_normal_(rc_g90_noise_rng_),
        base_z + antenna_offset_map.z() +
            rc_g90_run_bias_m_[2] + kRCG90PositionWhiteStdM[2] *
                rc_g90_unit_normal_(rc_g90_noise_rng_));
    const double raw_noisy_yaw = yaw + kRCG90HeadingWhiteStdRad *
        rc_g90_unit_normal_(rc_g90_noise_rng_);
    const double noisy_yaw =
        std::atan2(std::sin(raw_noisy_yaw), std::cos(raw_noisy_yaw));
    const tf2::Vector3 normalized_lever_arm_map = RotateMapFromBase(
        sensor_extrinsics_.gnss_pos_base_m[0],
        sensor_extrinsics_.gnss_pos_base_m[1],
        sensor_extrinsics_.gnss_pos_base_m[2],
        0.0, 0.0, noisy_yaw);

    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = stampFromSec(timestamp_sec);
    pose.header.frame_id = "map";
    pose.pose.pose.position.x = noisy_antenna_map.x() - normalized_lever_arm_map.x();
    pose.pose.pose.position.y = noisy_antenna_map.y() - normalized_lever_arm_map.y();
    pose.pose.pose.position.z = noisy_antenna_map.z() - normalized_lever_arm_map.z();
    // Production G90 normalization publishes yaw only; the +90 degree receiver
    // mounting compensation has already been applied at that hardware boundary.
    pose.pose.pose.orientation = tf2::toMsg(QuaternionFromRPY(0.0, 0.0, noisy_yaw));
    pose.pose.covariance[0] = kRCG90PositionStdM[0] * kRCG90PositionStdM[0];
    pose.pose.covariance[7] = kRCG90PositionStdM[1] * kRCG90PositionStdM[1];
    pose.pose.covariance[14] = kRCG90PositionStdM[2] * kRCG90PositionStdM[2];
    pose.pose.covariance[21] =
        kRCG90PublishedRollPitchStdRad * kRCG90PublishedRollPitchStdRad;
    pose.pose.covariance[28] =
        kRCG90PublishedRollPitchStdRad * kRCG90PublishedRollPitchStdRad;
    pose.pose.covariance[35] =
        kRCG90PublishedYawStdRad * kRCG90PublishedYawStdRad;
    rc_g90_pose_pub_->publish(pose);
}

double CarMakerROSBridge::drawFixpositionGaussian(double stddev)
{
    return std::max(0.0, stddev) * fixposition_unit_normal_(fixposition_noise_rng_);
}

double CarMakerROSBridge::drawLidarGaussian(double stddev)
{
    return std::max(0.0, stddev) * lidar_unit_normal_(lidar_noise_rng_);
}

FixpositionRuntimeParameters CarMakerROSBridge::fixpositionRuntimeParameters(
    double route_progress_m) const
{
    if (!fixposition_quality_profile_) {
        return RuntimeParametersFromConfig(fixposition_noise_config_);
    }
    return RuntimeParametersFromBin(
        fixposition_quality_profile_->lookup(route_progress_m));
}

FixpositionNoiseSample CarMakerROSBridge::sampleFixpositionNoise(
    double timestamp_sec, const FixpositionRuntimeParameters &parameters)
{
    if (!fixposition_noise_initialized_) {
        fixposition_bias_x_m_ = fixposition_noise_config_.initial_bias_x_m;
        fixposition_bias_y_m_ = fixposition_noise_config_.initial_bias_y_m;
        fixposition_bias_z_m_ = fixposition_noise_config_.initial_bias_z_m;
        fixposition_bias_yaw_rad_ = fixposition_noise_config_.initial_bias_yaw_rad;
        last_fixposition_noise_time_sec_ = timestamp_sec;
        fixposition_noise_initialized_ = true;
    } else {
        const double dt = std::max(0.0, timestamp_sec - last_fixposition_noise_time_sec_);
        const double alpha = std::exp(-dt / parameters.gauss_markov_tau_sec);
        const double gm_scale = std::sqrt(std::max(0.0, 1.0 - alpha * alpha));
        fixposition_bias_x_m_ =
            alpha * fixposition_bias_x_m_ +
            drawFixpositionGaussian(parameters.x_bias_sigma_m * gm_scale);
        fixposition_bias_y_m_ =
            alpha * fixposition_bias_y_m_ +
            drawFixpositionGaussian(parameters.y_bias_sigma_m * gm_scale);
        fixposition_bias_z_m_ =
            alpha * fixposition_bias_z_m_ +
            drawFixpositionGaussian(parameters.z_bias_sigma_m * gm_scale);
        fixposition_bias_yaw_rad_ =
            alpha * fixposition_bias_yaw_rad_ +
            drawFixpositionGaussian(parameters.yaw_bias_sigma_rad * gm_scale);
        last_fixposition_noise_time_sec_ = timestamp_sec;
    }

    return {
        fixposition_bias_x_m_ + drawFixpositionGaussian(parameters.x_white_sigma_m),
        fixposition_bias_y_m_ + drawFixpositionGaussian(parameters.y_white_sigma_m),
        fixposition_bias_z_m_ + drawFixpositionGaussian(parameters.z_white_sigma_m),
        fixposition_bias_yaw_rad_ + drawFixpositionGaussian(parameters.yaw_white_sigma_rad),
    };
}

void CarMakerROSBridge::publishFixpositionStatus(
    const rclcpp::Time &stamp,
    tm99::GnssQualityState state,
    bool position_update_available)
{
    fixposition_driver_msgs::msg::FpaOdomstatus status;
    status.header.stamp = stamp;
    status.header.frame_id = "gnss_base_link";
    status.init_status = status.consts.INIT_STATUS_GLOBAL_INIT;
    status.fusion_imu = status.consts.MEAS_STATUS_USED;
    status.fusion_gnss1 = position_update_available ?
        status.consts.MEAS_STATUS_USED : status.consts.MEAS_STATUS_NOT_USED;
    status.fusion_gnss2 = status.consts.MEAS_STATUS_NOT_USED;
    status.fusion_corr = status.consts.MEAS_STATUS_NOT_USED;
    status.fusion_cam1 = status.consts.MEAS_STATUS_NOT_USED;
    status.fusion_ws = status.consts.MEAS_STATUS_USED;
    status.fusion_markers = status.consts.MEAS_STATUS_NOT_USED;
    status.imu_status = status.consts.IMU_STATUS_FINE_CONVERGED;
    status.imu_noise = status.consts.IMU_NOISE_LOW_NOISE;
    status.imu_conv = status.consts.IMU_CONV_IDLE;
    switch (state) {
    case tm99::GnssQualityState::Fix:
        status.gnss1_status = status.consts.GNSS_STATUS_RTK_FIXED;
        break;
    case tm99::GnssQualityState::Float:
        status.gnss1_status = status.consts.GNSS_STATUS_RTK_FLOAT;
        break;
    case tm99::GnssQualityState::PsrDiff:
        status.gnss1_status = status.consts.GNSS_STATUS_SPP;
        break;
    case tm99::GnssQualityState::Propagated:
    case tm99::GnssQualityState::NoFix:
        status.gnss1_status = status.consts.GNSS_STATUS_NO_FIX;
        break;
    }
    status.gnss2_status = status.consts.GNSS_STATUS_NO_FIX;
    status.baseline_status = status.consts.BASELINE_STATUS_PASSING;
    status.corr_status = status.consts.CORR_STATUS_NO_CORR;
    status.cam1_status = status.consts.CAM_STATUS_UNSPECIFIED;
    status.ws_status = status.consts.WS_STATUS_ONE_CONVERGED;
    status.ws_conv = status.consts.WS_CONV_IDLE;
    status.markers_status = status.consts.MARKERS_STATUS_NOT_ENABLED;
    status.markers_conv = status.consts.MARKERS_CONV_IDLE;
    fixposition_status_pub_->publish(status);
}

void CarMakerROSBridge::flushPendingFixpositionPackets(double timestamp_sec)
{
    auto packet = pending_fixposition_packets_.begin();
    while (packet != pending_fixposition_packets_.end() &&
           packet->first <= timestamp_sec + 1.0e-9) {
        PendingFixpositionPacket &pending = packet->second;
        fixposition_orientation_pub_->publish(pending.orientation);
        publishFixpositionStatus(
            rclcpp::Time(pending.orientation.header.stamp),
            pending.state,
            pending.position_update_available);
        if (pending.publish_position) {
            fixposition_fix_pub_->publish(pending.compatibility_fix);
            fixposition_gnss1_pub_->publish(pending.receiver_fix);
            fixposition_odom_pub_->publish(pending.odometry);
        }
        packet = pending_fixposition_packets_.erase(packet);
    }
}

LidarNoiseSample CarMakerROSBridge::sampleLidarNoise(
    double x, double y, double z, double intensity)
{
    const double range = std::sqrt(x * x + y * y + z * z);
    if (sensor_suite_ == "rc") {
        double noisy_range = range;
        if (range > 1e-6) {
            // C32-151A specifies a +/-3 cm accuracy bound but no probability
            // distribution. Use an explicit fixed-seed bounded approximation
            // until a range-target calibration supplies a measured model.
            noisy_range = std::max(0.0, range + rc_lidar_range_noise_(rc_lidar_noise_rng_));
        }
        const double scale = range > 1e-6 ? noisy_range / range : 1.0;
        return {x * scale, y * scale, z * scale, intensity};
    }
    double noisy_x = x + drawLidarGaussian(kLidarLateralNoiseSigmaM);
    double noisy_y = y + drawLidarGaussian(kLidarLateralNoiseSigmaM);
    double noisy_z = z + drawLidarGaussian(kLidarLateralNoiseSigmaM);
    if (range > 1e-6) {
        const double radial_noise = drawLidarGaussian(kLidarRangeNoiseSigmaM);
        noisy_x += radial_noise * x / range;
        noisy_y += radial_noise * y / range;
        noisy_z += radial_noise * z / range;
    }

    return {
        noisy_x,
        noisy_y,
        noisy_z,
        std::max(0.0, intensity + drawLidarGaussian(kLidarIntensityNoiseSigma)),
    };
}

void CarMakerROSBridge::publishFixpositionData(
    double x, double y, double z,
    double roll, double pitch, double yaw,
    double vx, double vy, double vz,
    double omega_x, double omega_y, double omega_z,
    double vx_body, double vy_body, double vz_body,
    double ax_body, double ay_body, double az_body,
    double route_progress_m,
    double timestamp_sec)
{
    if (sensor_suite_ == "rc") {
        return;
    }
    if (fixposition_publish_time_seen_ && timestamp_sec + 1e-9 < last_fixposition_publish_time_sec_) {
        fixposition_publish_time_seen_ = false;
        fixposition_position_publish_time_seen_ = false;
        fixposition_orientation_prime_seen_ = false;
        fixposition_noise_initialized_ = false;
        pending_fixposition_packets_.clear();
    }
    // Deliver previously acquired packets when their measured transport time
    // has elapsed.  Their header stamps and poses remain acquisition-time
    // values; only publication is delayed.
    flushPendingFixpositionPackets(timestamp_sec);
    if (fixposition_noise_config_.publish_period_sec > 0.0 && fixposition_publish_time_seen_) {
        const double next_publish_time =
            last_fixposition_publish_time_sec_ + fixposition_noise_config_.publish_period_sec;
        if (timestamp_sec + 1e-9 < next_publish_time) {
            return;
        }
    }
    fixposition_publish_time_seen_ = true;
    last_fixposition_publish_time_sec_ = timestamp_sec;

    FixpositionRuntimeParameters runtime_parameters =
        fixpositionRuntimeParameters(route_progress_m);
    const bool fault_active = FaultIsActive(
        fixposition_fault_config_, route_progress_m);
    if (fault_active && fixposition_fault_config_.mode == "message_drop") {
        runtime_parameters.state = tm99::GnssQualityState::NoFix;
        runtime_parameters.position_update_available = false;
    } else if (fault_active && fixposition_fault_config_.mode == "state_degradation") {
        const double span = std::max(
            1.0e-6,
            fixposition_fault_config_.end_progress_m -
            fixposition_fault_config_.start_progress_m);
        const double phase =
            (route_progress_m - fixposition_fault_config_.start_progress_m) / span;
        if (phase < 0.25) {
            runtime_parameters.state = tm99::GnssQualityState::Fix;
            runtime_parameters.position_update_available = true;
        } else if (phase < 0.50) {
            runtime_parameters.state = tm99::GnssQualityState::Float;
            runtime_parameters.position_update_available = true;
            ApplyStateCovarianceFloor(
                runtime_parameters, 0.95, 1.50, 1.0 * M_PI / 180.0);
        } else if (phase < 0.75) {
            runtime_parameters.state = tm99::GnssQualityState::PsrDiff;
            runtime_parameters.position_update_available = true;
            ApplyStateCovarianceFloor(
                runtime_parameters, 1.35, 2.00, 2.0 * M_PI / 180.0);
        } else {
            runtime_parameters.state = tm99::GnssQualityState::Propagated;
            runtime_parameters.position_update_available = false;
        }
    }
    const double fault_delay_sec =
        fault_active && fixposition_fault_config_.mode == "delay" ?
        fixposition_fault_config_.delay_sec : 0.0;
    const double delivery_timestamp_sec =
        timestamp_sec + runtime_parameters.timestamp_delay_sec + fault_delay_sec;
    // The measurement was acquired from the current state.  Delay changes
    // when it is emitted, never the state or timestamp attached to it.
    auto stamp = rclcpp::Time(static_cast<int64_t>(timestamp_sec * 1e9));

    const tf2::Quaternion q_base_gnss = QuaternionFromRPY(
        sensor_extrinsics_.gnss_rpy_base_rad[0],
        sensor_extrinsics_.gnss_rpy_base_rad[1],
        sensor_extrinsics_.gnss_rpy_base_rad[2]);
    const tf2::Quaternion q_base_imu = QuaternionFromRPY(
        sensor_extrinsics_.imu_rpy_base_rad[0],
        sensor_extrinsics_.imu_rpy_base_rad[1],
        sensor_extrinsics_.imu_rpy_base_rad[2]);
    const tf2::Vector3 gnss_offset_map = RotateMapFromBase(
        sensor_extrinsics_.gnss_pos_base_m[0],
        sensor_extrinsics_.gnss_pos_base_m[1],
        sensor_extrinsics_.gnss_pos_base_m[2],
        roll,
        pitch,
        yaw);
    const double gnss_x = x + gnss_offset_map.x();
    const double gnss_y = y + gnss_offset_map.y();
    const double gnss_z = z + gnss_offset_map.z();
    FixpositionNoiseSample fixposition_noise =
        sampleFixpositionNoise(timestamp_sec, runtime_parameters);
    if (fault_active && fixposition_fault_config_.mode == "false_fix") {
        runtime_parameters.state = tm99::GnssQualityState::Fix;
        runtime_parameters.position_update_available = true;
        fixposition_noise.x_m += fixposition_fault_config_.offset_x_m;
        fixposition_noise.y_m += fixposition_fault_config_.offset_y_m;
    } else if (fault_active && fixposition_fault_config_.mode == "slow_bias") {
        const double span = std::max(
            1.0e-6,
            fixposition_fault_config_.end_progress_m -
            fixposition_fault_config_.start_progress_m);
        const double gain = std::clamp(
            (route_progress_m - fixposition_fault_config_.start_progress_m) / span,
            0.0, 1.0);
        fixposition_noise.x_m += gain * fixposition_fault_config_.offset_x_m;
        fixposition_noise.y_m += gain * fixposition_fault_config_.offset_y_m;
    } else if (fault_active && fixposition_fault_config_.mode == "height_step") {
        fixposition_noise.z_m += fixposition_fault_config_.offset_z_m;
    } else if (fault_active && fixposition_fault_config_.mode == "height_slow_bias") {
        const double span = std::max(
            1.0e-6,
            fixposition_fault_config_.end_progress_m -
            fixposition_fault_config_.start_progress_m);
        const double gain = std::clamp(
            (route_progress_m - fixposition_fault_config_.start_progress_m) / span,
            0.0, 1.0);
        fixposition_noise.z_m += gain * fixposition_fault_config_.offset_z_m;
    } else if (
        fault_active &&
        fixposition_fault_config_.mode == "height_underreported_covariance") {
        // Keep the generated physical error unchanged, then under-report only
        // the outgoing receiver covariance.  This is intentionally ordered
        // after sampleFixpositionNoise() so the fault cannot make the sensor
        // itself unrealistically quieter while claiming excessive confidence.
        fixposition_noise.z_m += fixposition_fault_config_.offset_z_m;
        runtime_parameters.z_sigma_m *=
            fixposition_fault_config_.height_sigma_scale;
    }
    const double noisy_gnss_x = gnss_x + fixposition_noise.x_m;
    const double noisy_gnss_y = gnss_y + fixposition_noise.y_m;
    const double noisy_gnss_z = gnss_z + fixposition_noise.z_m;
    const double noisy_yaw = yaw + fixposition_noise.yaw_rad;
    const tf2::Quaternion q_noisy_map_base = QuaternionFromRPY(roll, pitch, noisy_yaw);
    const tf2::Quaternion q_noisy_map_gnss = q_noisy_map_base * q_base_gnss;
    const tf2::Quaternion q_noisy_map_imu = q_noisy_map_base * q_base_imu;

    double lat, lon, alt;
    local_cartesian_->Reverse(noisy_gnss_x, noisy_gnss_y, noisy_gnss_z, lat, lon, alt);

    if (!std::isfinite(noisy_yaw)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Fixposition fix suppressed because orientation yaw is invalid");
        return;
    }

    autoware_sensing_msgs::msg::GnssInsOrientationStamped aw_orientation;
    aw_orientation.header.stamp = stamp;
    aw_orientation.header.frame_id = "gnss_antenna_link";
    aw_orientation.orientation.orientation = tf2::toMsg(q_noisy_map_gnss);
    aw_orientation.orientation.rmse_rotation_x =
        static_cast<float>(runtime_parameters.yaw_sigma_rad);
    aw_orientation.orientation.rmse_rotation_y =
        static_cast<float>(runtime_parameters.yaw_sigma_rad);
    aw_orientation.orientation.rmse_rotation_z =
        static_cast<float>(runtime_parameters.yaw_sigma_rad);
    if (!fixposition_orientation_prime_seen_) {
        fixposition_orientation_prime_seen_ = true;
        fixposition_orientation_prime_time_sec_ = timestamp_sec;
    }
    const bool orientation_ready =
        timestamp_sec - fixposition_orientation_prime_time_sec_ >= kFixpositionOrientationPrimeDelaySec;

    sensor_msgs::msg::NavSatFix receiver_fix;
    receiver_fix.header.stamp = stamp;
    // Match the physical Fixposition driver's primary BESTGNSSPOS frame id.
    // The static TF tree binds GNSS1 to the surveyed primary antenna lever arm.
    receiver_fix.header.frame_id = "GNSS1";
    receiver_fix.status.status = NavSatStatusFromQualityState(runtime_parameters.state);
    receiver_fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    receiver_fix.latitude = lat;
    receiver_fix.longitude = lon;
    receiver_fix.altitude = alt;
    receiver_fix.position_covariance[0] =
        runtime_parameters.x_sigma_m * runtime_parameters.x_sigma_m;
    receiver_fix.position_covariance[4] =
        runtime_parameters.y_sigma_m * runtime_parameters.y_sigma_m;
    receiver_fix.position_covariance[8] =
        runtime_parameters.z_sigma_m * runtime_parameters.z_sigma_m;
    receiver_fix.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;

    // Preserve the historical Fixposition fused-output topic for diagnostics
    // and external compatibility. It is deliberately no longer the input to
    // gnss_poser, so publishing both topics cannot create two EKF updates.
    sensor_msgs::msg::NavSatFix compatibility_fix = receiver_fix;
    compatibility_fix.header.frame_id = "gnss_antenna_link";

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "imu_link";
    imu.orientation = tf2::toMsg(q_noisy_map_imu);
    imu.orientation_covariance[0] =
        runtime_parameters.yaw_sigma_rad * runtime_parameters.yaw_sigma_rad;
    imu.orientation_covariance[4] =
        runtime_parameters.yaw_sigma_rad * runtime_parameters.yaw_sigma_rad;
    imu.orientation_covariance[8] =
        runtime_parameters.yaw_sigma_rad * runtime_parameters.yaw_sigma_rad;
    const tf2::Vector3 omega_imu = RotateChildFromBase(
        omega_x, omega_y, omega_z,
        sensor_extrinsics_.imu_rpy_base_rad[0],
        sensor_extrinsics_.imu_rpy_base_rad[1],
        sensor_extrinsics_.imu_rpy_base_rad[2]);
    imu.angular_velocity.x = omega_imu.x();
    imu.angular_velocity.y = omega_imu.y();
    imu.angular_velocity.z = omega_imu.z();
    imu.angular_velocity_covariance[0] = 0.01;
    imu.angular_velocity_covariance[4] = 0.01;
    imu.angular_velocity_covariance[8] = 0.01;
    const tf2::Vector3 accel_base(
        ax_body - 9.81 * sin(pitch),
        ay_body + 9.81 * sin(roll) * cos(pitch),
        az_body + 9.81 * cos(roll) * cos(pitch));
    const tf2::Vector3 accel_imu = RotateChildFromBase(
        accel_base.x(), accel_base.y(), accel_base.z(),
        sensor_extrinsics_.imu_rpy_base_rad[0],
        sensor_extrinsics_.imu_rpy_base_rad[1],
        sensor_extrinsics_.imu_rpy_base_rad[2]);
    imu.linear_acceleration.x = accel_imu.x();
    imu.linear_acceleration.y = accel_imu.y();
    imu.linear_acceleration.z = accel_imu.z();
    imu.linear_acceleration_covariance[0] = 0.01;
    imu.linear_acceleration_covariance[4] = 0.01;
    imu.linear_acceleration_covariance[8] = 0.01;
    fixposition_rawimu_pub_->publish(imu);

    bool publish_position = runtime_parameters.position_update_available &&
        orientation_ready;
    if (!runtime_parameters.position_update_available) {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Fixposition GNSS position suppressed at route=%.1fm state=%s",
            route_progress_m,
            tm99::GnssQualityStateName(runtime_parameters.state));
    } else if (!orientation_ready) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Fixposition fix priming suppressed until orientation has been published for %.3fs",
            kFixpositionOrientationPrimeDelaySec);
    }
    if (publish_position &&
        fixposition_position_publish_period_sec_ > 0.0 &&
        fixposition_position_publish_time_seen_) {
        const double next_position_publish_time =
            last_fixposition_position_publish_time_sec_ +
            fixposition_position_publish_period_sec_;
        if (timestamp_sec + 1e-9 < next_position_publish_time) {
            publish_position = false;
        }
    }
    if (publish_position) {
        fixposition_position_publish_time_seen_ = true;
        last_fixposition_position_publish_time_sec_ = timestamp_sec;
    }

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "map";
    odom.child_frame_id = "gnss_base_link";
    odom.pose.pose.position.x = noisy_gnss_x;
    odom.pose.pose.position.y = noisy_gnss_y;
    odom.pose.pose.position.z = noisy_gnss_z;
    odom.pose.pose.orientation = tf2::toMsg(q_noisy_map_gnss);
    odom.pose.covariance[0] =
        runtime_parameters.x_sigma_m * runtime_parameters.x_sigma_m;
    odom.pose.covariance[7] =
        runtime_parameters.y_sigma_m * runtime_parameters.y_sigma_m;
    odom.pose.covariance[14] =
        runtime_parameters.z_sigma_m * runtime_parameters.z_sigma_m;
    odom.pose.covariance[21] =
        runtime_parameters.yaw_sigma_rad * runtime_parameters.yaw_sigma_rad;
    odom.pose.covariance[28] =
        runtime_parameters.yaw_sigma_rad * runtime_parameters.yaw_sigma_rad;
    odom.pose.covariance[35] =
        runtime_parameters.yaw_sigma_rad * runtime_parameters.yaw_sigma_rad;
    odom.twist.twist.linear.x = vx_body;
    odom.twist.twist.linear.y = vy_body;
    odom.twist.twist.linear.z = vz_body;
    const tf2::Vector3 omega_gnss = RotateChildFromBase(
        omega_x, omega_y, omega_z,
        sensor_extrinsics_.gnss_rpy_base_rad[0],
        sensor_extrinsics_.gnss_rpy_base_rad[1],
        sensor_extrinsics_.gnss_rpy_base_rad[2]);
    odom.twist.twist.angular.x = omega_gnss.x();
    odom.twist.twist.angular.y = omega_gnss.y();
    odom.twist.twist.angular.z = omega_gnss.z();
    odom.twist.covariance[0] = kFixpositionVelocitySigmaMps * kFixpositionVelocitySigmaMps;
    odom.twist.covariance[7] = kFixpositionVelocitySigmaMps * kFixpositionVelocitySigmaMps;
    odom.twist.covariance[14] = kFixpositionVelocitySigmaMps * kFixpositionVelocitySigmaMps;
    odom.twist.covariance[35] = 0.01;

    pending_fixposition_packets_.emplace(
        delivery_timestamp_sec,
        PendingFixpositionPacket{
            std::move(aw_orientation),
            std::move(compatibility_fix),
            std::move(receiver_fix),
            std::move(odom),
            runtime_parameters.state,
            runtime_parameters.position_update_available,
            publish_position,
        });
    // Zero-delay profiles preserve the former same-cycle behavior.
    flushPendingFixpositionPackets(timestamp_sec);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Fixposition sim mode=%s acquisition=%.3f delivery=%.3f lla=(%.8f, %.8f, %.3f) "
        "enu=(%.2f, %.2f, %.2f) noise_xy=(%.2f, %.2f) yaw=%.3f noisy_yaw=%.3f speed=%.2f xy_sigma=%.2f z_sigma=%.2f "
        "yaw_sigma=%.3f route=%.1fm gnss_status=%s",
        fixposition_noise_config_.profile.c_str(),
        timestamp_sec, delivery_timestamp_sec,
        lat, lon, alt, noisy_gnss_x, noisy_gnss_y, noisy_gnss_z,
        fixposition_noise.x_m, fixposition_noise.y_m, yaw, noisy_yaw,
        std::sqrt(vx * vx + vy * vy),
        0.5 * (runtime_parameters.x_sigma_m + runtime_parameters.y_sigma_m),
        runtime_parameters.z_sigma_m, runtime_parameters.yaw_sigma_rad,
        route_progress_m, tm99::GnssQualityStateName(runtime_parameters.state));
}

void CarMakerROSBridge::publishGroundTruthState(
    double x, double y, double z,
    double roll, double pitch, double yaw,
    double vx_body, double vy_body, double yaw_rate,
    double steering_tire_angle,
    double timestamp_sec)
{
    auto stamp = rclcpp::Time(static_cast<int64_t>(timestamp_sec * 1e9));

    if (ground_truth_publish_time_seen_ &&
        timestamp_sec + 1e-9 < last_ground_truth_publish_time_sec_) {
        ground_truth_publish_time_seen_ = false;
    }
    const bool publish_ground_truth =
        ground_truth_publish_period_sec_ <= 0.0 ||
        !ground_truth_publish_time_seen_ ||
        timestamp_sec + 1e-9 >=
            last_ground_truth_publish_time_sec_ + ground_truth_publish_period_sec_;
    if (publish_ground_truth) {
        ground_truth_publish_time_seen_ = true;
        last_ground_truth_publish_time_sec_ = timestamp_sec;

        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = "map";
        pose.pose.pose.position.x = x;
        pose.pose.pose.position.y = y;
        pose.pose.pose.position.z = z;

        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        pose.pose.pose.orientation = tf2::toMsg(q);
        pose.pose.covariance[0] = 0.01;
        pose.pose.covariance[7] = 0.01;
        pose.pose.covariance[14] = 0.04;
        pose.pose.covariance[21] = 0.001;
        pose.pose.covariance[28] = 0.001;
        pose.pose.covariance[35] = 0.001;
        ground_truth_pose_pub_->publish(pose);
    }

    if (vehicle_status_publish_time_seen_ &&
        timestamp_sec + 1e-9 < last_vehicle_status_publish_time_sec_) {
        vehicle_status_publish_time_seen_ = false;
    }
    if (vehicle_status_publish_period_sec_ > 0.0 && vehicle_status_publish_time_seen_) {
        const double next_publish_time =
            last_vehicle_status_publish_time_sec_ + vehicle_status_publish_period_sec_;
        if (timestamp_sec + 1e-9 < next_publish_time) {
            return;
        }
    }
    vehicle_status_publish_time_seen_ = true;
    last_vehicle_status_publish_time_sec_ = timestamp_sec;

    autoware_vehicle_msgs::msg::VelocityReport velocity;
    velocity.header.stamp = stamp;
    velocity.header.frame_id = "base_link";
    velocity.longitudinal_velocity = static_cast<float>(vx_body);
    velocity.lateral_velocity = static_cast<float>(vy_body);
    velocity.heading_rate = static_cast<float>(yaw_rate);
    velocity_pub_->publish(velocity);

    autoware_vehicle_msgs::msg::SteeringReport steering;
    steering.stamp = stamp;
    steering.steering_tire_angle = static_cast<float>(steering_tire_angle);
    steering_pub_->publish(steering);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Ground-truth stamp=%.3f sim_time=%.3f pose=(%.2f, %.2f, %.2f) "
        "yaw=%.3f vx_body=%.2f vy_body=%.2f yaw_rate=%.3f steer_tire=%.3f "
        "frame=map/base_link",
        timestamp_sec, timestamp_sec, x, y, z, yaw, vx_body, vy_body,
        yaw_rate, steering_tire_angle);
}

void CarMakerROSBridge::publishRoadCenterline(
    const tRoadCenterlinePoint *points,
    int count,
    double timestamp_sec)
{
    if (!road_centerline_pub_ || points == nullptr || count < 2) {
        return;
    }

    nav_msgs::msg::Path path;
    path.header.stamp = rclcpp::Time(static_cast<int64_t>(timestamp_sec * 1e9));
    path.header.frame_id = "map";
    path.poses.reserve(count);

    for (int i = 0; i < count; ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position.x = points[i].x;
        pose.pose.position.y = points[i].y;
        pose.pose.position.z = points[i].z;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, points[i].yaw);
        pose.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(pose);
    }

    road_centerline_pub_->publish(path);
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "RoadEval trajectory source: /carmaker/road/centerline points=%d "
        "start=(%.2f, %.2f, %.2f) end=(%.2f, %.2f, %.2f)",
        count,
        points[0].x, points[0].y, points[0].z,
        points[count - 1].x, points[count - 1].y, points[count - 1].z);
}

void CarMakerROSBridge::publishLidarPointCloud(
    const tLidarPoint *points,
    int count,
    double timestamp_sec,
    double route_progress_m,
    const double lidar_pos_base[3],
    const double lidar_rot_base_rpy[3])
{
    if (points == nullptr || count < 0) {
        return;
    }
    // Diagnostic only: this method is the first ROS-side boundary after
    // LidarRSI.  Comparing its input timestamps with subscriber timestamps
    // distinguishes source delivery gaps from DDS/subscriber loss without
    // changing the pointcloud, QoS, or localization path.
    static double last_source_timestamp_sec = -1.0;
    static unsigned long long source_observation_count = 0;
    static unsigned long long source_gap_count = 0;
    if (last_source_timestamp_sec >= 0.0 &&
        timestamp_sec + 1e-9 < last_source_timestamp_sec) {
        last_source_timestamp_sec = -1.0;
        source_observation_count = 0;
        source_gap_count = 0;
    }
    const double source_timestamp_delta_sec = last_source_timestamp_sec >= 0.0
        ? timestamp_sec - last_source_timestamp_sec
        : 0.0;
    ++source_observation_count;
    if (last_source_timestamp_sec >= 0.0 && source_timestamp_delta_sec > 0.150001) {
        ++source_gap_count;
        RCLCPP_WARN(
            this->get_logger(),
            "Lidar bridge source discontinuity: observation=%llu gap=%llu "
            "previous_stamp=%.3f stamp=%.3f stamp_delta=%.3f points=%d",
            source_observation_count,
            source_gap_count,
            last_source_timestamp_sec,
            timestamp_sec,
            source_timestamp_delta_sec,
            count);
    }
    last_source_timestamp_sec = timestamp_sec;
    const bool fault_active =
        LidarFaultIsActive(lidar_fault_config_, timestamp_sec, route_progress_m);
    if (fault_active && !lidar_fault_was_active_) {
        RCLCPP_WARN(
            this->get_logger(),
            "LiDAR fault transition=ENTER stamp=%.3f route=%.3f trigger=%s",
            timestamp_sec, route_progress_m, lidar_fault_config_.trigger.c_str());
    } else if (!fault_active && lidar_fault_was_active_) {
        RCLCPP_WARN(
            this->get_logger(),
            "LiDAR fault transition=EXIT stamp=%.3f last_suppressed_route=%.3f "
            "first_published_route=%.3f trigger=%s",
            timestamp_sec,
            lidar_fault_last_suppressed_route_m_,
            route_progress_m,
            lidar_fault_config_.trigger.c_str());
    }
    lidar_fault_was_active_ = fault_active;
    if (fault_active) {
        lidar_fault_last_suppressed_route_m_ = route_progress_m;
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "LiDAR pointcloud suppressed by fault contract at stamp=%.3f route=%.3f trigger=%s",
            timestamp_sec, route_progress_m, lidar_fault_config_.trigger.c_str());
        return;
    }

    auto stamp = rclcpp::Time(static_cast<int64_t>(timestamp_sec * 1e9));

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = sensor_suite_ == "rc" ? "lidar_top" : "base_link";
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(count);
    cloud.is_bigendian = false;
    cloud.point_step = 16;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.is_dense = true;
    cloud.fields.resize(6);

    cloud.fields[0].name = "x";
    cloud.fields[0].offset = 0;
    cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[0].count = 1;
    cloud.fields[1].name = "y";
    cloud.fields[1].offset = 4;
    cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[1].count = 1;
    cloud.fields[2].name = "z";
    cloud.fields[2].offset = 8;
    cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[2].count = 1;
    cloud.fields[3].name = "intensity";
    cloud.fields[3].offset = 12;
    cloud.fields[3].datatype = sensor_msgs::msg::PointField::UINT8;
    cloud.fields[3].count = 1;
    cloud.fields[4].name = "return_type";
    cloud.fields[4].offset = 13;
    cloud.fields[4].datatype = sensor_msgs::msg::PointField::UINT8;
    cloud.fields[4].count = 1;
    cloud.fields[5].name = "channel";
    cloud.fields[5].offset = 14;
    cloud.fields[5].datatype = sensor_msgs::msg::PointField::UINT16;
    cloud.fields[5].count = 1;

    cloud.data.resize(static_cast<size_t>(cloud.row_step));
    std::vector<std::array<float, 3>> visualization_points_base;
    visualization_points_base.reserve(static_cast<size_t>(count));
    const tf2::Matrix3x3 lidar_to_base(QuaternionFromRPY(
        lidar_rot_base_rpy[0], lidar_rot_base_rpy[1], lidar_rot_base_rpy[2]));
    const tf2::Vector3 lidar_translation_base(
        lidar_pos_base[0], lidar_pos_base[1], lidar_pos_base[2]);
    for (int i = 0; i < count; ++i) {
        const LidarNoiseSample noise_sample =
            sampleLidarNoise(points[i].x, points[i].y, points[i].z, points[i].intensity);
        const tf2::Vector3 point_base =
            lidar_to_base * tf2::Vector3(
                                noise_sample.x_m,
                                noise_sample.y_m,
                                noise_sample.z_m) +
            lidar_translation_base;
        visualization_points_base.push_back({
            static_cast<float>(point_base.x()),
            static_cast<float>(point_base.y()),
            static_cast<float>(point_base.z()),
        });
        const float x_out = static_cast<float>(
            sensor_suite_ == "rc" ? noise_sample.x_m : point_base.x());
        const float y_out = static_cast<float>(
            sensor_suite_ == "rc" ? noise_sample.y_m : point_base.y());
        const float z_out = static_cast<float>(
            sensor_suite_ == "rc" ? noise_sample.z_m : point_base.z());
        const uint8_t intensity = static_cast<uint8_t>(
            std::clamp(std::llround(noise_sample.intensity * lidar_intensity_scale_), 0LL, 255LL));
        const uint8_t return_type = points[i].return_type;
        const uint16_t channel = points[i].channel;
        const size_t offset = static_cast<size_t>(i) * cloud.point_step;
        std::memcpy(&cloud.data[offset + 0], &x_out, sizeof(x_out));
        std::memcpy(&cloud.data[offset + 4], &y_out, sizeof(y_out));
        std::memcpy(&cloud.data[offset + 8], &z_out, sizeof(z_out));
        cloud.data[offset + 12] = intensity;
        cloud.data[offset + 13] = return_type;
        std::memcpy(&cloud.data[offset + 14], &channel, sizeof(channel));
        if (!std::isfinite(x_out) || !std::isfinite(y_out) || !std::isfinite(z_out)) {
            cloud.is_dense = false;
        }
    }

    tROS2LidarVisualizationSample visualization_sample{};
    visualization_sample.sequence = ++lidar_viz_sequence_;
    visualization_sample.stamp_sec = timestamp_sec;
    visualization_sample.source_point_count = count;
    visualization_sample.point_count =
        std::min(count, static_cast<int>(ROS2_LIDAR_VIZ_MAX_POINTS));
    for (int sample_index = 0;
         sample_index < visualization_sample.point_count;
         ++sample_index) {
        const std::size_t source_index = localization_viz::UniformSampleIndex(
            static_cast<std::size_t>(sample_index),
            static_cast<std::size_t>(visualization_sample.point_count),
            static_cast<std::size_t>(count));
        visualization_sample.xyz_base[sample_index][0] =
            visualization_points_base[source_index][0];
        visualization_sample.xyz_base[sample_index][1] =
            visualization_points_base[source_index][1];
        visualization_sample.xyz_base[sample_index][2] =
            visualization_points_base[source_index][2];
    }
    {
        std::lock_guard<std::mutex> lock(lidar_viz_mutex_);
        latest_lidar_viz_sample_ = visualization_sample;
    }
    lidar_pub_->publish(cloud);

    geometry_msgs::msg::PoseStamped extrinsic;
    extrinsic.header.stamp = stamp;
    extrinsic.header.frame_id = "base_link";
    extrinsic.pose.position.x = lidar_pos_base[0];
    extrinsic.pose.position.y = lidar_pos_base[1];
    extrinsic.pose.position.z = lidar_pos_base[2];
    tf2::Quaternion q;
    q.setRPY(lidar_rot_base_rpy[0], lidar_rot_base_rpy[1], lidar_rot_base_rpy[2]);
    extrinsic.pose.orientation = tf2::toMsg(q);
    lidar_extrinsic_pub_->publish(extrinsic);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Lidar stamp=%.3f points=%d source_observations=%llu source_gaps=%llu "
        "frame=%s fields=XYZIRC "
        "source_frame=lidar_top lidar_pos=(%.2f, %.2f, %.2f) "
        "lidar_rpy=(%.3f, %.3f, %.3f)",
        timestamp_sec, count, source_observation_count, source_gap_count,
        cloud.header.frame_id.c_str(),
        lidar_pos_base[0], lidar_pos_base[1], lidar_pos_base[2],
        lidar_rot_base_rpy[0], lidar_rot_base_rpy[1], lidar_rot_base_rpy[2]);
}

bool CarMakerROSBridge::getLatestLidarVisualizationSample(
    tROS2LidarVisualizationSample *sample)
{
    if (sample == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(lidar_viz_mutex_);
    *sample = latest_lidar_viz_sample_;
    return sample->sequence != 0;
}

void CarMakerROSBridge::resetLidarVisualizationSample()
{
    std::lock_guard<std::mutex> lock(lidar_viz_mutex_);
    latest_lidar_viz_sample_ = {};
}

void CarMakerROSBridge::controlCallback(autoware_control_msgs::msg::Control::ConstSharedPtr msg)
{
    const double receipt_sec = simulation_time_sec_.load(std::memory_order_relaxed);
    const double stamp_sec = TimeMsgToSec(msg->stamp);
    if (!std::isfinite(stamp_sec) || stamp_sec < 0.0 ||
        stamp_sec > receipt_sec + 0.05 ||
        !std::isfinite(msg->longitudinal.velocity) ||
        !std::isfinite(msg->longitudinal.acceleration) ||
        !std::isfinite(msg->lateral.steering_tire_angle) ||
        !std::isfinite(msg->lateral.steering_tire_rotation_rate)) {
        return;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (latest_control_snapshot_.control.sequence != 0 &&
        stamp_sec + 1e-9 < latest_control_snapshot_.control.command_stamp_sec) {
        return;
    }

    latest_control_snapshot_.control.velocity_mps = msg->longitudinal.velocity;
    latest_control_snapshot_.control.acceleration_mps2 = msg->longitudinal.acceleration;
    latest_control_snapshot_.control.steering_tire_angle_rad =
        msg->lateral.steering_tire_angle;
    latest_control_snapshot_.control.steering_tire_rotation_rate_radps =
        msg->lateral.steering_tire_rotation_rate;
    latest_control_snapshot_.control.steering_rate_defined =
        msg->lateral.is_defined_steering_tire_rotation_rate ? 1 : 0;
    latest_control_snapshot_.control.command_stamp_sec = stamp_sec;
    latest_control_snapshot_.control.receipt_ros_time_sec = receipt_sec;
    latest_control_snapshot_.control.sequence = ++control_sequence_;
    latest_control_snapshot_.snapshot_sequence = ++control_snapshot_sequence_;
}

void CarMakerROSBridge::gearCallback(autoware_vehicle_msgs::msg::GearCommand::ConstSharedPtr msg)
{
    const double receipt_sec = simulation_time_sec_.load(std::memory_order_relaxed);
    const double stamp_sec = TimeMsgToSec(msg->stamp);
    if (!std::isfinite(stamp_sec) || stamp_sec < 0.0 || stamp_sec > receipt_sec + 0.05) {
        return;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (latest_control_snapshot_.gear_sequence != 0 &&
        stamp_sec + 1e-9 < latest_control_snapshot_.gear_stamp_sec) {
        return;
    }
    latest_control_snapshot_.gear_command = msg->command;
    latest_control_snapshot_.gear_stamp_sec = stamp_sec;
    latest_control_snapshot_.gear_receipt_ros_time_sec = receipt_sec;
    latest_control_snapshot_.gear_sequence = ++gear_sequence_;
    latest_control_snapshot_.snapshot_sequence = ++control_snapshot_sequence_;
}

void CarMakerROSBridge::emergencyCallback(
    tier4_vehicle_msgs::msg::VehicleEmergencyStamped::ConstSharedPtr msg)
{
    const double receipt_sec = simulation_time_sec_.load(std::memory_order_relaxed);
    const double stamp_sec = TimeMsgToSec(msg->stamp);
    if (!std::isfinite(stamp_sec) || stamp_sec < 0.0 || stamp_sec > receipt_sec + 0.05) {
        return;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (latest_control_snapshot_.emergency_sequence != 0 &&
        stamp_sec + 1e-9 < latest_control_snapshot_.emergency_stamp_sec) {
        return;
    }
    latest_control_snapshot_.emergency = msg->emergency ? 1 : 0;
    latest_control_snapshot_.emergency_stamp_sec = stamp_sec;
    latest_control_snapshot_.emergency_receipt_ros_time_sec = receipt_sec;
    latest_control_snapshot_.emergency_sequence = ++emergency_sequence_;
    latest_control_snapshot_.snapshot_sequence = ++control_snapshot_sequence_;
}

void CarMakerROSBridge::engageCallback(autoware_vehicle_msgs::msg::Engage::ConstSharedPtr msg)
{
    const double receipt_sec = simulation_time_sec_.load(std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(control_mutex_);
    latest_control_snapshot_.engaged = msg->engage ? 1 : 0;
    latest_control_snapshot_.engage_receipt_ros_time_sec = receipt_sec;
    latest_control_snapshot_.engage_sequence = ++engage_sequence_;
    latest_control_snapshot_.snapshot_sequence = ++control_snapshot_sequence_;
}

void CarMakerROSBridge::operationModeCallback(
    autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr msg)
{
    race_operation_mode_.store(static_cast<int>(msg->mode));
    race_control_enabled_.store(msg->is_autoware_control_enabled ? 1 : 0);
}

void CarMakerROSBridge::mrmStateCallback(
    autoware_adapi_v1_msgs::msg::MrmState::ConstSharedPtr msg)
{
    race_mrm_state_.store(static_cast<int>(msg->state));
    race_mrm_behavior_.store(static_cast<int>(msg->behavior));
}

void CarMakerROSBridge::controlModeRequestCallback(
    autoware_vehicle_msgs::srv::ControlModeCommand::Request::SharedPtr request,
    autoware_vehicle_msgs::srv::ControlModeCommand::Response::SharedPtr response)
{
    const int requested = static_cast<int>(request->mode);
    const bool accepted =
        requested == autoware_vehicle_msgs::srv::ControlModeCommand::Request::NO_COMMAND ||
        requested == autoware_vehicle_msgs::srv::ControlModeCommand::Request::AUTONOMOUS ||
        requested == autoware_vehicle_msgs::srv::ControlModeCommand::Request::MANUAL;
    response->success = accepted;
    if (!accepted) {
        return;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    requested_control_mode_ = requested;
    ++requested_control_mode_sequence_;
}

bool CarMakerROSBridge::tryTakeLatestControlSnapshot(tROS2ControlSnapshot *snapshot)
{
    if (snapshot == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    *snapshot = latest_control_snapshot_;
    return snapshot->snapshot_sequence != 0;
}

int CarMakerROSBridge::getRequestedControlMode(uint64_t *sequence)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (sequence != nullptr) {
        *sequence = requested_control_mode_sequence_;
    }
    return requested_control_mode_;
}

void CarMakerROSBridge::publishVehicleInterfaceStatus(
    int control_mode_report, int gear_report, double timestamp_sec)
{
    if (!control_mode_report_pub_ || !gear_report_pub_) {
        return;
    }
    autoware_vehicle_msgs::msg::ControlModeReport mode;
    mode.stamp = stampFromSec(timestamp_sec);
    mode.mode = static_cast<uint8_t>(control_mode_report);
    control_mode_report_pub_->publish(mode);

    autoware_vehicle_msgs::msg::GearReport gear;
    gear.stamp = stampFromSec(timestamp_sec);
    gear.report = static_cast<uint8_t>(gear_report);
    gear_report_pub_->publish(gear);
}

bool CarMakerROSBridge::getRaceSystemState(tROS2RaceSystemState *state)
{
    if (state == nullptr || autoracer_mode_ != "race") {
        return false;
    }
    state->operation_mode = race_operation_mode_.load();
    state->control_enabled = race_control_enabled_.load();
    state->mrm_state = race_mrm_state_.load();
    state->mrm_behavior = race_mrm_behavior_.load();
    std::lock_guard<std::mutex> lock(control_mutex_);
    state->engaged = latest_control_snapshot_.engaged;
    return true;
}

void CarMakerROSBridge::resetControlState()
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    latest_control_snapshot_ = {};
    latest_control_snapshot_.gear_command =
        autoware_vehicle_msgs::msg::GearCommand::NEUTRAL;
    control_sequence_ = 0;
    gear_sequence_ = 0;
    emergency_sequence_ = 0;
    engage_sequence_ = 0;
    control_snapshot_sequence_ = 0;
    requested_control_mode_ =
        autoware_vehicle_msgs::srv::ControlModeCommand::Request::NO_COMMAND;
    requested_control_mode_sequence_ = 0;
    race_operation_mode_.store(0);
    race_control_enabled_.store(0);
    race_mrm_state_.store(0);
    race_mrm_behavior_.store(0);
}

bool CarMakerROSBridge::isLocalizationInitialized() const
{
    return localization_session_saw_not_initialized_.load() &&
           localization_state_.load() ==
           autoware_adapi_v1_msgs::msg::LocalizationInitializationState::INITIALIZED;
}

void CarMakerROSBridge::localizationStateCallback(
    autoware_adapi_v1_msgs::msg::LocalizationInitializationState::ConstSharedPtr msg)
{
    const int state = static_cast<int>(msg->state);
    if (state != autoware_adapi_v1_msgs::msg::LocalizationInitializationState::INITIALIZED) {
        localization_session_saw_not_initialized_.store(true);
    }
    localization_state_.store(state);
}

void CarMakerROSBridge::localizationPoseCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
    tROS2LocalizationPose snapshot{};
    snapshot.stamp_sec = TimeMsgToSec(msg->header.stamp);

    if (msg->header.frame_id != "map" ||
        (!msg->child_frame_id.empty() && msg->child_frame_id != "base_link")) {
        snapshot.status = ROS2_LOCALIZATION_POSE_INVALID_FRAME;
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "Localization visualization rejected frame contract: frame='%s' child='%s'",
            msg->header.frame_id.c_str(), msg->child_frame_id.c_str());
    } else {
        const auto &position = msg->pose.pose.position;
        const auto &orientation = msg->pose.pose.orientation;
        const auto &linear = msg->twist.twist.linear;
        const auto &angular = msg->twist.twist.angular;
        localization_viz::Quaternion quaternion{
            orientation.x, orientation.y, orientation.z, orientation.w};
        const bool finite =
            std::isfinite(snapshot.stamp_sec) && snapshot.stamp_sec >= 0.0 &&
            std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z) &&
            std::isfinite(linear.x) && std::isfinite(linear.y) && std::isfinite(linear.z) &&
            std::isfinite(angular.x) && std::isfinite(angular.y) && std::isfinite(angular.z);
        if (!finite || !localization_viz::NormalizeQuaternion(&quaternion)) {
            snapshot.status = ROS2_LOCALIZATION_POSE_INVALID_DATA;
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "Localization visualization rejected non-finite pose or invalid quaternion");
        } else {
            snapshot.status = ROS2_LOCALIZATION_POSE_VALID;
            snapshot.position[0] = position.x;
            snapshot.position[1] = position.y;
            snapshot.position[2] = position.z;
            snapshot.orientation_xyzw[0] = quaternion.x;
            snapshot.orientation_xyzw[1] = quaternion.y;
            snapshot.orientation_xyzw[2] = quaternion.z;
            snapshot.orientation_xyzw[3] = quaternion.w;
            snapshot.linear_velocity[0] = linear.x;
            snapshot.linear_velocity[1] = linear.y;
            snapshot.linear_velocity[2] = linear.z;
            snapshot.angular_velocity[0] = angular.x;
            snapshot.angular_velocity[1] = angular.y;
            snapshot.angular_velocity[2] = angular.z;
        }
    }

    std::lock_guard<std::mutex> lock(localization_pose_mutex_);
    snapshot.sequence = ++localization_pose_sequence_;
    latest_localization_pose_ = snapshot;
}

bool CarMakerROSBridge::getLatestLocalizationPose(tROS2LocalizationPose *pose)
{
    if (pose == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(localization_pose_mutex_);
    *pose = latest_localization_pose_;
    return pose->status != ROS2_LOCALIZATION_POSE_NONE;
}

void CarMakerROSBridge::resetLocalizationPose()
{
    {
        std::lock_guard<std::mutex> lock(localization_pose_mutex_);
        latest_localization_pose_ = {};
        latest_localization_pose_.sequence = ++localization_pose_sequence_;
    }
    /* This API resets only the per-TestRun visualization sample.  The ROS
       localization process is intentionally single-session, and User.cpp
       rejects a second TestRun.  Clearing the session witness here races the
       transient-local initialization-state publisher: NOT_INITIALIZED may
       have arrived immediately before TestRun_Start, leaving only the later
       INITIALIZED sample and permanently blocking vehicle handover.  Keep the
       session state/witness; isLocalizationInitialized() still requires a
       genuine non-initialized state from this freshly launched ROS session. */
}

void CarMakerROSBridge::planningTrajectoryCallback(
    autoware_planning_msgs::msg::Trajectory::ConstSharedPtr msg)
{
    tROS2PlanningVisualizationSample snapshot{};
    snapshot.stamp_sec = TimeMsgToSec(msg->header.stamp);
    snapshot.source_point_count = static_cast<int>(msg->points.size());
    snapshot.route_state = planning_route_state_.load();

    if (msg->header.frame_id != "map") {
        snapshot.status = ROS2_PLANNING_TRAJECTORY_INVALID_FRAME;
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "Planning visualization rejected frame='%s'",
            msg->header.frame_id.c_str());
    } else if (msg->points.size() < 2 || !std::isfinite(snapshot.stamp_sec) ||
               snapshot.stamp_sec < 0.0) {
        snapshot.status = ROS2_PLANNING_TRAJECTORY_INVALID_DATA;
    } else {
        double min_speed = std::numeric_limits<double>::infinity();
        double max_speed = -std::numeric_limits<double>::infinity();
        bool valid = true;
        for (const auto &point : msg->points) {
            const auto &position = point.pose.position;
            const auto &orientation = point.pose.orientation;
            const double speed = static_cast<double>(point.longitudinal_velocity_mps);
            const double acceleration = static_cast<double>(point.acceleration_mps2);
            const double quaternion_norm = std::sqrt(
                orientation.x * orientation.x + orientation.y * orientation.y +
                orientation.z * orientation.z + orientation.w * orientation.w);
            if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
                !std::isfinite(position.z) || !std::isfinite(speed) ||
                !std::isfinite(acceleration) || !std::isfinite(quaternion_norm) ||
                quaternion_norm < 1e-6) {
                valid = false;
                break;
            }
            min_speed = std::min(min_speed, speed);
            max_speed = std::max(max_speed, speed);
        }
        if (!valid) {
            snapshot.status = ROS2_PLANNING_TRAJECTORY_INVALID_DATA;
        } else {
            snapshot.status = ROS2_PLANNING_TRAJECTORY_VALID;
            snapshot.min_speed_mps = min_speed;
            snapshot.max_speed_mps = max_speed;
            snapshot.point_count = std::min<int>(
                snapshot.source_point_count, ROS2_PLANNING_VIZ_MAX_POINTS);
            for (int index = 0; index < snapshot.point_count; ++index) {
                const std::size_t source_index = localization_viz::UniformSampleIndex(
                    static_cast<std::size_t>(index),
                    static_cast<std::size_t>(snapshot.point_count),
                    msg->points.size());
                const auto &position = msg->points[source_index].pose.position;
                snapshot.xyz_map[index][0] = position.x;
                snapshot.xyz_map[index][1] = position.y;
                snapshot.xyz_map[index][2] = position.z;
            }
        }
    }

    std::lock_guard<std::mutex> lock(planning_viz_mutex_);
    if (latest_planning_viz_sample_.status != ROS2_PLANNING_TRAJECTORY_NONE &&
        snapshot.stamp_sec <= latest_planning_viz_sample_.stamp_sec) {
        snapshot.status = ROS2_PLANNING_TRAJECTORY_OUT_OF_ORDER;
        snapshot.point_count = 0;
    }
    snapshot.sequence = ++planning_viz_sequence_;
    latest_planning_viz_sample_ = snapshot;
}

void CarMakerROSBridge::planningRouteStateCallback(
    autoware_planning_msgs::msg::RouteState::ConstSharedPtr msg)
{
    planning_route_state_.store(static_cast<int>(msg->state));
    std::lock_guard<std::mutex> lock(planning_viz_mutex_);
    latest_planning_viz_sample_.route_state = static_cast<int>(msg->state);
}

bool CarMakerROSBridge::getLatestPlanningVisualizationSample(
    tROS2PlanningVisualizationSample *sample)
{
    if (sample == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(planning_viz_mutex_);
    *sample = latest_planning_viz_sample_;
    return sample->status != ROS2_PLANNING_TRAJECTORY_NONE;
}

void CarMakerROSBridge::resetPlanningVisualizationSample()
{
    std::lock_guard<std::mutex> lock(planning_viz_mutex_);
    latest_planning_viz_sample_ = {};
    latest_planning_viz_sample_.sequence = ++planning_viz_sequence_;
    latest_planning_viz_sample_.route_state = planning_route_state_.load();
}

// Global instances
static std::shared_ptr<CarMakerROSBridge> g_ros_bridge = nullptr;
static rclcpp::executors::SingleThreadedExecutor::SharedPtr g_executor = nullptr;

extern "C" {

int ROS2Bridge_Init(void)
{
    try {
        EnsureROS2Environment();
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }

        g_ros_bridge = std::make_shared<CarMakerROSBridge>();
        g_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        g_executor->add_node(g_ros_bridge);
        return 0;
    } catch (const std::exception &e) {
        fprintf(stderr, "ROS2Bridge_Init failed: %s\n", e.what());
        return -1;
    }
}

int ROS2Bridge_UseRCSensorSuite(void)
{
    return (g_ros_bridge && g_ros_bridge->useRCSensorSuite()) ? 1 : 0;
}

void ROS2Bridge_PublishClock(double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishClock(timestamp_sec);
    }
}

void ROS2Bridge_PublishFixpositionData(
    double x, double y, double z,
    double roll, double pitch, double yaw,
    double vx, double vy, double vz,
    double omega_x, double omega_y, double omega_z,
    double vx_body, double vy_body, double vz_body,
    double ax_body, double ay_body, double az_body,
    double route_progress_m,
    double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishFixpositionData(x, y, z, roll, pitch, yaw,
                                             vx, vy, vz,
                                             omega_x, omega_y, omega_z,
                                             vx_body, vy_body, vz_body,
                                             ax_body, ay_body, az_body,
                                             route_progress_m,
                                             timestamp_sec);
    }
}

void ROS2Bridge_PublishRCImuData(
    double roll, double pitch, double yaw,
    double angular_velocity_x,
    double angular_velocity_y,
    double angular_velocity_z,
    double linear_acceleration_x,
    double linear_acceleration_y,
    double linear_acceleration_z,
    double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishRCImuData(
            roll, pitch, yaw,
            angular_velocity_x, angular_velocity_y, angular_velocity_z,
            linear_acceleration_x, linear_acceleration_y, linear_acceleration_z,
            timestamp_sec);
    }
}

void ROS2Bridge_PublishRCG90Data(
    double base_x, double base_y, double base_z,
    double roll, double pitch, double yaw,
    double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishRCG90Data(
            base_x, base_y, base_z, roll, pitch, yaw, timestamp_sec);
    }
}

void ROS2Bridge_PublishGroundTruthState(
    double x, double y, double z,
    double roll, double pitch, double yaw,
    double vx_body, double vy_body,
    double yaw_rate,
    double steering_tire_angle,
    double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishGroundTruthState(x, y, z, roll, pitch, yaw,
                                              vx_body, vy_body, yaw_rate,
                                              steering_tire_angle,
                                              timestamp_sec);
    }
}

void ROS2Bridge_PublishRoadCenterline(
    const tRoadCenterlinePoint *points,
    int count,
    double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishRoadCenterline(points, count, timestamp_sec);
    }
}

void ROS2Bridge_PublishLidarPointCloud(
    const tLidarPoint *points,
    int count,
    double timestamp_sec,
    double route_progress_m,
    const double lidar_pos_base[3],
    const double lidar_rot_base_rpy[3])
{
    if (g_ros_bridge) {
        g_ros_bridge->publishLidarPointCloud(points, count, timestamp_sec, route_progress_m,
                                             lidar_pos_base, lidar_rot_base_rpy);
    }
}

int ROS2Bridge_GetLatestLidarVisualizationSample(
    tROS2LidarVisualizationSample *sample)
{
    return (g_ros_bridge && g_ros_bridge->getLatestLidarVisualizationSample(sample)) ? 1 : 0;
}

void ROS2Bridge_ResetLidarVisualizationSample(void)
{
    if (g_ros_bridge) {
        g_ros_bridge->resetLidarVisualizationSample();
    }
}

int ROS2Bridge_TryTakeLatestControlSnapshot(tROS2ControlSnapshot *snapshot)
{
    return (g_ros_bridge && g_ros_bridge->tryTakeLatestControlSnapshot(snapshot)) ? 1 : 0;
}

int ROS2Bridge_GetRequestedControlMode(uint64_t *sequence)
{
    return g_ros_bridge ? g_ros_bridge->getRequestedControlMode(sequence) : 0;
}

void ROS2Bridge_PublishVehicleInterfaceStatus(
    int control_mode_report, int gear_report, double timestamp_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->publishVehicleInterfaceStatus(
            control_mode_report, gear_report, timestamp_sec);
    }
}

int ROS2Bridge_GetRaceSystemState(tROS2RaceSystemState *state)
{
    return (g_ros_bridge && g_ros_bridge->getRaceSystemState(state)) ? 1 : 0;
}

void ROS2Bridge_ResetControlState(void)
{
    if (g_ros_bridge) {
        g_ros_bridge->resetControlState();
    }
}

int ROS2Bridge_IsLocalizationInitialized(void)
{
    return (g_ros_bridge && g_ros_bridge->isLocalizationInitialized()) ? 1 : 0;
}

int ROS2Bridge_GetLatestLocalizationPose(tROS2LocalizationPose *pose)
{
    return (g_ros_bridge && g_ros_bridge->getLatestLocalizationPose(pose)) ? 1 : 0;
}

void ROS2Bridge_ResetLocalizationPose(void)
{
    if (g_ros_bridge) {
        g_ros_bridge->resetLocalizationPose();
    }
}

int ROS2Bridge_GetLatestPlanningVisualizationSample(
    tROS2PlanningVisualizationSample *sample)
{
    return (g_ros_bridge && g_ros_bridge->getLatestPlanningVisualizationSample(sample))
               ? 1
               : 0;
}

void ROS2Bridge_ResetPlanningVisualizationSample(void)
{
    if (g_ros_bridge) {
        g_ros_bridge->resetPlanningVisualizationSample();
    }
}

void ROS2Bridge_SpinOnce(double simulation_time_sec)
{
    if (g_ros_bridge) {
        g_ros_bridge->setSimulationTime(simulation_time_sec);
    }
    if (g_executor) {
        /* 重入/并发保护:SingleThreadedExecutor::spin_some 不允许在已 spinning 时再次进入,
         * 否则抛 std::runtime_error("spin_some() called while already spinning")。
         * User.cpp 多处回调(不同执行上下文/线程)调用本函数,时序竞争下可能并发或重入。
         * 用 CAS 保证同一时刻只有一处真正 spin,其余本周期直接跳过——消息仍留在队列,
         * 下个周期照常处理,无数据丢失;对并发(跨线程)与重入(同线程 callback 回调)都安全。 */
        static std::atomic<bool> in_spin{false};
        bool expected = false;
        if (!in_spin.compare_exchange_strong(expected, true)) {
            return;
        }
        try {
            g_executor->spin_some(std::chrono::milliseconds(0));
        } catch (const std::exception &e) {
            fprintf(stderr, "ROS2Bridge_SpinOnce: spin_some skipped: %s\n", e.what());
        }
        in_spin.store(false);
    }
}

void ROS2Bridge_Cleanup(void)
{
    static bool cleaned = false;
    if (cleaned) {
        return;
    }
    cleaned = true;

    if (g_executor && g_ros_bridge) {
        g_executor->remove_node(g_ros_bridge);
    }
    g_ros_bridge.reset();
    g_executor.reset();

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
}

} // extern "C"

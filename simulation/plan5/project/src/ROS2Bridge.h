#ifndef ROS2_BRIDGE_H
#define ROS2_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize ROS2 bridge */
int ROS2Bridge_Init(void);

/* True only for the explicitly selected RC sensor suite. HOOKE remains the default. */
int ROS2Bridge_UseRCSensorSuite(void);

/* Publish ROS simulation time from CarMaker SimCore.Time. */
void ROS2Bridge_PublishClock(double timestamp_sec);

/* Publish native Fixposition ROS2 driver topics from CarMaker vehicle state. */
void ROS2Bridge_PublishFixpositionData(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw,
    double vx,
    double vy,
    double vz,
    double omega_x,
    double omega_y,
    double omega_z,
    double vx_body,
    double vy_body,
    double vz_body,
    double ax_body,
    double ay_body,
    double az_body,
    double route_progress_m,
    double timestamp_sec);

/* Publish the RC N300 Pro canonical IMU contract from CarMaker's native
 * inertial sensor. The bridge applies only the measured per-axis white noise
 * and the physical adapter's covariance contract. */
void ROS2Bridge_PublishRCImuData(
    double roll,
    double pitch,
    double yaw,
    double angular_velocity_x,
    double angular_velocity_y,
    double angular_velocity_z,
    double linear_acceleration_x,
    double linear_acceleration_y,
    double linear_acceleration_z,
    double timestamp_sec);

/* Publish the G90-normalized canonical base pose. The bridge models ANT1,
 * receiver-observed RTK-Float noise, and the production lever-arm conversion. */
void ROS2Bridge_PublishRCG90Data(
    double base_x,
    double base_y,
    double base_z,
    double roll,
    double pitch,
    double yaw,
    double timestamp_sec);

/* Publish CarMaker ground-truth state for diagnostics and map-building support.
 * Frames: diagnostic pose in "map"; velocity and steering in vehicle/base_link semantics.
 * Units: SI (m, rad, m/s, rad/s, m/s^2).
 */
void ROS2Bridge_PublishGroundTruthState(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw,
    double vx_body,
    double vy_body,
    double yaw_rate,
    double steering_tire_angle,
    double timestamp_sec);

typedef struct {
    double x;
    double y;
    double z;
    double yaw;
} tRoadCenterlinePoint;

/* Publish a rolling RoadEval centerline path for the stage A trajectory provider. */
void ROS2Bridge_PublishRoadCenterline(
    const tRoadCenterlinePoint *points,
    int count,
    double timestamp_sec);

typedef struct {
    float x;
    float y;
    float z;
    uint8_t intensity;
    uint8_t return_type;
    uint16_t channel;
} tLidarPoint;

enum { ROS2_LIDAR_VIZ_MAX_POINTS = 512 };

typedef struct {
    uint64_t sequence;
    double stamp_sec;
    int source_point_count;
    int point_count;
    double xyz_base[ROS2_LIDAR_VIZ_MAX_POINTS][3];
} tROS2LidarVisualizationSample;

void ROS2Bridge_PublishLidarPointCloud(
    const tLidarPoint *points,
    int count,
    double timestamp_sec,
    double route_progress_m,
    const double lidar_pos_base[3],
    const double lidar_rot_base_rpy[3]);

/* Copy a deterministic downsample of the exact PointCloud2 XYZ payload. */
int ROS2Bridge_GetLatestLidarVisualizationSample(
    tROS2LidarVisualizationSample *sample);

void ROS2Bridge_ResetLidarVisualizationSample(void);

typedef struct {
    double velocity_mps;
    double acceleration_mps2;
    double steering_tire_angle_rad;
    double steering_tire_rotation_rate_radps;
    int steering_rate_defined;
    int gear_command;
    double command_stamp_sec;
    double receipt_ros_time_sec;
    uint64_t sequence;
} tROS2ControlCommand;

typedef struct {
    tROS2ControlCommand control;
    int gear_command;
    double gear_stamp_sec;
    double gear_receipt_ros_time_sec;
    uint64_t gear_sequence;
    int emergency;
    double emergency_stamp_sec;
    double emergency_receipt_ros_time_sec;
    uint64_t emergency_sequence;
    int engaged;
    double engage_receipt_ros_time_sec;
    uint64_t engage_sequence;
    uint64_t snapshot_sequence;
} tROS2ControlSnapshot;

typedef struct {
    int operation_mode;
    int control_enabled;
    int mrm_state;
    int mrm_behavior;
    int engaged;
} tROS2RaceSystemState;

enum {
    ROS2_LOCALIZATION_POSE_NONE = 0,
    ROS2_LOCALIZATION_POSE_VALID = 1,
    ROS2_LOCALIZATION_POSE_INVALID_FRAME = 2,
    ROS2_LOCALIZATION_POSE_INVALID_DATA = 3
};

typedef struct {
    int status;
    uint64_t sequence;
    double stamp_sec;
    double position[3];
    double orientation_xyzw[4];
    double linear_velocity[3];
    double angular_velocity[3];
} tROS2LocalizationPose;

/* Copy the latest final command set under one lock. */
int ROS2Bridge_TryTakeLatestControlSnapshot(tROS2ControlSnapshot *snapshot);

/* Latest accepted control-mode request and its monotonic sequence. */
int ROS2Bridge_GetRequestedControlMode(uint64_t *sequence);

/* Publish actual adapter feedback, never command echo. */
void ROS2Bridge_PublishVehicleInterfaceStatus(
    int control_mode_report,
    int gear_report,
    double timestamp_sec);

/* Race system state for IPGMovie diagnostics only. */
int ROS2Bridge_GetRaceSystemState(tROS2RaceSystemState *state);

/* Invalidate all race commands and requests at TestRun boundaries. */
void ROS2Bridge_ResetControlState(void);

/* True once pilot localization reports INITIALIZED. */
int ROS2Bridge_IsLocalizationInitialized(void);

/* Copy the latest validated /localization/kinematic_state snapshot. */
int ROS2Bridge_GetLatestLocalizationPose(tROS2LocalizationPose *pose);

/* Invalidate localization data when a new TestRun starts. */
void ROS2Bridge_ResetLocalizationPose(void);

enum { ROS2_PLANNING_VIZ_MAX_POINTS = 128 };

enum {
    ROS2_PLANNING_TRAJECTORY_NONE = 0,
    ROS2_PLANNING_TRAJECTORY_VALID = 1,
    ROS2_PLANNING_TRAJECTORY_INVALID_FRAME = 2,
    ROS2_PLANNING_TRAJECTORY_INVALID_DATA = 3,
    ROS2_PLANNING_TRAJECTORY_OUT_OF_ORDER = 4
};

typedef struct {
    int status;
    uint64_t sequence;
    double stamp_sec;
    int source_point_count;
    int point_count;
    double min_speed_mps;
    double max_speed_mps;
    int route_state;
    double xyz_map[ROS2_PLANNING_VIZ_MAX_POINTS][3];
} tROS2PlanningVisualizationSample;

/* Copy the latest validated /planning/trajectory snapshot for IPGMovie only. */
int ROS2Bridge_GetLatestPlanningVisualizationSample(
    tROS2PlanningVisualizationSample *sample);

void ROS2Bridge_ResetPlanningVisualizationSample(void);

/* Process ROS2 callbacks using CarMaker simulation time as receipt time. */
void ROS2Bridge_SpinOnce(double simulation_time_sec);

/* Cleanup resources */
void ROS2Bridge_Cleanup(void);

#ifdef __cplusplus
}
#endif

#endif /* ROS2_BRIDGE_H */

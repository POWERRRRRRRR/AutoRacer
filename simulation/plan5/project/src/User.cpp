/*
 *****************************************************************************
 *  CarMaker - Version 15.1
 *  Virtual Test Driving Tool
 *
 *  Copyright ©1998-2026 IPG Automotive GmbH. All rights reserved.
 *  www.ipg-automotive.com
 *****************************************************************************
 *
 * Functions
 * ---------
 *
 * Initialization
 *
 *	User_Init_First ()
 *	User_PrintUsage ()
 *	User_ScanCmdLine ()
 *
 *	User_AppLogFilter ()
 *
 *	User_Init ()
 *	User_Register ()
 *	User_DeclQuants ()
 *
 *	User_Param_Add ()
 *	User_Param_Get ()
 *
 *
 * Main Test Run Start/End:
 *
 *	User_TestRun_Start_atBegin ()
 *	User_TestRun_Start_atEnd ()
 *	User_TestRun_Start_StaticCond_Calc ()
 *	User_TestRun_Start_Finalize ()
 *	User_TestRun_RampUp ()
 *
 *	User_TestRun_End_First ()
 *	User_TestRun_End ()
 *
 *
 * Main Cycle:
 *
 *	User_In ()
 *
 *	User_DrivMan_Calc ()
 * 	User_Traffic_Calc ()
 *	User_VehicleControl_Calc ()
 *	User_Brake_Calc ()           in Vhcl_Calc ()
 *	User_Calc ()
 *	User_Check_IsIdle ()
 *
 *	User_Out ()
 *
 *
 * APO Communication:
 *
 *	User_ApoMsg_Eval ()
 *	User_ApoMsg_Send ()
 *
 *	User_ShutDown ()
 *	User_End ()
 *	User_Cleanup ()
 *
 *
 *****************************************************************************
 */

#include <Global.h>

#if defined(WIN32)
# include <windows.h>
#endif

#include <stdlib.h>
#include <string.h>
#include <math.h>

#if defined(XENO)
# include <mio.h>
#endif
#include <ioconf.h>

#include <CarMaker.h>
# include <Car/Vehicle_Car.h>
#include <Car/Car.h>
#include <VehicleControl.h>
#include <Road.h>
#include <Vehicle/Sensor_LidarRSI.h>
#include <Vehicle/Sensor_Inertial.h>

#include <ADASRP.h>
#include <DrivMan.h>

#include <algorithm>
#include <fstream>
#include <atomic>
#include <sstream>
#include <string>
#include <vector>

#include "IOVec.h"
#include "User.h"
#include "ROS2Bridge.h"
#include "LocalizationVizMath.h"

/* @@PLUGIN-BEGIN-INCLUDE@@ - Automatically generated code - don't edit! */
/* @@PLUGIN-END@@ */

int UserCalcCalledByAppTestRunCalc = 0;

tUser User;

#define ROAD_CENTERLINE_MAX_POINTS 128

static tRoadCenterlinePoint s_centerline_points[ROAD_CENTERLINE_MAX_POINTS];
static std::vector<tLidarPoint> s_lidar_points_base;

static tRoadEval *s_road_eval = NULL;

struct tLidarBeamDirection {
    double azimuth_rad;
    double elevation_rad;
    int valid;
};

static std::vector<tLidarBeamDirection> s_lidar_beams;
static int s_last_lidar_scan_number = -1;
static double s_last_lidar_scan_time = -1.0;
static double s_last_lidar_scan_sim_time = -1.0;
static unsigned long long s_lidar_scan_observation_count = 0;
static unsigned long long s_lidar_scan_gap_count = 0;
static int s_lidar_beams_horizontal_count = 0;
static int s_lidar_beams_channel_count = 0;
static int s_lidar_beams_loaded = 0;
static double s_last_lidar_status_log_time = -1.0;

static const int kRCLidarSectorCount = 10;
static const int kRCLidarTriggerCapacity = 16;
static const double kRCLidarSectorPeriodSec = 0.005;

struct tRCLidarTriggerRecord {
    double scan_time;
    int sector;
    double yaw_rad;
};

static int s_rc_lidar_id = -1;
static tLidarRSI *s_rc_lidar = NULL;
static tBdySensor *s_rc_imu = NULL;
static tRCLidarTriggerRecord s_rc_lidar_triggers[kRCLidarTriggerCapacity]{};
static int s_rc_lidar_trigger_head = 0;
static int s_rc_lidar_trigger_count = 0;
static int s_rc_lidar_next_sector = 0;
static unsigned long long s_rc_lidar_trigger_events = 0;
static int s_rc_lidar_expected_sector = 0;
static double s_rc_lidar_last_job_started = -1.0;
static std::vector<tLidarPoint> s_rc_lidar_revolution_points;

enum tLocalizationVizState {
    LocVizState_Disabled = -1,
    LocVizState_Init = 0,
    LocVizState_Online = 1,
    LocVizState_Stale = 2,
    LocVizState_InvalidFrame = 3,
    LocVizState_InvalidData = 4,
    LocVizState_FutureStamp = 5,
    LocVizState_RestartRequired = 6
};

struct tLocalizationVizOutput {
    double enabled;
    double pose_valid;
    double error_valid;
    double state;
    double relative_position[3];
    double relative_rpy[3];
    double estimated_base_relative[3];
    double xy_error_m;
    double yaw_error_deg;
    double pose_age_sec;
    double live_gap_m;
    double match_dt_sec;
    double sequence;
};

struct tLocalizationVizGroundTruth {
    double stamp_sec;
    double position[3];
    double yaw_rad;
};

struct tLocalizationVizCloudOutput {
    double count;
    double source_count;
    double stamp_sec;
    double sequence;
    double xyz_base[ROS2_LIDAR_VIZ_MAX_POINTS][3];
};

enum tPlanningVizState {
    PlanVizState_Disabled = -1,
    PlanVizState_Init = 0,
    PlanVizState_Online = 1,
    PlanVizState_Stale = 2,
    PlanVizState_InvalidFrame = 3,
    PlanVizState_InvalidData = 4,
    PlanVizState_FutureStamp = 5,
    PlanVizState_OutOfOrder = 6
};

struct tPlanningVizOutput {
    double enabled;
    double valid;
    double state;
    double age_sec;
    double sequence;
    double point_count;
    double source_point_count;
    double min_speed_mps;
    double max_speed_mps;
    double route_state;
    double xyz_model[ROS2_PLANNING_VIZ_MAX_POINTS][3];
};

static const int kLocalizationVizGroundTruthCapacity = 8192;
static tLocalizationVizOutput s_localization_viz{};
static tLocalizationVizGroundTruth
    s_localization_viz_gt[kLocalizationVizGroundTruthCapacity]{};
static int s_localization_viz_gt_head = 0;
static int s_localization_viz_gt_count = 0;
static uint64_t s_localization_viz_error_sequence = 0;
static int s_localization_viz_previous_state = 999;
static double s_localization_viz_last_log_time = -1.0;
static std::atomic<int> s_localization_viz_restart_required{0};
static std::atomic<int> s_localization_viz_session_advanced{0};
static double s_localization_viz_max_sim_time = -1.0;
static tLocalizationVizCloudOutput s_localization_viz_cloud{};
static tPlanningVizOutput s_planning_viz{};
static int s_planning_viz_previous_state = 999;
static double s_planning_viz_last_log_time = -1.0;

struct tRaceVizOutput {
    double enabled;
    double control_mode;
    double requested_control_mode;
    double gear_report;
    double engaged;
    double emergency;
    double command_age_sec;
    double apply_age_sec;
    double target_speed_mps;
    double target_accel_mps2;
    double actual_speed_mps;
    double operation_mode;
    double control_enabled;
    double mrm_state;
    double snapshot_sequence;
};

static tROS2ControlSnapshot s_control_snapshot{};
static uint64_t s_control_request_sequence = 0;
static uint64_t s_consumed_auto_request_sequence = 0;
static int s_actual_control_mode = 4; /* ControlModeReport.MANUAL */
static int s_race_fault_stop = 0;
static int s_race_timeout_logged = 0;
static int s_last_race_vehicle_operation_state = -1;
static int s_race_adapter_armed = 0;
static int s_race_vehicle_handover_ready = 0;
static double s_race_vehicle_ready_since_sec = -1.0;
static double s_race_vehicle_operation_lost_since_sec = -1.0;
static double s_race_drive_ready_since_sec = -1.0;
static int s_race_clutch_launch_complete = 0;
static int s_race_forward_gear = 1;
static int s_race_shift_target_gear = 1;
static int s_race_shift_phase = 0;
static double s_race_last_shift_sec = -1.0;
static tRaceVizOutput s_race_viz{};

static const double kCommandTimeoutSec = 0.20;
static const double kEngageTimeoutSec = 0.50;
static const double kMessageFutureToleranceSec = 0.05;
static const double kDefaultMaxAccelMps2 = 2.0;
static const double kMaxDecelMps2 = -4.0;
static const double kDefaultFullGasAccelMps2 = 8.0;
static const double kDefaultFullBrakeDecelMps2 = 4.0;
static const double kDefaultBrakeReserveKneeMps2 = 4.0;
static const double kDefaultMaximumCombinedAccelerationMps2 = 0.0;
static const double kRaceMinDriveGas = 0.10;
static const double kRaceResidualUphillGasGain = 0.90;
static const double kControllerSlopeCompensationLimitRad = 0.10;
static const double kDefaultIpgDriverSpeedLimitMps = 8.3;
static const double kDefaultSteeringRatio = 16.70;
static const double kMaxSteeringWheelAngleRad = 10.11;
static const double kDefaultSteeringWheelRateRadps = 4.0;
static const double kRaceEngineHandoverMinRpm = 780.0;
static const double kRaceEngineHandoverDwellSec = 2.0;
static const double kRaceOperationLossDwellSec = 0.25;
static const double kRaceDriveReadyDwellSec = 0.5;
static const double kRaceClutchLaunchRpm = 1000.0;
static const double kRaceClutchLaunchCompleteSpeedMps = 2.0;
static const double kDefaultRaceClutchCoupleRatePerSec = 0.5;
static const double kDefaultRaceTargetSpeedBrakeGainPerSec = 0.0;
static const double kRaceUpshiftRpm = 6000.0;
static const double kRaceDownshiftRpm = 1800.0;
static const double kRaceShiftCooldownSec = 1.0;
static const int kRaceMaximumForwardGear = 5;
static const double kVehicleProgressLogPeriodSec = 1.0;
static const double kRoadTrajectoryLookaheadM = 200.0;
static const double kRoadTrajectoryStepM = 2.0;
static const double kDefaultLidarMinRangeM = 0.3;
static const double kConfigurableLidarMinRangeLowerBoundM = 0.15;
static const double kDefaultLidarMaxRangeM = 200.0;
static const double kLidarStampMaxDeltaSec = 0.2;
static const double kFr1AToBasePos[3] = {0.863, 0.0, 0.29};
static const double kDefaultLidarPosBase[3] = {1.90, 0.0, 1.384};
static const double kDefaultLidarRotBaseRPY[3] = {0.0, 0.0, 1.5707963267948966};
/* Vehicle.OuterSkin expressed in base_link, with a 5 cm crop margin. */
static const double kEgoCropMinBase[3] = {-0.913, -0.95, -0.14};
static const double kEgoCropMaxBase[3] = {3.467, 0.95, 1.25};
static const int kGearNeutral = 1;
static const int kGearDrive = 2;
static const int kGearReverse = 20;
static const int kGearPark = 22;
static const int kControlModeNoCommand = 0;
static const int kControlModeAutonomous = 1;
static const int kControlModeManual = 4;

static double s_clutch_position = 1.0;
static int s_debug_log_counter = 0;
static double s_last_progress_log_time = -1.0;
static double s_last_ipg_speed_limit_log_time = -1.0;
static int s_collection_stop_requested = 0;
static int s_localization_hold_active_prev = -1;

static double
ClampValue(double value, double min_value, double max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static int
ParseEnvironmentVector3(const char *name, double result[3])
{
    const char *value = getenv(name);
    if (value == NULL || value[0] == '\0') {
        return 0;
    }
    std::string normalized(value);
    std::replace(normalized.begin(), normalized.end(), ',', ' ');
    std::istringstream stream(normalized);
    double parsed[3];
    if (!(stream >> parsed[0] >> parsed[1] >> parsed[2])) {
        Log("Invalid %s=%s; expected three comma/space separated numbers\n", name, value);
        return 0;
    }
    std::string extra;
    if (stream >> extra) {
        Log("Invalid %s=%s; expected exactly three numbers\n", name, value);
        return 0;
    }
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(parsed[axis])) {
            Log("Invalid %s=%s; vector values must be finite\n", name, value);
            return 0;
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        result[axis] = parsed[axis];
    }
    return 1;
}

static const double *
Fr1AToBasePos(void)
{
    static int initialized = 0;
    static double position[3] = {
        kFr1AToBasePos[0],
        kFr1AToBasePos[1],
        kFr1AToBasePos[2],
    };
    if (!initialized) {
        ParseEnvironmentVector3("CM_FR1A_TO_BASE_POS_M", position);
        initialized = 1;
    }
    return position;
}

struct tEgoCropBounds {
    double min[3];
    double max[3];
};

static const tEgoCropBounds &
EgoCropBounds(void)
{
    static int initialized = 0;
    static tEgoCropBounds bounds = {
        {kEgoCropMinBase[0], kEgoCropMinBase[1], kEgoCropMinBase[2]},
        {kEgoCropMaxBase[0], kEgoCropMaxBase[1], kEgoCropMaxBase[2]},
    };
    if (!initialized) {
        tEgoCropBounds requested = bounds;
        ParseEnvironmentVector3("CM_EGO_CROP_MIN_BASE_M", requested.min);
        ParseEnvironmentVector3("CM_EGO_CROP_MAX_BASE_M", requested.max);
        int ordered = 1;
        for (int axis = 0; axis < 3; ++axis) {
            ordered = ordered && requested.min[axis] <= requested.max[axis];
        }
        if (ordered) {
            bounds = requested;
        } else {
            Log("Invalid ego crop bounds; using default HOOKE bounds\n");
        }
        initialized = 1;
    }
    return bounds;
}

static int
IsFreshAge(double age_sec, double timeout_sec)
{
    return std::isfinite(age_sec) && age_sec >= -kMessageFutureToleranceSec &&
           age_sec <= timeout_sec;
}

static int
LocalizationVizEnabled(void)
{
    static int initialized = 0;
    static int enabled = 1;
    if (!initialized) {
        const char *value = getenv("CM_LOCALIZATION_VIZ_ENABLED");
        if (value != NULL && value[0] != '\0') {
            enabled = atoi(value) != 0;
        }
        initialized = 1;
    }
    return enabled;
}

static const char *
AutoracerMode(void)
{
    static int initialized = 0;
    static char mode[32] = "localization";
    if (!initialized) {
        const char *value = getenv("CM_AUTORACER_MODE");
        if (value != NULL && value[0] != '\0') {
            snprintf(mode, sizeof(mode), "%s", value);
        }
        initialized = 1;
    }
    return mode;
}

static int
PlanningVizEnabled(void)
{
    return strcmp(AutoracerMode(), "planning_shadow") == 0 ||
           strcmp(AutoracerMode(), "race") == 0;
}

static int
RaceModeEnabled(void)
{
    return strcmp(AutoracerMode(), "race") == 0;
}

static double
RaceMaximumAccelerationMps2(void)
{
    static int initialized = 0;
    static double maximum_acceleration_mps2 = kDefaultMaxAccelMps2;
    if (!initialized) {
        const char *value = getenv("CM_RACE_MAX_NORMAL_ACCEL_MPS2");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested > 0.0) {
                maximum_acceleration_mps2 = ClampValue(
                    requested, 0.1, kDefaultFullGasAccelMps2);
            } else {
                Log("Invalid CM_RACE_MAX_NORMAL_ACCEL_MPS2=%s; using %.2f m/s2\n",
                    value, kDefaultMaxAccelMps2);
            }
        }
        initialized = 1;
    }
    return maximum_acceleration_mps2;
}

static double
RaceClutchCoupleRatePerSec(void)
{
    static int initialized = 0;
    static double clutch_couple_rate_per_sec =
        kDefaultRaceClutchCoupleRatePerSec;
    if (!initialized) {
        const char *value = getenv("CM_RACE_CLUTCH_COUPLE_RATE_PER_SEC");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested >= 0.1 &&
                requested <= 20.0) {
                clutch_couple_rate_per_sec = requested;
            } else {
                Log("Invalid CM_RACE_CLUTCH_COUPLE_RATE_PER_SEC=%s; using %.2f 1/s\n",
                    value, kDefaultRaceClutchCoupleRatePerSec);
            }
        }
        initialized = 1;
    }
    return clutch_couple_rate_per_sec;
}

static int
RaceFixedForwardGear(void)
{
    static int initialized = 0;
    static int fixed_forward_gear = 0;
    if (!initialized) {
        const char *value = getenv("CM_RACE_FIXED_FORWARD_GEAR");
        if (value != NULL && value[0] != '\0') {
            const int requested = atoi(value);
            if (requested >= 1 && requested <= kRaceMaximumForwardGear) {
                fixed_forward_gear = requested;
            } else {
                Log("Invalid CM_RACE_FIXED_FORWARD_GEAR=%s; using automatic shifting\n",
                    value);
            }
        }
        initialized = 1;
    }
    return fixed_forward_gear;
}

static int
RaceInitialForwardGear(void)
{
    const int fixed_forward_gear = RaceFixedForwardGear();
    return fixed_forward_gear > 0 ? fixed_forward_gear : 1;
}

static int
RaceTargetSpeedPropulsionGuardEnabled(void)
{
    static int initialized = 0;
    static int enabled = 0;
    if (!initialized) {
        const char *value = getenv("CM_RACE_TARGET_SPEED_PROPULSION_GUARD");
        enabled = value != NULL && value[0] != '\0' && atoi(value) != 0;
        initialized = 1;
    }
    return enabled;
}

static double
RaceTargetSpeedBrakeGainPerSec(void)
{
    static int initialized = 0;
    static double gain_per_sec = kDefaultRaceTargetSpeedBrakeGainPerSec;
    if (!initialized) {
        const char *value = getenv("CM_RACE_TARGET_SPEED_BRAKE_GAIN_PER_SEC");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested >= 0.0 &&
                requested <= 100.0) {
                gain_per_sec = requested;
            } else {
                Log("Invalid CM_RACE_TARGET_SPEED_BRAKE_GAIN_PER_SEC=%s; using %.2f 1/s\n",
                    value, kDefaultRaceTargetSpeedBrakeGainPerSec);
            }
        }
        initialized = 1;
    }
    return gain_per_sec;
}

static double
RaceSteeringRatio(void)
{
    static int initialized = 0;
    static double steering_ratio = kDefaultSteeringRatio;
    if (!initialized) {
        const char *value = getenv("CM_RACE_STEERING_RATIO");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested >= 5.0 && requested <= 30.0) {
                steering_ratio = requested;
            } else {
                Log("Invalid CM_RACE_STEERING_RATIO=%s; using %.2f\n",
                    value, kDefaultSteeringRatio);
            }
        }
        initialized = 1;
    }
    return steering_ratio;
}

static double
RaceMaximumSteeringWheelAngleRad(double steering_ratio)
{
    static int initialized = 0;
    static int override_present = 0;
    static double maximum_tire_angle_rad = 0.0;
    if (!initialized) {
        const char *value = getenv("CM_RACE_MAX_TIRE_ANGLE_RAD");
        if (value != NULL && value[0] != '\0') {
            std::istringstream stream(value);
            double requested = 0.0;
            std::string extra;
            if ((stream >> requested) && !(stream >> extra) &&
                std::isfinite(requested) && requested > 0.0 &&
                requested <= 1.5707963267948966) {
                maximum_tire_angle_rad = requested;
                override_present = 1;
            } else {
                Log("Invalid CM_RACE_MAX_TIRE_ANGLE_RAD=%s; using %.2f rad steering-wheel clamp\n",
                    value, kMaxSteeringWheelAngleRad);
            }
        }
        initialized = 1;
    }
    return override_present
        ? maximum_tire_angle_rad * steering_ratio
        : kMaxSteeringWheelAngleRad;
}

static double
RaceFullGasAccelerationMps2(void)
{
    static int initialized = 0;
    static double full_gas_acceleration_mps2 = kDefaultFullGasAccelMps2;
    if (!initialized) {
        const char *value = getenv("CM_RACE_FULL_GAS_ACCEL_MPS2");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested > 0.0) {
                full_gas_acceleration_mps2 = ClampValue(
                    requested, 0.1, kDefaultFullGasAccelMps2);
            } else {
                Log("Invalid CM_RACE_FULL_GAS_ACCEL_MPS2=%s; using %.2f m/s2\n",
                    value, kDefaultFullGasAccelMps2);
            }
        }
        initialized = 1;
    }
    return full_gas_acceleration_mps2;
}

static double
RaceFullBrakeDecelerationMps2(void)
{
    static int initialized = 0;
    static double full_brake_deceleration_mps2 = kDefaultFullBrakeDecelMps2;
    if (!initialized) {
        const char *value = getenv("CM_RACE_FULL_BRAKE_DECEL_MPS2");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested > 0.0) {
                full_brake_deceleration_mps2 = ClampValue(requested, 0.1, 20.0);
            } else {
                Log("Invalid CM_RACE_FULL_BRAKE_DECEL_MPS2=%s; using %.2f m/s2\n",
                    value, kDefaultFullBrakeDecelMps2);
            }
        }
        initialized = 1;
    }
    return full_brake_deceleration_mps2;
}

static double
RaceBrakeReserveKneeMps2(void)
{
    static int initialized = 0;
    static double brake_reserve_knee_mps2 = kDefaultBrakeReserveKneeMps2;
    if (!initialized) {
        const char *value = getenv("CM_RACE_BRAKE_RESERVE_KNEE_MPS2");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested > 0.0) {
                brake_reserve_knee_mps2 = ClampValue(
                    requested, 0.1, -kMaxDecelMps2);
            } else {
                Log("Invalid CM_RACE_BRAKE_RESERVE_KNEE_MPS2=%s; using %.2f m/s2\n",
                    value, kDefaultBrakeReserveKneeMps2);
            }
        }
        initialized = 1;
    }
    return brake_reserve_knee_mps2;
}

static double
RaceMaximumCombinedAccelerationMps2(void)
{
    static int initialized = 0;
    static double maximum_combined_acceleration_mps2 =
        kDefaultMaximumCombinedAccelerationMps2;
    if (!initialized) {
        const char *value = getenv("CM_RACE_MAX_COMBINED_ACCEL_MPS2");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (std::isfinite(requested) && requested >= 0.0) {
                maximum_combined_acceleration_mps2 = ClampValue(
                    requested, 0.0, 20.0);
            } else {
                Log("Invalid CM_RACE_MAX_COMBINED_ACCEL_MPS2=%s; using %.2f m/s2\n",
                    value, kDefaultMaximumCombinedAccelerationMps2);
            }
        }
        initialized = 1;
    }
    return maximum_combined_acceleration_mps2;
}

static double
RaceBrakePedalFraction(double requested_acceleration_mps2)
{
    const double maximum_demand_mps2 = -kMaxDecelMps2;
    const double demand_mps2 = ClampValue(
        -requested_acceleration_mps2, 0.0, maximum_demand_mps2);
    const double full_brake_deceleration_mps2 =
        RaceFullBrakeDecelerationMps2();
    const double nominal_fraction = ClampValue(
        demand_mps2 / full_brake_deceleration_mps2, 0.0, 1.0);
    const double reserve_knee_mps2 = RaceBrakeReserveKneeMps2();
    if (demand_mps2 <= reserve_knee_mps2 ||
        reserve_knee_mps2 >= maximum_demand_mps2 - 1.0e-9) {
        return nominal_fraction;
    }

    /* Preserve the measured normal-braking map below the knee, then blend
       continuously and monotonically to full service brake at the software
       deceleration limit.  This keeps an explicit stopping reserve without a
       pedal discontinuity or a second longitudinal controller. */
    const double knee_fraction = ClampValue(
        reserve_knee_mps2 / full_brake_deceleration_mps2, 0.0, 1.0);
    const double reserve_ratio = ClampValue(
        (demand_mps2 - reserve_knee_mps2) /
            (maximum_demand_mps2 - reserve_knee_mps2),
        0.0, 1.0);
    return ClampValue(
        knee_fraction + reserve_ratio * (1.0 - knee_fraction), 0.0, 1.0);
}

static double
ForcedTimeAccelerationFactor(void)
{
    static int initialized = 0;
    static double factor = 0.0;
    if (!initialized) {
        const char *value = getenv("CM_FORCE_TIME_ACCEL_FACTOR");
        if (value != NULL && value[0] != '\0') {
            const double requested = atof(value);
            if (isfinite(requested) && requested > 0.0) {
                factor = ClampValue(requested, 0.1, 100.0);
            }
        }
        initialized = 1;
    }
    return factor;
}

static void
ApplyConfiguredTimeAcceleration(void)
{
    const double factor = ForcedTimeAccelerationFactor();
    if (factor > 0.0) {
        SimCore.TAccel = factor;
    }
}

static int
OnlineRoadPublishersEnabled(void)
{
    return strcmp(AutoracerMode(), "localization") == 0;
}

static int
SingleTestRunSessionEnabled(void)
{
    static int initialized = 0;
    static int enabled = 0;
    if (!initialized) {
        const char *value = getenv("CM_SINGLE_TESTRUN_SESSION");
        if (value != NULL && value[0] != '\0') {
            enabled = atoi(value) != 0;
        }
        initialized = 1;
    }
    return enabled;
}

static double
LocalizationVizStaleSec(void)
{
    static int initialized = 0;
    static double stale_sec = 0.2;
    if (!initialized) {
        const char *value = getenv("CM_LOCALIZATION_VIZ_STALE_SEC");
        if (value != NULL && value[0] != '\0') {
            stale_sec = ClampValue(atof(value), 0.04, 5.0);
        }
        initialized = 1;
    }
    return stale_sec;
}

static double
LocalizationVizGroundTruthMatchSec(void)
{
    static int initialized = 0;
    static double match_sec = 0.05;
    if (!initialized) {
        const char *value = getenv("CM_LOCALIZATION_VIZ_GT_MATCH_MAX_SEC");
        if (value != NULL && value[0] != '\0') {
            match_sec = ClampValue(atof(value), 0.001, 0.2);
        }
        initialized = 1;
    }
    return match_sec;
}

static void
ResetLocalizationVizRunState(void)
{
    memset(&s_localization_viz, 0, sizeof(s_localization_viz));
    s_localization_viz.enabled = LocalizationVizEnabled() ? 1.0 : 0.0;
    s_localization_viz.state = LocalizationVizEnabled()
        ? LocVizState_Init : LocVizState_Disabled;
    memset(s_localization_viz_gt, 0, sizeof(s_localization_viz_gt));
    s_localization_viz_gt_head = 0;
    s_localization_viz_gt_count = 0;
    s_localization_viz_error_sequence = 0;
    s_localization_viz_previous_state = 999;
    s_localization_viz_last_log_time = -1.0;
    memset(&s_localization_viz_cloud, 0, sizeof(s_localization_viz_cloud));
    memset(&s_planning_viz, 0, sizeof(s_planning_viz));
    s_planning_viz.enabled = PlanningVizEnabled() ? 1.0 : 0.0;
    s_planning_viz.state = PlanningVizEnabled()
        ? PlanVizState_Init : PlanVizState_Disabled;
    s_planning_viz_previous_state = 999;
    s_planning_viz_last_log_time = -1.0;
    ROS2Bridge_ResetLocalizationPose();
    ROS2Bridge_ResetLidarVisualizationSample();
    ROS2Bridge_ResetPlanningVisualizationSample();
}

static void
ResetLocalizationVizProcessState(void)
{
    s_localization_viz_restart_required.store(0);
    s_localization_viz_session_advanced.store(0);
    s_localization_viz_max_sim_time = -1.0;
    ResetLocalizationVizRunState();
}

static void
RequireLocalizationSessionRestart(void)
{
    s_localization_viz_restart_required.store(1);
    s_localization_viz.enabled = LocalizationVizEnabled() ? 1.0 : 0.0;
    s_localization_viz.pose_valid = 0.0;
    s_localization_viz.error_valid = 0.0;
    s_localization_viz.state = LocVizState_RestartRequired;
    s_localization_viz.pose_age_sec = 0.0;
    s_localization_viz.live_gap_m = 0.0;
    s_localization_viz_cloud.count = 0.0;
    s_planning_viz.valid = 0.0;
    s_planning_viz.point_count = 0.0;
    s_planning_viz.state = PlanningVizEnabled()
        ? PlanVizState_Init : PlanVizState_Disabled;
    ROS2Bridge_ResetLocalizationPose();
    ROS2Bridge_ResetPlanningVisualizationSample();
}

static int
ObserveLocalizationVizSession(double timestamp_sec)
{
    if (!std::isfinite(timestamp_sec)) {
        RequireLocalizationSessionRestart();
        return 0;
    }

    if (s_localization_viz_restart_required.load() != 0) {
        return 0;
    }

    if (s_localization_viz_max_sim_time >= 0.0 &&
        timestamp_sec + 0.05 < s_localization_viz_max_sim_time) {
        Log("Localization session rejected: simulation time rolled back from %.3f to %.3f s; restart the desktop session\n",
            s_localization_viz_max_sim_time, timestamp_sec);
        RequireLocalizationSessionRestart();
        return 0;
    }

    if (timestamp_sec > s_localization_viz_max_sim_time) {
        s_localization_viz_max_sim_time = timestamp_sec;
    }
    if (timestamp_sec >= 0.05) {
        s_localization_viz_session_advanced.store(1);
    }
    return 1;
}

static void
RecordLocalizationVizGroundTruth(
    double stamp_sec, const double position[3], double yaw_rad)
{
    if (s_localization_viz_gt_count > 0) {
        const int newest_index =
            (s_localization_viz_gt_head + kLocalizationVizGroundTruthCapacity - 1) %
            kLocalizationVizGroundTruthCapacity;
        if (stamp_sec + 1e-9 < s_localization_viz_gt[newest_index].stamp_sec) {
            s_localization_viz_gt_head = 0;
            s_localization_viz_gt_count = 0;
            s_localization_viz_error_sequence = 0;
        }
    }

    tLocalizationVizGroundTruth &sample =
        s_localization_viz_gt[s_localization_viz_gt_head];
    sample.stamp_sec = stamp_sec;
    sample.position[0] = position[0];
    sample.position[1] = position[1];
    sample.position[2] = position[2];
    sample.yaw_rad = yaw_rad;
    s_localization_viz_gt_head =
        (s_localization_viz_gt_head + 1) % kLocalizationVizGroundTruthCapacity;
    if (s_localization_viz_gt_count < kLocalizationVizGroundTruthCapacity) {
        ++s_localization_viz_gt_count;
    }
}

static int
FindNearestLocalizationVizGroundTruth(
    double stamp_sec, tLocalizationVizGroundTruth *result)
{
    if (result == NULL || s_localization_viz_gt_count <= 0) {
        return 0;
    }

    double best_delta = 1e30;
    int best_index = -1;
    for (int offset = 0; offset < s_localization_viz_gt_count; ++offset) {
        const int index =
            (s_localization_viz_gt_head + kLocalizationVizGroundTruthCapacity - 1 - offset) %
            kLocalizationVizGroundTruthCapacity;
        const double delta = fabs(s_localization_viz_gt[index].stamp_sec - stamp_sec);
        if (delta < best_delta) {
            best_delta = delta;
            best_index = index;
        }
        if (s_localization_viz_gt[index].stamp_sec < stamp_sec && delta > best_delta) {
            break;
        }
    }

    if (best_index < 0 || best_delta > LocalizationVizGroundTruthMatchSec()) {
        return 0;
    }
    *result = s_localization_viz_gt[best_index];
    return 1;
}

static int
LidarPointInsideEgoBody(double x, double y, double z)
{
    const tEgoCropBounds &bounds = EgoCropBounds();
    return x >= bounds.min[0] && x <= bounds.max[0]
        && y >= bounds.min[1] && y <= bounds.max[1]
        && z >= bounds.min[2] && z <= bounds.max[2];
}

static int
ValidLidarScanTime(double scan_time)
{
    return scan_time > 0.0 && fabs(scan_time - SimCore.Time) <= kLidarStampMaxDeltaSec;
}

static double
LidarStampOffsetSec(void)
{
    static int initialized = 0;
    static double offset_sec = 0.0;
    if (!initialized) {
        const char *value = getenv("CM_LIDAR_STAMP_OFFSET_SEC");
        if (value != NULL && value[0] != '\0') {
            offset_sec = ClampValue(atof(value), -kLidarStampMaxDeltaSec, kLidarStampMaxDeltaSec);
        }
        initialized = 1;
    }
    return offset_sec;
}

static double
LidarMinRangeM(void)
{
    static int initialized = 0;
    static double min_range_m = kDefaultLidarMinRangeM;
    if (!initialized) {
        const char *value = getenv("CM_LIDAR_MIN_RANGE_M");
        if (value != NULL && value[0] != '\0') {
            min_range_m = ClampValue(
                atof(value), kConfigurableLidarMinRangeLowerBoundM, 10.0);
        }
        initialized = 1;
    }
    return min_range_m;
}

static double
LidarMaxRangeM(void)
{
    static int initialized = 0;
    static double max_range_m = kDefaultLidarMaxRangeM;
    if (!initialized) {
        const char *value = getenv("CM_LIDAR_MAX_RANGE_M");
        if (value != NULL && value[0] != '\0') {
            max_range_m = ClampValue(atof(value), LidarMinRangeM(), 250.0);
        }
        initialized = 1;
    }
    return max_range_m;
}

static const double *
LidarPosBase(void)
{
    static int initialized = 0;
    static double position[3] = {
        kDefaultLidarPosBase[0],
        kDefaultLidarPosBase[1],
        kDefaultLidarPosBase[2],
    };
    if (!initialized) {
        ParseEnvironmentVector3("CM_LIDAR_POS_BASE_M", position);
        initialized = 1;
    }
    return position;
}

static const double *
LidarRotBaseRPY(void)
{
    static int initialized = 0;
    static double rpy[3] = {
        kDefaultLidarRotBaseRPY[0],
        kDefaultLidarRotBaseRPY[1],
        kDefaultLidarRotBaseRPY[2],
    };
    if (!initialized) {
        double rpy_deg[3];
        if (ParseEnvironmentVector3("CM_LIDAR_RPY_BASE_DEG", rpy_deg)) {
            for (int axis = 0; axis < 3; ++axis) {
                rpy[axis] = rpy_deg[axis] * 3.14159265358979323846 / 180.0;
            }
        } else {
            const char *value = getenv("CM_LIDAR_YAW_DEG");
            if (value != NULL && value[0] != '\0') {
                rpy[2] = atof(value) * 3.14159265358979323846 / 180.0;
            }
        }
        initialized = 1;
    }
    return rpy;
}

static localization_viz::Mat3
RotationFromRpy(double roll, double pitch, double yaw)
{
    const double cr = cos(roll);
    const double sr = sin(roll);
    const double cp = cos(pitch);
    const double sp = sin(pitch);
    const double cy = cos(yaw);
    const double sy = sin(yaw);
    return {{{
        cy * cp,
        cy * sp * sr - sy * cr,
        cy * sp * cr + sy * sr,
    }, {
        sy * cp,
        sy * sp * sr + cy * cr,
        sy * sp * cr - cy * sr,
    }, {
        -sp,
        cp * sr,
        cp * cr,
    }}};
}

static int
HoldVehicleUntilLocalizationInitialized(void)
{
    static int initialized = 0;
    static int enabled = 0;
    if (!initialized) {
        const char *value = getenv("CM_HOLD_VEHICLE_UNTIL_LOCALIZATION_INITIALIZED");
        enabled = value != NULL && value[0] != '\0' && atoi(value) != 0;
        initialized = 1;
    }
    return enabled;
}

static double
LocalizationHoldMaxSec(void)
{
    static int initialized = 0;
    static double max_sec = 25.0;
    if (!initialized) {
        const char *value = getenv("CM_LOCALIZATION_HOLD_MAX_SEC");
        if (value != NULL && value[0] != '\0') {
            max_sec = ClampValue(atof(value), 0.0, 120.0);
        }
        initialized = 1;
    }
    return max_sec;
}

static double
IpgDriverSpeedLimitMps(void)
{
    static int initialized = 0;
    static double limit_mps = kDefaultIpgDriverSpeedLimitMps;
    if (!initialized) {
        const char *value = getenv("CM_IPGDRIVER_SPEED_LIMIT_MPS");
        if (value != NULL && value[0] != '\0') {
            limit_mps = ClampValue(atof(value), 0.0, 80.0);
        }
        initialized = 1;
    }
    return limit_mps;
}

static int
LocalizationStartupHoldActive(void)
{
    if (!HoldVehicleUntilLocalizationInitialized()) {
        return 0;
    }
    if (ROS2Bridge_IsLocalizationInitialized()) {
        return 0;
    }
    return SimCore.Time <= LocalizationHoldMaxSec();
}

static double
LidarPublishTime(double scan_time)
{
    if (!ValidLidarScanTime(scan_time)) {
        return SimCore.Time;
    }
    const double candidate = scan_time + LidarStampOffsetSec();
    if (candidate > 0.0 && fabs(candidate - SimCore.Time) <= kLidarStampMaxDeltaSec) {
        return candidate;
    }
    return scan_time;
}

static void
ResetControlState(void)
{
    memset(&s_control_snapshot, 0, sizeof(s_control_snapshot));
    s_control_snapshot.gear_command = kGearNeutral;
    s_control_request_sequence = 0;
    s_consumed_auto_request_sequence = 0;
    s_actual_control_mode = kControlModeManual;
    s_race_fault_stop = 0;
    s_race_timeout_logged = 0;
    s_last_race_vehicle_operation_state = -1;
    s_race_adapter_armed = 0;
    s_race_vehicle_handover_ready = 0;
    s_race_vehicle_ready_since_sec = -1.0;
    s_race_vehicle_operation_lost_since_sec = -1.0;
    s_race_drive_ready_since_sec = -1.0;
    s_race_clutch_launch_complete = 0;
    s_race_forward_gear = RaceInitialForwardGear();
    s_race_shift_target_gear = s_race_forward_gear;
    s_race_shift_phase = 0;
    s_race_last_shift_sec = -1.0;
    memset(&s_race_viz, 0, sizeof(s_race_viz));
    s_race_viz.enabled = RaceModeEnabled() ? 1.0 : 0.0;
    ROS2Bridge_ResetControlState();
    s_clutch_position = 1.0;
    s_debug_log_counter = 0;
    s_last_progress_log_time = -1.0;
    s_collection_stop_requested = 0;
    s_localization_hold_active_prev = -1;
}

static void
ResetRoadEval(void)
{
    if (s_road_eval != NULL) {
        RoadDeleteRoadEval(s_road_eval);
        s_road_eval = NULL;
    }
}

static void
ResetLidarState(void)
{
    s_last_lidar_scan_number = -1;
    s_last_lidar_scan_time = -1.0;
    s_last_lidar_scan_sim_time = -1.0;
    s_lidar_scan_observation_count = 0;
    s_lidar_scan_gap_count = 0;
    s_last_lidar_status_log_time = -1.0;
    s_lidar_points_base.clear();
    s_rc_lidar = NULL;
    s_rc_imu = NULL;
    s_rc_lidar_id = -1;
    s_rc_lidar_trigger_head = 0;
    s_rc_lidar_trigger_count = 0;
    s_rc_lidar_next_sector = 0;
    s_rc_lidar_trigger_events = 0;
    s_rc_lidar_expected_sector = 0;
    s_rc_lidar_last_job_started = -1.0;
    s_rc_lidar_revolution_points.clear();
}

static int
LoadLidarBeamsFromPath(const char *path)
{
    std::ifstream input(path);
    if (!input.is_open()) {
        return 0;
    }

    std::vector<tLidarBeamDirection> beams;
    std::string line;
    int in_beams = 0;
    int loaded = 0;
    int horizontal_count = 0;
    int channel_count = 0;
    while (std::getline(input, line)) {
        if (!in_beams && line.find("Beams.N") == 0) {
            const size_t equals = line.find('=');
            if (equals != std::string::npos) {
                std::istringstream stream(line.substr(equals + 1));
                stream >> horizontal_count >> channel_count;
            }
            continue;
        }
        if (line.find("Beams:") == 0) {
            in_beams = 1;
            continue;
        }
        if (!in_beams) {
            continue;
        }

        std::istringstream stream(line);
        int beam_id;
        double origin_x, origin_y, origin_z, azimuth_deg, elevation_deg;
        if (!(stream >> beam_id >> origin_x >> origin_y >> origin_z >> azimuth_deg >> elevation_deg)) {
            continue;
        }
        if (beam_id < 0) {
            continue;
        }
        if (static_cast<size_t>(beam_id) >= beams.size()) {
            beams.resize(static_cast<size_t>(beam_id) + 1, {0.0, 0.0, 0});
        }
        beams[beam_id].azimuth_rad = azimuth_deg * deg2rad;
        beams[beam_id].elevation_rad = elevation_deg * deg2rad;
        beams[beam_id].valid = 1;
        ++loaded;
    }

    if (loaded <= 0) {
        return 0;
    }
    s_lidar_beams.swap(beams);
    s_lidar_beams_horizontal_count = horizontal_count;
    s_lidar_beams_channel_count = channel_count;
    s_lidar_beams_loaded = 1;
    Log("LidarRSI beams loaded: path=%s count=%d horizontal=%d channels=%d\n",
        path, loaded, s_lidar_beams_horizontal_count, s_lidar_beams_channel_count);
    return 1;
}

static int
EnsureLidarBeamsLoaded(void)
{
    if (s_lidar_beams_loaded) {
        return 1;
    }

    const char *configured_path = getenv("CM_LIDAR_BEAM_PROFILE_PATH");
    if (configured_path != NULL && configured_path[0] != '\0') {
        if (LoadLidarBeamsFromPath(configured_path)) {
            return 1;
        }
        Log("LidarRSI configured beams load failed: path=%s\n", configured_path);
        return 0;
    }

    const char *paths[] = {
        "SimProject_TianmenRace/Data/Sensor/LidarRSI_Pandar40",
        "Data/Sensor/LidarRSI_Pandar40",
        NULL,
    };
    for (int i = 0; paths[i] != NULL; ++i) {
        if (LoadLidarBeamsFromPath(paths[i])) {
            return 1;
        }
    }

    Log("LidarRSI beams load failed: expected Data/Sensor/LidarRSI_Pandar40 or CM_LIDAR_BEAM_PROFILE_PATH\n");
    return 0;
}

static void
Fr1APointToMap(const double point_fr1a[3], double point_map[3])
{
    point_map[0] = Vehicle.Fr1A.t_0[0]
        + Vehicle.Fr1A.Tr2Fr0[0][0] * point_fr1a[0]
        + Vehicle.Fr1A.Tr2Fr0[0][1] * point_fr1a[1]
        + Vehicle.Fr1A.Tr2Fr0[0][2] * point_fr1a[2];
    point_map[1] = Vehicle.Fr1A.t_0[1]
        + Vehicle.Fr1A.Tr2Fr0[1][0] * point_fr1a[0]
        + Vehicle.Fr1A.Tr2Fr0[1][1] * point_fr1a[1]
        + Vehicle.Fr1A.Tr2Fr0[1][2] * point_fr1a[2];
    point_map[2] = Vehicle.Fr1A.t_0[2]
        + Vehicle.Fr1A.Tr2Fr0[2][0] * point_fr1a[0]
        + Vehicle.Fr1A.Tr2Fr0[2][1] * point_fr1a[1]
        + Vehicle.Fr1A.Tr2Fr0[2][2] * point_fr1a[2];
}

static void
CurrentBasePose(double base_pos_map[3], double base_rpy[3])
{
    Fr1APointToMap(Fr1AToBasePos(), base_pos_map);
    base_rpy[0] = Vehicle.Roll;
    base_rpy[1] = Vehicle.Pitch;
    base_rpy[2] = Vehicle.Yaw;
}

static void
CurrentBaseVelocityBody(double base_velocity_body[2])
{
    const double *fr1a_to_base = Fr1AToBasePos();
    const double poi_from_base_x =
        Vehicle.Cfg.PoI_Pos_1[0] - fr1a_to_base[0];
    const double poi_from_base_y =
        Vehicle.Cfg.PoI_Pos_1[1] - fr1a_to_base[1];

    base_velocity_body[0] =
        Vehicle.PoI_Vel_1[0] + Vehicle.YawRate * poi_from_base_y;
    base_velocity_body[1] =
        Vehicle.PoI_Vel_1[1] - Vehicle.YawRate * poi_from_base_x;
}

static const char *
LocalizationVizStateName(int state)
{
    switch (state) {
        case LocVizState_Disabled: return "DISABLED";
        case LocVizState_Init: return "INIT";
        case LocVizState_Online: return "ONLINE";
        case LocVizState_Stale: return "STALE";
        case LocVizState_InvalidFrame: return "INVALID_FRAME";
        case LocVizState_InvalidData: return "INVALID_DATA";
        case LocVizState_FutureStamp: return "FUTURE_STAMP";
        case LocVizState_RestartRequired: return "RESTART_REQUIRED";
        default: return "UNKNOWN";
    }
}

static void
UpdateLocalizationVisualization(double timestamp_sec)
{
    const int session_valid = ObserveLocalizationVizSession(timestamp_sec);
    double truth_base_position[3];
    double truth_base_rpy[3];
    CurrentBasePose(truth_base_position, truth_base_rpy);

    s_localization_viz.enabled = LocalizationVizEnabled() ? 1.0 : 0.0;
    if (!session_valid) {
        s_localization_viz.pose_valid = 0.0;
        s_localization_viz.error_valid = 0.0;
        s_localization_viz.state = LocVizState_RestartRequired;
        return;
    }
    if (!LocalizationVizEnabled()) {
        s_localization_viz.pose_valid = 0.0;
        s_localization_viz.error_valid = 0.0;
        s_localization_viz.state = LocVizState_Disabled;
        return;
    }

    RecordLocalizationVizGroundTruth(
        timestamp_sec, truth_base_position, truth_base_rpy[2]);

    tROS2LocalizationPose pose{};
    if (!ROS2Bridge_GetLatestLocalizationPose(&pose)) {
        s_localization_viz.pose_valid = 0.0;
        s_localization_viz.error_valid = 0.0;
        s_localization_viz.state = LocVizState_Init;
    } else if (pose.status == ROS2_LOCALIZATION_POSE_INVALID_FRAME) {
        s_localization_viz.pose_valid = 0.0;
        s_localization_viz.error_valid = 0.0;
        s_localization_viz.state = LocVizState_InvalidFrame;
    } else if (pose.status != ROS2_LOCALIZATION_POSE_VALID) {
        s_localization_viz.pose_valid = 0.0;
        s_localization_viz.error_valid = 0.0;
        s_localization_viz.state = LocVizState_InvalidData;
    } else if (!ROS2Bridge_IsLocalizationInitialized()) {
        s_localization_viz.pose_valid = 0.0;
        s_localization_viz.error_valid = 0.0;
        s_localization_viz.state = LocVizState_Init;
    } else {
        const double raw_age_sec = timestamp_sec - pose.stamp_sec;
        if (!std::isfinite(raw_age_sec) || raw_age_sec < -0.05) {
            s_localization_viz.pose_valid = 0.0;
            s_localization_viz.error_valid = 0.0;
            s_localization_viz.state = LocVizState_FutureStamp;
        } else {
            const localization_viz::Vec3 truth_model_position{
                Vehicle.Fr1A.t_0[0], Vehicle.Fr1A.t_0[1], Vehicle.Fr1A.t_0[2]};
            localization_viz::Mat3 truth_model_rotation{};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    truth_model_rotation.v[row][column] =
                        Vehicle.Fr1A.Tr2Fr0[row][column];
                }
            }
            const localization_viz::Vec3 estimated_base_position{
                pose.position[0], pose.position[1], pose.position[2]};
            const localization_viz::Quaternion estimated_base_orientation{
                pose.orientation_xyzw[0], pose.orientation_xyzw[1],
                pose.orientation_xyzw[2], pose.orientation_xyzw[3]};
            const double *fr1a_to_base = Fr1AToBasePos();
            const localization_viz::Vec3 model_to_base{
                fr1a_to_base[0], fr1a_to_base[1], fr1a_to_base[2]};
            localization_viz::RelativePose relative_pose{};
            if (!localization_viz::ComputeRelativeModelPose(
                    truth_model_position, truth_model_rotation,
                    estimated_base_position, estimated_base_orientation,
                    model_to_base, &relative_pose)) {
                s_localization_viz.pose_valid = 0.0;
                s_localization_viz.error_valid = 0.0;
                s_localization_viz.state = LocVizState_InvalidData;
            } else {
                s_localization_viz.pose_valid = 1.0;
                s_localization_viz.state = raw_age_sec > LocalizationVizStaleSec()
                    ? LocVizState_Stale : LocVizState_Online;
                s_localization_viz.pose_age_sec = raw_age_sec > 0.0 ? raw_age_sec : 0.0;
                s_localization_viz.relative_position[0] = relative_pose.model_position.x;
                s_localization_viz.relative_position[1] = relative_pose.model_position.y;
                s_localization_viz.relative_position[2] = relative_pose.model_position.z;
                s_localization_viz.relative_rpy[0] = relative_pose.model_rpy.roll;
                s_localization_viz.relative_rpy[1] = relative_pose.model_rpy.pitch;
                s_localization_viz.relative_rpy[2] = relative_pose.model_rpy.yaw;
                s_localization_viz.estimated_base_relative[0] =
                    relative_pose.estimated_base_position.x;
                s_localization_viz.estimated_base_relative[1] =
                    relative_pose.estimated_base_position.y;
                s_localization_viz.estimated_base_relative[2] =
                    relative_pose.estimated_base_position.z;
                const double live_dx = pose.position[0] - truth_base_position[0];
                const double live_dy = pose.position[1] - truth_base_position[1];
                s_localization_viz.live_gap_m = sqrt(live_dx * live_dx + live_dy * live_dy);
                s_localization_viz.sequence = static_cast<double>(pose.sequence);

                if (pose.sequence != s_localization_viz_error_sequence) {
                    tLocalizationVizGroundTruth matched_gt{};
                    s_localization_viz.error_valid = 0.0;
                    if (FindNearestLocalizationVizGroundTruth(pose.stamp_sec, &matched_gt)) {
                        const double dx = pose.position[0] - matched_gt.position[0];
                        const double dy = pose.position[1] - matched_gt.position[1];
                        const localization_viz::Quaternion q{
                            pose.orientation_xyzw[0], pose.orientation_xyzw[1],
                            pose.orientation_xyzw[2], pose.orientation_xyzw[3]};
                        const double estimated_yaw = localization_viz::YawFromQuaternion(q);
                        s_localization_viz.xy_error_m = sqrt(dx * dx + dy * dy);
                        s_localization_viz.yaw_error_deg = fabs(
                            localization_viz::NormalizeAngle(
                                estimated_yaw - matched_gt.yaw_rad) / deg2rad);
                        s_localization_viz.match_dt_sec =
                            pose.stamp_sec - matched_gt.stamp_sec;
                        s_localization_viz.error_valid = 1.0;
                        s_localization_viz_error_sequence = pose.sequence;
                    }
                }
            }
        }
    }

    const int state = static_cast<int>(s_localization_viz.state);
    if (state != s_localization_viz_previous_state ||
        timestamp_sec - s_localization_viz_last_log_time >= 5.0) {
        Log("Localization viz: state=%s pose_valid=%d error_valid=%d age=%.3f xy_error=%.3f yaw_error_deg=%.3f live_gap=%.3f match_dt_ms=%.3f sequence=%.0f renderer=IPGMovie-only cloud=published_PointCloud2_sample sample_points=%.0f source_points=%.0f\n",
            LocalizationVizStateName(state),
            s_localization_viz.pose_valid > 0.5 ? 1 : 0,
            s_localization_viz.error_valid > 0.5 ? 1 : 0,
            s_localization_viz.pose_age_sec,
            s_localization_viz.xy_error_m,
            s_localization_viz.yaw_error_deg,
            s_localization_viz.live_gap_m,
            s_localization_viz.match_dt_sec * 1000.0,
            s_localization_viz.sequence,
            s_localization_viz_cloud.count,
            s_localization_viz_cloud.source_count);
        s_localization_viz_previous_state = state;
        s_localization_viz_last_log_time = timestamp_sec;
    }
}

static const char *
PlanningVizStateName(int state)
{
    switch (state) {
        case PlanVizState_Disabled: return "DISABLED";
        case PlanVizState_Init: return "INIT";
        case PlanVizState_Online: return "ONLINE";
        case PlanVizState_Stale: return "STALE";
        case PlanVizState_InvalidFrame: return "INVALID_FRAME";
        case PlanVizState_InvalidData: return "INVALID_DATA";
        case PlanVizState_FutureStamp: return "FUTURE_STAMP";
        case PlanVizState_OutOfOrder: return "OUT_OF_ORDER";
        default: return "UNKNOWN";
    }
}

static void
UpdatePlanningVisualization(double timestamp_sec)
{
    s_planning_viz.enabled = PlanningVizEnabled() ? 1.0 : 0.0;
    s_planning_viz.valid = 0.0;
    s_planning_viz.point_count = 0.0;
    if (!PlanningVizEnabled()) {
        s_planning_viz.state = PlanVizState_Disabled;
        return;
    }

    tROS2PlanningVisualizationSample sample{};
    if (!ROS2Bridge_GetLatestPlanningVisualizationSample(&sample)) {
        s_planning_viz.state = PlanVizState_Init;
        return;
    }

    s_planning_viz.sequence = static_cast<double>(sample.sequence);
    s_planning_viz.source_point_count = static_cast<double>(sample.source_point_count);
    s_planning_viz.min_speed_mps = sample.min_speed_mps;
    s_planning_viz.max_speed_mps = sample.max_speed_mps;
    s_planning_viz.route_state = static_cast<double>(sample.route_state);

    if (sample.status == ROS2_PLANNING_TRAJECTORY_INVALID_FRAME) {
        s_planning_viz.state = PlanVizState_InvalidFrame;
    } else if (sample.status == ROS2_PLANNING_TRAJECTORY_INVALID_DATA) {
        s_planning_viz.state = PlanVizState_InvalidData;
    } else if (sample.status == ROS2_PLANNING_TRAJECTORY_OUT_OF_ORDER) {
        s_planning_viz.state = PlanVizState_OutOfOrder;
    } else if (sample.status != ROS2_PLANNING_TRAJECTORY_VALID) {
        s_planning_viz.state = PlanVizState_Init;
    } else {
        const double age_sec = timestamp_sec - sample.stamp_sec;
        s_planning_viz.age_sec = std::max(0.0, age_sec);
        if (!std::isfinite(age_sec) || age_sec < -0.05) {
            s_planning_viz.state = PlanVizState_FutureStamp;
        } else {
            localization_viz::Vec3 truth_model_position{
                Vehicle.Fr1A.t_0[0], Vehicle.Fr1A.t_0[1], Vehicle.Fr1A.t_0[2]};
            localization_viz::Mat3 truth_model_rotation{};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    truth_model_rotation.v[row][column] =
                        Vehicle.Fr1A.Tr2Fr0[row][column];
                }
            }
            const int count = std::min(
                sample.point_count, static_cast<int>(ROS2_PLANNING_VIZ_MAX_POINTS));
            bool valid = count >= 2;
            for (int index = 0; index < count && valid; ++index) {
                const localization_viz::Vec3 point_map{
                    sample.xyz_map[index][0],
                    sample.xyz_map[index][1],
                    sample.xyz_map[index][2]};
                const localization_viz::Vec3 delta{
                    point_map.x - truth_model_position.x,
                    point_map.y - truth_model_position.y,
                    point_map.z - truth_model_position.z};
                const localization_viz::Vec3 point_model =
                    localization_viz::RotateTranspose(truth_model_rotation, delta);
                valid = localization_viz::IsFinite(point_model);
                s_planning_viz.xyz_model[index][0] = point_model.x;
                s_planning_viz.xyz_model[index][1] = point_model.y;
                s_planning_viz.xyz_model[index][2] = point_model.z;
            }
            if (!valid) {
                s_planning_viz.state = PlanVizState_InvalidData;
            } else {
                s_planning_viz.valid = 1.0;
                s_planning_viz.point_count = static_cast<double>(count);
                s_planning_viz.state = age_sec > 0.35
                    ? PlanVizState_Stale : PlanVizState_Online;
            }
        }
    }

    const int state = static_cast<int>(s_planning_viz.state);
    if (state != s_planning_viz_previous_state ||
        timestamp_sec - s_planning_viz_last_log_time >= 5.0) {
        Log("Planning viz: state=%s valid=%d age=%.3f points=%.0f/%.0f speed=[%.2f,%.2f] route_state=%.0f sequence=%.0f renderer=IPGMovie-only\n",
            PlanningVizStateName(state),
            s_planning_viz.valid > 0.5 ? 1 : 0,
            s_planning_viz.age_sec,
            s_planning_viz.point_count,
            s_planning_viz.source_point_count,
            s_planning_viz.min_speed_mps,
            s_planning_viz.max_speed_mps,
            s_planning_viz.route_state,
            s_planning_viz.sequence);
        s_planning_viz_previous_state = state;
        s_planning_viz_last_log_time = timestamp_sec;
    }
}

static uint8_t
NormalizeLidarIntensity(double intensity)
{
    if (intensity != intensity || intensity <= 0.0) {
        return 0U;
    }
    if (intensity >= 255.0) {
        return 255U;
    }
    return static_cast<uint8_t>(floor(intensity + 0.5));
}

static uint8_t
LidarReturnTypeFromEchoID(int /* echo_id */)
{
    /* The live C32 canonical adapter publishes return mode 1 (single
       strongest). CarMaker EchoID remains useful for diagnostics, but it is
       not a vendor return-mode enum and must not change the canonical field.
       Every CarMaker echo is still forwarded. */
    return 1U;
}

static uint16_t
LidarChannelFromBeamID(int beam_id)
{
    if (beam_id < 0) {
        return 0U;
    }
    if (s_lidar_beams_horizontal_count > 0) {
        /* UserDefined LidarRSI beams are enumerated as horizontal rays grouped
           by vertical channel, so BeamID / horizontal_count recovers channel. */
        const int channel = beam_id / s_lidar_beams_horizontal_count;
        if (channel < 0) {
            return 0U;
        }
        if (channel >= 65535) {
            return 65535U;
        }
        return static_cast<uint16_t>(channel);
    }
    return static_cast<uint16_t>(beam_id % 65536);
}

static double
RCLidarSectorYawRad(int sector)
{
    return -36.0 * static_cast<double>(sector) * deg2rad;
}

static int
PopRCLidarTrigger(double scan_time, tRCLidarTriggerRecord *record)
{
    while (s_rc_lidar_trigger_count > 0) {
        const tRCLidarTriggerRecord &candidate =
            s_rc_lidar_triggers[s_rc_lidar_trigger_head];
        if (candidate.scan_time + 1e-9 < scan_time) {
            s_rc_lidar_trigger_head =
                (s_rc_lidar_trigger_head + 1) % kRCLidarTriggerCapacity;
            --s_rc_lidar_trigger_count;
            continue;
        }
        if (fabs(candidate.scan_time - scan_time) > 1e-9) {
            return 0;
        }
        *record = candidate;
        s_rc_lidar_trigger_head =
            (s_rc_lidar_trigger_head + 1) % kRCLidarTriggerCapacity;
        --s_rc_lidar_trigger_count;
        return 1;
    }
    return 0;
}

static void
UpdateRCLidarVisualizationSample(void)
{
    if (!LocalizationVizEnabled()) {
        return;
    }
    tROS2LidarVisualizationSample sample{};
    if (!ROS2Bridge_GetLatestLidarVisualizationSample(&sample)) {
        return;
    }
    s_localization_viz_cloud.count = sample.point_count;
    s_localization_viz_cloud.source_count = sample.source_point_count;
    s_localization_viz_cloud.stamp_sec = sample.stamp_sec;
    s_localization_viz_cloud.sequence = static_cast<double>(sample.sequence);
    for (int i = 0; i < sample.point_count; ++i) {
        s_localization_viz_cloud.xyz_base[i][0] = sample.xyz_base[i][0];
        s_localization_viz_cloud.xyz_base[i][1] = sample.xyz_base[i][1];
        s_localization_viz_cloud.xyz_base[i][2] = sample.xyz_base[i][2];
    }
}

static void
CaptureRCLidarSector(void)
{
    if (s_rc_lidar == NULL || s_rc_lidar->ScanNumber < 0) {
        return;
    }
    if (s_rc_lidar->ScanNumber == s_last_lidar_scan_number &&
        fabs(s_rc_lidar->ScanTime - s_last_lidar_scan_time) < 1e-12) {
        return;
    }
    if (s_rc_lidar_trigger_events == 0 &&
        s_rc_lidar->ScanNumber == 0 && s_rc_lidar->nScanPoints == 0) {
        s_last_lidar_scan_number = 0;
        s_last_lidar_scan_time = s_rc_lidar->ScanTime;
        return;
    }

    tRCLidarTriggerRecord trigger{};
    if (!PopRCLidarTrigger(s_rc_lidar->ScanTime, &trigger)) {
        Log("RC C32 unmatched external scan: scan=%d scan_time=%.9f pending=%d\n",
            s_rc_lidar->ScanNumber,
            s_rc_lidar->ScanTime,
            s_rc_lidar_trigger_count);
        s_last_lidar_scan_number = s_rc_lidar->ScanNumber;
        s_last_lidar_scan_time = s_rc_lidar->ScanTime;
        s_rc_lidar_revolution_points.clear();
        s_rc_lidar_expected_sector = 0;
        return;
    }

    ++s_lidar_scan_observation_count;
    if (s_last_lidar_scan_number >= 0 &&
        s_rc_lidar->ScanNumber != s_last_lidar_scan_number + 1) {
        ++s_lidar_scan_gap_count;
    }
    s_last_lidar_scan_number = s_rc_lidar->ScanNumber;
    s_last_lidar_scan_time = s_rc_lidar->ScanTime;
    s_last_lidar_scan_sim_time = SimCore.Time;

    if (trigger.sector == 0) {
        s_rc_lidar_revolution_points.clear();
        s_rc_lidar_expected_sector = 0;
    }
    if (trigger.sector != s_rc_lidar_expected_sector) {
        Log("RC C32 sector discontinuity: expected=%d actual=%d scan=%d\n",
            s_rc_lidar_expected_sector, trigger.sector, s_rc_lidar->ScanNumber);
        s_rc_lidar_revolution_points.clear();
        s_rc_lidar_expected_sector = 0;
        if (trigger.sector != 0) {
            return;
        }
    }

    if (s_rc_lidar->nScanPoints > 0) {
        s_rc_lidar_revolution_points.reserve(
            s_rc_lidar_revolution_points.size() +
            static_cast<size_t>(s_rc_lidar->nScanPoints));
    }
    const double *lidar_pos_base = LidarPosBase();
    const double *lidar_rpy = LidarRotBaseRPY();
    const localization_viz::Mat3 lidar_rotation = RotationFromRpy(
        lidar_rpy[0], lidar_rpy[1], lidar_rpy[2]);
    const double cos_sector = cos(trigger.yaw_rad);
    const double sin_sector = sin(trigger.yaw_rad);
    for (int i = 0; i < s_rc_lidar->nScanPoints; ++i) {
        const tScanPoint *scan_point = &s_rc_lidar->ScanPoint[i];
        if (scan_point->BeamID < 0 ||
            static_cast<size_t>(scan_point->BeamID) >= s_lidar_beams.size() ||
            !s_lidar_beams[scan_point->BeamID].valid) {
            continue;
        }
        const double range_m = 0.5 * scan_point->LengthOF;
        if (range_m < LidarMinRangeM() || range_m > LidarMaxRangeM()) {
            continue;
        }
        const tLidarBeamDirection &beam = s_lidar_beams[scan_point->BeamID];
        const double azimuth = beam.azimuth_rad + trigger.yaw_rad;
        const double cos_el = cos(beam.elevation_rad);
        const double origin_x =
            cos_sector * scan_point->Origin[0] - sin_sector * scan_point->Origin[1];
        const double origin_y =
            sin_sector * scan_point->Origin[0] + cos_sector * scan_point->Origin[1];
        const double hit_sensor[3] = {
            origin_x + cos_el * cos(azimuth) * range_m,
            origin_y + cos_el * sin(azimuth) * range_m,
            scan_point->Origin[2] + sin(beam.elevation_rad) * range_m,
        };
        const double base_x = lidar_rotation.v[0][0] * hit_sensor[0]
            + lidar_rotation.v[0][1] * hit_sensor[1]
            + lidar_rotation.v[0][2] * hit_sensor[2]
            + lidar_pos_base[0];
        const double base_y = lidar_rotation.v[1][0] * hit_sensor[0]
            + lidar_rotation.v[1][1] * hit_sensor[1]
            + lidar_rotation.v[1][2] * hit_sensor[2]
            + lidar_pos_base[1];
        const double base_z = lidar_rotation.v[2][0] * hit_sensor[0]
            + lidar_rotation.v[2][1] * hit_sensor[1]
            + lidar_rotation.v[2][2] * hit_sensor[2]
            + lidar_pos_base[2];
        if (LidarPointInsideEgoBody(base_x, base_y, base_z)) {
            continue;
        }
        tLidarPoint point;
        point.x = static_cast<float>(hit_sensor[0]);
        point.y = static_cast<float>(hit_sensor[1]);
        point.z = static_cast<float>(hit_sensor[2]);
        point.intensity = NormalizeLidarIntensity(scan_point->Intensity);
        point.return_type = LidarReturnTypeFromEchoID(scan_point->EchoID);
        point.channel = LidarChannelFromBeamID(scan_point->BeamID);
        s_rc_lidar_revolution_points.push_back(point);
    }

    if (trigger.sector + 1 < kRCLidarSectorCount) {
        s_rc_lidar_expected_sector = trigger.sector + 1;
        return;
    }

    const double publish_time = LidarPublishTime(trigger.scan_time);
    ROS2Bridge_PublishLidarPointCloud(
        s_rc_lidar_revolution_points.empty()
            ? NULL
            : s_rc_lidar_revolution_points.data(),
        static_cast<int>(s_rc_lidar_revolution_points.size()),
        publish_time,
        Vehicle.sRoad,
        lidar_pos_base,
        lidar_rpy);
    UpdateRCLidarVisualizationSample();
    if (SimCore.Time - s_last_lidar_status_log_time >= 5.0) {
        s_last_lidar_status_log_time = SimCore.Time;
        Log("RC C32 sweep stamp=%.3f sectors=10 points=%d observations=%llu gaps=%llu "
            "frame=lidar_top fields=XYZIRC scan_direction=clockwise\n",
            publish_time,
            static_cast<int>(s_rc_lidar_revolution_points.size()),
            s_lidar_scan_observation_count,
            s_lidar_scan_gap_count);
    }
    s_rc_lidar_revolution_points.clear();
    s_rc_lidar_expected_sector = 0;
}

static void
TriggerRCLidarSector(void)
{
    if (s_rc_lidar == NULL || s_rc_lidar_id < 0) {
        return;
    }
    const double due_time =
        kRCLidarSectorPeriodSec * static_cast<double>(s_rc_lidar_trigger_events);
    if (SimCore.Time + 1e-9 < due_time) {
        return;
    }

    const double yaw_rad = RCLidarSectorYawRad(s_rc_lidar_next_sector);
    s_rc_lidar->rot_zyx_ext[0] = 0.0;
    s_rc_lidar->rot_zyx_ext[1] = 0.0;
    s_rc_lidar->rot_zyx_ext[2] = yaw_rad;
    double job_started = s_rc_lidar_last_job_started;
    (void)LidarRSI_TriggerCalc(s_rc_lidar_id, 0, 5, &job_started);
    if (job_started <= s_rc_lidar_last_job_started + 1e-12) {
        return;
    }
    if (s_rc_lidar_trigger_count >= kRCLidarTriggerCapacity) {
        Log("RC C32 trigger FIFO overflow at sim_time=%.6f\n", SimCore.Time);
        s_rc_lidar_trigger_head = 0;
        s_rc_lidar_trigger_count = 0;
        s_rc_lidar_revolution_points.clear();
        s_rc_lidar_expected_sector = 0;
    }
    const int tail =
        (s_rc_lidar_trigger_head + s_rc_lidar_trigger_count) %
        kRCLidarTriggerCapacity;
    s_rc_lidar_triggers[tail] = {
        job_started, s_rc_lidar_next_sector, yaw_rad};
    ++s_rc_lidar_trigger_count;
    s_rc_lidar_last_job_started = job_started;
    s_rc_lidar_next_sector =
        (s_rc_lidar_next_sector + 1) % kRCLidarSectorCount;
    ++s_rc_lidar_trigger_events;
}

static void
PublishRCSensorsFromVehicle(double timestamp_sec)
{
    double base_pos[3];
    double base_rpy[3];
    CurrentBasePose(base_pos, base_rpy);
    if (s_rc_imu != NULL) {
        ROS2Bridge_PublishRCImuData(
            base_rpy[0], base_rpy[1], base_rpy[2],
            s_rc_imu->Omega_B[0],
            s_rc_imu->Omega_B[1],
            s_rc_imu->Omega_B[2],
            s_rc_imu->Acc_B[0],
            s_rc_imu->Acc_B[1],
            s_rc_imu->Acc_B[2],
            timestamp_sec);
    }
    ROS2Bridge_PublishRCG90Data(
        base_pos[0], base_pos[1], base_pos[2],
        base_rpy[0], base_rpy[1], base_rpy[2],
        timestamp_sec);
}

static void
PublishLidarFromSensor(void)
{
    if (SimCore.State != SCState_Simulate) {
        return;
    }
    if (!EnsureLidarBeamsLoaded()) {
        return;
    }
    if (LidarRSICount <= 0) {
        if (SimCore.Time - s_last_lidar_status_log_time >= 5.0) {
            s_last_lidar_status_log_time = SimCore.Time;
            Log("LidarRSI status: no configured LidarRSI sensor instances\n");
        }
        return;
    }

    tLidarRSI *lidar = LidarRSI_GetByIndex(0);
    if (lidar == NULL) {
        return;
    }
    if (lidar->ScanNumber == s_last_lidar_scan_number) {
        return;
    }
    const int previous_scan_number = s_last_lidar_scan_number;
    const double previous_scan_time = s_last_lidar_scan_time;
    const double previous_scan_sim_time = s_last_lidar_scan_sim_time;
    const int scan_number_delta = previous_scan_number >= 0
        ? lidar->ScanNumber - previous_scan_number
        : 1;
    const double scan_time_delta = previous_scan_time >= 0.0
        ? lidar->ScanTime - previous_scan_time
        : 0.0;
    const double scan_sim_time_delta = previous_scan_sim_time >= 0.0
        ? SimCore.Time - previous_scan_sim_time
        : 0.0;
    ++s_lidar_scan_observation_count;
    if (previous_scan_number >= 0 &&
        (scan_number_delta != 1 || scan_time_delta > 0.150001 ||
         scan_time_delta < -1e-9 || scan_sim_time_delta > 0.150001)) {
        ++s_lidar_scan_gap_count;
        Log("Lidar source discontinuity: observation=%llu gap=%llu previous_scan=%d "
            "scan=%d scan_delta=%d previous_scan_time=%.3f scan_time=%.3f "
            "scan_time_delta=%.3f previous_sim_time=%.3f sim_time=%.3f "
            "sim_time_delta=%.3f raw_points=%d\n",
            s_lidar_scan_observation_count,
            s_lidar_scan_gap_count,
            previous_scan_number,
            lidar->ScanNumber,
            scan_number_delta,
            previous_scan_time,
            lidar->ScanTime,
            scan_time_delta,
            previous_scan_sim_time,
            SimCore.Time,
            scan_sim_time_delta,
            lidar->nScanPoints);
    }
    s_last_lidar_scan_number = lidar->ScanNumber;
    s_last_lidar_scan_time = lidar->ScanTime;
    s_last_lidar_scan_sim_time = SimCore.Time;

    s_lidar_points_base.clear();
    if (lidar->nScanPoints > 0) {
        s_lidar_points_base.reserve(static_cast<size_t>(lidar->nScanPoints));
    }

    int skipped = 0;
    int skipped_invalid_beam = 0;
    int skipped_min_range = 0;
    int skipped_max_range = 0;
    int skipped_ego_body = 0;
    int non_first_echoes = 0;
    int beam_id_min = 2147483647;
    int beam_id_max = -1;
    int azimuth_front = 0;
    int azimuth_back = 0;
    int azimuth_left = 0;
    int azimuth_right = 0;
    int base_front = 0;
    int base_back = 0;
    int base_left = 0;
    int base_right = 0;
    int echo_hist[8] = {0};
    int echo_overflow = 0;
    const int channel_seen_count =
        s_lidar_beams_channel_count > 0 ? s_lidar_beams_channel_count : 64;
    std::vector<int> channel_seen(static_cast<size_t>(channel_seen_count), 0);
    double hit_min_x = 1e30;
    double hit_max_x = -1e30;
    double hit_min_y = 1e30;
    double hit_max_y = -1e30;
    double hit_min_z = 1e30;
    double hit_max_z = -1e30;
    double base_min_x = 1e30;
    double base_max_x = -1e30;
    double base_min_y = 1e30;
    double base_max_y = -1e30;
    const double *lidar_pos_base = LidarPosBase();
    const double *lidar_rpy = LidarRotBaseRPY();
    const localization_viz::Mat3 lidar_rotation = RotationFromRpy(
        lidar_rpy[0], lidar_rpy[1], lidar_rpy[2]);
    for (int i = 0; i < lidar->nScanPoints; ++i) {
        const tScanPoint *scan_point = &lidar->ScanPoint[i];
        if (scan_point->EchoID > 0) {
            ++non_first_echoes;
        }
        if (scan_point->BeamID < 0 ||
            static_cast<size_t>(scan_point->BeamID) >= s_lidar_beams.size() ||
            !s_lidar_beams[scan_point->BeamID].valid) {
            ++skipped;
            ++skipped_invalid_beam;
            continue;
        }
        /* LidarRSI LengthOF is the complete transmitter-to-target-to-receiver
           path.  A monostatic lidar reports the apparent one-way range. */
        const double range_m = 0.5 * scan_point->LengthOF;
        if (range_m < LidarMinRangeM()) {
            ++skipped;
            ++skipped_min_range;
            continue;
        }
        if (range_m > LidarMaxRangeM()) {
            ++skipped;
            ++skipped_max_range;
            continue;
        }

        const tLidarBeamDirection *beam = &s_lidar_beams[scan_point->BeamID];
        const double cos_el = cos(beam->elevation_rad);
        const double direction[3] = {
            cos_el * cos(beam->azimuth_rad),
            cos_el * sin(beam->azimuth_rad),
            sin(beam->elevation_rad),
        };
        double hit_sensor[3] = {
            scan_point->Origin[0] + direction[0] * range_m,
            scan_point->Origin[1] + direction[1] * range_m,
            scan_point->Origin[2] + direction[2] * range_m,
        };
        const double base_x = lidar_rotation.v[0][0] * hit_sensor[0]
            + lidar_rotation.v[0][1] * hit_sensor[1]
            + lidar_rotation.v[0][2] * hit_sensor[2]
            + lidar_pos_base[0];
        const double base_y = lidar_rotation.v[1][0] * hit_sensor[0]
            + lidar_rotation.v[1][1] * hit_sensor[1]
            + lidar_rotation.v[1][2] * hit_sensor[2]
            + lidar_pos_base[1];
        const double base_z = lidar_rotation.v[2][0] * hit_sensor[0]
            + lidar_rotation.v[2][1] * hit_sensor[1]
            + lidar_rotation.v[2][2] * hit_sensor[2]
            + lidar_pos_base[2];
        if (LidarPointInsideEgoBody(base_x, base_y, base_z)) {
            ++skipped;
            ++skipped_ego_body;
            continue;
        }
        if (scan_point->BeamID < beam_id_min) {
            beam_id_min = scan_point->BeamID;
        }
        if (scan_point->BeamID > beam_id_max) {
            beam_id_max = scan_point->BeamID;
        }
        azimuth_front += direction[0] >= 0.0 ? 1 : 0;
        azimuth_back += direction[0] < 0.0 ? 1 : 0;
        azimuth_left += direction[1] >= 0.0 ? 1 : 0;
        azimuth_right += direction[1] < 0.0 ? 1 : 0;
        const int echo_index = scan_point->EchoID;
        if (echo_index >= 0 && echo_index < static_cast<int>(sizeof(echo_hist) / sizeof(echo_hist[0]))) {
            ++echo_hist[echo_index];
        } else {
            ++echo_overflow;
        }
        const uint16_t channel = LidarChannelFromBeamID(scan_point->BeamID);
        if (channel < channel_seen.size()) {
            channel_seen[channel] = 1;
        }
        hit_min_x = hit_sensor[0] < hit_min_x ? hit_sensor[0] : hit_min_x;
        hit_max_x = hit_sensor[0] > hit_max_x ? hit_sensor[0] : hit_max_x;
        hit_min_y = hit_sensor[1] < hit_min_y ? hit_sensor[1] : hit_min_y;
        hit_max_y = hit_sensor[1] > hit_max_y ? hit_sensor[1] : hit_max_y;
        hit_min_z = hit_sensor[2] < hit_min_z ? hit_sensor[2] : hit_min_z;
        hit_max_z = hit_sensor[2] > hit_max_z ? hit_sensor[2] : hit_max_z;
        base_min_x = base_x < base_min_x ? base_x : base_min_x;
        base_max_x = base_x > base_max_x ? base_x : base_max_x;
        base_min_y = base_y < base_min_y ? base_y : base_min_y;
        base_max_y = base_y > base_max_y ? base_y : base_max_y;
        base_front += base_x >= 0.0 ? 1 : 0;
        base_back += base_x < 0.0 ? 1 : 0;
        base_left += base_y >= 0.0 ? 1 : 0;
        base_right += base_y < 0.0 ? 1 : 0;
        tLidarPoint point;
        point.x = static_cast<float>(hit_sensor[0]);
        point.y = static_cast<float>(hit_sensor[1]);
        point.z = static_cast<float>(hit_sensor[2]);
        point.intensity = NormalizeLidarIntensity(scan_point->Intensity);
        point.return_type = LidarReturnTypeFromEchoID(scan_point->EchoID);
        point.channel = channel;
        s_lidar_points_base.push_back(point);
    }

    const double scan_time = lidar->ScanTime;
    const double publish_time = LidarPublishTime(scan_time);
    if (scan_time > 0.0 && fabs(scan_time - SimCore.Time) > kLidarStampMaxDeltaSec
        && SimCore.Time - s_last_lidar_status_log_time >= 5.0) {
        Log("Lidar stamp domain mismatch: sim_time=%.3f scan_time=%.3f delta=%.3f, using sim_time\n",
            SimCore.Time, scan_time, fabs(scan_time - SimCore.Time));
    }

    ROS2Bridge_PublishLidarPointCloud(
        s_lidar_points_base.empty() ? NULL : s_lidar_points_base.data(),
        static_cast<int>(s_lidar_points_base.size()),
        publish_time,
        Vehicle.sRoad,
        lidar_pos_base,
        lidar_rpy);

    if (LocalizationVizEnabled()) {
        tROS2LidarVisualizationSample sample{};
        if (ROS2Bridge_GetLatestLidarVisualizationSample(&sample)) {
            s_localization_viz_cloud.count = sample.point_count;
            s_localization_viz_cloud.source_count = sample.source_point_count;
            s_localization_viz_cloud.stamp_sec = sample.stamp_sec;
            s_localization_viz_cloud.sequence = static_cast<double>(sample.sequence);
            for (int i = 0; i < sample.point_count; ++i) {
                s_localization_viz_cloud.xyz_base[i][0] = sample.xyz_base[i][0];
                s_localization_viz_cloud.xyz_base[i][1] = sample.xyz_base[i][1];
                s_localization_viz_cloud.xyz_base[i][2] = sample.xyz_base[i][2];
            }
        }
    }

    if (SimCore.Time - s_last_lidar_status_log_time >= 5.0) {
        s_last_lidar_status_log_time = SimCore.Time;
        int channel_unique = 0;
        for (size_t i = 0; i < channel_seen.size(); ++i) {
            channel_unique += channel_seen[i] != 0 ? 1 : 0;
        }
        Log("Lidar stamp=%.3f sim_time=%.3f scan_time=%.3f scan_time_delta=%.3f scan=%d source_observations=%llu source_gaps=%llu raw_points=%d published_points=%d skipped_points=%d skipped_invalid_beam=%d skipped_min_range=%d skipped_max_range=%d skipped_ego_body=%d non_first_echoes=%d max_range=%.1f range_semantics=LengthOF/2 frame=base_link fields=XYZIRC\n",
            publish_time,
            SimCore.Time,
            scan_time,
            fabs(scan_time - SimCore.Time),
            lidar->ScanNumber,
            s_lidar_scan_observation_count,
            s_lidar_scan_gap_count,
            lidar->nScanPoints,
            static_cast<int>(s_lidar_points_base.size()),
            skipped,
            skipped_invalid_beam,
            skipped_min_range,
            skipped_max_range,
            skipped_ego_body,
            non_first_echoes,
            LidarMaxRangeM());
        Log("Lidar diagnostic: beam_id_min=%d beam_id_max=%d channels=%d/%d echo_hist=[%d,%d,%d,%d,%d,%d,%d,%d]+%d beam_azimuth_front_back=%d/%d beam_azimuth_left_right=%d/%d hit_sensor_x=[%.2f,%.2f] y=[%.2f,%.2f] z=[%.2f,%.2f] base_x=[%.2f,%.2f] base_y=[%.2f,%.2f] base_front_back=%d/%d base_left_right=%d/%d lidar_yaw_rad=%.6f\n",
            beam_id_min == 2147483647 ? -1 : beam_id_min,
            beam_id_max,
            channel_unique,
            s_lidar_beams_channel_count,
            echo_hist[0],
            echo_hist[1],
            echo_hist[2],
            echo_hist[3],
            echo_hist[4],
            echo_hist[5],
            echo_hist[6],
            echo_hist[7],
            echo_overflow,
            azimuth_front,
            azimuth_back,
            azimuth_left,
            azimuth_right,
            hit_min_x == 1e30 ? 0.0 : hit_min_x,
            hit_max_x == -1e30 ? 0.0 : hit_max_x,
            hit_min_y == 1e30 ? 0.0 : hit_min_y,
            hit_max_y == -1e30 ? 0.0 : hit_max_y,
            hit_min_z == 1e30 ? 0.0 : hit_min_z,
            hit_max_z == -1e30 ? 0.0 : hit_max_z,
            base_min_x == 1e30 ? 0.0 : base_min_x,
            base_max_x == -1e30 ? 0.0 : base_max_x,
            base_min_y == 1e30 ? 0.0 : base_min_y,
            base_max_y == -1e30 ? 0.0 : base_max_y,
            base_front,
            base_back,
            base_left,
            base_right,
            lidar_rpy[2]);
    }
}

static double
CurrentFrontTireSteerAngle(void)
{
    return 0.5 * (Car.Susp[0].SteerAngle + Car.Susp[1].SteerAngle);
}

static int
CurrentGearReport(void)
{
    if (Vehicle.GearNo > 0) {
        return kGearDrive;
    }
    if (Vehicle.GearNo < 0) {
        return kGearReverse;
    }
    if (Brake.IF.Park >= 0.5 && fabs(Vehicle.v) < 0.1) {
        return kGearPark;
    }
    return kGearNeutral;
}

static void
PublishRaceVehicleInterfaceStatus(double timestamp_sec)
{
    static double last_publish_sec = -1.0;
    if (!RaceModeEnabled()) {
        return;
    }
    if (last_publish_sec >= 0.0 && timestamp_sec >= last_publish_sec &&
        timestamp_sec - last_publish_sec < 0.05) {
        return;
    }
    if (last_publish_sec >= 0.0 && timestamp_sec + 0.05 < last_publish_sec) {
        last_publish_sec = -1.0;
    }
    ROS2Bridge_PublishVehicleInterfaceStatus(
        s_actual_control_mode, CurrentGearReport(), timestamp_sec);
    last_publish_sec = timestamp_sec;
}

static void
PublishFixpositionFromVehicle(double timestamp_sec)
{
    double base_pos[3];
    double base_rpy[3];
    CurrentBasePose(base_pos, base_rpy);
    ROS2Bridge_PublishFixpositionData(
        base_pos[0], base_pos[1], base_pos[2],
        base_rpy[0], base_rpy[1], base_rpy[2],
        Vehicle.PoI_Vel[0], Vehicle.PoI_Vel[1], Vehicle.PoI_Vel[2],
        Vehicle.Fr1A.omega_B[0], Vehicle.Fr1A.omega_B[1], Vehicle.Fr1A.omega_B[2],
        Vehicle.PoI_Vel_1[0], Vehicle.PoI_Vel_1[1], Vehicle.PoI_Vel_1[2],
        Vehicle.PoI_Acc_1[0], Vehicle.PoI_Acc_1[1], Vehicle.PoI_Acc_1[2],
        Vehicle.sRoad,
        timestamp_sec);
}

static void
PublishGroundTruthFromVehicle(double timestamp_sec)
{
    double base_pos[3];
    double base_rpy[3];
    double base_velocity_body[2];
    CurrentBasePose(base_pos, base_rpy);
    CurrentBaseVelocityBody(base_velocity_body);
    ROS2Bridge_PublishGroundTruthState(
        base_pos[0], base_pos[1], base_pos[2],
        base_rpy[0], base_rpy[1], base_rpy[2],
        base_velocity_body[0], base_velocity_body[1],
        Vehicle.YawRate,
        CurrentFrontTireSteerAngle(),
        timestamp_sec);
}

static int
EnsureRoadEval(void)
{
    if (s_road_eval != NULL) {
        return 1;
    }
    if (Env.Road == NULL) {
        return 0;
    }

    s_road_eval = RoadNewRoadEval(Env.Road, ROAD_BUMP_NONE,
                                  ROAD_OT_WIDTH | ROAD_OT_EXT, NULL);
    if (s_road_eval == NULL) {
        Log("ROS2 bridge: failed to create RoadEval handle\n");
        return 0;
    }

    Log("ROS2 bridge: RoadEval handle created for centerline and progress reporting\n");
    return 1;
}

static void
PublishRoadCenterlineFromRoad(void)
{
    if (Vehicle.OperationState != OperState_Driving || !EnsureRoadEval()) {
        return;
    }

    tRoadGeoInExt veh_geo_in = {};
    tRoadGeoOutExt veh_geo_out = {};
    const double veh_yaw = Vehicle.Yaw;

    veh_geo_in.xyz[0] = Vehicle.PoI_Pos[0];
    veh_geo_in.xyz[1] = Vehicle.PoI_Pos[1];
    veh_geo_in.xyz[2] = Vehicle.PoI_Pos[2];
    veh_geo_in.suv[0] = cos(veh_yaw);
    veh_geo_in.suv[1] = sin(veh_yaw);

    int ret = RoadGeoEvalExt(s_road_eval, NULL, &veh_geo_in, &veh_geo_out);
    if (ret != ROAD_Ok) {
        return;
    }

    int count = 0;
    for (double d = 0.0; d <= kRoadTrajectoryLookaheadM; d += kRoadTrajectoryStepM) {
        if (count >= ROAD_CENTERLINE_MAX_POINTS) {
            break;
        }

        tRoadLinkIn link_in = {};
        tRoadLinkOut link_out = {};
        link_in.lObjId = veh_geo_out.linkObjId;
        link_in.useST = 1;
        link_in.st[0] = veh_geo_out.st[0] + d;
        link_in.st[1] = 0.0;
        link_in.xyz[0] = veh_geo_in.xyz[0];
        link_in.xyz[1] = veh_geo_in.xyz[1];
        link_in.xyz[2] = veh_geo_in.xyz[2];

        ret = RoadLinkGeoEval(s_road_eval, NULL, &link_in, &link_out);
        if (ret != ROAD_Ok || link_out.onRoad == 0) {
            break;
        }

        s_centerline_points[count].x = link_out.xyz[0];
        s_centerline_points[count].y = link_out.xyz[1];
        s_centerline_points[count].z = link_out.xyz[2];
        s_centerline_points[count].yaw = atan2(link_out.suv[1], link_out.suv[0]);
        ++count;
    }

    if (count >= 2) {
        ROS2Bridge_PublishRoadCenterline(s_centerline_points, count, SimCore.Time);
    }
}

static void
LogVehicleProgressFromRoad(bool force = false)
{
    if (!force && SimCore.Time - s_last_progress_log_time < kVehicleProgressLogPeriodSec) {
        return;
    }
    s_last_progress_log_time = SimCore.Time;

    if (!force && Vehicle.OperationState != OperState_Driving) {
        return;
    }

    if (!EnsureRoadEval()) {
        Log("Vehicle progress: sim_time=%.3f road_s=%.3f lateral_t=%.3f distance=%.3f speed=%.3f on_road=0 roadeval_ok=0\n",
            SimCore.Time, Vehicle.sRoad, Vehicle.tRoad, Vehicle.Distance, Vehicle.v);
        return;
    }

    tRoadGeoInExt geo_in = {};
    tRoadGeoOutExt geo_out = {};
    geo_in.xyz[0] = Vehicle.PoI_Pos[0];
    geo_in.xyz[1] = Vehicle.PoI_Pos[1];
    geo_in.xyz[2] = Vehicle.PoI_Pos[2];
    geo_in.suv[0] = cos(Vehicle.Yaw);
    geo_in.suv[1] = sin(Vehicle.Yaw);

    const int ret = RoadGeoEvalExt(s_road_eval, NULL, &geo_in, &geo_out);
    const int on_road = (ret == ROAD_Ok && geo_out.onRoad != 0) ? 1 : 0;

    Log("Vehicle progress: sim_time=%.3f road_s=%.3f lateral_t=%.3f distance=%.3f speed=%.3f on_road=%d roadeval_ok=%d link_s=%.3f link_t=%.3f\n",
        SimCore.Time, Vehicle.sRoad, Vehicle.tRoad, Vehicle.Distance, Vehicle.v,
        on_road, ret == ROAD_Ok ? 1 : 0, geo_out.st[0], geo_out.st[1]);

    const char *stop_distance_env = getenv("AUTORACER_COLLECTION_STOP_DISTANCE_M");
    const double stop_distance = stop_distance_env != NULL ? atof(stop_distance_env) : 0.0;
    if (!s_collection_stop_requested && stop_distance > 0.0 && Vehicle.Distance >= stop_distance) {
        s_collection_stop_requested = 1;
        Log("Urban collection stop requested: distance=%.3f stop_distance=%.3f\n",
            Vehicle.Distance, stop_distance);
        SimStop();
    }
}

/*
 * User_Init_First ()
 *
 * First, low level initialization of the User module
 *
 * Call:
 * - one times at start of program
 * - no realtime conditions
 *
 */

int
User_Init_First(void)
{
    memset(&User, 0, sizeof(User));

    return 0;
}

/*
 * User_PrintUsage ()
 *
 * Print the user/application specific program arguments
 */

void
User_PrintUsage(char const *Pgm)
{
    /* REMARK: 1 log statement for each usage line, no line breaks */
    LogUsage("\n");
    LogUsage("Usage: %s [options] [testrun]\n", Pgm);
    LogUsage("Options:\n");

#if defined(CM_HIL)
    {
        tIOConfig const *cf;
        char const      *defio = IO_GetDefault();
        LogUsage(" -io %-12s Default I/O configuration (%s)\n", "default",
            (defio != NULL && strcmp(defio, "none") != 0) ? defio : "minimal I/O");
        for (cf = IO_GetConfigurations(); cf->Name != NULL; cf++) {
            LogUsage(" -io %-12s %s\n", cf->Name, cf->Description);
        }
    }
#endif
}

/*
 * User_ScanCmdLine ()
 *
 * Scan application specific command line arguments
 *
 * Return:
 * - argv: last unscanned argument
 * - NULL: error or unknown argument
 */

char **
User_ScanCmdLine(int argc, char **argv)
{
    char const *Pgm = argv[0];

    /* I/O configuration to be used in case no configuration was
       specified on the command line. */
    IO_SelectDefault("default" /* or "brakecu", "stwheel", "can,flexray" etc. */);

    while (*++argv) {
        if (strcmp(*argv, "-io") == 0 && argv[1] != NULL) {
            if (IO_Select(*++argv) != 0) {
                return NULL;
            }
        } else if (strcmp(*argv, "-h") == 0 || strcmp(*argv, "-help") == 0) {
            User_PrintUsage(Pgm);
            SimCore_PrintUsage(Pgm); /* Possible exit(), depending on CM-platform! */
            return NULL;
        } else if ((*argv)[0] == '-') {
            LogErrF(EC_General, "Unknown option '%s'", *argv);
            return NULL;
        } else {
            break;
        }
    }

    return argv;
}

/*
 * User_Init ()
 *
 * Basic initialization of the module User.o
 *
 * Call:
 * - once at program start
 * - no realtime conditions
 */

int
User_Init(void)
{
    if (ROS2Bridge_Init() != 0) {
        LogErrF(EC_Init, "Failed to initialize ROS2 bridge");
        return -1;
    }

    ResetControlState();
    ResetLocalizationVizProcessState();
    Log("ROS2 bridge initialized for CarMaker 15.1 mode=%s race_max_accel=%.2f m/s2 full_gas_accel=%.2f m/s2 full_brake_decel=%.2f m/s2 brake_reserve_knee=%.2f m/s2 max_combined_accel=%.2f m/s2 steering_ratio=%.3f clutch_couple_rate=%.2f 1/s fixed_forward_gear=%d target_speed_propulsion_guard=%d target_speed_brake_gain=%.2f 1/s\n",
        AutoracerMode(), RaceMaximumAccelerationMps2(),
        RaceFullGasAccelerationMps2(), RaceFullBrakeDecelerationMps2(),
        RaceBrakeReserveKneeMps2(), RaceMaximumCombinedAccelerationMps2(),
        RaceSteeringRatio(), RaceClutchCoupleRatePerSec(),
        RaceFixedForwardGear(),
        RaceTargetSpeedPropulsionGuardEnabled(),
        RaceTargetSpeedBrakeGainPerSec());

    return 0;
}

int
User_Register(void)
{

    /* @@PLUGIN-BEGIN-REGISTER@@ - Automatically generated code - don't edit! */
    /* @@PLUGIN-END@@ */

    return 0;
}

/*
 * User_DeclQuants ()
 *
 * Add user specific quantities to the dictionary
 *
 * Call:
 * - once at program start
 * - no realtime conditions
 */

void
User_DeclQuants(void)
{
    int i;

    for (i = 0; i < N_USEROUTPUT; i++) {
        char sbuf[32];
        sprintf(sbuf, "UserOut_%02d", i);
        DDefDouble(NULL, sbuf, "", &User.Out[i], DVA_IO_Out);
    }

    DDefDouble(NULL, "LocViz.Enabled", "", &s_localization_viz.enabled, DVA_None);
    DDefDouble(NULL, "LocViz.PoseValid", "", &s_localization_viz.pose_valid, DVA_None);
    DDefDouble(NULL, "LocViz.ErrorValid", "", &s_localization_viz.error_valid, DVA_None);
    DDefDouble(NULL, "LocViz.State", "", &s_localization_viz.state, DVA_None);
    DDefDouble(NULL, "LocViz.Rel.x", "m", &s_localization_viz.relative_position[0], DVA_None);
    DDefDouble(NULL, "LocViz.Rel.y", "m", &s_localization_viz.relative_position[1], DVA_None);
    DDefDouble(NULL, "LocViz.Rel.z", "m", &s_localization_viz.relative_position[2], DVA_None);
    DDefDouble(NULL, "LocViz.Rel.roll", "rad", &s_localization_viz.relative_rpy[0], DVA_None);
    DDefDouble(NULL, "LocViz.Rel.pitch", "rad", &s_localization_viz.relative_rpy[1], DVA_None);
    DDefDouble(NULL, "LocViz.Rel.yaw", "rad", &s_localization_viz.relative_rpy[2], DVA_None);
    DDefDouble(NULL, "LocViz.EstBaseRel.x", "m", &s_localization_viz.estimated_base_relative[0], DVA_None);
    DDefDouble(NULL, "LocViz.EstBaseRel.y", "m", &s_localization_viz.estimated_base_relative[1], DVA_None);
    DDefDouble(NULL, "LocViz.EstBaseRel.z", "m", &s_localization_viz.estimated_base_relative[2], DVA_None);
    DDefDouble(NULL, "LocViz.XYError", "m", &s_localization_viz.xy_error_m, DVA_None);
    DDefDouble(NULL, "LocViz.YawError", "deg", &s_localization_viz.yaw_error_deg, DVA_None);
    DDefDouble(NULL, "LocViz.PoseAge", "s", &s_localization_viz.pose_age_sec, DVA_None);
    DDefDouble(NULL, "LocViz.LiveGap", "m", &s_localization_viz.live_gap_m, DVA_None);
    DDefDouble(NULL, "LocViz.MatchDt", "s", &s_localization_viz.match_dt_sec, DVA_None);
    DDefDouble(NULL, "LocViz.Sequence", "", &s_localization_viz.sequence, DVA_None);
    DDefDouble(NULL, "LocViz.Cloud.Count", "", &s_localization_viz_cloud.count, DVA_None);
    DDefDouble(NULL, "LocViz.Cloud.SourceCount", "", &s_localization_viz_cloud.source_count, DVA_None);
    DDefDouble(NULL, "LocViz.Cloud.Stamp", "s", &s_localization_viz_cloud.stamp_sec, DVA_None);
    DDefDouble(NULL, "LocViz.Cloud.Sequence", "", &s_localization_viz_cloud.sequence, DVA_None);
    for (i = 0; i < ROS2_LIDAR_VIZ_MAX_POINTS; ++i) {
        static const char axes[] = {'x', 'y', 'z'};
        for (int axis = 0; axis < 3; ++axis) {
            char name[64];
            snprintf(name, sizeof(name), "LocViz.Cloud.P%03d.%c", i, axes[axis]);
            DDefDouble(
                NULL, name, "m", &s_localization_viz_cloud.xyz_base[i][axis], DVA_None);
        }
    }
    DDefDouble(NULL, "PlanViz.Enabled", "", &s_planning_viz.enabled, DVA_None);
    DDefDouble(NULL, "PlanViz.Valid", "", &s_planning_viz.valid, DVA_None);
    DDefDouble(NULL, "PlanViz.State", "", &s_planning_viz.state, DVA_None);
    DDefDouble(NULL, "PlanViz.Age", "s", &s_planning_viz.age_sec, DVA_None);
    DDefDouble(NULL, "PlanViz.Sequence", "", &s_planning_viz.sequence, DVA_None);
    DDefDouble(NULL, "PlanViz.PointCount", "", &s_planning_viz.point_count, DVA_None);
    DDefDouble(
        NULL, "PlanViz.SourcePointCount", "", &s_planning_viz.source_point_count, DVA_None);
    DDefDouble(NULL, "PlanViz.MinSpeed", "m/s", &s_planning_viz.min_speed_mps, DVA_None);
    DDefDouble(NULL, "PlanViz.MaxSpeed", "m/s", &s_planning_viz.max_speed_mps, DVA_None);
    DDefDouble(NULL, "PlanViz.RouteState", "", &s_planning_viz.route_state, DVA_None);
    for (i = 0; i < ROS2_PLANNING_VIZ_MAX_POINTS; ++i) {
        static const char axes[] = {'x', 'y', 'z'};
        for (int axis = 0; axis < 3; ++axis) {
            char name[64];
            snprintf(name, sizeof(name), "PlanViz.P%03d.%c", i, axes[axis]);
            DDefDouble(
                NULL, name, "m", &s_planning_viz.xyz_model[i][axis], DVA_None);
        }
    }
    DDefDouble(NULL, "RaceViz.Enabled", "", &s_race_viz.enabled, DVA_None);
    DDefDouble(NULL, "RaceViz.ControlMode", "", &s_race_viz.control_mode, DVA_None);
    DDefDouble(
        NULL, "RaceViz.RequestedControlMode", "", &s_race_viz.requested_control_mode, DVA_None);
    DDefDouble(NULL, "RaceViz.Gear", "", &s_race_viz.gear_report, DVA_None);
    DDefDouble(NULL, "RaceViz.Engaged", "", &s_race_viz.engaged, DVA_None);
    DDefDouble(NULL, "RaceViz.Emergency", "", &s_race_viz.emergency, DVA_None);
    DDefDouble(NULL, "RaceViz.CommandAge", "s", &s_race_viz.command_age_sec, DVA_None);
    DDefDouble(NULL, "RaceViz.ApplyAge", "s", &s_race_viz.apply_age_sec, DVA_None);
    DDefDouble(NULL, "RaceViz.TargetSpeed", "m/s", &s_race_viz.target_speed_mps, DVA_None);
    DDefDouble(NULL, "RaceViz.TargetAccel", "m/s2", &s_race_viz.target_accel_mps2, DVA_None);
    DDefDouble(NULL, "RaceViz.ActualSpeed", "m/s", &s_race_viz.actual_speed_mps, DVA_None);
    DDefDouble(NULL, "RaceViz.OperationMode", "", &s_race_viz.operation_mode, DVA_None);
    DDefDouble(NULL, "RaceViz.ControlEnabled", "", &s_race_viz.control_enabled, DVA_None);
    DDefDouble(NULL, "RaceViz.MrmState", "", &s_race_viz.mrm_state, DVA_None);
    DDefDouble(NULL, "RaceViz.Sequence", "", &s_race_viz.snapshot_sequence, DVA_None);
}

/*
 * User_Param_Add ()
 *
 * Update all modified application specific parameters in the test stand
 * parameter file (ECUParameters).
 *
 * If the variable SimCore.TestRig.ECUParam.Modified is set to 1 somewhere
 * else CarMaker calls this function to let the user add or change all
 * necessary entries before the file is written.
 * So, if writing the ECUParam file is necessary, set ECUParam.Modified to 1.
 * The next Test Run start or end, CarMaker calls this function and writes
 * the file to the harddisk.
 *
 * Call:
 * - in a separate thread (no realtime conditions)
 * - when starting a new Test Run
 */

int
User_Param_Add(void)
{
#if defined(CM_HIL)
    /* ECU parameters */
    if (SimCore.TestRig.ECUParam.Inf == NULL) {
        return -1;
    }
#endif

    return 0;
}

/*
 * User_Param_Get ()
 *
 * Update all modified application specific parameters from the test stand
 * parameter file (ECUParameters).
 *
 * Call:
 * - in a separate thread (no realtime conditions)
 * - if User_Param_Get() wasn't called
 * - when starting a new Test Run, if
 *   - the files SimParameters and/or
 *   - ECUParameters
 *   are modified since last reading
 *
 * return values:
 *  0	ok
 * -1	no testrig parameter file
 * -2	testrig parameter error
 * -3	i/o configuration specific error
 * -4	no simulation parameters
 * -5	simulation parameters error
 * -6	Fail Safe Tester parameter/init error
 */

int
User_Param_Get(void)
{
    int rv = 0;

    if (RT_ACTIVE) {

        /*** testrig / ECU parameters */
        if (SimCore.TestRig.ECUParam.Inf == NULL) {
            return -1;
        }
        if (IO_Param_Get(SimCore.TestRig.ECUParam.Inf) != 0) {
            rv = -2;
        }
    }

    /*** simulation parameters */
    if (SimCore.TestRig.SimParam.Inf == NULL) {
        return -4;
    }

    return rv;
}

/*
 * User_TestRun_Start_atBegin ()
 *
 * Special things before a new simulation starts like
 * - reset user variables to their default values
 * - reset counters
 * - ...
 *
 * Call:
 * - in separate thread (no realtime conditions)
 * - when starting a new Test Run
 * - after (standard) Info Files are read in
 * - before reading parameters for Environment, DrivMan, Car, ...
 *   the models are NOT in the simulation-can-start-now state
 *   (after Start(), before StaticCond())
 */

int
User_TestRun_Start_atBegin(void)
{
    int rv = 0;
    int i;

    if (SingleTestRunSessionEnabled() &&
        s_localization_viz_session_advanced.load() != 0) {
        RequireLocalizationSessionRestart();
        LogErrF(
            EC_Init,
            "A second TestRun is not allowed in this localization session. Close CarMaker and relaunch the desktop entry so NDT/EKF start from a clean state.");
        return -98;
    }

    ResetControlState();
    ResetRoadEval();
    ResetLidarState();
    ResetLocalizationVizRunState();
    ApplyConfiguredTimeAcceleration();

    for (i = 0; i < N_USEROUTPUT; i++) {
        User.Out[i] = 0.0;
    }

    if (IO_None) {
        return rv;
    }
#if defined(CM_HIL)

    if (FST_New(SimCore.TestRig.ECUParam.Inf) != 0) {
        rv = -6;
    }
#endif

    return rv;
}


/*
 * User_TestRun_Start_atEnd ()
 *
 * Special things before a new simulation starts like
 * - reset user variables to their default values
 * - reset counters
 * - ...
 *
 * Call:
 * - in separate thread (no realtime conditions)
 * - when starting a new Test Run
 * - at the end, behind reading parameters for Environment, DrivMan,
 *   Car, ...
 *   the models are NOT in the simulation-can-start-now state
 *   (after Start(), before StaticCond())
 */

int
User_TestRun_Start_atEnd(void)
{
    if (ROS2Bridge_UseRCSensorSuite()
        && (SimCore.TestRun.Name == NULL || SimCore.TestRun.Name[0] == '\0')) {
        Log("RC sensor suite initialization deferred during internal default initialization\n");
        return 0;
    }
    if (!EnsureLidarBeamsLoaded()) {
        return -1;
    }
    if (ROS2Bridge_UseRCSensorSuite()) {
        s_rc_lidar_id = LidarRSI_FindIndexForName("Vhcl.C32");
        s_rc_lidar = s_rc_lidar_id >= 0
            ? LidarRSI_GetByIndex(s_rc_lidar_id)
            : NULL;
        const int imu_id = InertialSensor_FindIndexForName("Vhcl.IMU00");
        s_rc_imu = imu_id >= 0 ? InertialSensor_GetByIndex(imu_id) : NULL;
        if (s_rc_lidar == NULL || s_rc_imu == NULL) {
            Log("RC sensor suite initialization failed: C32 index=%d IMU index=%d\n",
                s_rc_lidar_id, imu_id);
            return -1;
        }
        Log("RC sensor suite initialized: C32 index=%d IMU index=%d "
            "C32=20Hz_external_sector N300=100Hz G90=10Hz\n",
            s_rc_lidar_id, imu_id);
    }
    return 0;
}

/*
 * User_TestRun_Start_StaticCond_Calc ()
 *
 * called in non RT context
 */

int
User_TestRun_Start_StaticCond_Calc(void)
{
    return 0;
}

/*
 * User_TestRun_Start_Finalize ()
 *
 * called in RT context
 */

int
User_TestRun_Start_Finalize(void)
{
    return 0;
}

/*
 * User_TestRun_RampUp ()
 *
 * Perform a smooth transition of variables (e.g. I/O)
 * from their current state to the new Test Run.
 * This function is called repeatedly, once during each cycle, until
 * it returns true (or issues an error message), so the function should
 * return true if transitioning is done, false otherwise.
 *
 * In case of an error the function should issue an appropriate
 * error message and return false;
 *
 * Called in RT context, in state SCState_StartSim,
 * after preprocessing is done, before starting the engine.
 * Please note, that in this early initialization state no calculation
 * of the vehicle model takes place.
 */

int
User_TestRun_RampUp(double dt)
{
    int IsReady = 1;

    return IsReady;
}

/*
 * User_TestRun_End_First ()
 *
 * Invoked immediately after the end of a simulation is initiated,
 * but before data storage ends and before transitioning into SCState_Idle.
 * - Send Scratchpad-note
 * - ...
 *
 * Call:
 * - in main task, in the main loop (real-time conditions!)
 * - when a Test Run is finished (SimCore.State is SCState_End)
 */

int
User_TestRun_End_First(void)
{
    return 0;
}

/*
 * User_TestRun_End ()
 *
 * Special things after the end of a simulation like
 * - switch off an air compressor
 * - Write something to a file
 * - ...
 *
 * Call:
 * - in separate thread (no realtime conditions)
 * - when a test run is finished (SimCore.State is SCState_End<xyz>)
 */

int
User_TestRun_End(void)
{
    /* Preserve the actual terminal RoadEval state.  Periodic 1 Hz progress
     * logging can otherwise miss almost one second of a short route and make
     * a completed traversal look incomplete to the offline evidence gates. */
    LogVehicleProgressFromRoad(true);
    ROS2Bridge_PublishClock(SimCore.Time);
    PublishFixpositionFromVehicle(SimCore.Time);
    PublishGroundTruthFromVehicle(SimCore.Time);
    PublishRaceVehicleInterfaceStatus(SimCore.Time);

    ResetRoadEval();
    Log("ROS2 bridge final state published\n");

    return 0;
}

/*
 * User_In ()
 *
 * Assign quantities of the i/o vector to model variables
 *
 * Call:
 * - in the main loop
 * - pay attention to realtime condition
 * - just after IO_In()
 */

void
User_In(unsigned const CycleNo)
{
    ROS2Bridge_SpinOnce(SimCore.Time);

    if (SimCore.State != SCState_Simulate) {
        return;
    }

    ROS2Bridge_PublishClock(SimCore.Time);
    if (ROS2Bridge_UseRCSensorSuite()) {
        PublishRCSensorsFromVehicle(SimCore.Time);
    } else {
        PublishFixpositionFromVehicle(SimCore.Time);
    }
    PublishGroundTruthFromVehicle(SimCore.Time);
    PublishRaceVehicleInterfaceStatus(SimCore.Time);
    UpdateLocalizationVisualization(SimCore.Time);
    UpdatePlanningVisualization(SimCore.Time);

    static int centerline_publish_divider = 0;
    if (OnlineRoadPublishersEnabled() && ++centerline_publish_divider >= 10) {
        centerline_publish_divider = 0;
        PublishRoadCenterlineFromRoad();
    }

    LogVehicleProgressFromRoad();
}

/*
 * User_DrivMan_Calc ()
 *
 * called
 * - in RT context
 * - after DrivMan_Calc()
 */

int
User_DrivMan_Calc(double dt)
{
    if (RaceModeEnabled() && SimCore.State == SCState_Simulate) {
        DrivMan.OperatorActive = 1;
        DrivMan.OperationState_trg = OperState_Driving;
        const double engine_rpm = PowerTrain.IF.Engine_rotv * 60.0 / (2.0 * M_PI);
        if (s_race_vehicle_handover_ready &&
            s_actual_control_mode == kControlModeAutonomous) {
            if (Vehicle.OperationState == OperState_Driving) {
                s_race_vehicle_operation_lost_since_sec = -1.0;
            } else if (s_race_vehicle_operation_lost_since_sec < 0.0) {
                s_race_vehicle_operation_lost_since_sec = SimCore.Time;
            } else if (SimCore.Time - s_race_vehicle_operation_lost_since_sec >=
                       kRaceOperationLossDwellSec) {
                s_race_vehicle_handover_ready = 0;
                s_race_vehicle_ready_since_sec = -1.0;
                s_race_vehicle_operation_lost_since_sec = -1.0;
                s_actual_control_mode = kControlModeManual;
                s_race_fault_stop = 1;
                s_consumed_auto_request_sequence = s_control_request_sequence;
                DrivMan.UserDriverActive = 0;
                DrivMan.DriverActive = 0;
                Log("Race vehicle operation lost after handover: actual=%d engine_rpm=%.0f\n",
                    Vehicle.OperationState, engine_rpm);
            }
        }
        const int vehicle_ready =
            Vehicle.OperationState == OperState_Driving &&
            engine_rpm >= kRaceEngineHandoverMinRpm;
        if (!s_race_adapter_armed && vehicle_ready) {
            if (s_race_vehicle_ready_since_sec < 0.0) {
                s_race_vehicle_ready_since_sec = SimCore.Time;
            } else if (SimCore.Time - s_race_vehicle_ready_since_sec >=
                       kRaceEngineHandoverDwellSec) {
                s_race_adapter_armed = 1;
                s_race_vehicle_ready_since_sec = -1.0;
                Log("Race adapter armed: operation=%d engine_rpm=%.0f\n",
                    Vehicle.OperationState, engine_rpm);
            }
        } else if (!s_race_adapter_armed) {
            s_race_vehicle_ready_since_sec = -1.0;
        } else if (!s_race_vehicle_handover_ready && vehicle_ready) {
            if (s_race_vehicle_ready_since_sec < 0.0) {
                s_race_vehicle_ready_since_sec = SimCore.Time;
            } else if (SimCore.Time - s_race_vehicle_ready_since_sec >=
                       kRaceEngineHandoverDwellSec) {
                s_race_vehicle_handover_ready = 1;
                Log("Race vehicle handover ready: operation=%d engine_rpm=%.0f dwell=%.2f\n",
                    Vehicle.OperationState,
                    engine_rpm,
                    SimCore.Time - s_race_vehicle_ready_since_sec);
            }
        } else if (!s_race_vehicle_handover_ready) {
            s_race_vehicle_ready_since_sec = -1.0;
        }
        if (!s_race_vehicle_handover_ready) {
            DrivMan.UserDriverActive = 0;
            DrivMan.DriverActive = 0;
        }
        if (Vehicle.OperationState != s_last_race_vehicle_operation_state) {
            Log("Race vehicle operation state: actual=%d target=%d user_driver=%d ipg_driver=%d\n",
                Vehicle.OperationState,
                DrivMan.OperationState_trg,
                DrivMan.UserDriverActive,
                DrivMan.DriverActive);
            s_last_race_vehicle_operation_state = Vehicle.OperationState;
        }
    }

    /* Rely on the Vehicle Operator within DrivMan module to get
       the vehicle in driving state using the IPG's
       PowerTrain Control model 'Generic' or similar */
    if (Vehicle.OperationState != OperState_Driving) {
        return 0;
    }

    return 0;
}

/*
 * User_VehicleControl_Calc ()
 *
 * called
 * - in RT context
 * - after VehicleControl_Calc()
 */

int
User_VehicleControl_Calc(double dt)
{
    if (Vehicle.OperationState != OperState_Driving) {
        return 0;
    }

    /* A mid-route start can be on a steep grade.  Before the race adapter is
       armed, the stock driver command must not be allowed to roll the vehicle
       or accelerate it into the stop-before-AUTO interlock.  Hold with service
       brake while moving, then apply PARK only after the vehicle is physically
       stopped.  The original safety interlock remains unchanged. */
    if (RaceModeEnabled() && !s_race_adapter_armed) {
        VehicleControl.Gas = 0.0;
        VehicleControl.Brake = 1.0;
        VehicleControl.Clutch = 1.0;
        VehicleControl.GearNo = 0;
        VehicleControl.BrakePark = fabs(Vehicle.v) < 0.1 ? 1.0 : 0.0;
        VehicleControl.Steering.AngVel = kDefaultSteeringWheelRateRadps;
        return 0;
    }

    if (!RaceModeEnabled()) {
        const int localization_hold_active = LocalizationStartupHoldActive();
        if (localization_hold_active) {
            VehicleControl.Gas = 0.0;
            VehicleControl.Brake = 1.0;
            VehicleControl.Clutch = 1.0;
            VehicleControl.GearNo = 0;
            VehicleControl.BrakePark = 0.0;
            VehicleControl.Steering.AngVel = kDefaultSteeringWheelRateRadps;
        }
        if (localization_hold_active != s_localization_hold_active_prev) {
            Log("Localization startup vehicle hold %s at t=%.3fs initialized=%d max=%.1fs\n",
                localization_hold_active ? "active" : "released",
                SimCore.Time,
                ROS2Bridge_IsLocalizationInitialized(),
                LocalizationHoldMaxSec());
            s_localization_hold_active_prev = localization_hold_active;
        }
        const double ipg_speed_limit_mps = IpgDriverSpeedLimitMps();
        if (!localization_hold_active && ipg_speed_limit_mps > 0.0 &&
            Vehicle.v > ipg_speed_limit_mps) {
            const double overspeed_mps = Vehicle.v - ipg_speed_limit_mps;
            VehicleControl.Gas = 0.0;
            VehicleControl.Brake = ClampValue(0.12 * overspeed_mps, 0.05, 0.8);
            VehicleControl.BrakePark = 0.0;
            if (SimCore.Time - s_last_ipg_speed_limit_log_time >= 1.0) {
                Log("IPGDriver speed limiter: actual=%.2f m/s limit=%.2f m/s brake=%.2f\n",
                    Vehicle.v, ipg_speed_limit_mps, VehicleControl.Brake);
                s_last_ipg_speed_limit_log_time = SimCore.Time;
            }
        }
        DrivMan.OperatorActive = 1;
        DrivMan.OperationState_trg = OperState_Driving;
        DrivMan.Key = KeyPos_KeyIn_PowerOn;
        DrivMan.UserDriverActive = 0;
        DrivMan.DriverActive = 1;
        return 0;
    }

    ROS2Bridge_TryTakeLatestControlSnapshot(&s_control_snapshot);
    const int requested_control_mode =
        ROS2Bridge_GetRequestedControlMode(&s_control_request_sequence);
    const double command_age = SimCore.Time - s_control_snapshot.control.command_stamp_sec;
    const double gear_age = SimCore.Time - s_control_snapshot.gear_stamp_sec;
    const double emergency_age = SimCore.Time - s_control_snapshot.emergency_stamp_sec;
    const double control_receipt_age =
        SimCore.Time - s_control_snapshot.control.receipt_ros_time_sec;
    const double gear_receipt_age =
        SimCore.Time - s_control_snapshot.gear_receipt_ros_time_sec;
    const double emergency_receipt_age =
        SimCore.Time - s_control_snapshot.emergency_receipt_ros_time_sec;
    const double engage_receipt_age =
        SimCore.Time - s_control_snapshot.engage_receipt_ros_time_sec;
    const int control_fresh =
        s_control_snapshot.control.sequence != 0 &&
        IsFreshAge(command_age, kCommandTimeoutSec) &&
        IsFreshAge(control_receipt_age, kCommandTimeoutSec);
    const int gear_fresh =
        s_control_snapshot.gear_sequence != 0 &&
        IsFreshAge(gear_age, kCommandTimeoutSec) &&
        IsFreshAge(gear_receipt_age, kCommandTimeoutSec);
    const int emergency_fresh =
        s_control_snapshot.emergency_sequence != 0 &&
        IsFreshAge(emergency_age, kCommandTimeoutSec) &&
        IsFreshAge(emergency_receipt_age, kCommandTimeoutSec);
    const int engage_fresh =
        s_control_snapshot.engage_sequence != 0 &&
        IsFreshAge(engage_receipt_age, kEngageTimeoutSec);
    const int preparing_auto =
        requested_control_mode == kControlModeAutonomous &&
        s_control_request_sequence > s_consumed_auto_request_sequence &&
        s_race_vehicle_handover_ready && gear_fresh &&
        s_control_snapshot.gear_command == kGearDrive;
    const int drive_stage_ready =
        preparing_auto && CurrentGearReport() == kGearDrive &&
        fabs(Vehicle.v) < 0.1;
    if (drive_stage_ready) {
        if (s_race_drive_ready_since_sec < 0.0) {
            s_race_drive_ready_since_sec = SimCore.Time;
        }
    } else {
        s_race_drive_ready_since_sec = -1.0;
    }
    const int drive_stage_stable =
        s_race_drive_ready_since_sec >= 0.0 &&
        SimCore.Time - s_race_drive_ready_since_sec >= kRaceDriveReadyDwellSec;

    if (s_control_request_sequence != 0 &&
        requested_control_mode != kControlModeAutonomous) {
        s_actual_control_mode = kControlModeManual;
        s_race_fault_stop = 0;
        s_consumed_auto_request_sequence = s_control_request_sequence;
        s_race_drive_ready_since_sec = -1.0;
    }
    if (requested_control_mode == kControlModeAutonomous &&
        s_race_vehicle_handover_ready &&
        drive_stage_stable &&
        s_control_request_sequence > s_consumed_auto_request_sequence &&
        ROS2Bridge_IsLocalizationInitialized() && control_fresh && gear_fresh &&
        emergency_fresh && s_control_snapshot.control.velocity_mps <= 0.05 &&
        s_control_snapshot.control.acceleration_mps2 <= 0.1) {
        s_actual_control_mode = kControlModeAutonomous;
        s_consumed_auto_request_sequence = s_control_request_sequence;
        s_race_fault_stop = 0;
        Log("Race adapter AUTO ownership confirmed at t=%.3f request_seq=%llu\n",
            SimCore.Time,
            static_cast<unsigned long long>(s_control_request_sequence));
    }

    if (s_actual_control_mode == kControlModeAutonomous &&
        (!ROS2Bridge_IsLocalizationInitialized() || !control_fresh || !gear_fresh ||
         !emergency_fresh || !engage_fresh)) {
        s_actual_control_mode = kControlModeManual;
        s_race_fault_stop = 1;
        s_consumed_auto_request_sequence = s_control_request_sequence;
        if (!s_race_timeout_logged) {
            Log("Race adapter fail-closed at t=%.3f control=%d gear=%d emergency=%d engage=%d localization=%d\n",
                SimCore.Time, control_fresh, gear_fresh, emergency_fresh, engage_fresh,
                ROS2Bridge_IsLocalizationInitialized());
            s_race_timeout_logged = 1;
        }
    } else if (control_fresh && gear_fresh && emergency_fresh && engage_fresh) {
        s_race_timeout_logged = 0;
    }

    const int autonomous = s_actual_control_mode == kControlModeAutonomous;
    const int emergency = s_control_snapshot.emergency != 0 || s_race_fault_stop;
    const int engaged = autonomous && engage_fresh && s_control_snapshot.engaged != 0;
    const int active_drive = engaged && !emergency && control_fresh;
    const double target_speed = active_drive
        ? fmax(0.0, s_control_snapshot.control.velocity_mps) : 0.0;
    const double requested_accel = active_drive
        ? ClampValue(
              s_control_snapshot.control.acceleration_mps2,
              kMaxDecelMps2,
              RaceMaximumAccelerationMps2())
        : kMaxDecelMps2;
    double actuation_accel = requested_accel;
    const double target_speed_brake_gain_per_sec =
        RaceTargetSpeedBrakeGainPerSec();
    if (active_drive && target_speed > 0.05 &&
        target_speed_brake_gain_per_sec > 0.0 &&
        fabs(Vehicle.v) > target_speed) {
        const double overspeed_mps = fabs(Vehicle.v) - target_speed;
        const double governor_deceleration_mps2 = fmin(
            -kMaxDecelMps2,
            target_speed_brake_gain_per_sec * overspeed_mps);
        actuation_accel = fmin(
            actuation_accel, -governor_deceleration_mps2);
    }
    const int target_speed_propulsion_guard =
        RaceTargetSpeedPropulsionGuardEnabled() && active_drive &&
        target_speed > 0.05 && fabs(Vehicle.v) >= target_speed &&
        requested_accel > 0.0;
    const double propulsion_accel = target_speed_propulsion_guard
        ? 0.0 : actuation_accel;

    const double positive_accel_fraction =
        ClampValue(propulsion_accel / RaceFullGasAccelerationMps2(), 0.0, 1.0);
    const double uncompensated_uphill_sine = fmax(
        0.0,
        -sin(Vehicle.Pitch) - sin(kControllerSlopeCompensationLimitRad));
    const double uphill_gas_compensation = propulsion_accel > 0.0
        ? kRaceResidualUphillGasGain * uncompensated_uphill_sine : 0.0;
    const double base_gas = propulsion_accel > 0.0
        ? kRaceMinDriveGas + (1.0 - kRaceMinDriveGas) * positive_accel_fraction
        : 0.0;
    VehicleControl.Gas = ClampValue(
        base_gas + uphill_gas_compensation, 0.0, 1.0);
    double brake_fraction = actuation_accel <= 0.0
        ? RaceBrakePedalFraction(actuation_accel)
        : 0.0;
    const double maximum_combined_acceleration_mps2 =
        RaceMaximumCombinedAccelerationMps2();
    if (brake_fraction > 0.0 && maximum_combined_acceleration_mps2 > 0.0) {
        double base_velocity_body[2];
        CurrentBaseVelocityBody(base_velocity_body);
        const double lateral_acceleration_mps2 = fabs(
            base_velocity_body[0] * Vehicle.YawRate);
        const double available_longitudinal_acceleration_mps2 = sqrt(fmax(
            0.0,
            maximum_combined_acceleration_mps2 *
                    maximum_combined_acceleration_mps2 -
                lateral_acceleration_mps2 * lateral_acceleration_mps2));
        const double combined_envelope_brake_fraction = ClampValue(
            available_longitudinal_acceleration_mps2 /
                RaceFullBrakeDecelerationMps2(),
            0.0, 1.0);
        brake_fraction = fmin(
            brake_fraction, combined_envelope_brake_fraction);
    }
    VehicleControl.Brake = brake_fraction;

    const double tire_angle = active_drive
        ? s_control_snapshot.control.steering_tire_angle_rad
        : CurrentFrontTireSteerAngle();
    const double steering_ratio = RaceSteeringRatio();
    const double steering_wheel_angle = active_drive
        ? tire_angle * steering_ratio : Vehicle.Steering.Ang;
    const double maximum_steering_wheel_angle_rad =
        RaceMaximumSteeringWheelAngleRad(steering_ratio);
    VehicleControl.Steering.Ang = ClampValue(
        steering_wheel_angle,
        -maximum_steering_wheel_angle_rad,
        maximum_steering_wheel_angle_rad);
    VehicleControl.Steering.AngVel = active_drive &&
        s_control_snapshot.control.steering_rate_defined
        ? fabs(s_control_snapshot.control.steering_tire_rotation_rate_radps * steering_ratio)
        : kDefaultSteeringWheelRateRadps;
    VehicleControl.Steering.AngVel = ClampValue(
        VehicleControl.Steering.AngVel, 0.1, kDefaultSteeringWheelRateRadps);

    int gear = (autonomous || preparing_auto) && gear_fresh
        ? s_control_snapshot.gear_command : kGearPark;
    if ((emergency || !control_fresh) && fabs(Vehicle.v) >= 0.1) {
        gear = kGearDrive;
    }
    const int want_drive = gear == kGearDrive || gear == kGearReverse;
    const double dt_safe = dt > 1e-6 ? dt : 0.01;
    const double engine_rpm = PowerTrain.IF.Engine_rotv * 60.0 / (2.0 * M_PI);
    const int shift_cooldown_complete =
        s_race_last_shift_sec < 0.0 ||
        SimCore.Time - s_race_last_shift_sec >= kRaceShiftCooldownSec;
    if (RaceFixedForwardGear() == 0 && active_drive &&
        gear == kGearDrive && s_race_shift_phase == 0 &&
        shift_cooldown_complete) {
        if (s_race_clutch_launch_complete &&
            engine_rpm >= kRaceUpshiftRpm &&
            s_race_forward_gear < kRaceMaximumForwardGear &&
            target_speed > fabs(Vehicle.v) && requested_accel > 0.0) {
            s_race_shift_target_gear = s_race_forward_gear + 1;
            s_race_shift_phase = 1;
            Log("Race adapter upshift requested: gear=%d->%d rpm=%.0f speed=%.2f\n",
                s_race_forward_gear, s_race_shift_target_gear,
                engine_rpm, Vehicle.v);
        } else if (engine_rpm <= kRaceDownshiftRpm && s_race_forward_gear > 1) {
            s_race_shift_target_gear = s_race_forward_gear - 1;
            s_race_shift_phase = 1;
            Log("Race adapter downshift requested: gear=%d->%d rpm=%.0f speed=%.2f\n",
                s_race_forward_gear, s_race_shift_target_gear,
                engine_rpm, Vehicle.v);
        }
    }
    const int shift_in_progress = s_race_shift_phase != 0;
    const int anti_stall_clutch_release =
        active_drive && want_drive && engine_rpm < kRaceClutchLaunchRpm;
    const int terminal_clutch_release =
        active_drive && target_speed < 2.0 && requested_accel < 0.0 &&
        fabs(Vehicle.v) < 2.5;
    if (!want_drive || !active_drive || target_speed <= 0.05 ||
        terminal_clutch_release || anti_stall_clutch_release) {
        s_race_clutch_launch_complete = 0;
    } else if (fabs(Vehicle.v) >= kRaceClutchLaunchCompleteSpeedMps &&
               s_clutch_position <= 0.05) {
        s_race_clutch_launch_complete = 1;
    }
    const int couple_drivetrain = !shift_in_progress &&
        want_drive && active_drive && target_speed > 0.05 &&
        !terminal_clutch_release && !anti_stall_clutch_release &&
        (s_race_clutch_launch_complete ||
         (requested_accel > 0.0 && engine_rpm >= kRaceClutchLaunchRpm));
    const double desired_clutch = s_race_shift_phase == 1
        ? 1.0 : (couple_drivetrain || s_race_shift_phase == 2 ? 0.0 : 1.0);
    const double rate = s_race_shift_phase == 1
        ? 8.0
        : (s_race_shift_phase == 2
               ? 4.0
               : (couple_drivetrain ? RaceClutchCoupleRatePerSec() : 20.0));
    const double step = rate * dt_safe;

    if (s_clutch_position > desired_clutch) {
        s_clutch_position = fmax(desired_clutch, s_clutch_position - step);
    } else {
        s_clutch_position = fmin(desired_clutch, s_clutch_position + step);
    }

    if (s_race_shift_phase == 1 && s_clutch_position >= 0.95) {
        s_race_forward_gear = s_race_shift_target_gear;
        s_race_shift_phase = 2;
    } else if (s_race_shift_phase == 2 && s_clutch_position <= 0.05) {
        s_race_shift_phase = 0;
        s_race_last_shift_sec = SimCore.Time;
        Log("Race adapter shift completed: gear=%d rpm=%.0f speed=%.2f\n",
            s_race_forward_gear, engine_rpm, Vehicle.v);
    }

    if (shift_in_progress) {
        VehicleControl.Gas = 0.0;
    }

    VehicleControl.Clutch = ClampValue(s_clutch_position, 0.0, 1.0);
    if (gear == kGearPark && fabs(Vehicle.v) < 0.1) {
        s_race_forward_gear = RaceInitialForwardGear();
        s_race_shift_target_gear = s_race_forward_gear;
        s_race_shift_phase = 0;
        VehicleControl.GearNo = 0;
        VehicleControl.BrakePark = 1.0;
    } else if (gear == kGearReverse) {
        VehicleControl.GearNo = -1;
        VehicleControl.BrakePark = 0.0;
    } else if (gear == kGearDrive) {
        VehicleControl.GearNo = s_race_forward_gear;
        VehicleControl.BrakePark = 0.0;
    } else {
        VehicleControl.GearNo = 0;
        VehicleControl.BrakePark = 0.0;
    }

    DrivMan.OperatorActive = 1;
    DrivMan.OperationState_trg = OperState_Driving;
    DrivMan.UserDriverActive = autonomous ? 1 : 0;
    DrivMan.DriverActive = 0;

    s_race_viz.enabled = 1.0;
    s_race_viz.control_mode = s_actual_control_mode;
    s_race_viz.requested_control_mode = requested_control_mode;
    s_race_viz.gear_report = CurrentGearReport();
    s_race_viz.engaged = engaged;
    s_race_viz.emergency = emergency;
    s_race_viz.command_age_sec = control_fresh ? fmax(0.0, command_age) : 1.0;
    s_race_viz.apply_age_sec = control_fresh ? fmax(0.0, command_age) : 1.0;
    s_race_viz.target_speed_mps = target_speed;
    s_race_viz.target_accel_mps2 = requested_accel;
    s_race_viz.actual_speed_mps = Vehicle.v;
    s_race_viz.snapshot_sequence = s_control_snapshot.snapshot_sequence;
    tROS2RaceSystemState system_state{};
    if (ROS2Bridge_GetRaceSystemState(&system_state)) {
        s_race_viz.operation_mode = system_state.operation_mode;
        s_race_viz.control_enabled = system_state.control_enabled;
        s_race_viz.mrm_state = system_state.mrm_state;
    }

    if (++s_debug_log_counter >= 100) {
        Log("Race adapter: mode=%d requested=%d request_seq=%llu consumed_seq=%llu preparing_auto=%d handover_ready=%d drive_ready=%d drive_stable=%d drive_ready_age=%.3f localization=%d fresh_control=%d fresh_gear=%d fresh_emergency=%d fresh_engage=%d engaged=%d emergency=%d cmd_seq=%llu cmd_stamp=%.3f ros_rx=%.3f apply_age=%.3f target_v=%.2f target_a=%.2f actual_v=%.2f command_tire=%.3f actual_tire=%.3f steer_proxy=%.3f steer_wheel=%.3f pitch=%.3f uphill_gas=%.3f gas=%.2f brake=%.2f clutch=%.2f clutch_latched=%d terminal_clutch=%d gear_cmd=%d gear_report=%d gear=%d pt_gas=%.2f pt_brake=%.2f pt_clutch=%.2f pt_gear_trg=%d pt_gear=%d pt_oper=%d engine_rpm=%.0f\n",
            s_actual_control_mode,
            requested_control_mode,
            static_cast<unsigned long long>(s_control_request_sequence),
            static_cast<unsigned long long>(s_consumed_auto_request_sequence),
            preparing_auto,
            s_race_vehicle_handover_ready,
            drive_stage_ready,
            drive_stage_stable,
            s_race_drive_ready_since_sec >= 0.0
                ? SimCore.Time - s_race_drive_ready_since_sec : -1.0,
            ROS2Bridge_IsLocalizationInitialized(),
            control_fresh,
            gear_fresh,
            emergency_fresh,
            engage_fresh,
            engaged,
            emergency,
            static_cast<unsigned long long>(s_control_snapshot.control.sequence),
            s_control_snapshot.control.command_stamp_sec,
            s_control_snapshot.control.receipt_ros_time_sec,
            command_age,
            target_speed,
            requested_accel,
            Vehicle.v,
            tire_angle,
            CurrentFrontTireSteerAngle(),
            Vehicle.Steering.Ang / steering_ratio,
            VehicleControl.Steering.Ang,
            Vehicle.Pitch,
            uphill_gas_compensation,
            VehicleControl.Gas, VehicleControl.Brake,
            VehicleControl.Clutch, s_race_clutch_launch_complete,
            terminal_clutch_release,
            gear,
            CurrentGearReport(),
            VehicleControl.GearNo,
            PowerTrain.IF.Gas,
            PowerTrain.IF.Brake,
            PowerTrain.IF.Clutch,
            PowerTrain.IF.GearNoTrg,
            PowerTrain.IF.GearNo,
            PowerTrain.IF.OperationState,
            PowerTrain.IF.Engine_rotv * 60.0 / (2.0 * M_PI));
        s_debug_log_counter = 0;
    }

    return 0;
}

/*
 * User_Brake_Calc ()
 *
 * called
 * - in RT context
 * - after Brake_Calc() in Vhcl_Calc()
 */

int
User_Brake_Calc(double dt)
{
    /* Modify the total brake torque from the brake system model Brake.Trq_tot[]
       or the target drive source torque from the brake control unit
       Brake.HydBrakeCU_IF.Trq_DriveSrc_trg[]
    */

    return 0;
}

/*
 * User_Traffic_Calc ()
 *
 * called
 * - in RT context
 * - after Traffic_Calc()
 */

int
User_Traffic_Calc(double dt)
{
    if (SimCore.State != SCState_Simulate) {
        return 0;
    }

    return 0;
}

/*
 * User_Calc ()
 *
 * called in RT context
 */

int
User_Calc(double dt)
{
    /* Starting with CM 6.0 User_Calc() will be invoked in EVERY simulation
       state. Uncomment the following line in order to restore the behaviour
       of CM 5.1 and earlier. */
    /*if (!UserCalcCalledByAppTestRunCalc) return 0;*/

    ApplyConfiguredTimeAcceleration();
    if (ROS2Bridge_UseRCSensorSuite()) {
        if (SimCore.State == SCState_Simulate) {
            CaptureRCLidarSector();
            TriggerRCLidarSector();
        }
    } else {
        PublishLidarFromSensor();
    }

    return 0;
}

/*
 * User_Check_IsIdle ()
 *
 * Checking, if the simulation model is in idle conditions (stand still,
 * steering wheel angle zero, clutch pedal pressed, ...).
 * If reached idle state, the calculation of vehicle model and driving
 * maneuvers is stopped.
 * Ready for start new simulation.
 *
 * Return:
 * 1  idle state reached
 * 0  else
 *
 * Call:
 * - in main task, in the main loop
 * - pay attention to realtime condition
 * - while SimCore.State==SCState_EndIdleGet
 */

int
User_Check_IsIdle(int IsIdle)
{
    double val;

    /*** ECU / car model signals */

    /* vehicle and wheels: stand still */
    val = 0.5 * kmh2ms;
    if (Vehicle.v > val || fabs(Vehicle.Wheel[0]->vBelt) > val || fabs(Vehicle.Wheel[1]->vBelt) > val
        || fabs(Vehicle.Wheel[2]->vBelt) > val || fabs(Vehicle.Wheel[3]->vBelt) > val) {
        IsIdle = 0;
    }

    /* SteerAngle: drive straight forward position */
    val = 1.0 * deg2rad;
    if (Vehicle.Steering.Ang > val || Vehicle.Steering.Ang < -val) {
        IsIdle = 0;
    }

    return IsIdle;
}

/*
 * User_Out ()
 *
 * Assigns model quantities to variables of the i/o vector
 *
 * call:
 * - in the main loop
 * - pay attention to realtime condition
 * - just before IO_Out();
 */

void
User_Out(unsigned const CycleNo)
{

    if (SimCore.State != SCState_Simulate) {
        return;
    }
}

/*
 * User_ApoMsg_Eval ()
 *
 * Communication between the application and connected GUIs.
 * Evaluate messages from GUIs
 *
 * Call:
 * - in the main loop
 * - pay attention to realtime condition
 * - near the end of the main loop, if the function SimCore_ApoMsg_Eval()
 *    skips the message
 *
 * Return:
 *   0 : message evaluated
 *  -1 : message not handled
 */

int
User_ApoMsg_Eval(int Ch, char *Msg, int len, int who)
{
    if (Ch == ApoCh_CarMaker) {
#if defined(CM_HIL)
        /*** Fail Safe Tester */
        if (FST_ApoMsgEval(Ch, Msg, len) <= 0) {
            return 0;
        }
#endif
    }

    return -1;
}

/*
 * User_ApoMsg_Send ()
 *
 * Communication between the application and connected GUIs.
 * Sends messages to GUIs
 *
 * Call:
 * - near the end of the main loop, in MainThread_FinishCycle()
 * - pay attention to realtime condition
 */

void
User_ApoMsg_Send(double T, unsigned const CycleNo)
{
}

/*
 * User_ShutDown ()
 *
 * Prepare application for shut down
 *
 * Call:
 * - at end of program
 * - no realtime conditions
 */

int
User_ShutDown(int ShutDownForced)
{
    int IsDown = 0;
    static int bridge_cleaned = 0;

    if (!bridge_cleaned) {
        ResetRoadEval();
        ROS2Bridge_Cleanup();
        bridge_cleaned = 1;
        Log("ROS2 bridge cleaned up\n");
    }

    /* Prepare application for shutdown and return that
       shutdown conditions are reached */
    if (1) {
        IsDown = 1;
    }

    return IsDown;
}

/*
 * User_End ()
 *
 * End all models of the user module
 *
 * Call:
 * - one times at end of program
 * - no realtime conditions
 */

int
User_End(void)
{
    return 0;
}

/*
 * User_Cleanup ()
 *
 * Cleanup function of the User module
 *
 * Call:
 * - one times at end of program, just before exit
 * - no realtime conditions
 */

void
User_Cleanup(void)
{
}

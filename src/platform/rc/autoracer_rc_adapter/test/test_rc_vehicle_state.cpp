#include "autoracer_rc_adapter/rc_vehicle_state.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace autoracer_rc_adapter
{
namespace
{

TEST(RcVehicleState, ReportsOnlyFirmwareObservableControlModes) {
  ChassisFeedback feedback;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kNoCommand);

  feedback.status_bits = kRcStatusAutoEnabled;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kAutonomous);

  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusRcOverrideActive;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kManual);
}

TEST(RcVehicleState, DoesNotReportBlockedAutomaticCommandsAsAutonomous) {
  ChassisFeedback feedback;
  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusCommandTimeout;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kNoCommand);

  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusStopOverrideActive;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kNoCommand);

  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusFaultLatched;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kNoCommand);

  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusHallFault;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kAutonomous);

  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusRcInputFault;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kNoCommand);

  feedback.status_bits = kRcStatusAutoEnabled | kRcStatusFrameErrorSeen;
  EXPECT_EQ(
    reported_control_mode(feedback),
    ReportedControlMode::kNoCommand);
}

TEST(RcVehicleState, SeparatesLiveFaultSourcesFromHistoricalLatch) {
  ChassisFeedback feedback;
  EXPECT_FALSE(has_latched_chassis_fault(feedback));
  EXPECT_FALSE(has_live_chassis_fault(feedback));

  feedback.status_bits = kRcStatusFaultLatched;
  EXPECT_TRUE(has_latched_chassis_fault(feedback));
  EXPECT_FALSE(has_live_chassis_fault(feedback));

  feedback.status_bits = kRcStatusHallFault;
  EXPECT_FALSE(has_latched_chassis_fault(feedback));
  EXPECT_FALSE(has_live_chassis_fault(feedback));

  feedback.status_bits = kRcStatusRcInputFault;
  EXPECT_TRUE(has_live_chassis_fault(feedback));

  feedback.status_bits = kRcStatusFrameErrorSeen;
  EXPECT_FALSE(has_live_chassis_fault(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusHallFault |
    kRcStatusRcInputFault | kRcStatusFrameErrorSeen;
  EXPECT_TRUE(has_latched_chassis_fault(feedback));
  EXPECT_TRUE(has_live_chassis_fault(feedback));
}

TEST(RcVehicleState, PermitsClearOnlyAfterZeroStreamOwnsTheChassis) {
  ChassisFeedback feedback;
  EXPECT_FALSE(fault_clear_is_permitted(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusAutoEnabled;
  EXPECT_TRUE(fault_clear_is_permitted(feedback));

  feedback.status_bits |= kRcStatusCommandTimeout;
  EXPECT_FALSE(fault_clear_is_permitted(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusAutoEnabled |
    kRcStatusRcOverrideActive;
  EXPECT_FALSE(fault_clear_is_permitted(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusAutoEnabled |
    kRcStatusStopOverrideActive;
  EXPECT_FALSE(fault_clear_is_permitted(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusAutoEnabled |
    kRcStatusHallFault;
  EXPECT_TRUE(fault_clear_is_permitted(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusAutoEnabled |
    kRcStatusRcInputFault;
  EXPECT_FALSE(fault_clear_is_permitted(feedback));

  feedback.status_bits = kRcStatusFaultLatched | kRcStatusAutoEnabled |
    kRcStatusFrameErrorSeen;
  EXPECT_TRUE(fault_clear_is_permitted(feedback));
}

TEST(RcVehicleState, ExposesSteeringOnlyWhenFirmwareMarksEstimateValid) {
  ChassisFeedback feedback;
  EXPECT_FALSE(steering_estimate_is_valid(feedback));

  feedback.status_bits = kRcStatusSteeringEstimateValid;
  EXPECT_TRUE(steering_estimate_is_valid(feedback));

  feedback.status_bits =
    kRcStatusSteeringEstimateValid | kRcStatusSteeringIsMeasured;
  EXPECT_TRUE(steering_estimate_is_valid(feedback));
}

ChassisFeedback esc_feedback()
{
  ChassisFeedback feedback;
  feedback.esc_pwm_us = 1500U;
  feedback.status_bits = kRcStatusEscFe32Fresh | kRcStatusEscRpmRawValid |
    kRcStatusEscSpeedCalibrationValid;
  return feedback;
}

TEST(RcVehicleState, PublishesEscStandstillDuringStartupAndBraking) {
  auto feedback = esc_feedback();
  feedback.status_bits |= kRcStatusEscStandstillConfirmed;
  EXPECT_EQ(velocity_feedback_state(feedback),
    VelocityFeedbackState::kConfirmedStandstill);
  // A current ESC stop remains observable after a nonzero command is sent.
  EXPECT_TRUE(velocity_report_is_publishable(feedback));
  // Hall diagnostics and ADC-valid bit do not affect the primary speed.
  feedback.status_bits |= kRcStatusHallFault | kRcStatusHallSpeedValid |
    kRcStatusBatteryValid;
  feedback.hall_speed_mmps = 900;
  EXPECT_TRUE(velocity_report_is_publishable(feedback));
}

TEST(RcVehicleState, AcceptsRecordedEscStandstillWithoutHallDependency) {
  auto feedback = esc_feedback();
  feedback.status_flags = 0x4AU;
  feedback.status_bits = 0x81781906UL;
  EXPECT_EQ(velocity_feedback_state(feedback),
    VelocityFeedbackState::kConfirmedStandstill);
  EXPECT_TRUE(velocity_report_is_publishable(feedback));
}

TEST(RcVehicleState, WaitsForStopConfirmationAfterFreshZeroRpm) {
  auto feedback = esc_feedback();
  feedback.status_bits |= kRcStatusEscSpeedMagnitudeValid;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kUnavailable);
  feedback.status_bits |= kRcStatusVehicleDirectionKnown;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kUnavailable);
  EXPECT_FALSE(velocity_report_is_publishable(feedback));
}

TEST(RcVehicleState, RequiresDirectionForEscMotionButNotStandstill) {
  auto feedback = esc_feedback();
  feedback.status_bits |= kRcStatusEscSpeedMagnitudeValid;
  feedback.esc_speed_mps = 0.5;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kUnavailable);
  feedback.status_bits |= kRcStatusVehicleDirectionKnown;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kMeasuredMotion);
  feedback.esc_speed_mps = -0.5;
  EXPECT_TRUE(velocity_report_is_publishable(feedback));
  feedback.status_bits |= kRcStatusEscStandstillConfirmed;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kInconsistent);
  feedback.esc_speed_mps = 0.0;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kInconsistent);
  feedback.status_bits &= ~kRcStatusEscSpeedMagnitudeValid;
  EXPECT_EQ(velocity_feedback_state(feedback), VelocityFeedbackState::kConfirmedStandstill);
}

TEST(RcVehicleState, RejectsStaleUncalibratedAndLegacySpeedFeedback) {
  auto feedback = esc_feedback();
  feedback.status_bits |= kRcStatusEscStandstillConfirmed;
  const auto valid_bits = feedback.status_bits;
  for (const auto missing : {kRcStatusEscFe32Fresh, kRcStatusEscRpmRawValid,
    kRcStatusEscSpeedCalibrationValid})
  {
    feedback.status_bits = valid_bits & ~missing;
    EXPECT_FALSE(velocity_report_is_publishable(feedback));
  }
  // Legacy A1: ADC voltage occupies the field now carrying PWM.
  feedback.status_bits = kRcStatusEscStandstillConfirmed;
  feedback.esc_pwm_us = 12150U;
  EXPECT_FALSE(velocity_report_is_publishable(feedback));
}

TEST(RcVehicleState, EnforcesLogicalDirectionWithoutInventingGearHardware) {
  EXPECT_TRUE(logical_gear_allows_speed(LogicalGear::kDrive, 0.5));
  EXPECT_TRUE(logical_gear_allows_speed(LogicalGear::kDrive, 0.0));
  EXPECT_FALSE(logical_gear_allows_speed(LogicalGear::kDrive, -0.5));

  EXPECT_TRUE(logical_gear_allows_speed(LogicalGear::kReverse, -0.5));
  EXPECT_TRUE(logical_gear_allows_speed(LogicalGear::kReverse, 0.0));
  EXPECT_FALSE(logical_gear_allows_speed(LogicalGear::kReverse, 0.5));

  EXPECT_TRUE(logical_gear_allows_speed(LogicalGear::kPark, 0.0));
  EXPECT_FALSE(logical_gear_allows_speed(LogicalGear::kPark, 0.5));
  EXPECT_FALSE(logical_gear_allows_speed(LogicalGear::kPark, -0.5));

  EXPECT_TRUE(logical_gear_allows_speed(LogicalGear::kNeutral, -0.0));
  EXPECT_FALSE(logical_gear_allows_speed(LogicalGear::kNeutral, 0.5));
  EXPECT_FALSE(logical_gear_allows_speed(LogicalGear::kNeutral, -0.5));
}

TEST(RcVehicleState, RequiresFreshClearEmergencyStatus) {
  EmergencyStatusMonitor monitor(250);
  EXPECT_FALSE(monitor.fresh_and_clear(0));

  monitor.observe(false, 1000);
  EXPECT_FALSE(monitor.active());
  EXPECT_TRUE(monitor.fresh_and_clear(1000));
  EXPECT_TRUE(monitor.fresh_and_clear(1250));
  EXPECT_FALSE(monitor.fresh_and_clear(1251));
  EXPECT_FALSE(monitor.fresh_and_clear(999));

  monitor.observe(true, 1300);
  EXPECT_TRUE(monitor.active());
  EXPECT_FALSE(monitor.fresh_and_clear(1300));

  monitor.observe(false, 1400);
  EXPECT_FALSE(monitor.active());
  EXPECT_TRUE(monitor.fresh_and_clear(1400));
  EXPECT_THROW((void)EmergencyStatusMonitor(0), std::invalid_argument);
}

TEST(RcVehicleState, GivesInitialEscAcquisitionADeadline) {
  EscFeedbackMonitor monitor(1500, 250);
  EXPECT_EQ(
    monitor.observe(false, 0),
    EscFeedbackDecision::kNotRequired);

  monitor.note_effective_command(0.5, 100);
  EXPECT_EQ(
    monitor.observe(false, 100),
    EscFeedbackDecision::kAcquiring);
  EXPECT_EQ(
    monitor.observe(false, 1599),
    EscFeedbackDecision::kAcquiring);
  EXPECT_EQ(
    monitor.observe(false, 1600),
    EscFeedbackDecision::kFault);
}

TEST(RcVehicleState, FailsClosedWhenAcquiredEscFeedbackIsLost) {
  EscFeedbackMonitor monitor(1500, 250);
  monitor.note_effective_command(-0.5, 100);
  EXPECT_EQ(
    monitor.observe(true, 800),
    EscFeedbackDecision::kValid);
  EXPECT_EQ(
    monitor.observe(false, 850),
    EscFeedbackDecision::kAcquiring);
  EXPECT_EQ(
    monitor.observe(true, 900),
    EscFeedbackDecision::kValid);
  EXPECT_EQ(
    monitor.observe(false, 950),
    EscFeedbackDecision::kAcquiring);
  EXPECT_EQ(
    monitor.observe(false, 1199),
    EscFeedbackDecision::kAcquiring);
  EXPECT_EQ(
    monitor.observe(false, 1200),
    EscFeedbackDecision::kFault);

  monitor.note_effective_command(0.0, 900);
  EXPECT_EQ(
    monitor.observe(false, 5000),
    EscFeedbackDecision::kNotRequired);

  monitor.note_effective_command(0.5, 5100);
  monitor.note_effective_command(-0.5, 5200);
  EXPECT_EQ(
    monitor.observe(false, 6699),
    EscFeedbackDecision::kAcquiring);
  EXPECT_EQ(
    monitor.observe(false, 6700),
    EscFeedbackDecision::kFault);

  monitor.reset();
  EXPECT_EQ(
    monitor.observe(false, 9000),
    EscFeedbackDecision::kNotRequired);
  EXPECT_THROW((void)EscFeedbackMonitor(-1, 250), std::invalid_argument);
  EXPECT_THROW((void)EscFeedbackMonitor(1500, 0), std::invalid_argument);
}

TEST(RcVehicleState, SendsManualStopOnlyForAStillUnstoppedCommandPath) {
  EXPECT_FALSE(manual_stop_is_required(false, false, false));
  EXPECT_TRUE(manual_stop_is_required(true, false, false));
  EXPECT_TRUE(manual_stop_is_required(false, true, false));
  EXPECT_TRUE(manual_stop_is_required(true, true, false));
  EXPECT_FALSE(manual_stop_is_required(true, true, true));
}

} // namespace
} // namespace autoracer_rc_adapter

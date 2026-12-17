#pragma once

#include <cstdint>

namespace hooke2
{
// Preserve the receipt times of the values actually used, even if a new
// subscription callback runs before the CAN timer sends the cached command.
struct CommandAge
{
  std::int64_t control_ns{};
  std::int64_t actuation_ns{};
  bool uses_actuation{false};
  bool ready{false};

  bool expired(std::int64_t now_ns, int timeout_ms) const
  {
    const auto stale = [=](std::int64_t stamp) {
      return stamp < 0 || now_ns < stamp || timeout_ms < 0 ||
             now_ns - stamp > static_cast<std::int64_t>(timeout_ms) * 1000000;
    };
    return !ready || stale(control_ns) || (uses_actuation && stale(actuation_ns));
  }
};

// A stale command can only retain an already active path for braking.
// Every manual transition, override or feedback fault cancels the request.
inline bool allow_command_path(
  bool requested, bool active, bool override_active, bool fault,
  std::int64_t report_age_ns, bool stopping)
{
  return requested && !override_active && !fault && report_age_ns >= 0 &&
         report_age_ns <= 1000000000 && (active || !stopping);
}

template<class Throttle, class Brake>
void inhibit_drive(Throttle & throttle, Brake & brake, double stop_pedal)
{
  throttle.throttle_pedal_target = 0.0;
  throttle.throttle_acc = 0.0;
  throttle.vel_target = 0.0;
  brake.brake_pedal_target = stop_pedal;
  brake.aeb_en_ctrl = Brake::AEB_EN_CTRL_ENABLE_AEB;
}
}  // namespace hooke2

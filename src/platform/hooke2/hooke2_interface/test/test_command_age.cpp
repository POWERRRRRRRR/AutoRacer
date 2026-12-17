#include <hooke2_interface/command_age.hpp>

#include <cassert>

struct Throttle
{
  double throttle_pedal_target{0.3};
  double throttle_acc{1.2};
  double vel_target{2.5};
};
struct Brake
{
  enum { AEB_EN_CTRL_ENABLE_AEB = 1 };
  int aeb_en_ctrl{0};
  double brake_pedal_target{0.0};
};

int main()
{
  constexpr std::int64_t start = 1700000000000000000LL;
  constexpr auto deadline = start + 1000000000;
  hooke2::CommandAge cache;
  assert(cache.expired(start, 1000));
  cache = {start, 0, false, true};
  assert(!cache.expired(deadline, 1000));
  assert(cache.expired(deadline + 1, 1000));
  assert(cache.expired(start - 1, 1000));
  assert(cache.expired(start, -1));
  assert(cache.expired(start + 1, 0));
  cache = {deadline, start, true, true};
  assert(!cache.expired(deadline, 1000));
  assert(cache.expired(deadline + 1, 1000));
  cache = {start, deadline, true, true};
  assert(cache.expired(deadline + 1, 1000));
  using hooke2::allow_command_path;
  assert(!allow_command_path(false, false, false, false, 0, false));
  assert(!allow_command_path(false, true, false, false, 0, false));
  assert(!allow_command_path(true, true, true, false, 0, false));
  assert(!allow_command_path(true, true, false, true, 0, false));
  assert(!allow_command_path(true, true, false, false, -1, false));
  assert(!allow_command_path(true, true, false, false, 1000000001, false));
  assert(!allow_command_path(true, false, false, false, 0, true));
  assert(allow_command_path(true, false, false, false, 1000000000, false));
  assert(allow_command_path(true, true, false, false, 0, true));
  Throttle throttle;
  Brake brake;
  hooke2::inhibit_drive(throttle, brake, 0.7);
  assert(throttle.throttle_pedal_target == 0 && throttle.throttle_acc == 0 && throttle.vel_target == 0);
  assert(brake.brake_pedal_target == 0.7 && brake.aeb_en_ctrl == Brake::AEB_EN_CTRL_ENABLE_AEB);
}

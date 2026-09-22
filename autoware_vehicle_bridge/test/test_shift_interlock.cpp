#include "autoware_vehicle_bridge/shift_interlock.hpp"

#include <cassert>
#include <cmath>

using autoware_vehicle_bridge::ShiftDirection;
using autoware_vehicle_bridge::ShiftInterlock;
using autoware_vehicle_bridge::ShiftInterlockConfig;
using autoware_vehicle_bridge::ShiftInterlockInput;
using autoware_vehicle_bridge::ShiftPhase;

namespace
{

constexpr int64_t ms(const int64_t value) { return value * 1000000; }

ShiftInterlockInput input(
  const int64_t time_ms, const ShiftDirection desired, const ShiftDirection actual,
  const double raw_speed, const double control_velocity, const bool shifting = false)
{
  return {ms(time_ms), desired, actual, raw_speed, control_velocity, shifting, true};
}

}  // namespace

int main()
{
  ShiftInterlockConfig config;
  config.stop_speed_mps = 0.02;
  config.direction_deadband_mps = 0.01;
  config.stop_hold_ns = ms(300);
  config.gear_stable_ns = ms(200);
  config.shift_timeout_ns = ms(3000);
  config.release_ns = ms(500);
  ShiftInterlock interlock(config);

  // Matching drive command passes through.
  auto d = interlock.update(input(100, ShiftDirection::FORWARD, ShiftDirection::FORWARD, 0.5, 0.5));
  assert(d.phase == ShiftPhase::PASS_THROUGH);
  assert(!d.hold_brake);

  // A reverse control velocity while the requested/actual gear is DRIVE is blocked immediately.
  d = interlock.update(input(120, ShiftDirection::FORWARD, ShiftDirection::FORWARD, 0.08, -0.1));
  assert(d.phase == ShiftPhase::BRAKE_TO_STOP);
  assert(d.hold_brake);
  assert(d.output_direction == ShiftDirection::FORWARD);

  // A new REVERSE request remains in the current gear while braking to a stable stop.
  d = interlock.update(input(140, ShiftDirection::BACKWARD, ShiftDirection::FORWARD, 0.08, -0.1));
  assert(d.phase == ShiftPhase::BRAKE_TO_STOP);
  assert(d.output_direction == ShiftDirection::FORWARD);
  d = interlock.update(input(200, ShiftDirection::BACKWARD, ShiftDirection::FORWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::BRAKE_TO_STOP);
  d = interlock.update(input(499, ShiftDirection::BACKWARD, ShiftDirection::FORWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::BRAKE_TO_STOP);
  d = interlock.update(input(500, ShiftDirection::BACKWARD, ShiftDirection::FORWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::WAIT_GEAR_FEEDBACK);
  assert(d.hold_brake);

  // The requested gear is sent with zero propulsion and brake held.
  d = interlock.update(input(520, ShiftDirection::BACKWARD, ShiftDirection::FORWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::WAIT_GEAR_FEEDBACK);
  assert(d.output_direction == ShiftDirection::BACKWARD);
  assert(d.hold_brake);

  // Gear feedback must be stable before a ramped release.
  d = interlock.update(input(600, ShiftDirection::BACKWARD, ShiftDirection::BACKWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::WAIT_GEAR_FEEDBACK);
  d = interlock.update(input(799, ShiftDirection::BACKWARD, ShiftDirection::BACKWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::WAIT_GEAR_FEEDBACK);
  d = interlock.update(input(800, ShiftDirection::BACKWARD, ShiftDirection::BACKWARD, 0.01, -0.1));
  assert(d.phase == ShiftPhase::RELEASE);
  assert(!d.hold_brake);
  assert(d.release_scale == 0.0);
  d = interlock.update(input(1050, ShiftDirection::BACKWARD, ShiftDirection::BACKWARD, 0.1, -0.1));
  assert(d.phase == ShiftPhase::RELEASE);
  assert(std::abs(d.release_scale - 0.5) < 1e-9);
  d = interlock.update(input(1300, ShiftDirection::BACKWARD, ShiftDirection::BACKWARD, 0.2, -0.1));
  assert(d.release_scale == 1.0);
  d = interlock.update(input(1320, ShiftDirection::BACKWARD, ShiftDirection::BACKWARD, 0.2, -0.1));
  assert(d.phase == ShiftPhase::PASS_THROUGH);
  assert(!d.hold_brake);

  return 0;
}

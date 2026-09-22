#ifndef AUTOWARE_VEHICLE_BRIDGE__SHIFT_INTERLOCK_HPP_
#define AUTOWARE_VEHICLE_BRIDGE__SHIFT_INTERLOCK_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace autoware_vehicle_bridge
{

enum class ShiftDirection : uint8_t
{
  UNKNOWN,
  NEUTRAL,
  FORWARD,
  BACKWARD,
};

enum class ShiftPhase : uint8_t
{
  PASS_THROUGH,
  BRAKE_TO_STOP,
  WAIT_GEAR_FEEDBACK,
  RELEASE,
};

struct ShiftInterlockConfig
{
  double stop_speed_mps{0.02};
  double direction_deadband_mps{0.01};
  int64_t stop_hold_ns{300000000};
  int64_t gear_stable_ns{200000000};
  int64_t shift_timeout_ns{3000000000};
  int64_t release_ns{500000000};
};

struct ShiftInterlockInput
{
  int64_t now_ns{0};
  ShiftDirection desired_direction{ShiftDirection::UNKNOWN};
  ShiftDirection actual_direction{ShiftDirection::UNKNOWN};
  double raw_speed_mps{0.0};
  double control_velocity_mps{0.0};
  bool gear_shifting{false};
  bool vehicle_state_fresh{false};
};

struct ShiftInterlockDecision
{
  ShiftPhase phase{ShiftPhase::PASS_THROUGH};
  ShiftDirection output_direction{ShiftDirection::NEUTRAL};
  bool hold_brake{true};
  bool timed_out{false};
  double release_scale{0.0};
};

class ShiftInterlock
{
public:
  explicit ShiftInterlock(const ShiftInterlockConfig & config) : config_(config) {}

  ShiftInterlockDecision update(const ShiftInterlockInput & input)
  {
    const auto desired = sanitize_desired(input.desired_direction);
    const bool direction_conflict = control_direction_conflicts(
      input.control_velocity_mps, desired, config_.direction_deadband_mps);
    const bool actual_matches = input.vehicle_state_fresh &&
                                input.actual_direction == desired && !input.gear_shifting;

    if (phase_ == ShiftPhase::PASS_THROUGH &&
      (!actual_matches || direction_conflict))
    {
      enter_brake_to_stop(input.now_ns, desired);
    }

    if (phase_ != ShiftPhase::PASS_THROUGH && desired != target_direction_) {
      enter_brake_to_stop(input.now_ns, desired);
    }

    switch (phase_) {
      case ShiftPhase::PASS_THROUGH:
        return pass_through(desired);

      case ShiftPhase::BRAKE_TO_STOP: {
        if (!input.vehicle_state_fresh ||
          std::abs(input.raw_speed_mps) > config_.stop_speed_mps)
        {
          stopped_since_ns_ = 0;
        } else if (stopped_since_ns_ == 0) {
          stopped_since_ns_ = input.now_ns;
        } else if (input.now_ns - stopped_since_ns_ >= config_.stop_hold_ns) {
          phase_ = ShiftPhase::WAIT_GEAR_FEEDBACK;
          phase_started_ns_ = input.now_ns;
          gear_stable_since_ns_ = 0;
        }
        return hold_decision(safe_current_direction(input.actual_direction));
      }

      case ShiftPhase::WAIT_GEAR_FEEDBACK: {
        if (!input.vehicle_state_fresh ||
          std::abs(input.raw_speed_mps) > config_.stop_speed_mps)
        {
          enter_brake_to_stop(input.now_ns, desired);
          return hold_decision(safe_current_direction(input.actual_direction));
        }

        const bool timed_out =
          input.now_ns - phase_started_ns_ >= config_.shift_timeout_ns;
        if (actual_matches && !direction_conflict) {
          if (gear_stable_since_ns_ == 0) {
            gear_stable_since_ns_ = input.now_ns;
          } else if (input.now_ns - gear_stable_since_ns_ >= config_.gear_stable_ns) {
            phase_ = ShiftPhase::RELEASE;
            phase_started_ns_ = input.now_ns;
            return release_decision(0.0);
          }
        } else {
          gear_stable_since_ns_ = 0;
        }

        auto decision = hold_decision(target_direction_);
        decision.timed_out = timed_out;
        return decision;
      }

      case ShiftPhase::RELEASE: {
        if (!actual_matches || direction_conflict) {
          enter_brake_to_stop(input.now_ns, desired);
          return hold_decision(safe_current_direction(input.actual_direction));
        }

        if (config_.release_ns <= 0) {
          phase_ = ShiftPhase::PASS_THROUGH;
          return pass_through(desired);
        }
        const double scale = std::clamp(
          static_cast<double>(input.now_ns - phase_started_ns_) /
            static_cast<double>(config_.release_ns),
          0.0, 1.0);
        if (scale >= 1.0) {
          phase_ = ShiftPhase::PASS_THROUGH;
        }
        return release_decision(scale);
      }
    }

    enter_brake_to_stop(input.now_ns, desired);
    return hold_decision(ShiftDirection::NEUTRAL);
  }

  ShiftPhase phase() const { return phase_; }
  ShiftDirection target_direction() const { return target_direction_; }

private:
  static ShiftDirection sanitize_desired(const ShiftDirection direction)
  {
    return direction == ShiftDirection::UNKNOWN ? ShiftDirection::NEUTRAL : direction;
  }

  static ShiftDirection safe_current_direction(const ShiftDirection direction)
  {
    return direction == ShiftDirection::UNKNOWN ? ShiftDirection::NEUTRAL : direction;
  }

  static bool control_direction_conflicts(
    const double velocity, const ShiftDirection desired, const double deadband)
  {
    if (velocity > deadband) {
      return desired != ShiftDirection::FORWARD;
    }
    if (velocity < -deadband) {
      return desired != ShiftDirection::BACKWARD;
    }
    return false;
  }

  void enter_brake_to_stop(const int64_t now_ns, const ShiftDirection desired)
  {
    phase_ = ShiftPhase::BRAKE_TO_STOP;
    target_direction_ = desired;
    phase_started_ns_ = now_ns;
    stopped_since_ns_ = 0;
    gear_stable_since_ns_ = 0;
  }

  ShiftInterlockDecision pass_through(const ShiftDirection direction) const
  {
    return {ShiftPhase::PASS_THROUGH, direction, false, false, 1.0};
  }

  ShiftInterlockDecision hold_decision(const ShiftDirection direction) const
  {
    return {phase_, direction, true, false, 0.0};
  }

  ShiftInterlockDecision release_decision(const double scale) const
  {
    return {ShiftPhase::RELEASE, target_direction_, false, false, scale};
  }

  ShiftInterlockConfig config_;
  ShiftPhase phase_{ShiftPhase::PASS_THROUGH};
  ShiftDirection target_direction_{ShiftDirection::NEUTRAL};
  int64_t phase_started_ns_{0};
  int64_t stopped_since_ns_{0};
  int64_t gear_stable_since_ns_{0};
};

}  // namespace autoware_vehicle_bridge

#endif  // AUTOWARE_VEHICLE_BRIDGE__SHIFT_INTERLOCK_HPP_

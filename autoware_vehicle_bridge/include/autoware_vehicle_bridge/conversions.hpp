#ifndef AUTOWARE_VEHICLE_BRIDGE__CONVERSIONS_HPP_
#define AUTOWARE_VEHICLE_BRIDGE__CONVERSIONS_HPP_

#include <algorithm>
#include <cmath>

#include "autoware_control_msgs/msg/control.hpp"
#include "autoware_vehicle_msgs/msg/control_mode_report.hpp"
#include "autoware_vehicle_msgs/msg/gear_command.hpp"
#include "autoware_vehicle_msgs/msg/gear_report.hpp"
#include "autoware_vehicle_msgs/msg/steering_report.hpp"
#include "autoware_vehicle_msgs/msg/velocity_report.hpp"
#include "autoware_vehicle_bridge/shift_interlock.hpp"
#include "autonomous_proto_pb.hpp"
#include "autonomous_proto_utils.hpp"

namespace autoware_vehicle_bridge
{

inline double steer_angle_to_k(const double steer_angle, const double wheel_base)
{
  return std::tan(steer_angle) / wheel_base;
}

inline double k_to_steer_angle(const double k, const double wheel_base)
{
  return std::atan(k * wheel_base);
}

inline autonomous_proto::Control_Direction_Value gear_command_to_direction(const uint8_t gear)
{
  using GearCommand = autoware_vehicle_msgs::msg::GearCommand;
  switch (gear) {
    case GearCommand::DRIVE:
    case GearCommand::DRIVE_2:
    case GearCommand::DRIVE_3:
    case GearCommand::DRIVE_4:
    case GearCommand::DRIVE_5:
    case GearCommand::DRIVE_6:
    case GearCommand::DRIVE_7:
    case GearCommand::DRIVE_8:
    case GearCommand::DRIVE_9:
    case GearCommand::DRIVE_10:
    case GearCommand::DRIVE_11:
    case GearCommand::DRIVE_12:
    case GearCommand::DRIVE_13:
    case GearCommand::DRIVE_14:
    case GearCommand::DRIVE_15:
    case GearCommand::DRIVE_16:
    case GearCommand::DRIVE_17:
    case GearCommand::DRIVE_18:
    case GearCommand::LOW:
    case GearCommand::LOW_2:
      return autonomous_proto::Control_Direction_Value_forward;
    case GearCommand::REVERSE:
    case GearCommand::REVERSE_2:
      return autonomous_proto::Control_Direction_Value_backward;
    case GearCommand::NEUTRAL:
    case GearCommand::PARK:
    case GearCommand::NONE:
      return autonomous_proto::Control_Direction_Value_neutral;
    default:
      return autonomous_proto::Control_Direction_Value_unknown;
  }
}

inline autonomous_proto::Control_Direction_Value resolve_direction(const uint8_t gear)
{
  // GearCommand is authoritative; velocity is a speed magnitude on the chassis.
  const auto gear_direction = gear_command_to_direction(gear);
  if (gear_direction != autonomous_proto::Control_Direction_Value_unknown) {
    return gear_direction;
  }
  return autonomous_proto::Control_Direction_Value_neutral;
}

inline ShiftDirection gear_command_to_shift_direction(const uint8_t gear)
{
  const auto direction = gear_command_to_direction(gear);
  switch (direction) {
    case autonomous_proto::Control_Direction_Value_forward:
      return ShiftDirection::FORWARD;
    case autonomous_proto::Control_Direction_Value_backward:
      return ShiftDirection::BACKWARD;
    case autonomous_proto::Control_Direction_Value_neutral:
      return ShiftDirection::NEUTRAL;
    default:
      return ShiftDirection::UNKNOWN;
  }
}

inline ShiftDirection gear_mode_to_shift_direction(
  const autonomous_proto::VehicleState_Gear_Mode gear)
{
  switch (gear) {
    case autonomous_proto::VehicleState_Gear_Mode_D:
      return ShiftDirection::FORWARD;
    case autonomous_proto::VehicleState_Gear_Mode_R:
    case autonomous_proto::VehicleState_Gear_Mode_r_spin:
      return ShiftDirection::BACKWARD;
    case autonomous_proto::VehicleState_Gear_Mode_N:
    case autonomous_proto::VehicleState_Gear_Mode_P:
    case autonomous_proto::VehicleState_Gear_Mode_halt:
    case autonomous_proto::VehicleState_Gear_Mode_spin:
      return ShiftDirection::NEUTRAL;
    default:
      return ShiftDirection::UNKNOWN;
  }
}

inline autonomous_proto::Control_Direction_Value shift_direction_to_proto(
  const ShiftDirection direction)
{
  switch (direction) {
    case ShiftDirection::FORWARD:
      return autonomous_proto::Control_Direction_Value_forward;
    case ShiftDirection::BACKWARD:
      return autonomous_proto::Control_Direction_Value_backward;
    case ShiftDirection::NEUTRAL:
    case ShiftDirection::UNKNOWN:
    default:
      return autonomous_proto::Control_Direction_Value_neutral;
  }
}

inline double gear_mode_to_velocity_sign(const autonomous_proto::VehicleState_Gear_Mode gear)
{
  switch (gear) {
    case autonomous_proto::VehicleState_Gear_Mode_D:
      return 1.0;
    case autonomous_proto::VehicleState_Gear_Mode_R:
    case autonomous_proto::VehicleState_Gear_Mode_r_spin:
      return -1.0;
    case autonomous_proto::VehicleState_Gear_Mode_N:
    case autonomous_proto::VehicleState_Gear_Mode_P:
    case autonomous_proto::VehicleState_Gear_Mode_halt:
    case autonomous_proto::VehicleState_Gear_Mode_spin:
    case autonomous_proto::VehicleState_Gear_Mode_unknown:
    default:
      return 0.0;
  }
}

inline double apply_gear_to_signed_velocity(
  const double abs_velocity, const autonomous_proto::VehicleState_Gear_Mode gear)
{
  return abs_velocity * gear_mode_to_velocity_sign(gear);
}

inline uint8_t vehicle_state_gear_to_report(const autonomous_proto::VehicleState_Gear_Mode gear)
{
  using GearReport = autoware_vehicle_msgs::msg::GearReport;
  switch (gear) {
    case autonomous_proto::VehicleState_Gear_Mode_D:
      return GearReport::DRIVE;
    case autonomous_proto::VehicleState_Gear_Mode_R:
      return GearReport::REVERSE;
    case autonomous_proto::VehicleState_Gear_Mode_P:
      return GearReport::PARK;
    case autonomous_proto::VehicleState_Gear_Mode_N:
      return GearReport::NEUTRAL;
    default:
      return GearReport::NONE;
  }
}

inline uint8_t vehicle_mode_to_control_mode(const autonomous_proto::VehicleState_Mode_Enum mode)
{
  using ControlModeReport = autoware_vehicle_msgs::msg::ControlModeReport;
  switch (mode) {
    case autonomous_proto::VehicleState_Mode_Enum_autonomous:
      return ControlModeReport::AUTONOMOUS;
    case autonomous_proto::VehicleState_Mode_Enum_manual_driving:
    case autonomous_proto::VehicleState_Mode_Enum_remote_controller:
      return ControlModeReport::MANUAL;
    default:
      return ControlModeReport::NOT_READY;
  }
}

inline double first_or_zero(const google::protobuf::RepeatedField<double> & values)
{
  return values.empty() ? 0.0 : values.Get(0);
}

}  // namespace autoware_vehicle_bridge

#endif  // AUTOWARE_VEHICLE_BRIDGE__CONVERSIONS_HPP_

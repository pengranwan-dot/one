#ifndef AUTOWARE_VEHICLE_BRIDGE__VEHICLE_BRIDGE_NODE_HPP_
#define AUTOWARE_VEHICLE_BRIDGE__VEHICLE_BRIDGE_NODE_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "autoware_control_msgs/msg/control.hpp"
#include "autoware_adapi_v1_msgs/msg/operation_mode_state.hpp"
#include "autoware_vehicle_bridge/bridge_config.hpp"
#include "autoware_vehicle_bridge/shift_interlock.hpp"
#include "autoware_vehicle_msgs/msg/control_mode_report.hpp"
#include "autoware_vehicle_msgs/msg/gear_command.hpp"
#include "autoware_vehicle_msgs/msg/gear_report.hpp"
#include "autoware_vehicle_msgs/msg/hazard_lights_report.hpp"
#include "autoware_vehicle_msgs/msg/steering_report.hpp"
#include "autoware_vehicle_msgs/msg/turn_indicators_report.hpp"
#include "autoware_vehicle_msgs/msg/velocity_report.hpp"
#include "autonomous_proto_pb.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "tier4_vehicle_msgs/msg/vehicle_emergency_stamped.hpp"
#include "tier4_vehicle_msgs/msg/wheel_linear_speed_report.hpp"

namespace autoware_vehicle_bridge
{

class VehicleBridgeNode : public rclcpp::Node
{
public:
  explicit VehicleBridgeNode(const BridgeConfig & bridge_config);

private:
  void on_control_cmd(const autoware_control_msgs::msg::Control::SharedPtr msg);
  void on_gear_cmd(const autoware_vehicle_msgs::msg::GearCommand::SharedPtr msg);
  void on_operation_mode(
    const autoware_adapi_v1_msgs::msg::OperationModeState::SharedPtr msg);
  void on_emergency_cmd(
    const tier4_vehicle_msgs::msg::VehicleEmergencyStamped::SharedPtr msg);
  void on_vehicle_state_proto(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);
  void on_control_timer();

  void publish_chassis_control();
  void publish_autoware_status(const autonomous_proto::VehicleState & vs);

  autonomous_proto::Control build_control_proto(
    const autoware_control_msgs::msg::Control & cmd, bool autonomous_enabled,
    bool emergency_stop);

  BridgeConfig bridge_config_;
  ShiftInterlock shift_interlock_;
  ShiftPhase last_shift_phase_{ShiftPhase::PASS_THROUGH};

  std::string proto_control_topic_;
  std::string proto_vehicle_state_topic_;

  rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr control_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::GearCommand>::SharedPtr gear_sub_;
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr
    operation_mode_sub_;
  rclcpp::Subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>::SharedPtr
    emergency_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr vehicle_state_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr proto_control_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr velocity_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr steering_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::GearReport>::SharedPtr gear_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr control_mode_pub_;
  rclcpp::Publisher<tier4_vehicle_msgs::msg::WheelLinearSpeedReport>::SharedPtr
    wheel_linear_speed_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::TurnIndicatorsReport>::SharedPtr
    turn_indicators_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::HazardLightsReport>::SharedPtr hazard_lights_pub_;

  std::mutex control_mutex_;
  autoware_control_msgs::msg::Control latest_control_cmd_;
  bool has_control_cmd_{false};
  int64_t last_control_recv_ns_{0};

  std::mutex gear_mutex_;
  uint8_t latest_gear_{autoware_vehicle_msgs::msg::GearCommand::NONE};
  bool has_gear_cmd_{false};

  std::mutex vehicle_state_mutex_;
  double latest_vehicle_speed_abs_mps_{0.0};
  autonomous_proto::VehicleState_Gear_Mode latest_actual_gear_{
    autonomous_proto::VehicleState_Gear_Mode_unknown};
  bool latest_gear_shifting_{false};
  bool has_vehicle_state_{false};
  int64_t last_vehicle_state_recv_ns_{0};

  std::mutex operation_mode_mutex_;
  bool has_operation_mode_{false};
  bool autoware_control_enabled_{false};
  int64_t last_operation_mode_recv_ns_{0};

  std::atomic_bool emergency_requested_{false};

  std::atomic<int64_t> control_count_{0};
};

}  // namespace autoware_vehicle_bridge

#endif  // AUTOWARE_VEHICLE_BRIDGE__VEHICLE_BRIDGE_NODE_HPP_

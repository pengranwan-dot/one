#include "autoware_vehicle_bridge/vehicle_bridge_node.hpp"

#include <algorithm>
#include <cmath>

#include "autoware_vehicle_bridge/conversions.hpp"
#include "utils.hpp"
#include "vehicle_state_extras.hpp"

namespace autoware_vehicle_bridge
{

namespace
{

namespace vse = autonomous_proto::vehicle_state_extras;

rclcpp::QoS chassis_qos()
{
  rmw_qos_profile_t profile = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false};
  return rclcpp::QoS{rclcpp::QoSInitialization::from_rmw(profile), profile};
}

rclcpp::QoS state_qos()
{
  return rclcpp::QoS(1).reliable().transient_local();
}

void set_control_priority(
  autonomous_proto::Control & proto, const int32_t priority)
{
  proto.mutable_priority()->mutable_mode()->set_value(priority);
  proto.mutable_priority()->mutable_direction()->set_value(priority);
  proto.mutable_priority()->mutable_k()->set_value(priority);
  proto.mutable_priority()->mutable_kv()->set_value(priority);
  proto.mutable_priority()->mutable_v()->set_value(priority);
  proto.mutable_priority()->mutable_acc()->set_value(priority);
  proto.mutable_priority()->mutable_throttle()->set_value(priority);
  proto.mutable_priority()->mutable_brake()->set_value(priority);
}

builtin_interfaces::msg::Time to_msg_time(const rclcpp::Time & time)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(time.seconds());
  stamp.nanosec = time.nanoseconds() % 1000000000ULL;
  return stamp;
}

ShiftInterlockConfig make_shift_interlock_config(const BridgeConfig & config)
{
  constexpr int64_t ns_per_ms = 1000000;
  ShiftInterlockConfig shift_config;
  shift_config.stop_speed_mps = config.shift_stop_speed_mps;
  shift_config.direction_deadband_mps = config.shift_direction_deadband_mps;
  shift_config.stop_hold_ns = config.shift_stop_hold_ms * ns_per_ms;
  shift_config.gear_stable_ns = config.shift_gear_stable_ms * ns_per_ms;
  shift_config.shift_timeout_ns = config.shift_timeout_ms * ns_per_ms;
  shift_config.release_ns = config.shift_release_ms * ns_per_ms;
  return shift_config;
}

const char * shift_phase_name(const ShiftPhase phase)
{
  switch (phase) {
    case ShiftPhase::PASS_THROUGH:
      return "PASS_THROUGH";
    case ShiftPhase::BRAKE_TO_STOP:
      return "BRAKE_TO_STOP";
    case ShiftPhase::WAIT_GEAR_FEEDBACK:
      return "WAIT_GEAR_FEEDBACK";
    case ShiftPhase::RELEASE:
      return "RELEASE";
    default:
      return "UNKNOWN";
  }
}

}  // namespace

VehicleBridgeNode::VehicleBridgeNode(const BridgeConfig & bridge_config)
: Node("autoware_vehicle_bridge"),
  bridge_config_(bridge_config),
  shift_interlock_(make_shift_interlock_config(bridge_config_)),
  proto_control_topic_(bridge_config_.proto_control_topic),
  proto_vehicle_state_topic_(bridge_config_.proto_vehicle_state_topic)
{
  const auto qos = chassis_qos();

  control_sub_ = create_subscription<autoware_control_msgs::msg::Control>(
    bridge_config_.input_control_cmd, qos,
    std::bind(&VehicleBridgeNode::on_control_cmd, this, std::placeholders::_1));

  gear_sub_ = create_subscription<autoware_vehicle_msgs::msg::GearCommand>(
    bridge_config_.input_gear_cmd, qos,
    std::bind(&VehicleBridgeNode::on_gear_cmd, this, std::placeholders::_1));

  operation_mode_sub_ =
    create_subscription<autoware_adapi_v1_msgs::msg::OperationModeState>(
    bridge_config_.input_operation_mode, state_qos(),
    std::bind(&VehicleBridgeNode::on_operation_mode, this, std::placeholders::_1));

  emergency_sub_ = create_subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>(
    bridge_config_.input_emergency_cmd, state_qos(),
    std::bind(&VehicleBridgeNode::on_emergency_cmd, this, std::placeholders::_1));

  vehicle_state_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
    proto_vehicle_state_topic_, qos,
    std::bind(&VehicleBridgeNode::on_vehicle_state_proto, this, std::placeholders::_1));

  proto_control_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(proto_control_topic_, qos);

  velocity_pub_ = create_publisher<autoware_vehicle_msgs::msg::VelocityReport>(
    bridge_config_.output_velocity_status, rclcpp::QoS(1));
  steering_pub_ = create_publisher<autoware_vehicle_msgs::msg::SteeringReport>(
    bridge_config_.output_steering_status, rclcpp::QoS(1));
  gear_pub_ = create_publisher<autoware_vehicle_msgs::msg::GearReport>(
    bridge_config_.output_gear_status, rclcpp::QoS(1));
  control_mode_pub_ = create_publisher<autoware_vehicle_msgs::msg::ControlModeReport>(
    bridge_config_.output_control_mode, rclcpp::QoS(1));
  wheel_linear_speed_pub_ = create_publisher<tier4_vehicle_msgs::msg::WheelLinearSpeedReport>(
    bridge_config_.output_wheel_linear_speed, rclcpp::QoS(1));
  turn_indicators_pub_ = create_publisher<autoware_vehicle_msgs::msg::TurnIndicatorsReport>(
    bridge_config_.output_turn_indicators, rclcpp::QoS(1));
  hazard_lights_pub_ = create_publisher<autoware_vehicle_msgs::msg::HazardLightsReport>(
    bridge_config_.output_hazard_lights, rclcpp::QoS(1));

  control_timer_ = create_wall_timer(
    std::chrono::milliseconds(20),
    std::bind(&VehicleBridgeNode::on_control_timer, this));

  RCLCPP_INFO(
    get_logger(),
    "Bridge started. proto control: '%s', proto vehicle_state: '%s', wheel_base: %.3f, "
    "shift interlock: %s",
    proto_control_topic_.c_str(), proto_vehicle_state_topic_.c_str(), bridge_config_.wheel_base,
    bridge_config_.enable_shift_interlock ? "enabled" : "disabled");
}

void VehicleBridgeNode::on_control_cmd(const autoware_control_msgs::msg::Control::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  latest_control_cmd_ = *msg;
  has_control_cmd_ = true;
  last_control_recv_ns_ = get_now_ns();
}

void VehicleBridgeNode::on_gear_cmd(const autoware_vehicle_msgs::msg::GearCommand::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(gear_mutex_);
  latest_gear_ = msg->command;
  has_gear_cmd_ = true;
}

void VehicleBridgeNode::on_operation_mode(
  const autoware_adapi_v1_msgs::msg::OperationModeState::SharedPtr msg)
{
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;

  std::lock_guard<std::mutex> lock(operation_mode_mutex_);
  autoware_control_enabled_ =
    msg->mode == OperationModeState::AUTONOMOUS && msg->is_autoware_control_enabled &&
    !msg->is_in_transition;
  has_operation_mode_ = true;
  last_operation_mode_recv_ns_ = get_now_ns();
}

void VehicleBridgeNode::on_emergency_cmd(
  const tier4_vehicle_msgs::msg::VehicleEmergencyStamped::SharedPtr msg)
{
  emergency_requested_.store(msg->emergency);
}

void VehicleBridgeNode::on_vehicle_state_proto(
  const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
  autonomous_proto::VehicleState vs;
  if (msg->data.empty()) {
    return;
  }
  if (not vs.ParseFromArray(msg->data.data(), static_cast<int>(msg->data.size()))) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Failed to parse VehicleState protobuf");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(vehicle_state_mutex_);
    latest_vehicle_speed_abs_mps_ = std::abs(first_or_zero(vs.v()));
    latest_actual_gear_ = vs.gear().empty()
                            ? autonomous_proto::VehicleState_Gear_Mode_unknown
                            : vs.gear(0).mode();
    latest_gear_shifting_ =
      !vs.gear().empty() && vs.gear(0).has_shifting() && vs.gear(0).shifting().value();
    // The interlock needs both raw speed and actual gear.  A partially filled
    // protobuf is still published as status, but must not release propulsion.
    has_vehicle_state_ = !vs.v().empty() && !vs.gear().empty();
    last_vehicle_state_recv_ns_ = get_now_ns();
  }
  publish_autoware_status(vs);
}

void VehicleBridgeNode::on_control_timer()
{
  publish_chassis_control();
}

autonomous_proto::Control VehicleBridgeNode::build_control_proto(
  const autoware_control_msgs::msg::Control & cmd, const bool autonomous_enabled,
  const bool emergency_stop)
{
  autonomous_proto::Control proto;
  const auto now_ns = get_now_ns();

  autonomous_proto::set_info(
    proto, control_count_.fetch_add(1) + 1, now_ns,
    autonomous_proto::MessageInfo_ModuleName_Value_msg_converter,
    autonomous_proto::MessageInfo_TopicName_Value_control);

  set_control_priority(proto, bridge_config_.control_priority);

  if (!autonomous_enabled) {
    proto.set_mode(autonomous_proto::Control_Mode_Value_standby);
    proto.add_direction(autonomous_proto::Control_Direction_Value_neutral);
    proto.add_k(0.0);
    proto.add_v(0.0);
    proto.add_acc(0.0);
    proto.add_throttle(0.0);
    proto.add_brake(20.0);
    return proto;
  }

  proto.set_mode(autonomous_proto::Control_Mode_Value_autonomous);

  const double steer_angle = cmd.lateral.steering_tire_angle;
  const double velocity = cmd.longitudinal.velocity;
  const double acceleration = cmd.longitudinal.is_defined_acceleration
                                ? cmd.longitudinal.acceleration
                                : 0.0;

  uint8_t gear = autoware_vehicle_msgs::msg::GearCommand::NONE;
  {
    std::lock_guard<std::mutex> lock(gear_mutex_);
    if (has_gear_cmd_) {
      gear = latest_gear_;
    }
  }

  const auto requested_direction = gear_command_to_shift_direction(gear);
  auto output_direction = requested_direction;
  bool shift_hold_brake = false;
  double release_scale = 1.0;

  if (bridge_config_.enable_shift_interlock) {
    ShiftDirection actual_direction = ShiftDirection::UNKNOWN;
    double raw_speed_mps = 0.0;
    bool gear_shifting = false;
    bool vehicle_state_fresh = false;
    {
      std::lock_guard<std::mutex> lock(vehicle_state_mutex_);
      actual_direction = gear_mode_to_shift_direction(latest_actual_gear_);
      raw_speed_mps = latest_vehicle_speed_abs_mps_;
      gear_shifting = latest_gear_shifting_;
      vehicle_state_fresh = has_vehicle_state_ && duration_check(
        last_vehicle_state_recv_ns_, bridge_config_.vehicle_state_timeout_ms, now_ns);
    }

    const ShiftInterlockInput input{
      now_ns, requested_direction, actual_direction, raw_speed_mps, velocity, gear_shifting,
      vehicle_state_fresh};
    const auto decision = shift_interlock_.update(input);
    output_direction = decision.output_direction;
    shift_hold_brake = decision.hold_brake;
    release_scale = decision.release_scale;

    if (decision.phase != last_shift_phase_) {
      RCLCPP_INFO(
        get_logger(), "Shift interlock: %s -> %s, raw speed %.3f m/s",
        shift_phase_name(last_shift_phase_), shift_phase_name(decision.phase), raw_speed_mps);
      last_shift_phase_ = decision.phase;
    }
    if (decision.timed_out) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Shift feedback timeout; holding zero speed and brake");
    }
  }

  const auto direction = shift_direction_to_proto(output_direction);
  proto.add_direction(direction);
  proto.add_k(steer_angle_to_k(steer_angle, bridge_config_.wheel_base));

  if (emergency_stop) {
    proto.add_v(0.0);
    proto.add_acc(0.0);
    proto.add_throttle(0.0);
    proto.add_brake(
      std::clamp(bridge_config_.emergency_brake, 0.0, bridge_config_.max_brake));
    return proto;
  }

  const bool drive_gear =
    direction == autonomous_proto::Control_Direction_Value_forward ||
    direction == autonomous_proto::Control_Direction_Value_backward;
  if (shift_hold_brake) {
    proto.add_v(0.0);
    proto.add_acc(0.0);
    proto.add_throttle(0.0);
    proto.add_brake(
      std::clamp(bridge_config_.shift_hold_brake, 0.0, bridge_config_.max_brake));
    return proto;
  }

  // N/P, an unknown gear, or no GearCommand must not request propulsion.
  const double released_velocity =
    std::min(std::abs(velocity), bridge_config_.max_speed) * release_scale;
  const double released_acceleration = release_scale < 1.0
                                         ? std::clamp(
                                             acceleration,
                                             -bridge_config_.shift_release_acceleration,
                                             bridge_config_.shift_release_acceleration) *
                                             release_scale
                                         : acceleration;
  proto.add_v(drive_gear ? released_velocity : 0.0);
  proto.add_acc(drive_gear ? released_acceleration : 0.0);
  proto.add_throttle(0.0);
  proto.add_brake(0.0);

  return proto;
}

void VehicleBridgeNode::publish_chassis_control()
{
  autoware_control_msgs::msg::Control cmd;
  bool has_cmd = false;
  bool control_fresh = false;
  bool autonomous_enabled = false;
  const auto now_ns = get_now_ns();

  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    has_cmd = has_control_cmd_;
    if (has_cmd) {
      cmd = latest_control_cmd_;
      control_fresh = duration_check(
        last_control_recv_ns_, bridge_config_.control_timeout_ms, now_ns);
    }
  }

  {
    std::lock_guard<std::mutex> lock(operation_mode_mutex_);
    //autonomous_enabled =
    //  has_operation_mode_ && autoware_control_enabled_ &&
    //  duration_check(
    //    last_operation_mode_recv_ns_, bridge_config_.operation_mode_timeout_ms, now_ns);
    autonomous_enabled = true;
  }

  const bool control_timeout = autonomous_enabled && (!has_cmd || !control_fresh);
  const bool emergency_stop =
    autonomous_enabled && (emergency_requested_.load() || control_timeout);

  if (control_timeout) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Autoware control command timeout; applying emergency brake");
  }

  const auto proto = build_control_proto(cmd, autonomous_enabled, emergency_stop);

  std_msgs::msg::UInt8MultiArray msg;
  msg.data.resize(proto.ByteSizeLong());
  if (not proto.SerializeToArray(msg.data.data(), static_cast<int>(msg.data.size()))) {
    RCLCPP_ERROR(get_logger(), "Failed to serialize Control protobuf");
    return;
  }
  proto_control_pub_->publish(msg);
}

void VehicleBridgeNode::publish_autoware_status(const autonomous_proto::VehicleState & vs)
{
  const auto stamp = to_msg_time(now());

  const double k = first_or_zero(vs.k());
  const double abs_v = first_or_zero(vs.v());
  const auto gear_mode = vs.gear().empty()
                           ? autonomous_proto::VehicleState_Gear_Mode_unknown
                           : vs.gear(0).mode();
  const double v = apply_gear_to_signed_velocity(abs_v, gear_mode);
  const double steer_angle =
    vs.steer_size() > 0 ? vs.steer(0) : k_to_steer_angle(k, bridge_config_.wheel_base);

  autoware_vehicle_msgs::msg::VelocityReport velocity;
  velocity.header.stamp = stamp;
  velocity.header.frame_id = "base_link";
  velocity.longitudinal_velocity = static_cast<float>(v);
  velocity.lateral_velocity = 0.0F;
  velocity.heading_rate = static_cast<float>(k * v);
  velocity_pub_->publish(velocity);

  autoware_vehicle_msgs::msg::SteeringReport steering;
  steering.stamp = stamp;
  steering.steering_tire_angle = static_cast<float>(steer_angle);
  steering_pub_->publish(steering);

  autoware_vehicle_msgs::msg::GearReport gear;
  gear.stamp = stamp;
  if (not vs.gear().empty()) {
    gear.report = vehicle_state_gear_to_report(vs.gear(0).mode());
  } else {
    gear.report = autoware_vehicle_msgs::msg::GearReport::NONE;
  }
  gear_pub_->publish(gear);

  autoware_vehicle_msgs::msg::ControlModeReport control_mode;
  control_mode.stamp = stamp;
  control_mode.mode = vehicle_mode_to_control_mode(vs.mode().vehicle());
  control_mode_pub_->publish(control_mode);

  // repeated 扩展位（communication_utilities prepare_vs 追加，索引表 vehicle_state_extras.hpp）。
  // v[1..4] 四轮轮速 km/h：转成 WheelLinearSpeedReport 的 m/s（恒正）。
  if (vs.v_size() > vse::v_wheel_rear_right) {
    const auto to_mps = [&vs](const int index) {
      return static_cast<float>(std::abs(vs.v(index)) / 3.6);
    };
    tier4_vehicle_msgs::msg::WheelLinearSpeedReport wheel;
    wheel.stamp = stamp;
    wheel.front_left_wheel_speed = to_mps(vse::v_wheel_front_left);
    wheel.front_right_wheel_speed = to_mps(vse::v_wheel_front_right);
    wheel.rear_left_wheel_speed = to_mps(vse::v_wheel_rear_left);
    wheel.rear_right_wheel_speed = to_mps(vse::v_wheel_rear_right);
    wheel_linear_speed_pub_->publish(wheel);
  }

  // acc[4..15] 灯状态 0/1：左右转向灯 -> TurnIndicatorsReport，双闪（或左右同亮）-> HazardLightsReport。
  if (vs.acc_size() > vse::acc_turn_r_lamp) {
    const bool turn_left = vs.acc(vse::acc_turn_l_lamp) > 0.5;
    const bool turn_right = vs.acc(vse::acc_turn_r_lamp) > 0.5;
    const bool hazard_on = vs.acc(vse::acc_dbl_flash_lamp) > 0.5 || (turn_left && turn_right);

    autoware_vehicle_msgs::msg::TurnIndicatorsReport turn;
    turn.stamp = stamp;
    if (hazard_on) {
      turn.report = autoware_vehicle_msgs::msg::TurnIndicatorsReport::DISABLE;
    } else if (turn_left) {
      turn.report = autoware_vehicle_msgs::msg::TurnIndicatorsReport::ENABLE_LEFT;
    } else if (turn_right) {
      turn.report = autoware_vehicle_msgs::msg::TurnIndicatorsReport::ENABLE_RIGHT;
    } else {
      turn.report = autoware_vehicle_msgs::msg::TurnIndicatorsReport::DISABLE;
    }
    turn_indicators_pub_->publish(turn);

    autoware_vehicle_msgs::msg::HazardLightsReport hazard;
    hazard.stamp = stamp;
    hazard.report = hazard_on ? autoware_vehicle_msgs::msg::HazardLightsReport::ENABLE
                              : autoware_vehicle_msgs::msg::HazardLightsReport::DISABLE;
    hazard_lights_pub_->publish(hazard);
  }
}

}  // namespace autoware_vehicle_bridge

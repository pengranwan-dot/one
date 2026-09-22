#ifndef AUTOWARE_VEHICLE_BRIDGE__BRIDGE_CONFIG_HPP_
#define AUTOWARE_VEHICLE_BRIDGE__BRIDGE_CONFIG_HPP_

#include <cstdlib>
#include <stdexcept>
#include <string>

#include "yaml-cpp/yaml.h"

#ifndef AUTOWARE_VEHICLE_BRIDGE_CONFIG_FILE
#define AUTOWARE_VEHICLE_BRIDGE_CONFIG_FILE "config/msg_converter_config.yaml"
#endif

namespace autoware_vehicle_bridge
{

inline std::string default_config_file()
{
  // Allow a system integrator to override the package location without
  // recompiling the node.  The compiled-in path is the default used by the
  // generated Debian package.
  if (const char * override_path = std::getenv("AUTOWARE_VEHICLE_BRIDGE_CONFIG_FILE");
    override_path != nullptr && *override_path != '\0')
  {
    return override_path;
  }
  return AUTOWARE_VEHICLE_BRIDGE_CONFIG_FILE;
}

struct BridgeConfig
{
  std::string proto_control_topic{"control"};
  std::string proto_vehicle_state_topic{"vehicle_state"};
  std::string input_control_cmd{"/control/command/control_cmd"};
  std::string input_gear_cmd{"/control/command/gear_cmd"};
  std::string input_operation_mode{"/api/operation_mode/state"};
  std::string input_emergency_cmd{"/control/command/emergency_cmd"};
  std::string output_velocity_status{"/vehicle/status/velocity_status"};
  std::string output_steering_status{"/vehicle/status/steering_status"};
  std::string output_gear_status{"/vehicle/status/gear_status"};
  std::string output_control_mode{"/vehicle/status/control_mode"};
  std::string output_wheel_linear_speed{"/vehicle/status/wheel_linear_speed"};
  std::string output_turn_indicators{"/vehicle/status/turn_indicators_status"};
  std::string output_hazard_lights{"/vehicle/status/hazard_lights_status"};

  int32_t control_priority{1000};
  double wheel_base{1.8};
  double max_speed{3.0};
  double max_brake{100.0};
  double emergency_brake{20.0};
  int64_t control_timeout_ms{500};
  int64_t operation_mode_timeout_ms{500};
  bool enable_shift_interlock{true};
  double shift_stop_speed_mps{0.02};
  double shift_direction_deadband_mps{0.01};
  int64_t shift_stop_hold_ms{300};
  int64_t shift_gear_stable_ms{200};
  int64_t shift_timeout_ms{3000};
  int64_t shift_release_ms{500};
  double shift_hold_brake{20.0};
  double shift_release_acceleration{0.2};
  int64_t vehicle_state_timeout_ms{500};

  static BridgeConfig Load(const std::string & config_file = default_config_file())
  {
    BridgeConfig cfg;
    const auto node = YAML::LoadFile(config_file);

    cfg.proto_control_topic =
      node["proto_control_topic"].as<std::string>(cfg.proto_control_topic);
    cfg.proto_vehicle_state_topic =
      node["proto_vehicle_state_topic"].as<std::string>(cfg.proto_vehicle_state_topic);
    cfg.input_control_cmd = node["input_control_cmd"].as<std::string>(cfg.input_control_cmd);
    cfg.input_gear_cmd = node["input_gear_cmd"].as<std::string>(cfg.input_gear_cmd);
    cfg.input_operation_mode =
      node["input_operation_mode"].as<std::string>(cfg.input_operation_mode);
    cfg.input_emergency_cmd =
      node["input_emergency_cmd"].as<std::string>(cfg.input_emergency_cmd);
    cfg.output_velocity_status =
      node["output_velocity_status"].as<std::string>(cfg.output_velocity_status);
    cfg.output_steering_status =
      node["output_steering_status"].as<std::string>(cfg.output_steering_status);
    cfg.output_gear_status = node["output_gear_status"].as<std::string>(cfg.output_gear_status);
    cfg.output_control_mode =
      node["output_control_mode"].as<std::string>(cfg.output_control_mode);
    cfg.output_wheel_linear_speed =
      node["output_wheel_linear_speed"].as<std::string>(cfg.output_wheel_linear_speed);
    cfg.output_turn_indicators =
      node["output_turn_indicators"].as<std::string>(cfg.output_turn_indicators);
    cfg.output_hazard_lights =
      node["output_hazard_lights"].as<std::string>(cfg.output_hazard_lights);

    cfg.control_priority = node["control_priority"].as<int32_t>(cfg.control_priority);
    cfg.wheel_base = node["wheel_base"].as<double>(cfg.wheel_base);
    cfg.max_speed = node["max_speed"].as<double>(cfg.max_speed);
    cfg.max_brake = node["max_brake"].as<double>(cfg.max_brake);
    cfg.emergency_brake = node["emergency_brake"].as<double>(cfg.emergency_brake);
    cfg.control_timeout_ms = node["control_timeout_ms"].as<int64_t>(cfg.control_timeout_ms);
    cfg.operation_mode_timeout_ms =
      node["operation_mode_timeout_ms"].as<int64_t>(cfg.operation_mode_timeout_ms);
    cfg.enable_shift_interlock =
      node["enable_shift_interlock"].as<bool>(cfg.enable_shift_interlock);
    cfg.shift_stop_speed_mps =
      node["shift_stop_speed_mps"].as<double>(cfg.shift_stop_speed_mps);
    cfg.shift_direction_deadband_mps =
      node["shift_direction_deadband_mps"].as<double>(cfg.shift_direction_deadband_mps);
    cfg.shift_stop_hold_ms =
      node["shift_stop_hold_ms"].as<int64_t>(cfg.shift_stop_hold_ms);
    cfg.shift_gear_stable_ms =
      node["shift_gear_stable_ms"].as<int64_t>(cfg.shift_gear_stable_ms);
    cfg.shift_timeout_ms = node["shift_timeout_ms"].as<int64_t>(cfg.shift_timeout_ms);
    cfg.shift_release_ms = node["shift_release_ms"].as<int64_t>(cfg.shift_release_ms);
    cfg.shift_hold_brake =
      node["shift_hold_brake"].as<double>(cfg.shift_hold_brake);
    cfg.shift_release_acceleration =
      node["shift_release_acceleration"].as<double>(cfg.shift_release_acceleration);
    cfg.vehicle_state_timeout_ms =
      node["vehicle_state_timeout_ms"].as<int64_t>(cfg.vehicle_state_timeout_ms);

    if (cfg.proto_control_topic.empty() || cfg.proto_vehicle_state_topic.empty() ||
      cfg.wheel_base <= 0.0 || cfg.max_speed < 0.0 || cfg.max_brake < 0.0 ||
      cfg.emergency_brake < 0.0 || cfg.control_timeout_ms <= 0 ||
      cfg.operation_mode_timeout_ms <= 0 || cfg.shift_stop_speed_mps < 0.0 ||
      cfg.shift_direction_deadband_mps < 0.0 || cfg.shift_stop_hold_ms < 0 ||
      cfg.shift_gear_stable_ms < 0 || cfg.shift_timeout_ms <= 0 || cfg.shift_release_ms < 0 ||
      cfg.shift_hold_brake < 0.0 || cfg.shift_hold_brake > cfg.max_brake ||
      cfg.shift_release_acceleration < 0.0 || cfg.vehicle_state_timeout_ms <= 0)
    {
      throw std::runtime_error("Invalid bridge config: " + config_file);
    }

    return cfg;
  }
};

}  // namespace autoware_vehicle_bridge

#endif  // AUTOWARE_VEHICLE_BRIDGE__BRIDGE_CONFIG_HPP_

#include <exception>
#include <iostream>
#include <memory>

#include "autoware_vehicle_bridge/bridge_config.hpp"
#include "autoware_vehicle_bridge/vehicle_bridge_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    const auto bridge_config = autoware_vehicle_bridge::BridgeConfig::Load();
    auto node = std::make_shared<autoware_vehicle_bridge::VehicleBridgeNode>(bridge_config);
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    std::cerr << "Failed to start autoware_vehicle_bridge: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}

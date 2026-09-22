#ifndef COMMUNICATION_UTILITIES_CONFIG_HPP
#define COMMUNICATION_UTILITIES_CONFIG_HPP

#include "autonomous_config.hpp"
#include "global_data.hpp"

class Config {
public:
    static std::string local_host;
    static std::string local_port;
    static std::string remote_host;
    static std::string remote_port;

    static double wheel_base;
    static double track_width;

    static std::string log_console_level;
    static std::string log_file_level;

    static std::string command_server_host;
    static std::string command_server_port;
    static std::string command_client_host;
    static std::string command_client_port;

    static std::string ecu_interface;
    static std::string can_name;

    static double max_throttle;
    static double max_brake;
    static double max_v;

    [[nodiscard]] static bool Load() {
        const auto &communication = autonomous_config.communication;
        const auto &vehicle = autonomous_config.vehicle;

        local_host = communication["local_host"].as<std::string>("localhost");
        local_port = communication["local_port"].as<std::string>("13901");
        remote_host = communication["remote_host"].as<std::string>("localhost");
        remote_port = communication["remote_port"].as<std::string>("13902");
        wheel_base = vehicle["wheel_base"].as<double>(0);
        track_width = vehicle["track_width"].as<double>(0);
        if (local_host.empty() or local_port.empty() or
            remote_host.empty() or remote_port.empty() or
            wheel_base < 0.001 or track_width < 0.001) {
            std::cout << "config is not valid" << std::endl;
            return false;
        }

        command_server_host = communication["command_server_host"].as<std::string>(local_host);
        command_server_port = communication["command_server_port"].as<std::string>("13903");
        command_client_host = communication["command_client_host"].as<std::string>(local_host);
        command_client_port = communication["command_client_port"].as<std::string>("");

        ecu_interface = communication["ecu_interface"].as<std::string>("canet");
        can_name = communication["can_name"].as<std::string>("can0");

        global::marker.ecu_send = communication["ecu_send_on_default"].as<bool>(true);
        global::marker.enable.autonomous = communication["auto_enable_default"].as<bool>(false);
        global::marker.enable.steer = communication["steer_enable_default"].as<bool>(true);
        global::marker.enable.speed = communication["speed_enable_default"].as<bool>(true);
        global::marker.enable.gear = communication["gear_enable_default"].as<bool>(true);
        global::marker.enable.throttle = communication["throttle_enable_default"].as<bool>(true);
        global::marker.enable.brake = communication["brake_enable_default"].as<bool>(true);
        global::marker.enable.park = communication["park_enable_default"].as<bool>(true);

        max_throttle = communication["max_throttle"].as<double>(100);
        max_brake = communication["max_brake"].as<double>(100);
        max_v = communication["max_v"].as<double>(100);

        return true;
    };
};

inline std::string Config::local_host{};
inline std::string Config::local_port{};
inline std::string Config::remote_host{};
inline std::string Config::remote_port{};

inline double Config::wheel_base{};
inline double Config::track_width{};

inline std::string Config::command_server_host{};
inline std::string Config::command_server_port{"13903"};
inline std::string Config::command_client_host{};
inline std::string Config::command_client_port{};

inline std::string Config::ecu_interface{};
inline std::string Config::can_name{};

inline double Config::max_throttle{100};
inline double Config::max_brake{100};
inline double Config::max_v{100};

#endif //COMMUNICATION_UTILITIES_CONFIG_HPP

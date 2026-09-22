#ifndef COMMUNICATION_UTILITIES_DISPLAY_HPP
#define COMMUNICATION_UTILITIES_DISPLAY_HPP

#include "global_data.hpp"


#define B std::back_inserter(display.buffer)
class Display {
public:
    ConsoleDisplayLegacy display{};

    bool Init() {
        set_console_display_nonblock();
        auto angle_deg_from_k = [&](double k) {
            return math_degrees(atan(Config::wheel_base * k));
        };
        auto &map = display.function_map;
        map["switcher_check"] = [&]() {
            const auto vehicle_state_pub_type = global::switcher.vehicle_state_pub.type.load();
            const auto ecu_send_control_type = global::switcher.ecu_send_control.type.load();
            if (vehicle_state_pub_type == SteadySwitcher::Type::off or
                ecu_send_control_type == SteadySwitcher::Type::off) {
                if (not global::marker.all_ecu_recv_normal) {
                    fmt::format_to(B, "\n\033[0;93mecu recv: abnormal\033[0m");
                }
            }
            if (ecu_send_control_type == SteadySwitcher::Type::off) {
                if (global::report.mode.vehicle != autonomous_proto::VehicleState_Mode_Enum_autonomous) {
                    fmt::format_to(B, "\n\033[0;93mvehicle not autonomous\033[0m");
                }
                if (global::marker.platform_internal_error) {
                    fmt::format_to(B, "\n\033[0;93mplatform internal error\033[0m");
                }
                if (not global::marker.enable.autonomous) {
                    fmt::format_to(B, "\n\033[0;93mauto_enable: false\033[0m");
                }
                if (not global::marker.control_recv_normal) {
                    fmt::format_to(B, "\n\033[0;93mcontrol recv: abnormal\033[0m");
                }
                if (global::control.mode != autonomous_proto::Control_Mode_Value_autonomous) {
                    fmt::format_to(B, "\n\033[0;93mcontrol mode not autonomous\033[0m");
                }
                auto control_direction_legal = [&]() {
                    int direction = global::control.direction;
                    return direction == autonomous_proto::Control_Direction_Value_forward or
                           direction == autonomous_proto::Control_Direction_Value_backward or
                           direction == autonomous_proto::Control_Direction_Value_neutral;
                };
                if (not control_direction_legal()) {
                    fmt::format_to(B, "\n\033[0;93mcontrol direction: abnormal\033[0m");
                }
            }
        };

        map["vs_pub"] = [&]() {
            const auto type = global::switcher.vehicle_state_pub.type.load();
            const auto type_str = SteadySwitcher::TypeString(type);
            fmt::format_to(B, "vs pub: {:>4}", type_str);
        };
        map["send_control"] = [&]() {
            const auto type = global::switcher.ecu_send_control.type.load();
            const auto type_str = SteadySwitcher::TypeString(type);
            fmt::format_to(B, "send control: {:>4}", type_str);
        };
        map["ecu_send"] = [&]() {
            fmt::format_to(B, "ecu send: {:>5}", global::marker.ecu_send);
        };
        map["auto_enable"] = [&]() {
            fmt::format_to(B, "auto enable: {:>5}", global::marker.enable.autonomous);
        };
        map["report"] = [&]() {
            const auto m = global::report.mode.vehicle.load();
            const auto k = global::report.k.load();
            const auto v = global::report.v.load();
            const auto a = global::report.acc.load();
            const auto t = global::report.throttle.load();
            const auto b = global::report.brake.load();
            const auto g = global::report.gear_mode.load();
            fmt::format_to(B,
                           "R : {}\n"
                           "  : k: {:>7.4f} / {:>7.4f}° / {:>9.2f}m\n"
                           "  : v: {:>6.3f} / {:>6.2f}km/h | a: {:>6.3f}\n"
                           "  : t: {:>6.2f} | b: {:>6.2f}\n"
                           "  : g: {}\n",
                           autonomous_proto::vehicle_state_mode_string(static_cast<autonomous_proto::VehicleState_Mode_Enum>(m)),
                           k, angle_deg_from_k(k), 1. / k,
                           v, v * 3.6, a,
                           t, b,
                           autonomous_proto::vehicle_state_gear_string(static_cast<autonomous_proto::VehicleState_Gear_Mode>(g)));
        };
        map["control"] = [&]() {
            const auto m = global::control.mode.load();
            const auto k = global::control.k.load();
            const auto v = global::control.v.load();
            const auto a = global::control.acc.load();
            const auto t = global::control.throttle.load();
            const auto b = global::control.brake.load();
            const auto d = global::control.direction.load();
            fmt::format_to(B,
                           "C : {}\n"
                           "  : k: {:>7.4f} / {:>7.4f}° / {:>9.2f}m\n"
                           "  : v: {:>6.3f} / {:>6.2f}km/h | a: {:>6.3f}\n"
                           "  : t: {:>6.2f} | b: {:>6.2f}\n"
                           "  : g: {}\n",
                           autonomous_proto::control_mode_string(static_cast<autonomous_proto::Control_Mode_Value>(m)),
                           k, angle_deg_from_k(k), 1. / k,
                           v, v * 3.6, a,
                           t, b,
                           autonomous_proto::control_direction_string(static_cast<autonomous_proto::Control_Direction_Value>(d)));
        };
        map["final"] = [&]() {
            const auto k = global::final.k.load();
            const auto v = global::final.v.load();
            const auto a = global::final.acc.load();
            const auto t = global::final.throttle.load();
            const auto b = global::final.brake.load();
            const auto g = global::final.gear.load();
            fmt::format_to(B,
                           "F : k: {:>7.4f} / {:>7.4f}° / {:>9.2f}m\n"
                           "  : v: {:>6.3f} / {:>6.2f}km/h | a: {:>6.3f}\n"
                           "  : t: {:>6.2f} | b: {:>6.2f}\n"
                           "  : g: {}\n",
                           k, angle_deg_from_k(k), 1. / k,
                           v, v * 3.6, a,
                           t, b,
                           autonomous_proto::vehicle_state_gear_string(static_cast<autonomous_proto::VehicleState_Gear_Mode>(g)));
        };


        display.param.separator = autonomous_config.communication["console_display_separator"].as<std::string>(" | ");

        const auto display_mode = autonomous_config.communication["console_display_mode"].as<std::string>("release");
        std::vector<std::vector<std::string>> display_config{};
        if (display_mode == "release") {
            display_config = {
                    {"CommunicationUtilities"},
                    {"--------------------------------------"},
                    {"report"},
                    {"control"},
                    {"final"},
                    {"--------------------------------------"},
                    {"localtime"},
                    {"ecu_send", "auto_enable"},
                    {"vs_pub", "send_control"},
                    {"switcher_check"},
            };
        } else {
            display_config = autonomous_config.communication[display_mode].as<std::vector<std::vector<std::string>>>(std::vector<std::vector<std::string>>{});
        }
        display.Init(display_config);
        return true;
    }

    void Play() {
        display.Print();
    }
};

#endif //COMMUNICATION_UTILITIES_DISPLAY_HPP

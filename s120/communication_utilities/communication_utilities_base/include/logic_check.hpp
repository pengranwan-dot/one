#ifndef COMMUNICATION_UTILITIES_LOGIC_CHECK_HPP
#define COMMUNICATION_UTILITIES_LOGIC_CHECK_HPP

#include "global_data.hpp"
#include "ecu_interface_canet.hpp"

inline void communication_default_logic_check() {
    const auto now_ns = get_now_ns();
    auto check_all_ecu_recv_normal = [&now_ns]() {
        bool result = true;
        for(auto &recver : EcuInterfaceCanet::recvers) {
            recver.check_pass = duration_check(recver.last_ns, recver.max_duration_ms, now_ns);
            result &= recver.check_pass;
            if (not recver.check_pass) {
                spdlog::error("error: ecu recv abnormal: id: {:02X}", fmt::join(recver.can_id_bytes, recver.can_id_bytes + 4, ""));
            }
        }
        return result;
    };
    auto control_direction_legal = [&]() {
        const int direction = global::control.direction;
        return direction == autonomous_proto::Control_Direction_Value_forward or
               direction == autonomous_proto::Control_Direction_Value_backward or
               direction == autonomous_proto::Control_Direction_Value_neutral;
    };
    auto check_send_control = [&]() {
        return global::marker.enable.autonomous and
               global::report.mode.vehicle == autonomous_proto::VehicleState_Mode_Enum_autonomous and
               global::control.mode ==  autonomous_proto::Control_Mode_Value_autonomous and
               global::marker.all_ecu_recv_normal and
               global::marker.control_recv_normal and
               control_direction_legal() and
               not global::marker.platform_internal_error;
    };

    global::marker.all_ecu_recv_normal = check_all_ecu_recv_normal();
    global::marker.control_recv_normal = duration_check(global::marker.last_control_recv_ns, 200, now_ns);
    global::switcher.vehicle_state_pub.set_state(global::marker.all_ecu_recv_normal, now_ns);
    global::switcher.ecu_send_control.set_state(check_send_control(), now_ns);

    if (global::throne.want_to_control) {
        global::marker.ecu_send.store(global::throne.can_control.load());
    }
}

#endif //COMMUNICATION_UTILITIES_LOGIC_CHECK_HPP

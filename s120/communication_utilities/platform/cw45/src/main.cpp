#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"

std::atomic_int report_vcu_direction{};
std::atomic<double> report_vcu_v{};
std::atomic<double> report_vcu_a{};
std::atomic<double> report_vcu_k{};

std::atomic<int64_t> report_left_motor_rpm{};
std::atomic<int64_t> report_right_motor_rpm{};
std::atomic<double> report_left_v{};
std::atomic<double> report_right_v{};
std::atomic_int report_diff_direction{};
std::atomic<double> report_diff_v{};
std::atomic<double> report_diff_a{};
std::atomic<double> report_diff_k{};

//std::atomic<double> v_delta_diff{};
//std::atomic<double> v_delta_factor{};
//std::atomic_bool adaptive_adjust{};
//std::atomic<double> control_v{};
//std::atomic<double> control_k{};

#pragma pack(1)
union ecu_send_control_220_type {
    struct {
        uint8_t heartbeat: 4;
        uint8_t computer_state: 2;
        uint8_t motion_mode: 2;
        uint8_t speed;
        uint16_t curvature;
        uint32_t tmp1;
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_control_220() {
    static ecu_send_control_220_type control{};
    static auto run_once = [&]() {
        std::fill(std::begin(control.data), std::end(control.data), 0);
        return true;
    }();
    ++control.heartbeat;
    control.computer_state = 1;
    control.motion_mode = 1;
    control.speed = 120;

    // max rpm acceleration 200 rpm per second.
    // max rpm deceleration 1400 rpm per second.
    // 600 rpm means 1m/s.
//    const auto target_delta_v = 0.5 * Config::track_width * GlobalData::control_k * GlobalData::control_v;
//    auto target_left_v = GlobalData::control_v - target_delta_v;
//    auto target_right_v = GlobalData::control_v + target_delta_v;

//    auto left_delta_v = target_left_v - report_left_v;
//    auto right_delta_v = target_right_v - report_right_v;
//    if (left_delta_v * right_delta_v > 0) {
//        v_delta_diff = fabs(left_delta_v - right_delta_v);
//        v_delta_factor = v_delta_diff / fabs(left_delta_v + right_delta_v);
//        static const auto v_delta_diff_max = Config::vehicle_config["v_delta_diff_max"].as<double>(0.15);
//        static const auto v_delta_factor_max = Config::vehicle_config["v_delta_factor_max"].as<double>(0.07);
//        adaptive_adjust = v_delta_diff > v_delta_diff_max or v_delta_factor > v_delta_factor_max;
//        if (adaptive_adjust) {
//            const auto adjust_value = std::min(fabs(left_delta_v), fabs(right_delta_v)) * (left_delta_v > 0 ? 1. : -1.);
//            left_delta_v -= adjust_value;
//            right_delta_v -= adjust_value;
//            target_left_v = report_left_v + left_delta_v;
//            target_right_v = report_right_v + right_delta_v;
//        }
//    }

//    control_v = 0.5 * (target_left_v + target_right_v);
//    control_k = 2. / Config::track_width * (target_right_v - target_left_v) / (target_right_v + target_left_v);

//    control_v = (double)GlobalData::control_v;
//    control_k = (double)GlobalData::control_k;

    // (v + 60) * 2.
    if (global::control.direction == autonomous_proto::Control_Direction_Value_forward) {
        control.speed = global::control.v * 7.2 + 120.;
    }
    if (global::control.direction == autonomous_proto::Control_Direction_Value_backward) {
        control.speed = -global::control.v * 7.2 + 120.;
    }
    control.curvature = global::control.k * 1000. + 30000.;
    if (not global::switcher.ecu_send_control.on(get_now_ns())) {
        control.speed = 120;
        control.curvature = 30000;
    }
    return control.data;
}

#pragma pack(1)
union {
    struct {
        uint8_t heartbeat: 4;
        uint8_t motion_mode: 2;
        uint8_t vehicle_mode: 2;
        uint8_t speed;
        uint8_t curvature;
        uint8_t tmp1;
        uint16_t left_motor_rpm;
        uint16_t right_motor_rpm;
    };
    uint8_t data[8];
} ecu_recv_control_400;
#pragma pack()
void recv_control_400() {
    auto signed_vcu_v = double(ecu_recv_control_400.speed - 60) / 3.6;
    if (fabs(signed_vcu_v) < 0.3) {
        report_vcu_direction = global::control.direction == autonomous_proto::Control_Direction_Value_backward ? -1 : 1;
        if (report_vcu_direction == 1) {
            signed_vcu_v = std::max(signed_vcu_v, 0.);
        }
        if (report_vcu_direction == -1) {
            signed_vcu_v = std::min(signed_vcu_v, 0.);
        }
    } else {
        report_vcu_direction = signed_vcu_v < 0 ? -1 : 1;
    }
    report_vcu_v = fabs(signed_vcu_v);
    report_vcu_a = unreliable_acc(report_vcu_v);
    report_vcu_k = ecu_recv_control_400.curvature * 0.1 - 10.;

    report_left_motor_rpm = ecu_recv_control_400.left_motor_rpm - 15000;
    report_right_motor_rpm = ecu_recv_control_400.right_motor_rpm - 15000;
    report_left_v = (double)report_left_motor_rpm / 600.;
    report_right_v = (double)report_right_motor_rpm / 600.;
    auto signed_diff_v = 0.5 * (report_left_v + report_right_v);
    if (fabs(signed_diff_v) < 0.3) {
        report_diff_direction = global::control.direction == autonomous_proto::Control_Direction_Value_backward ? -1 : 1;
        if (report_diff_direction == 1) {
            signed_diff_v = std::max(signed_diff_v, 0.);
        }
        if (report_diff_direction == -1) {
            signed_diff_v = std::min(signed_diff_v, 0.);
        }
        report_diff_k = 0;
    } else {
        report_diff_direction = signed_diff_v < 0 ? -1 : 1;
        report_diff_k = 2. / Config::track_width * (report_right_v - report_left_v) / (report_right_v + report_left_v);
    }
    report_diff_v = fabs(signed_diff_v);
    report_diff_a = unreliable_acc(report_diff_v);

    global::report.mode.vehicle = [&]() {
        switch (ecu_recv_control_400.vehicle_mode) {
            case 1: {
                return autonomous_proto::VehicleState_Mode_Enum_remote_controller;
            }
            case 3: {
                return autonomous_proto::VehicleState_Mode_Enum_autonomous;
            }
            default: {
                return autonomous_proto::VehicleState_Mode_Enum_unknown;
            }
        }
    }();
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    static autonomous_proto::VehicleState_Gear vs_gear{};
    vs.Clear();
    vs_gear.Clear();

    vs.mutable_mode()->set_vehicle((autonomous_proto::VehicleState_Mode_Enum)(int)(global::report.mode.vehicle));

    vs.mutable_angle()->Add(atan(Config::wheel_base * report_diff_k));
    vs.mutable_angle()->Add(atan(Config::wheel_base * report_vcu_k));

    vs.mutable_v()->Add(report_diff_v);
    vs.mutable_v()->Add(report_left_v);
    vs.mutable_v()->Add(report_right_v);
    vs.mutable_v()->Add(report_left_motor_rpm);
    vs.mutable_v()->Add(report_right_motor_rpm);
    vs.mutable_v()->Add(report_vcu_v);

    vs.mutable_acc()->Add(report_diff_a);
    vs.mutable_acc()->Add(report_vcu_a);

    vs_gear.set_mode(report_diff_direction == -1 ? autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D);
    vs.mutable_gear()->Add(std::move(vs_gear));
    vs_gear.set_mode(report_vcu_direction == -1 ? autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D);
    vs.mutable_gear()->Add(std::move(vs_gear));

    static int64_t count = 0;
    autonomous_proto::set_info(vs, ++count, get_now_ns(),
                               autonomous_proto::MessageInfo_ModuleName_Value_communication_utilities,
                               autonomous_proto::MessageInfo_TopicName_Value_vehicle_state);
}

void add_on_display() {
    if (duration_check(global::marker.last_control_recv_ns, 200)) {
        spdlog::info("control: k: {:7.3f}", global::control.k);
        spdlog::info("control: direction: {}  v: {:7.3f}",
                     global::control.direction,
                     global::control.v);
    }
    if (global::switcher.vehicle_state_pub.on(get_now_ns())) {
        spdlog::info("report diff: k: {:6.3f}", report_diff_k);
        spdlog::info("report diff: direction: {}  v: {:7.3f}", report_diff_direction, report_diff_v);
        spdlog::info("report diff: vl: {:7.3f}  vl: {:7.3f}", report_left_v, report_right_v);
        spdlog::info("report diff: rpm: left: {}  right: {}", report_left_motor_rpm, report_right_motor_rpm);
        spdlog::info("report diff: a: {:7.3f}", report_diff_a);

        spdlog::info("report vcu: k: {:6.3f}", report_vcu_k);
        spdlog::info("report vcu: direction: {}  v: {:7.3f}", report_vcu_direction, report_vcu_v);
        spdlog::info("report vcu: a: {:7.3f}", report_vcu_a);
    }
//    if (adaptive_adjust) {
//        spdlog::warn("adaptive adjust: yes");
//        spdlog::warn("adaptive adjust: k: {:7.3f}", control_k);
//        spdlog::warn("adaptive adjust: v: {:7.3f}", control_v);
//    } else {
//        spdlog::info("adaptive adjust: no");
//        spdlog::info("adaptive adjust: k: {:7.3f}", control_k);
//        spdlog::info("adaptive adjust: v: {:7.3f}", control_v);
//    }
}

int main(int argc, char **argv) {
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::communication_utilities);
    autonomous_log.Init(autonomous_config.communication);
    if (not Config::Load()) {
        return 0;
    }
    if (not EcuInterfaceCanet::Init()) {
        spdlog::critical("error: ecu init failed");
        return 0;
    }
    if (not CommandServer::Init()) {
        spdlog::critical("error: command server init failed");
        return 0;
    }

    EcuInterfaceCanet::RegisterRecver(0x08, 0x00000400, recv_control_400, ecu_recv_control_400.data, 1000);

    EcuInterfaceCanet::RegisterSender<ecu_send_control_220_type>(0x08, 0x00000220, send_control_220, 10);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

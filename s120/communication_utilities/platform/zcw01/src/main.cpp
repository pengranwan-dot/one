#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "f1_618.h"

std::atomic_int report_vcu_gear_mode{};
std::atomic<double> report_vcu_v{};
std::atomic<double> report_vcu_a{};
std::atomic<double> report_vcu_k{};

std::atomic<int64_t> report_left_motor_rpm{};
std::atomic<int64_t> report_right_motor_rpm{};
std::atomic<double> report_left_v{};
std::atomic<double> report_right_v{};
std::atomic_int report_diff_gear_mode{};
std::atomic<double> report_diff_v{};
std::atomic<double> report_diff_a{};
std::atomic<double> report_diff_k{};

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

    auto final_v = global::control.v.load();
    auto final_k = global::control.k.load();
    if (not global::switcher.ecu_send_control.on(get_now_ns())) {
        final_v = 0;
        final_k = 0;
    }
    global::final.v = final_v;
    global::final.k = final_k;

    if (global::control.direction == autonomous_proto::Control_Direction_Value_forward) {
        control.speed = final_v * 7.2 + 120.;
    }
    if (global::control.direction == autonomous_proto::Control_Direction_Value_backward) {
        control.speed = -final_v * 7.2 + 120.;
    }
    control.curvature = final_k * 1000. + 30000.;
    return control.data;
}

auto rpm_to_v(const double rpm) {
    constexpr auto wheel_radius = 0.188;
    constexpr auto ratio = 8.21;
    const auto wheel_rpm = rpm / ratio;
    const auto wheel_round = wheel_rpm / 60.;
    const auto v = wheel_round * wheel_radius * 2. * M_PI;
    return v;
}

void update_wheel_speed() {
    const auto left_v = rpm_to_v(report_left_motor_rpm.load());
    const auto right_v = rpm_to_v(report_right_motor_rpm.load());
    report_left_v = left_v;
    report_right_v = right_v;
    auto signed_diff_v = 0.5 * (left_v + right_v);
    if (fabs(signed_diff_v) < 0.3) {
        report_diff_gear_mode = global::control.direction == autonomous_proto::Control_Direction_Value_backward ?
        autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
        if (report_diff_gear_mode == autonomous_proto::VehicleState_Gear_Mode_D) {
            signed_diff_v = std::max(signed_diff_v, 0.);
        }
        if (report_diff_gear_mode == autonomous_proto::VehicleState_Gear_Mode_R) {
            signed_diff_v = std::min(signed_diff_v, 0.);
        }
        report_diff_k = 0;
    } else {
        report_diff_gear_mode = signed_diff_v < 0 ? autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
        report_diff_k = 2. / Config::track_width * (right_v - left_v) / (right_v + left_v);
    }
    report_diff_v = fabs(signed_diff_v);
    report_diff_a = unreliable_acc(report_diff_v);
}

uint8_t recv_mcu1_data[8];
void recv_mcu1() {
    static f1_618_mcu1_t msg{};
    f1_618_mcu1_unpack(&msg, recv_mcu1_data, sizeof(recv_mcu1_data));
    report_left_motor_rpm = static_cast<int64_t>(f1_618_mcu1_m1_speed_decode(msg.m1_speed));
    update_wheel_speed();
}

uint8_t recv_mcu3_data[8];
void recv_mcu3() {
    static f1_618_mcu3_t msg{};
    f1_618_mcu3_unpack(&msg, recv_mcu3_data, sizeof(recv_mcu3_data));
    report_right_motor_rpm = static_cast<int64_t>(f1_618_mcu3_m2_speed_decode(msg.m2_speed));
    update_wheel_speed();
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
        uint32_t tmp2;
    };
    uint8_t data[8];
} ecu_recv_control_400;
#pragma pack()
void recv_control_400() {
    auto signed_vcu_v = static_cast<double>(ecu_recv_control_400.speed - 60) / 3.6;
    if (fabs(signed_vcu_v) < 0.3) {
        report_vcu_gear_mode = global::control.direction == autonomous_proto::Control_Direction_Value_backward ?
        autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
        if (report_vcu_gear_mode == autonomous_proto::VehicleState_Gear_Mode_D) {
            signed_vcu_v = std::max(signed_vcu_v, 0.);
        }
        if (report_vcu_gear_mode == autonomous_proto::VehicleState_Gear_Mode_R) {
            signed_vcu_v = std::min(signed_vcu_v, 0.);
        }
    } else {
        report_vcu_gear_mode = signed_vcu_v < 0 ? autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
    }
    report_vcu_v = fabs(signed_vcu_v);
    report_vcu_a = unreliable_acc(report_vcu_v);
    report_vcu_k = ecu_recv_control_400.curvature * 0.1 - 10.;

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
    auto &r = global::report;
    r.k = report_diff_k.load();
    r.v = report_diff_v.load();
    r.acc = report_diff_a.load();
    r.gear_mode = report_diff_gear_mode.load();

    vs.Clear();
    default_prepare_vs_basic(vs);

    static autonomous_proto::VehicleState_Gear vs_gear{};

    vs.mutable_v()->Add(report_left_v);
    vs.mutable_v()->Add(report_right_v);
    vs.mutable_v()->Add(report_left_motor_rpm);
    vs.mutable_v()->Add(report_right_motor_rpm);
    vs.mutable_v()->Add(report_vcu_v);

    vs.mutable_acc()->Add(report_vcu_a);

    vs.mutable_k()->Add(report_vcu_k);

    vs_gear.Clear();
    vs_gear.set_mode(static_cast<autonomous_proto::VehicleState_Gear_Mode>(report_vcu_gear_mode.load()));
    vs.mutable_gear()->Add(std::move(vs_gear));

    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    if (global::switcher.vehicle_state_pub.on(get_now_ns())) {
        spdlog::info("report diff: k: {:6.3f}", report_diff_k);
        spdlog::info("report diff: direction: {}  v: {:7.3f}", report_diff_gear_mode, report_diff_v);
        spdlog::info("report diff: vl: {:7.3f}  vl: {:7.3f}", report_left_v, report_right_v);
        spdlog::info("report diff: rpm: left: {}  right: {}", report_left_motor_rpm, report_right_motor_rpm);
        spdlog::info("report diff: a: {:7.3f}", report_diff_a);

        spdlog::info("report vcu: k: {:6.3f}", report_vcu_k);
        spdlog::info("report vcu: direction: {}  v: {:7.3f}", report_vcu_gear_mode, report_vcu_v);
        spdlog::info("report vcu: a: {:7.3f}", report_vcu_a);
    }
}

uint8_t* send_throne_143() {
    static throne_type t{};
    global::throne.GetSendThrone(t);
    return t.data;
}

throne_type recv_throne{};
void recv_throne_00000077() {
    static auto run_once = [&]() {
        recv_throne.id_data = 0x77000000;
        return true;
    }();
    global::throne.FacingOthers(recv_throne);
}

int main(int argc, char **argv) {
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::communication_utilities);
    autonomous_log.Init(autonomous_config.communication);
    if (not Config::Load()) {
        spdlog::critical("Config Load failed");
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

    global::throne.want_to_control = true;
    EcuInterfaceCanet::RegisterSender<throne_type>(0x08, 0x00000077, send_throne_143, 143);
    EcuInterfaceCanet::RegisterRecver(0x08, 0x00000077, recv_throne_00000077, recv_throne.data, 0);

    EcuInterfaceCanet::RegisterRecver(0x08, 0x00000400, recv_control_400, ecu_recv_control_400.data, 1000);
    EcuInterfaceCanet::RegisterRecver(0x88, F1_618_MCU1_FRAME_ID, recv_mcu1, recv_mcu1_data, 1000);
    EcuInterfaceCanet::RegisterRecver(0x88, F1_618_MCU3_FRAME_ID, recv_mcu3, recv_mcu3_data, 1000);
    EcuInterfaceCanet::RegisterSender<ecu_send_control_220_type>(0x08, 0x00000220, send_control_220, 50);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

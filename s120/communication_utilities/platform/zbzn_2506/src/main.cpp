#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"

std::atomic_int report_vcu_direction{};
std::atomic<double> report_vcu_v{};
std::atomic<double> report_vcu_a{};
std::atomic<double> report_vcu_k{};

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
    auto signed_vcu_v = static_cast<double>(ecu_recv_control_400.speed - 60) / 3.6;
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

    global::report.gear_mode = report_vcu_direction == -1 ? autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
    global::report.v = fabs(signed_vcu_v);
    global::report.acc = unreliable_acc(report_vcu_v);
    global::report.k = ecu_recv_control_400.curvature * 0.1 - 10.;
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
    default_prepare_vs_basic(vs);
    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    if (duration_check(global::marker.last_control_recv_ns, 200)) {
        spdlog::info("control: k: {:7.3f}", global::control.k);
        spdlog::info("control: direction: {}  v: {:7.3f}",
                     global::control.direction,
                     global::control.v);
    }
    if (global::switcher.vehicle_state_pub.on(get_now_ns())) {
        spdlog::info("report vcu: k: {:6.3f}", report_vcu_k);
        spdlog::info("report vcu: direction: {}  v: {:7.3f}", report_vcu_direction, report_vcu_v);
        spdlog::info("report vcu: a: {:7.3f}", report_vcu_a);
    }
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

#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "c90_v1_1.h"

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

uint8_t* send_110() {
    static c90_v1_1_ca_nnet1_t msg{};
    static auto run_once = [&]() {
        c90_v1_1_ca_nnet1_init(&msg);
        msg.ocu_control_mode = 0b11;
        msg.ocu_chassis_enable = 1;
        msg.ocu_power_mode = 0;
        msg.ocu_cross = 0;
        msg.ocu_veh_spd_limit = 80;
        return true;
    }();

    if (global::control.direction ==  autonomous_proto::Control_Direction_Value_backward) {
        msg.ocu_gear = 0b10;
    } else {
        msg.ocu_gear = 0b01;
    }
    ++msg.ocu_life1;

    static uint8_t data[8];
    c90_v1_1_ca_nnet1_pack(data, &msg, sizeof(data));

    return data;
}

uint8_t* send_113() {
    static c90_v1_1_ca_nnet2_t msg{};
    static auto run_once = [&]() {
        c90_v1_1_ca_nnet2_init(&msg);
        return true;
    }();

    auto final_v = global::control.v.load();
    auto final_k = global::control.k.load();

    if (not global::switcher.ecu_send_control.on(get_now_ns())) {
        final_v = 0.;
        final_k = 0.;
    }
    global::final.v = final_v;
    global::final.k = final_k;
    const auto final_v_sign = global::control.direction ==  autonomous_proto::Control_Direction_Value_backward ? -1 : 1;
    msg.acu_veh_spd_req = c90_v1_1_ca_nnet2_acu_veh_spd_req_encode(final_v * 3.6 * final_v_sign);
    msg.acu_ste_cur_req = c90_v1_1_ca_nnet2_acu_ste_cur_req_encode(final_k);
    ++msg.acu_life;

    static uint8_t data[8];
    c90_v1_1_ca_nnet2_pack(data, &msg, sizeof(data));

    return data;
}

auto rpm_to_v(const double rpm) {
    constexpr auto wheel_radius = 0.188;
    constexpr auto ratio = 8.21;
    const auto wheel_rpm = rpm / ratio;
    const auto wheel_round = wheel_rpm / 60.;
    const auto v = wheel_round * wheel_radius * 2. * M_PI;
    return v * 3.415;
}

auto vcu_gear_to_mode(const uint8_t vcu_gear) {
    switch (vcu_gear) {
        case 0:
            return autonomous_proto::VehicleState_Gear_Mode_N;
        case 1:
            return autonomous_proto::VehicleState_Gear_Mode_D;
        case 2:
            return autonomous_proto::VehicleState_Gear_Mode_R;
        default:
            return autonomous_proto::VehicleState_Gear_Mode_unknown;
    }
}

auto apply_gear_to_signed_v(const double abs_v, const int gear_mode) {
    if (gear_mode == autonomous_proto::VehicleState_Gear_Mode_R) {
        return -abs_v;
    }
    if (gear_mode == autonomous_proto::VehicleState_Gear_Mode_D) {
        return abs_v;
    }
    return 0.;
}

uint8_t recv_221_data[8];
void recv_221() {
    static c90_v1_1_vcu_ca_nnet1_t msg{};
    c90_v1_1_vcu_ca_nnet1_unpack(&msg, recv_221_data, sizeof(recv_221_data));

    report_left_motor_rpm = c90_v1_1_vcu_ca_nnet1_vcu_m1_speed_decode(msg.vcu_m1_speed);
    report_right_motor_rpm = c90_v1_1_vcu_ca_nnet1_vcu_m2_speed_decode(msg.vcu_m2_speed);
    report_left_v = rpm_to_v(std::abs(report_left_motor_rpm));
    report_right_v = rpm_to_v(std::abs(report_right_motor_rpm));

    const auto avg_v = 0.5 * (report_left_v + report_right_v);
    const auto vcu_gear_mode = global::report.gear_mode.load();
    auto signed_diff_v = apply_gear_to_signed_v(avg_v, vcu_gear_mode);
    if (vcu_gear_mode == autonomous_proto::VehicleState_Gear_Mode_unknown) {
        signed_diff_v = 0.5 * (report_left_v * (report_left_motor_rpm < 0 ? -1 : 1) +
                               report_right_v * (report_right_motor_rpm < 0 ? -1 : 1));
    }

    if (fabs(signed_diff_v) < 0.2) {
        if (vcu_gear_mode == autonomous_proto::VehicleState_Gear_Mode_unknown) {
            report_diff_gear_mode = global::control.direction == autonomous_proto::Control_Direction_Value_backward ?
            autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
        } else {
            report_diff_gear_mode = vcu_gear_mode;
        }
        signed_diff_v = apply_gear_to_signed_v(avg_v, report_diff_gear_mode);
        report_diff_k = 0;
    } else {
        report_diff_gear_mode = signed_diff_v < 0 ? autonomous_proto::VehicleState_Gear_Mode_R : autonomous_proto::VehicleState_Gear_Mode_D;
        report_diff_k = 2. / Config::track_width * (report_right_v - report_left_v) / (report_right_v + report_left_v);
    }
    report_diff_v = fabs(signed_diff_v);
    report_diff_a = unreliable_acc(report_diff_v);
}

uint8_t recv_222_data[8];
void recv_222() {
    static c90_v1_1_vcu_ca_nnet2_t msg{};
    c90_v1_1_vcu_ca_nnet2_unpack(&msg, recv_222_data, sizeof(recv_222_data));
    if (msg.vcu_control_mode == 0b11) {
        global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
    } else {
        global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_unknown;
    }

    global::report.gear_mode = vcu_gear_to_mode(msg.vcu_gear);
    global::report.throttle = c90_v1_1_vcu_ca_nnet2_vcu_aps_decode(msg.vcu_aps);
    global::report.brake = c90_v1_1_vcu_ca_nnet2_vcu_bps_decode(msg.vcu_bps);
}

#pragma pack(1)
union {
    struct {
        uint16_t tmp1;
        uint16_t raw_speed;
        uint16_t tmp2;
        uint16_t raw_curvature;
    };
    uint8_t data[8];
} ecu_recv_410;
#pragma pack()
void recv_410() {
    auto signed_vcu_v = static_cast<double>(ecu_recv_410.raw_speed * 0.05 - 100) / 3.6;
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
    report_vcu_k = ecu_recv_410.raw_curvature * 0.0001 - 1;
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    auto &r = global::report;
    r.k = report_diff_k.load();
    r.v = report_diff_v.load();
    r.acc = report_diff_a.load();
    if (r.gear_mode == autonomous_proto::VehicleState_Gear_Mode_unknown) {
        r.gear_mode = report_diff_gear_mode.load();
    }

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
    vs_gear.set_mode(static_cast<autonomous_proto::VehicleState_Gear_Mode>(global::report.gear_mode.load()));
    vs.mutable_gear()->Add(std::move(vs_gear));

    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    if (global::switcher.vehicle_state_pub.on(get_now_ns())) {
        fmt::print("report diff: k: {:6.3f}\n", report_diff_k);
        fmt::print("report diff: direction: {}  v: {:7.3f}\n", report_diff_gear_mode, report_diff_v);
        fmt::print("report diff: vl: {:7.3f}  vl: {:7.3f}\n", report_left_v, report_right_v);
        fmt::print("report diff: rpm: left: {}  right: {}\n", report_left_motor_rpm, report_right_motor_rpm);
        fmt::print("report diff: a: {:7.3f}\n", report_diff_a);

        fmt::print("report vcu: k: {:6.3f}\n", report_vcu_k);
        fmt::print("report vcu: direction: {}  v: {:7.3f}\n", global::report.gear_mode.load(), report_vcu_v);
        fmt::print("report vcu: a: {:7.3f}\n", report_vcu_a);
        fflush(stdout);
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


    struct T1{};
    EcuInterfaceCanet::RegisterSender<T1>(C90_V1_1_CA_NNET1_IS_EXTENDED? 0x88 : 0x08, C90_V1_1_CA_NNET1_FRAME_ID, send_110, 50);
    struct T2{};
    EcuInterfaceCanet::RegisterSender<T2>(C90_V1_1_CA_NNET2_IS_EXTENDED? 0x88 : 0x08, C90_V1_1_CA_NNET2_FRAME_ID, send_113, 50);

    EcuInterfaceCanet::RegisterRecver(C90_V1_1_VCU_CA_NNET1_IS_EXTENDED? 0x88 : 0x08, C90_V1_1_VCU_CA_NNET1_FRAME_ID, recv_221, recv_221_data, 100 * 10);
    EcuInterfaceCanet::RegisterRecver(C90_V1_1_VCU_CA_NNET2_IS_EXTENDED? 0x88 : 0x08, C90_V1_1_VCU_CA_NNET2_FRAME_ID, recv_222, recv_222_data, 100 * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, 0x410, recv_410, ecu_recv_410.data, 100 * 10);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

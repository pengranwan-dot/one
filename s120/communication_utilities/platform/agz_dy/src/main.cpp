#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "stopper.hpp"
#include "acc_smoother.hpp"
#include "can_matrix_2_0_20251231_to_ipc.h"

inline auto k_from_angle_degree(double angle_degree) {
    auto a = fabs(angle_degree / 35. * 100.);
    if (a < 30) {
        auto b = a / 30. * 0.0208;
        return angle_degree > 0? b : -b;
    }
    if (a < 60) {
        auto b = 0.0208 + (a - 30.) / (60. - 30.) * (0.0385 - 0.0208);
        return angle_degree > 0 ? b : -b;
    }
    auto b = 0.0385 + (a - 60.) / (100. - 60.) * (0.091 - 0.0385);
    return angle_degree > 0 ? b : -b;
}

inline auto u_from_k(double k) {
    auto abs_k = fabs(k);
    if (abs_k < 0.0208) {
        auto b = abs_k / 0.0208 * 30.;
        return k > 0? b : -b;
    }
    if (abs_k < 0.0385) {
        auto b = 30. + (abs_k - 0.0208) / (0.0385 - 0.0208) * (60. - 30.);
        return k > 0? b : -b;
    }
    auto b = 60 + (abs_k - 0.0385) / (0.091 - 0.0385) * (100. - 60.);
    return k > 0? b : -b;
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


std::atomic_bool send_generator{};

uint8_t recv_vcu1_data[8];
void recv_vcu1() {
    static can_matrix_2_0_20251231_to_ipc_vcu_to_ipc1_t msg{};
    can_matrix_2_0_20251231_to_ipc_vcu_to_ipc1_unpack(&msg, recv_vcu1_data, sizeof(recv_vcu1_data));
    switch (msg.gear) {
        case 0b00:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_N;
            break;
        case 0b01:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_D;
            break;
        case 0b10:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_R;
            break;
        case 0b11:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_P;
            break;
        default:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_unknown;
            break;
    }

    auto report_kph = can_matrix_2_0_20251231_to_ipc_vcu_to_ipc1_vehicle_speed_decode(msg.vehicle_speed);
    if (global::report.gear_mode != autonomous_proto::VehicleState_Gear_Mode_D and
        global::report.gear_mode != autonomous_proto::VehicleState_Gear_Mode_R) {
        report_kph = 0;
    }
    global::report.v = report_kph / 3.6;

    const auto report_angle_degree = -can_matrix_2_0_20251231_to_ipc_vcu_to_ipc1_steering_angle_decode(msg.steering_angle);
    global::report.angle = math_radians(report_angle_degree);
    // todo calibrate this
    global::report.k = k_from_angle_degree(report_angle_degree);
}

std::atomic<double> real_send_ku_atomic{};

uint8_t* send_vcu1() {
    static can_matrix_2_0_20251231_to_ipc_ipc_to_vcu1_t msg{};
    static auto run_once = [&]() {
        can_matrix_2_0_20251231_to_ipc_ipc_to_vcu1_init(&msg);
        msg.generator_control = 1;
        msg.emergency_stop = 0;
        msg.heart_beat = 0;
        msg.brake_enable = 1;
        return true;
    }();
    auto final_v = global::control.v.load();
    auto final_k = global::control.k.load();
    auto final_gear = autonomous_proto::control_direction_to_state_gear(global::control.direction.load());
    if (final_gear != autonomous_proto::VehicleState_Gear_Mode_D and final_gear != autonomous_proto::VehicleState_Gear_Mode_R) {
        final_gear = autonomous_proto::VehicleState_Gear_Mode_P;
    }
    msg.generator_control = 1;
    if (not global::switcher.ecu_send_control.on(get_now_ns())) {
        //msg.generator_control = 0;
        final_v = 0;
        final_k = 0;
        final_gear = autonomous_proto::VehicleState_Gear_Mode_P;
    }
    bool need_brake = false;
    const auto report_gear_mode = global::report.gear_mode.load();
    const auto report_v = global::report.v.load();
    if (report_gear_mode != final_gear) {
        final_v = 0;
        final_k = 0;
        need_brake = true;
    }
    const auto report_stop_gear = (report_gear_mode == autonomous_proto::VehicleState_Gear_Mode_P) or
                                  (report_gear_mode == autonomous_proto::VehicleState_Gear_Mode_N);
    auto issue_gear = fabs(report_v) < 0.2 or report_stop_gear? final_gear : report_gear_mode;

    switch (issue_gear) {
        case autonomous_proto::VehicleState_Gear_Mode_D:
            msg.gear = 0b01;
            break;
        case autonomous_proto::VehicleState_Gear_Mode_R:
            msg.gear = 0b10;
            break;
        case autonomous_proto::VehicleState_Gear_Mode_P:
            msg.gear = 0b11;
            break;
        case autonomous_proto::VehicleState_Gear_Mode_N:
            msg.gear = 0b00;
            break;
        default:
            msg.gear = 0b11;
            break;
    }

    if (final_v < report_v - 0.05) {
        msg.brake_enable = 1;
    } else {
        msg.brake_enable = 0;
    }

    // // override active brake logic
    // msg.brake_enable = 0;
    // if (final_v < report_v - 0.4) {  // or some bigger value
    //     msg.brake_enable = 1;
    // }
    // if (msg.brake_enable == 1) {
    //     final_v = std::max(report_v - 0.8, 0.0);
    //     final_v = 0.1;
    // }

    msg.target_speed = can_matrix_2_0_20251231_to_ipc_ipc_to_vcu1_target_speed_encode(final_v * 3.6);
    msg.steering_angle = can_matrix_2_0_20251231_to_ipc_ipc_to_vcu1_steering_angle_encode(final_k);
    const auto real_send_ku = u_from_k(final_k);
    // const auto real_send_ku = final_k;
    real_send_ku_atomic = real_send_ku;
    msg.steering_angle = (uint16_t)((-real_send_ku - -100.0) / 0.048828);
    ++msg.heart_beat;

    send_generator = msg.generator_control;

    global::final.v = final_v;
    global::final.k = final_k;
    global::final.gear = issue_gear;
    global::final.brake = need_brake;

    static uint8_t data[8];
    can_matrix_2_0_20251231_to_ipc_ipc_to_vcu1_pack(data, &msg, sizeof(data));
    return data;
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
    vs.Clear();
    default_prepare_vs_basic(vs);
    default_prepare_vs_engine(vs);
    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    fmt::print("send generator: {}\n", send_generator.load());
    fmt::print("real send ku: {}\n", real_send_ku_atomic.load());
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


    global::throne.want_to_control = true;
    EcuInterfaceCanet::RegisterSender<throne_type>(0x08, 0x00000077, send_throne_143, 143);
    EcuInterfaceCanet::RegisterRecver(0x08, 0x00000077, recv_throne_00000077, recv_throne.data, 500);


    EcuInterfaceCanet::RegisterRecver(CAN_MATRIX_2_0_20251231_TO_IPC_VCU_TO_IPC1_IS_EXTENDED ? 0x88 : 0x08,
                                      CAN_MATRIX_2_0_20251231_TO_IPC_VCU_TO_IPC1_FRAME_ID,
                                      recv_vcu1,
                                      recv_vcu1_data,
                                      100 * 10);


    struct T1{};
    EcuInterfaceCanet::RegisterSender<T1>(CAN_MATRIX_2_0_20251231_TO_IPC_IPC_TO_VCU1_IS_EXTENDED ? 0x88 : 0x08,
                                          CAN_MATRIX_2_0_20251231_TO_IPC_IPC_TO_VCU1_FRAME_ID,
                                          send_vcu1,
                                          20);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

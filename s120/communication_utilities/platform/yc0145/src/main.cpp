#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "yc0145.h"
#include "stopper.hpp"
#include "acc_smoother.hpp"

constexpr double steer_coefficient{23.688175};

inline auto gear_match(int control_gear, int report_gear) {
    if (control_gear == autonomous_proto::Control_Direction_Value_forward and
        report_gear == autonomous_proto::VehicleState_Gear_Mode_D) {
        return true;
    }
    if (control_gear == autonomous_proto::Control_Direction_Value_backward and
        report_gear == autonomous_proto::VehicleState_Gear_Mode_R) {
        return true;
    }
    if (control_gear == autonomous_proto::Control_Direction_Value_neutral and
        report_gear == autonomous_proto::VehicleState_Gear_Mode_N) {
        return true;
    }
    return false;
}

uint8_t* send_auto_request() {
    yc0145_auto_request_t msg{};
    if (yc0145_auto_request_init(&msg) != 0) {
        return nullptr;
    }

    const auto now_ns = get_now_ns();

    double final_k{0}, final_t{0}, final_b{0};
    autonomous_proto::VehicleState_Gear_Mode final_gear{autonomous_proto::VehicleState_Gear_Mode_N};

    final_k = global::control.k;
    final_t = global::control.throttle;
    final_b = global::control.brake;
    final_gear = autonomous_proto::control_direction_to_state_gear(global::control.direction);

    auto gear_direction_change = [](int control_gear, int report_gear) {
        if (control_gear == autonomous_proto::Control_Direction_Value_forward and
            report_gear == autonomous_proto::VehicleState_Gear_Mode_R) {
            return true;
        }
        if (control_gear == autonomous_proto::Control_Direction_Value_backward and
            report_gear == autonomous_proto::VehicleState_Gear_Mode_D) {
            return true;
        }
        return false;
    };

    if (not gear_match(global::control.direction, global::report.gear_mode)) {
        static BrakeStopper stopper(50, 8, 3);
        final_t = 0;
        final_b = stopper.Get(now_ns);
        if (gear_direction_change(global::control.direction, global::report.gear_mode)) {
            final_gear = autonomous_proto::VehicleState_Gear_Mode_N;
        }
        if (global::report.v > 0.1) {
            final_gear = (autonomous_proto::VehicleState_Gear_Mode)global::report.gear_mode.load();
        }
    }

    if (not global::switcher.ecu_send_control.on(now_ns)) {
        static BrakeStopper stopper(60, 15, 3);
        final_t = 0;
        final_b = stopper.Get(now_ns);
        final_gear = autonomous_proto::VehicleState_Gear_Mode_N;
    }

    global::final.k = final_k;
    global::final.throttle = final_t;
    global::final.brake = final_b;
    global::final.gear = final_gear;

    auto protocol_k = [](double k) {
        return -math_degrees(atan(k * Config::wheel_base)) * steer_coefficient;
    };
    auto protocol_t = [](double t) {
        return t;
    };
    auto protocol_b = [](double b) {
        return b * -0.15;
    };
    auto protocol_gear = [](autonomous_proto::VehicleState_Gear_Mode g) {
        switch (g) {
            case autonomous_proto::VehicleState_Gear_Mode_D:
                return 1;
            case autonomous_proto::VehicleState_Gear_Mode_R:
                return 2;
            default:
                return 0;
        }
    };

    msg.auto_deg_steerangel = yc0145_auto_request_auto_deg_steerangel_encode(protocol_k(final_k));
    msg.auto_percent_torque = yc0145_auto_request_auto_percent_torque_encode(protocol_t(final_t));
    msg.auto_mps2_xbr_request = yc0145_auto_request_auto_mps2_xbr_request_encode(protocol_b(final_b));
    msg.auto_select_gear = yc0145_auto_request_auto_select_gear_encode(protocol_gear(final_gear));

    static uint8_t data[8];
    if (not yc0145_auto_request_pack(data, &msg, sizeof(data))) {
        spdlog::error("pack auto_request failed");
        return nullptr;
    }
    return data;
}

uint8_t auto_status_recv_data[8];
void recv_auto_status() {
    yc0145_auto_status_t msg{};
    if (yc0145_auto_status_unpack(&msg, auto_status_recv_data, sizeof(auto_status_recv_data)) != 0) {
        spdlog::error("unpack auto_status failed");
        return;
    }
    const auto drv_mode_working = yc0145_auto_status_drv_mode_working_decode(msg.drv_mode_working);
    const auto drv_follow_path_mode = yc0145_auto_status_drv_follow_path_mode_decode(msg.drv_follow_path_mode);
    if ((int)drv_mode_working == 3 and (int)drv_follow_path_mode == 1) {
        global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
    } else {
        global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_unknown;
    }
}

uint8_t ehps_2_recv_data[8];
void recv_ehps_2() {
    yc0145_ehps_2_t msg{};
    if (yc0145_ehps_2_unpack(&msg, ehps_2_recv_data, sizeof(ehps_2_recv_data)) != 0) {
        spdlog::error("unpack ehps_2 failed");
        return;
    }
    double steer = -math_radians(yc0145_ehps_2_actual_steering_angle1_decode(msg.actual_steering_angle1));
    double angle = steer / steer_coefficient;
    double steer_speed = yc0145_ehps_2_actual_steering_velocity1_decode(msg.actual_steering_velocity1);
    double steer_torque = yc0145_ehps_2_electric_machinery_wheel_torque1_decode(msg.electric_machinery_wheel_torque1);

    global::report.steer = steer;
    global::report.angle = angle;
    global::report.k = tan(angle) / Config::wheel_base;
    global::report.steer_speed = steer_speed;
    global::report.angle_velocity = steer_speed / steer_coefficient;
    global::report.steer_torque = steer_torque;
}

uint8_t etc2_recv_data[8];
void recv_etc2() {
    yc0145_etc2_t msg{};
    if (yc0145_etc2_unpack(&msg, etc2_recv_data, sizeof(etc2_recv_data)) != 0) {
        spdlog::error("unpack etc2 failed");
        return;
    }
    const auto transmission_current_gear = yc0145_etc2_transmission_current_gear_decode(msg.transmission_current_gear);
    global::report.gear_selection = (int)transmission_current_gear;
    do {
        if ((int)transmission_current_gear > 0) {
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_D;
            break;
        }
        if ((int)transmission_current_gear == 0) {
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_N;
            break;
        }
        if ((int)transmission_current_gear < 0) {
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_R;
            break;
        }
    } while (false);
    double selection_ratio = yc0145_etc2_transmission_actual_gear_ratio_decode(msg.transmission_actual_gear_ratio);
    global::report.gear_selection_ratio = selection_ratio;
}

uint8_t ccvs_recv_data[8];
void recv_ccvs() {
    yc0145_ccvs_t msg{};
    if (yc0145_ccvs_unpack(&msg, ccvs_recv_data, sizeof(ccvs_recv_data)) != 0) {
        spdlog::error("unpack ccvs failed");
        return;
    }
    const auto wheel_based_vehicle_speed = yc0145_ccvs_wheel_based_vehicle_speed_decode(msg.wheel_based_vehicle_speed);
    const auto v = wheel_based_vehicle_speed / 3.6;
    global::report.v = v;
    global::report.acc = unreliable_acc(v);
}

uint8_t eec1_recv_data[8];
void recv_eec1() {
    yc0145_eec1_t msg{};
    if (yc0145_eec1_unpack(&msg, eec1_recv_data, sizeof(eec1_recv_data)) != 0) {
        spdlog::error("unpack eec1 failed");
        return;
    }
    const auto actual_engine_percent_torque = yc0145_eec1_actual_engine_percent_torque_decode(msg.actual_engine_percent_torque);
    double rpm = yc0145_eec1_engine_speed_decode(msg.engine_speed);
    global::report.throttle = actual_engine_percent_torque * 0.8;
    global::report.engine.rpm = rpm;
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    vs.Clear();
    prepare_vs_basic(vs);
    prepare_vs_engine(vs);
    prepare_vs_info(vs, get_now_ns());
}

int main(int argc, char **argv) {
    if (not Config::Load()) {
        return 0;
    }
    AutonomousLog::Init(Config::log_file_level, Config::log_console_level);
    if (not EcuInterfaceCanet::Init()) {
        spdlog::critical("error: ecu init failed");
        return 0;
    }
    if (not CommandServer::Init()) {
        spdlog::critical("error: command server init failed");
        return 0;
    }

    EcuInterfaceCanet::RegisterRecver(YC0145_AUTO_STATUS_IS_EXTENDED ? 0x88 : 0x08,
                                      YC0145_AUTO_STATUS_FRAME_ID,
                                      recv_auto_status,
                                      auto_status_recv_data,
                                      YC0145_AUTO_STATUS_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(YC0145_EHPS_2_IS_EXTENDED ? 0x88 : 0x08,
                                      YC0145_EHPS_2_FRAME_ID,
                                      recv_ehps_2,
                                      ehps_2_recv_data,
                                      YC0145_EHPS_2_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(YC0145_ETC2_IS_EXTENDED ? 0x88 : 0x08,
                                      YC0145_ETC2_FRAME_ID,
                                      recv_etc2,
                                      etc2_recv_data,
                                      YC0145_ETC2_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(YC0145_CCVS_IS_EXTENDED ? 0x88 : 0x08,
                                      YC0145_CCVS_FRAME_ID,
                                      recv_ccvs,
                                      ccvs_recv_data,
                                      YC0145_CCVS_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(YC0145_EEC1_IS_EXTENDED ? 0x88 : 0x08,
                                      YC0145_EEC1_FRAME_ID,
                                      recv_eec1,
                                      eec1_recv_data,
                                      YC0145_EEC1_CYCLE_TIME_MS * 10);

    struct T1{};
    EcuInterfaceCanet::RegisterSender<T1>(YC0145_AUTO_REQUEST_IS_EXTENDED ? 0x88 : 0x08,
                                          YC0145_AUTO_REQUEST_FRAME_ID,
                                          send_auto_request,
                                          YC0145_AUTO_REQUEST_CYCLE_TIME_MS);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    MWInterface::prepare_vs = prepare_vs;
    MWInterface::Start();
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}
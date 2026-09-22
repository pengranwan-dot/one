#include <numeric>

#include "speed.h"

#include "acc_smoother.hpp"
#include "agz_fs.h"
#include "command_server.hpp"
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "stopper.hpp"
#include "steer_calibration.hpp"

std::atomic<double> control_throttle{};
std::atomic<double> control_brake{};

std::atomic_int report_vcu_emergency{false};
std::atomic_int report_vcu_eps_support_enable{false};
std::atomic_int report_vcu_oil_pump_status{false};

std::atomic_int report_ebs_emerg_brake_tx{};
std::atomic_int report_ebs_pb_applied_tx{};
std::atomic_int report_ebs_pb_released_tx{};
std::atomic_int report_ebs_pb_applied{};
std::atomic_int report_ebs_pb_release{};

std::atomic_int report_eps_work_mode{};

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

std::atomic_int atomic_veh_hv_sts{};
std::atomic_int atomic_brake_switch{};
std::atomic_int atomic_hand_brake_switch{};
std::atomic_int atomic_auxiliary_box_gear{};
std::atomic_int atomic_eps_support_enable{};
std::atomic_int atomic_oil_pump_status{};
std::atomic<double> atomic_acltr_pedal_ap_position{};
std::atomic<double> atomic_brake_pedal_position{};
uint8_t recv_vcu210_data[8];
void recv_vcu210() {
    static agz_fs_vcu_to_ipc_t msg{};
    agz_fs_vcu_to_ipc_unpack(&msg, recv_vcu210_data, sizeof(recv_vcu210_data));
    switch (msg.act_gear) {
        case 0b00:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_N;
            break;
        case 0b01:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_D;
            break;
        case 0b10:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_R;
            break;
        default:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_unknown;
            break;
    }
    switch (msg.vcu_veh_model) {
        case 0:
            global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_manual_driving;
            break;
        case 1:
            global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
            break;
        default:
            global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_unknown;
            break;
    }

    report_vcu_emergency          = msg.emergency_stop_status;
    report_vcu_eps_support_enable = msg.eps_support_enable;
    report_vcu_oil_pump_status    = msg.oil_pump_status;

    global::report.v = agz_fs_vcu_to_ipc_vehicle_speed_decode(msg.vehicle_speed) / 3.6;
    global::report.driver.throttle =
        agz_fs_vcu_to_ipc_acltr_pedal_ap_position_decode(msg.acltr_pedal_ap_position);
    global::report.driver.brake =
        agz_fs_vcu_to_ipc_brake_pedal_position_decode(msg.brake_pedal_position);

    atomic_veh_hv_sts         = msg.veh_hv_sts;
    atomic_brake_switch       = msg.brake_switch;
    atomic_hand_brake_switch  = msg.hand_brake_switch;
    atomic_auxiliary_box_gear = msg.auxiliary_box_gear;
    atomic_eps_support_enable = msg.eps_support_enable;
    atomic_oil_pump_status    = msg.oil_pump_status;
    atomic_acltr_pedal_ap_position =
        agz_fs_vcu_to_ipc_acltr_pedal_ap_position_decode(msg.acltr_pedal_ap_position);
    atomic_brake_pedal_position =
        agz_fs_vcu_to_ipc_brake_pedal_position_decode(msg.brake_pedal_position);
}

std::atomic<double> atomic_rear_motor_speed{};
std::atomic<double> atomic_rear_motor_torque{};
uint8_t recv_vcu211_data[8];
void recv_vcu211() {
    static agz_fs_vcu_to_ipc1_t msg{};
    agz_fs_vcu_to_ipc1_unpack(&msg, recv_vcu211_data, sizeof(recv_vcu211_data));
    atomic_rear_motor_speed  = agz_fs_vcu_to_ipc1_rear_motor_speed_decode(msg.rear_motor_speed);
    atomic_rear_motor_torque = agz_fs_vcu_to_ipc1_rear_motor_torque_decode(msg.rear_motor_torque);

    // todo this may report addon speed, and use torque as real throttle in autonomous
}

std::atomic<double> atomic_eps_hand_torq{};
std::atomic<double> atomic_eps_motor_torq{};
uint8_t recv_eps212_data[8];
void recv_eps212() {
    static agz_fs_eps_to_ipc_t msg{};
    agz_fs_eps_to_ipc_unpack(&msg, recv_eps212_data, sizeof(recv_eps212_data));
    const auto report_steer_degree = agz_fs_eps_to_ipc_steering_angle_decode(msg.steering_angle);
    // const auto report_angle_degree = report_steer_degree / 23.0;
    // const auto report_angle        = math_radians(report_angle_degree);
    global::report.steer           = math_radians(report_steer_degree);

    global::report.k = steer_calibration::k_from_steer_degree(report_steer_degree);
    global::report.angle = atan(Config::wheel_base * global::report.k);

    report_eps_work_mode  = msg.eps_work_mode;
    atomic_eps_hand_torq  = agz_fs_eps_to_ipc_eps_hand_torq_decode(msg.eps_hand_torq);
    atomic_eps_motor_torq = agz_fs_eps_to_ipc_eps_motor_torq_decode(msg.eps_motor_torq);
}

// std::atomic_int atomic_b1_press_current_tx{};
uint8_t recv_ebs213_data[8];
void recv_ebs213() {
    static agz_fs_ebs_to_ipc_t msg{};
    agz_fs_ebs_to_ipc_unpack(&msg, recv_ebs213_data, sizeof(recv_ebs213_data));
    report_ebs_emerg_brake_tx = msg.emerg_braketx;
    report_ebs_pb_applied_tx  = msg.pb_appliedtx;
    report_ebs_pb_released_tx = msg.pb_releasedtx;
    report_ebs_pb_applied     = msg.pb_applied;
    report_ebs_pb_release     = msg.pb_release;
    global::report.brake = agz_fs_ebs_to_ipc_b1_press_currenttx_decode(msg.b1_press_currenttx) /
                           8.5;  // kPa 1percent match 8.5kPa
}


std::atomic_int final_send_gear{};
std::atomic_int final_send_generator{};
std::atomic_int final_target_torque{};
std::atomic_int final_gear_box_mode{};
uint8_t* send_ipc_to_vcu() {
    static const auto use_torque_control = autonomous_config.communication["use_torque_control"].as<bool>(true);
    // vcu needs always send
    // if (global::report.mode.vehicle != autonomous_proto::VehicleState_Mode_Enum_autonomous) {
    //     return nullptr;
    // }
    static agz_fs_ipc_to_vcu_t msg{};
    static auto run_once = [&]() {
        agz_fs_ipc_to_vcu_init(&msg);
        msg.emergency_stop    = 0;
        msg.generator_control = 1;
        msg.gear              = 0;
        msg.gear_box_mode     = 1;
        msg.ipc_veh_model     = 0;
        msg.heart_beat        = 0;
        return true;
    }();
    auto autonomous_judge = [&]() {
        if (global::report.mode.vehicle != autonomous_proto::VehicleState_Mode_Enum_autonomous) {
            return false;
        }
        if (global::report.driver.brake > 20) {
            return false;
        }
        return true;
    };
    const auto local_autonomous = autonomous_judge();
    const auto key_is_auto = global::report.mode.vehicle == autonomous_proto::VehicleState_Mode_Enum_autonomous;
    const auto hv_is_on = atomic_veh_hv_sts == 1;

    // const auto handbrake    = (report_ebs_pb_applied_tx == 1) or (report_ebs_pb_released_tx != 0)
    // or
    //                           (report_ebs_emerg_brake_tx == 1);
    const auto handbrake    = (report_ebs_pb_applied_tx == 1);
    auto send_default_judge = [&]() {
        if (not global::switcher.ecu_send_control.on(get_now_ns())) {
            return true;
        }
        if (not local_autonomous) {
            return true;
        }
        if (report_eps_work_mode != 1) {
            return true;
        }
        return false;
    };
    const auto send_default = send_default_judge();
    msg.ipc_veh_model       = local_autonomous ? 1 : 0;
    if (send_default and handbrake) {
        // keep handbrake
        msg.generator_control = 0;
        if (global::switcher.ecu_send_control.on(get_now_ns())) {
            msg.generator_control = 1;
        }

        msg.gear               = 0;
        msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(0);
        global::final.gear     = autonomous_proto::VehicleState_Gear_Mode_N;
        global::final.throttle = 0;
    }
    if (not send_default and handbrake) {
        // we have not right release handbrake here, keep send default
        msg.generator_control = key_is_auto? 1 : 0;
        msg.gear               = 0;
        msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(0);
        global::final.gear     = autonomous_proto::VehicleState_Gear_Mode_N;
        global::final.throttle = 0;
    }
    if (send_default and not handbrake) {
        // same as above
        msg.generator_control = 0;
        if (global::switcher.ecu_send_control.on(get_now_ns())) {
            msg.generator_control = 1;
        }
        msg.gear               = 0;
        msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(0);
        global::final.gear     = autonomous_proto::VehicleState_Gear_Mode_N;
        global::final.throttle = 0;
    }
    if (not send_default and not handbrake) {
        msg.generator_control = key_is_auto? 1 : 0;
        // auto final_t = global::control.throttle.load();
        static const auto mass = autonomous_config.communication["mass"].as<double>(5000);
        static const auto torque_limit = autonomous_config.communication["torque_limit"].as<double>(860);
        static const auto torque_init = autonomous_config.communication["torque_init"].as<double>(430);
        double pitch = 0.0; // TODO: get pitch from nav data
        auto final_t = solveMotorTorqueAll(
            global::control.acc.load(),
            global::report.v.load(),
            pitch,
            torque_limit,
            torque_init,
            mass,
            false
        );
        final_t /= 21.5;
        if (not use_torque_control) {
            final_t = global::control.throttle.load();
        }
        auto final_gear =
            autonomous_proto::control_direction_to_state_gear(global::control.direction.load());
        if (final_gear != autonomous_proto::VehicleState_Gear_Mode_D and
            final_gear != autonomous_proto::VehicleState_Gear_Mode_R) {
            final_gear = autonomous_proto::VehicleState_Gear_Mode_N;
        }
        if (final_gear != global::report.gear_mode) {
            final_t = 0;
            if (global::report.gear_mode != autonomous_proto::VehicleState_Gear_Mode_N) {
                final_gear = autonomous_proto::VehicleState_Gear_Mode_N;
            }
        }
        // if (final_gear != global::report.gear_mode) {
        //     if (global::report.brake < 15) {
        //         final_gear = global::
        //     }
        // }
        global::final.gear = final_gear;
        global::final.throttle = final_t;
        switch (final_gear) {
            case autonomous_proto::VehicleState_Gear_Mode_N:
                msg.gear               = 0;
                msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(0);
                global::final.throttle = 0;
                break;
            case autonomous_proto::VehicleState_Gear_Mode_D:
                msg.gear               = 1;
                msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(final_t * 21.5);
                global::final.throttle = final_t;
                break;
            case autonomous_proto::VehicleState_Gear_Mode_R:
                msg.gear               = 2;
                msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(final_t * -21.5);
                global::final.throttle = final_t;
                break;
            default:
                msg.gear               = 0;
                msg.target_torque      = agz_fs_ipc_to_vcu_target_torque_encode(0);
                global::final.throttle = 0;
                break;
        }
    }

    // if (key_is_auto and hv_is_on) {
    //     msg.generator_control = 1;
    // }
    // if (key_is_auto and not hv_is_on) {
    //     if (global::report.brake < 15) {
    //         msg.generator_control = 0;
    //     } else {
    //         msg.generator_control = 1;
    //     }
    // }
    // if (not key_is_auto) {
    //     msg.generator_control = 0;
    // }



    final_send_gear = msg.gear;
    final_send_generator = msg.generator_control;
    // TODO: calcualte msg.target_torque using functions in speed.h (or motor_torque.h directly)
    final_target_torque = agz_fs_ipc_to_vcu_target_torque_decode(msg.target_torque);
    final_gear_box_mode = msg.gear_box_mode;

    control_throttle = final_target_torque;

    ++msg.heart_beat;

    static uint8_t data[8];
    agz_fs_ipc_to_vcu_pack(data, &msg, sizeof(data));
    return data;
}


std::atomic_int send_ipc_veh_model{};
uint8_t* send_ipc_to_eps() {
    auto autonomous_judge = [&]() {
        if (global::report.mode.vehicle != autonomous_proto::VehicleState_Mode_Enum_autonomous) {
            return false;
        }
        if (global::report.driver.brake > 20) {
            return false;
        }
        return true;
    };
    const auto local_autonomous = autonomous_judge();
    if (not local_autonomous) {
        return nullptr;
    }
    static agz_fs_ipc_to_eps_t msg{};
    static auto run_once = [&]() {
        agz_fs_ipc_to_eps_init(&msg);
        msg.eps_support_enable = 1;
        msg.oil_pump_status    = 1;
        msg.ipc_veh_model      = 1;
        msg.heart_beat         = 0;
        return true;
    }();
    msg.eps_support_enable = report_vcu_eps_support_enable;
    msg.oil_pump_status    = report_vcu_oil_pump_status;

    // const auto handbrake    = (report_ebs_pb_applied_tx == 1) or (report_ebs_pb_released_tx != 0)
    // or
    //                           (report_ebs_emerg_brake_tx == 1);
    const auto handbrake    = (report_ebs_pb_applied_tx == 1);
    auto send_default_judge = [&]() {
        if (not global::switcher.ecu_send_control.on(get_now_ns())) {
            return true;
        }
        if (not local_autonomous) {
            return true;
        }
        if (report_eps_work_mode != 1) {
            return true;
        }
        return false;
    };
    const auto send_default = send_default_judge();
    msg.ipc_veh_model       = local_autonomous ? 1 : 0;
    if (send_default and handbrake) {
        // keep handbrake
        if (report_eps_work_mode == 5) {
            msg.ipc_veh_model = 0;
        }
        msg.steering_angle = agz_fs_ipc_to_eps_steering_angle_encode(0);
        global::final.k    = 0;
    }
    if (not send_default and handbrake) {
        // we have not right release handbrake here, keep send default
        msg.steering_angle = agz_fs_ipc_to_eps_steering_angle_encode(0);
        global::final.k    = 0;
    }
    if (send_default and not handbrake) {
        // same as above
        if (report_eps_work_mode == 5) {
            msg.ipc_veh_model = 0;
        }
        msg.steering_angle = agz_fs_ipc_to_eps_steering_angle_encode(0);
        global::final.k    = 0;
    }
    if (not send_default and not handbrake) {
        const auto final_k = global::control.k.load();
        global::final.k    = final_k;
        // todo test send degree as k
        const auto final_degree = steer_calibration::steer_degree_from_k(final_k);
        msg.steering_angle      = agz_fs_ipc_to_eps_steering_angle_encode(final_degree);
    }
    ++msg.heart_beat;
    send_ipc_veh_model = msg.ipc_veh_model;

    static uint8_t data[8];
    agz_fs_ipc_to_eps_pack(data, &msg, sizeof(data));
    return data;
}

uint8_t* send_ipc_to_ebs() {
    static const auto use_torque_control = autonomous_config.communication["use_torque_control"].as<bool>(true);
    auto autonomous_judge = [&]() {
        if (global::report.mode.vehicle != autonomous_proto::VehicleState_Mode_Enum_autonomous) {
            return false;
        }
        if (global::report.driver.brake > 20) {
            return false;
        }
        return true;
    };
    const auto local_autonomous = autonomous_judge();

    if (not local_autonomous) {
        return nullptr;
    }
    static agz_fs_ipc_to_ebs_t msg{};
    static auto run_once = [&]() {
        agz_fs_ipc_to_ebs_init(&msg);
        msg.brake_position = 0;
        msg.pb_appliedtx   = 0;
        msg.pb_releasedtx  = 1;
        return true;
    }();

    // const auto handbrake    = (report_ebs_pb_applied_tx == 1) or (report_ebs_pb_released_tx != 0)
    // or
    //                           (report_ebs_emerg_brake_tx == 1);
    const auto handbrake    = (report_ebs_pb_applied_tx == 1);
    auto send_default_judge = [&]() {
        if (not global::switcher.ecu_send_control.on(get_now_ns())) {
            return true;
        }
        if (not local_autonomous) {
            return true;
        }
        if (report_eps_work_mode != 1) {
            return true;
        }
        return false;
    };
    const auto send_default = send_default_judge();
    if (send_default and handbrake) {
        // keep handbrake
        auto local_brake = 0.;
        const auto hv_is_on = (atomic_veh_hv_sts == 1);
        if (not hv_is_on) {
            local_brake = std::max(local_brake, 20.);
        }
        msg.pb_appliedtx    = 1;
        msg.pb_releasedtx   = 0;
        msg.brake_position  = local_brake;
        global::final.brake = msg.brake_position;
    }
    if (not send_default and handbrake) {
        // release handbrake first, while releasing, do some brake
        auto local_brake = 20.;
        const auto hv_is_on = (atomic_veh_hv_sts == 1);
        if (not hv_is_on) {
            local_brake = std::max(local_brake, 20.);
        }
        msg.pb_appliedtx    = 0;
        msg.pb_releasedtx   = 1;
        msg.brake_position  = local_brake;
        global::final.brake = msg.brake_position;
    }
    if (send_default and not handbrake) {
        // do the stop logic
        const auto hv_is_on = (atomic_veh_hv_sts == 1);
        auto local_brake = 0.;
        if (not hv_is_on) {
            local_brake = std::max(local_brake, 20.);
        }
        if (global::report.v > 0.1) {
            msg.pb_appliedtx    = 0;
            msg.pb_releasedtx   = 1;
            msg.brake_position  = std::max(local_brake, 25.);
            global::final.brake = msg.brake_position;
        } else {
            msg.pb_appliedtx    = 1;
            msg.pb_releasedtx   = 0;
            msg.brake_position  = std::max(local_brake, 0.);
            global::final.brake = msg.brake_position;
        }
    }
    if (not send_default and not handbrake) {
        // auto final_b  = global::control.brake.load();
        double pitch = 0.0; // TODO: get pitch from nav data
        static const auto mass = autonomous_config.communication["mass"].as<double>(5000);
        static const auto brake_limit = autonomous_config.communication["brake_limit"].as<double>(25);
        auto final_b = solveBrake(
            global::control.acc.load(),
            global::report.v.load(),
            pitch,
            brake_limit,
            mass,
            false
        );
        if (not use_torque_control) {
            final_b = global::control.brake.load();
        }
        const auto control_gear = autonomous_proto::control_direction_to_state_gear(global::control.direction);
        if (control_gear != global::report.gear_mode) {
            final_b = std::max(final_b, 20.);
        }
        const auto hv_is_on = (atomic_veh_hv_sts == 1);
        if (not hv_is_on) {
            final_b = std::max(final_b, 20.);
        }

        msg.pb_appliedtx    = 0;
        msg.pb_releasedtx   = 1;
        // TODO: calcualte msg.brake_position using functions in speed.h (or brake.h directly)
        msg.brake_position  = final_b;
        global::final.brake = msg.brake_position;
    }
    ++msg.heart_beat;

    control_brake = msg.brake_position;

    static uint8_t data[8];
    agz_fs_ipc_to_ebs_pack(data, &msg, sizeof(data));
    return data;
}

void prepare_vs(autonomous_proto::VehicleState& vs) {
    vs.Clear();
    default_prepare_vs_basic(vs);
    vs.mutable_v()->Add(control_throttle);  // Nm
    vs.mutable_v()->Add(control_brake * 8.5);  // kPa
    vs.mutable_v()->Add(global::report.brake * 8.5); // kPa
    vs.mutable_v()->Add(atomic_rear_motor_speed.load()); // rpm
    vs.mutable_v()->Add(atomic_rear_motor_torque.load()); // Nm
    vs.mutable_v()->Add(atomic_auxiliary_box_gear); //

    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    fmt::print("vcu report as below:\n");
    fmt::print("atomic_veh_hv_sts: {}\n", atomic_veh_hv_sts);
    fmt::print("atomic_brake_switch: {}\n", atomic_brake_switch);
    fmt::print("atomic_hand_brake_switch: {}\n", atomic_hand_brake_switch);
    fmt::print("atomic_auxiliary_box_gear: {}\n", atomic_auxiliary_box_gear);
    fmt::print("atomic_eps_support_enable: {}\n", atomic_eps_support_enable);
    fmt::print("atomic_oil_pump_status: {}\n", atomic_oil_pump_status);
    fmt::print("atomic_acltr_pedal_ap_position: {}\n", atomic_acltr_pedal_ap_position);
    fmt::print("atomic_brake_pedal_position: {}\n", atomic_brake_pedal_position);

    fmt::print("atomic_rear_motor_speed: {}\n", atomic_rear_motor_speed);
    fmt::print("atomic_rear_motor_torque: {}\n", atomic_rear_motor_torque);

    fmt::print("eps report as below:\n");
    fmt::print("atomic_eps_work_mode: {}\n", report_eps_work_mode);
    fmt::print("atomic_eps_hand_torq: {}\n", atomic_eps_hand_torq);
    fmt::print("atomic_eps_motor_torq: {}\n", atomic_eps_motor_torq);

    fmt::print("ebs report as below:\n");
    fmt::print("atomic_emerg_brake_tx: {}\n", report_ebs_emerg_brake_tx);
    fmt::print("atomic_pb_applied_tx: {}\n", report_ebs_pb_applied_tx);
    fmt::print("atomic_pb_released_tx: {}\n", report_ebs_pb_released_tx);
    fmt::print("atomic_pb_applied: {}\n", report_ebs_pb_applied);
    fmt::print("atomic_pb_release: {}\n", report_ebs_pb_release);

    fmt::print("send_ipc_veh_model: {}\n", send_ipc_veh_model);

    fmt::print("driver brake: {}\n", global::report.driver.brake);
    fmt::print("final_send_gear: {}\n", final_send_gear);
    fmt::print("final_send_generator: {}\n", final_send_generator);
    fmt::print("final_send_target_torque: {}\n", final_target_torque);
    fmt::print("final_send_gear_box_mode: {}\n", final_gear_box_mode);
}

int main(int argc, char** argv) {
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
    global::throne.can_control     = true;
    // EcuInterfaceCanet::RegisterSender<throne_type>(0x08, 0x00000077, send_throne_143, 143);
    // EcuInterfaceCanet::RegisterRecver(0x08, 0x00000077, recv_throne_00000077, recv_throne.data,
    // 500);

    EcuInterfaceCanet::RegisterRecver(AGZ_FS_VCU_TO_IPC_IS_EXTENDED ? 0x88 : 0x08,
                                      AGZ_FS_VCU_TO_IPC_FRAME_ID, recv_vcu210, recv_vcu210_data,
                                      20 * 25);

    EcuInterfaceCanet::RegisterRecver(AGZ_FS_VCU_TO_IPC1_IS_EXTENDED ? 0x88 : 0x08,
                                      AGZ_FS_VCU_TO_IPC1_FRAME_ID, recv_vcu211, recv_vcu211_data,
                                      20 * 25);

    EcuInterfaceCanet::RegisterRecver(AGZ_FS_EPS_TO_IPC_IS_EXTENDED ? 0x88 : 0x08,
                                      AGZ_FS_EPS_TO_IPC_FRAME_ID, recv_eps212, recv_eps212_data,
                                      20 * 25);

    EcuInterfaceCanet::RegisterRecver(AGZ_FS_EBS_TO_IPC_IS_EXTENDED ? 0x88 : 0x08,
                                      AGZ_FS_EBS_TO_IPC_FRAME_ID, recv_ebs213, recv_ebs213_data,
                                      20 * 25);

    struct T1 {};
    EcuInterfaceCanet::RegisterSender<T1>(AGZ_FS_IPC_TO_VCU_IS_EXTENDED ? 0x88 : 0x08,
                                          AGZ_FS_IPC_TO_VCU_FRAME_ID, send_ipc_to_vcu, 20);

    struct T2 {};
    EcuInterfaceCanet::RegisterSender<T2>(AGZ_FS_IPC_TO_EPS_IS_EXTENDED ? 0x88 : 0x08,
                                          AGZ_FS_IPC_TO_EPS_FRAME_ID, send_ipc_to_eps, 20);

    struct T3 {};
    EcuInterfaceCanet::RegisterSender<T3>(AGZ_FS_EBS_TO_IPC_IS_EXTENDED ? 0x88 : 0x08,
                                          AGZ_FS_IPC_TO_EBS_FRAME_ID, send_ipc_to_ebs, 20);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void (*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

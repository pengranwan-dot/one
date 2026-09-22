#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "stopper.hpp"
#include "clean_car.h"
#include "steer_calibration.hpp"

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

inline auto gear_status_to_mode(unsigned gear_status) {
    switch (gear_status) {
        case CLEAN_CAR_BYWIRE_GEAR_INFO_GEAR_STATUS_RETROACTION_P_CHOICE:
            return autonomous_proto::VehicleState_Gear_Mode_P;
        case CLEAN_CAR_BYWIRE_GEAR_INFO_GEAR_STATUS_RETROACTION_R_CHOICE:
            return autonomous_proto::VehicleState_Gear_Mode_R;
        case CLEAN_CAR_BYWIRE_GEAR_INFO_GEAR_STATUS_RETROACTION_N_CHOICE:
            return autonomous_proto::VehicleState_Gear_Mode_N;
        case CLEAN_CAR_BYWIRE_GEAR_INFO_GEAR_STATUS_RETROACTION_D_CHOICE:
            return autonomous_proto::VehicleState_Gear_Mode_D;
        default:
            return autonomous_proto::VehicleState_Gear_Mode_unknown;
    }
}

inline auto gear_mode_to_control_value(autonomous_proto::VehicleState_Gear_Mode gear) {
    // Gear_Value_Control (2bit): 0=N, 1=D, 2=R, 3=P
    switch (gear) {
        case autonomous_proto::VehicleState_Gear_Mode_N:
            return 0;
        case autonomous_proto::VehicleState_Gear_Mode_D:
            return 1;
        case autonomous_proto::VehicleState_Gear_Mode_R:
            return 2;
        case autonomous_proto::VehicleState_Gear_Mode_P:
            return 3;
        default:
            return 0;
    }
}

inline auto protocol_steer_degree(const double k) {
    // k(控制左正) → 方向盘角(底盘左负) deg；控制帧 offset=0，零曲率约 -7.70°
    return math_degrees(steer_calibration::k_to_steer(k));
}

uint8_t* send_drive_control() {
    static clean_car_bywire_drive_control_t msg{};
    static auto run_once = [&]() {
        clean_car_bywire_drive_control_init(&msg);
        msg.gear_enable_control = CLEAN_CAR_BYWIRE_DRIVE_CONTROL_GEAR_ENABLE_CONTROL______CHOICE;
        msg.auto_mode_control = CLEAN_CAR_BYWIRE_DRIVE_CONTROL_AUTO_MODE_CONTROL______CHOICE;
        msg.throttle_enable_control = 1;
        msg.steer_enable_control = 1;
        msg.brake_enable_control = 1;
        return true;
    }();

    const auto now_ns = get_now_ns();

    double final_k{0};
    double final_t{0};
    double final_b{0};
    auto final_gear = autonomous_proto::control_direction_to_state_gear(global::control.direction);

    final_k = global::control.k;
    final_t = global::control.throttle;
    final_b = global::control.brake;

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
            final_gear = static_cast<autonomous_proto::VehicleState_Gear_Mode>(global::report.gear_mode.load());
        }
    }

    if (not global::switcher.ecu_send_control.on(now_ns)) {
        static BrakeStopper stopper(60, 30, 3);
        final_k = 0;
        final_t = 0;
        final_b = stopper.Get(now_ns);
        final_gear = autonomous_proto::VehicleState_Gear_Mode_D;
        msg.auto_mode_control = CLEAN_CAR_BYWIRE_DRIVE_CONTROL_AUTO_MODE_CONTROL______CHOICE;
        msg.gear_enable_control = CLEAN_CAR_BYWIRE_DRIVE_CONTROL_GEAR_ENABLE_CONTROL______CHOICE;
        msg.throttle_enable_control = 1;
        msg.steer_enable_control = 1;
        msg.brake_enable_control = 1;
    } else {
        // 下发控制时：自动模式 + 档位/油门/转向/刹车使能默认均为 1
        msg.auto_mode_control = CLEAN_CAR_BYWIRE_DRIVE_CONTROL_AUTO_MODE_CONTROL______CHOICE;
        msg.gear_enable_control = CLEAN_CAR_BYWIRE_DRIVE_CONTROL_GEAR_ENABLE_CONTROL______CHOICE;
        msg.throttle_enable_control = 1;
        msg.steer_enable_control = 1;
        msg.brake_enable_control = 1;
    }
    
    global::final.k = final_k;
    global::final.throttle = final_t;
    global::final.brake = final_b;
    global::final.gear = final_gear;

    msg.gear_value_control = clean_car_bywire_drive_control_gear_value_control_encode(
        gear_mode_to_control_value(final_gear));
    msg.throttle_value_control = clean_car_bywire_drive_control_throttle_value_control_encode(final_t);
    msg.brake_value_control = clean_car_bywire_drive_control_brake_value_control_encode(final_b);
    msg.steer_angle_control = clean_car_bywire_drive_control_steer_angle_control_encode(protocol_steer_degree(final_k));

    static uint8_t data[8];
    if (clean_car_bywire_drive_control_pack(data, &msg, sizeof(data)) < 0) {
        spdlog::error("pack BYWIRE_DRIVE_CONTROL failed");
        return nullptr;
    }
    return data;
}

uint8_t steer_info_recv_data[8];
void recv_steer_info() {
    clean_car_bywire_steer_info_t msg{};
    if (clean_car_bywire_steer_info_unpack(&msg, steer_info_recv_data, sizeof(steer_info_recv_data)) < 0) {
        spdlog::error("unpack BYWIRE_STEER_INFO failed");
        return;
    }

    // 方向盘角(底盘：左负右正) → 曲率 k(控制：左正)，零位偏置已含在标定多项式中
    const auto steer_deg = clean_car_bywire_steer_info_steer_angle_retroaction_decode(msg.steer_angle_retroaction);
    const auto steer_rad = math_radians(steer_deg);
    const auto steer_speed = clean_car_bywire_steer_info_steer_speed_retroaction_decode(msg.steer_speed_retroaction);
    const auto steer_torque = clean_car_bywire_steer_info_steer_torque_retroaction_decode(msg.steer_torque_retroaction);

    global::report.steer = steer_rad;
    global::report.angle = steer_rad;
    global::report.k = steer_calibration::steer_to_k(steer_rad);
    global::report.steer_speed = steer_speed;
    global::report.angle_velocity = math_radians(steer_speed);
    global::report.steer_torque = steer_torque;
}

uint8_t state_info_recv_data[8];
void recv_state_info() {
    clean_car_bywire_state_info_t msg{};
    if (clean_car_bywire_state_info_unpack(&msg, state_info_recv_data, sizeof(state_info_recv_data)) < 0) {
        spdlog::error("unpack BYWIRE_STATE_INFO failed");
        return;
    }

    // 物理自动按钮 Auto_Switch_Retroaction：按下即视为自动驾驶。
    if (msg.auto_switch_retroaction) {
        global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
        global::report.mode.throttle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
        global::report.mode.steer = autonomous_proto::VehicleState_Mode_Enum_autonomous;
        global::report.mode.brake = autonomous_proto::VehicleState_Mode_Enum_autonomous;
        global::report.mode.gear = autonomous_proto::VehicleState_Mode_Enum_autonomous;
    } else {
        global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_manual_driving;
        global::report.mode.throttle = autonomous_proto::VehicleState_Mode_Enum_unknown;
        global::report.mode.steer = autonomous_proto::VehicleState_Mode_Enum_unknown;
        global::report.mode.brake = autonomous_proto::VehicleState_Mode_Enum_unknown;
        global::report.mode.gear = autonomous_proto::VehicleState_Mode_Enum_unknown;
    }
}

uint8_t gear_info_recv_data[8];
void recv_gear_info() {
    clean_car_bywire_gear_info_t msg{};
    if (clean_car_bywire_gear_info_unpack(&msg, gear_info_recv_data, sizeof(gear_info_recv_data)) < 0) {
        spdlog::error("unpack BYWIRE_GEAR_INFO failed");
        return;
    }
    const auto gear_status = static_cast<unsigned>(msg.gear_status_retroaction);
    global::report.gear_mode = gear_status_to_mode(gear_status);
}

uint8_t front_speed_info_recv_data[8];
void recv_front_speed_info() {
    clean_car_bywire_front_speed_info_t msg{};
    if (clean_car_bywire_front_speed_info_unpack(&msg, front_speed_info_recv_data, sizeof(front_speed_info_recv_data)) < 0) {
        spdlog::error("unpack BYWIRE_FRONT_SPEED_INFO failed");
        return;
    }

    const auto left_kph = clean_car_bywire_front_speed_info_front_left_speed_retroaction_decode(
        msg.front_left_speed_retroaction);
    const auto right_kph = clean_car_bywire_front_speed_info_front_right_speed_retroaction_decode(
        msg.front_right_speed_retroaction);
    // DBC scale reads ~35 km/h when dashboard shows ~25 km/h.
    constexpr double front_wheel_speed_scale{25.0 / 35.0};
    const auto v = 0.5 * (left_kph + right_kph) * front_wheel_speed_scale / 3.6;
    global::report.v = v;
    global::report.acc = unreliable_acc(v);
}

uint8_t brake_info_recv_data[8];
void recv_brake_info() {
    clean_car_bywire_brake_info_t msg{};
    if (clean_car_bywire_brake_info_unpack(&msg, brake_info_recv_data, sizeof(brake_info_recv_data)) < 0) {
        spdlog::error("unpack BYWIRE_BRAKE_INFO failed");
        return;
    }

    const auto front_brake = clean_car_bywire_brake_info_front_brake_pressure_retroaction_decode(
        msg.front_brake_pressure_retroaction);
    const auto rear_brake = clean_car_bywire_brake_info_rear_brake_pressure_retroaction_decode(
        msg.rear_brake_pressure_retroaction);
    const auto throttle = clean_car_bywire_brake_info_throttle_raw_retroaction_decode(msg.throttle_raw_retroaction);

    global::report.brake = 0.5 * (front_brake + rear_brake);
    global::report.throttle = throttle;
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    vs.Clear();
    default_prepare_vs_basic(vs);
    default_prepare_vs_info(vs, get_now_ns());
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

    EcuInterfaceCanet::RegisterRecver(CLEAN_CAR_BYWIRE_STEER_INFO_IS_EXTENDED ? 0x88 : 0x08,
                                      CLEAN_CAR_BYWIRE_STEER_INFO_FRAME_ID,
                                      recv_steer_info,
                                      steer_info_recv_data,
                                      CLEAN_CAR_BYWIRE_STEER_INFO_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(CLEAN_CAR_BYWIRE_STATE_INFO_IS_EXTENDED ? 0x88 : 0x08,
                                      CLEAN_CAR_BYWIRE_STATE_INFO_FRAME_ID,
                                      recv_state_info,
                                      state_info_recv_data,
                                      CLEAN_CAR_BYWIRE_STATE_INFO_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(CLEAN_CAR_BYWIRE_GEAR_INFO_IS_EXTENDED ? 0x88 : 0x08,
                                      CLEAN_CAR_BYWIRE_GEAR_INFO_FRAME_ID,
                                      recv_gear_info,
                                      gear_info_recv_data,
                                      CLEAN_CAR_BYWIRE_GEAR_INFO_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(CLEAN_CAR_BYWIRE_FRONT_SPEED_INFO_IS_EXTENDED ? 0x88 : 0x08,
                                      CLEAN_CAR_BYWIRE_FRONT_SPEED_INFO_FRAME_ID,
                                      recv_front_speed_info,
                                      front_speed_info_recv_data,
                                      CLEAN_CAR_BYWIRE_FRONT_SPEED_INFO_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(CLEAN_CAR_BYWIRE_BRAKE_INFO_IS_EXTENDED ? 0x88 : 0x08,
                                      CLEAN_CAR_BYWIRE_BRAKE_INFO_FRAME_ID,
                                      recv_brake_info,
                                      brake_info_recv_data,
                                      CLEAN_CAR_BYWIRE_BRAKE_INFO_CYCLE_TIME_MS * 10);

    struct T1{};
    EcuInterfaceCanet::RegisterSender<T1>(CLEAN_CAR_BYWIRE_DRIVE_CONTROL_IS_EXTENDED ? 0x88 : 0x08,
                                          CLEAN_CAR_BYWIRE_DRIVE_CONTROL_FRAME_ID,
                                          send_drive_control,
                                          CLEAN_CAR_BYWIRE_DRIVE_CONTROL_CYCLE_TIME_MS);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

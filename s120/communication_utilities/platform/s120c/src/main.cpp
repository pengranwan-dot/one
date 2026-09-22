#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "acc_smoother.hpp"
#include "command_server.hpp"
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "stopper.hpp"
#include "ucan_dbc_v3_21.h"

namespace {

constexpr int kControlCycleMs = 50;
constexpr int kStatusTimeoutMs = 200;
constexpr int kDriverOperationTimeoutMs = 200;
constexpr uint8_t kAutoButtonMask = 0x40u;  // CDCU_DriverOperation_St byte 3 bit 6.
constexpr double kStopSpeedMps = 0.1;
constexpr double kShiftBrakePercent = 20.0;
constexpr double kDefaultSteerSpeedDegps = 20.0;
constexpr double kSteerSign = 1.0;
constexpr double kSteerOffsetDeg = -1.17;

std::atomic_bool severe_vehicle_fault{false};
std::atomic_bool auto_button_request{false};
std::atomic_int64_t driver_operation_last_ns{0};

uint8_t checksum(const uint8_t *data) {
    uint8_t sum = 0;
    for (size_t i = 0; i < 7; ++i) {
        sum = static_cast<uint8_t>(sum + data[i]);
    }
    return static_cast<uint8_t>(sum ^ 0xffu);
}

bool checksum_valid(const uint8_t *data) {
    return data[7] == checksum(data);
}

bool chassis_is_automatic() {
    return global::report.mode.vehicle == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

bool frame_244_is_fresh() {
    const int64_t last_ns = driver_operation_last_ns.load();
    return last_ns > 0 &&
           get_now_ns() - last_ns <= static_cast<int64_t>(kDriverOperationTimeoutMs) * 1000000LL;
}

bool auto_button_requested() {
    return auto_button_request.load();
}

bool platform_requests_control() {
    return global::marker.enable.autonomous &&
           auto_button_requested() &&
           frame_244_is_fresh();
}

bool platform_owns_control() {
    return platform_requests_control() && chassis_is_automatic();
}

bool control_allowed() {
    return platform_owns_control() &&
           global::switcher.ecu_send_control.on(get_now_ns());
}

void s120c_logic_check() {
    communication_default_logic_check();

    // The generic check does not know about the S120C driver's autonomous
    // button.  Drop the effective send-control state immediately when the
    // button is released or frame 0x244 becomes stale.
    const auto now_ns = get_now_ns();
    const bool generic_control_allowed = global::switcher.ecu_send_control.state.load();
    global::switcher.ecu_send_control.set_state(
        generic_control_allowed && platform_requests_control(), now_ns);
    global::switcher.ecu_send_control.update(now_ns);
}

autonomous_proto::VehicleState_Gear_Mode requested_gear() {
    switch (global::control.direction.load()) {
        case autonomous_proto::Control_Direction_Value_forward:
            return autonomous_proto::VehicleState_Gear_Mode_D;
        case autonomous_proto::Control_Direction_Value_backward:
            return autonomous_proto::VehicleState_Gear_Mode_R;
        default:
            return autonomous_proto::VehicleState_Gear_Mode_N;
    }
}

uint8_t gear_to_protocol(autonomous_proto::VehicleState_Gear_Mode gear) {
    switch (gear) {
        case autonomous_proto::VehicleState_Gear_Mode_D:
            return 1;
        case autonomous_proto::VehicleState_Gear_Mode_R:
            return 2;
        default:
            return 0;
    }
}

autonomous_proto::VehicleState_Gear_Mode protocol_to_gear(uint8_t gear) {
    switch (gear) {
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

autonomous_proto::VehicleState_Mode_Enum work_mode_to_report(uint8_t mode) {
    switch (mode) {
        case 1:
            return autonomous_proto::VehicleState_Mode_Enum_manual_driving;
        case 2:
            return autonomous_proto::VehicleState_Mode_Enum_remote_controller;
        case 3:
            return autonomous_proto::VehicleState_Mode_Enum_autonomous;
        default:
            return autonomous_proto::VehicleState_Mode_Enum_unknown;
    }
}

struct LongitudinalTarget {
    double speed_mps{0.0};
    double acc_mps2{0.0};
    double brake_percent{0.0};
    autonomous_proto::VehicleState_Gear_Mode gear{autonomous_proto::VehicleState_Gear_Mode_N};
    bool shifting{false};
};

LongitudinalTarget make_longitudinal_target() {
    LongitudinalTarget target{};
    const bool command_allowed = control_allowed();
    const auto desired_gear = platform_owns_control()
        ? requested_gear()
        : autonomous_proto::VehicleState_Gear_Mode_N;
    const auto actual_gear = static_cast<autonomous_proto::VehicleState_Gear_Mode>(
        global::report.gear_mode.load());
    const double actual_speed = std::abs(global::report.v.load());
    const double requested_brake = command_allowed
        ? std::clamp(global::control.brake.load(), 0.0, Config::max_brake)
        : 0.0;

    target.gear = desired_gear;
    target.speed_mps = command_allowed ? std::abs(global::control.v.load()) : 0.0;
    target.acc_mps2 = command_allowed
        ? std::clamp(global::control.acc.load(), -15.0, 10.0)
        : 0.0;
    target.brake_percent = requested_brake;
    target.shifting = desired_gear != actual_gear;

    const bool must_stop = !command_allowed || requested_brake > 0.0 ||
                           target.shifting || desired_gear == autonomous_proto::VehicleState_Gear_Mode_N;
    if (must_stop) {
        target.speed_mps = 0.0;
        target.acc_mps2 = 0.0;
    }

    if (target.shifting) {
        target.brake_percent = std::max(target.brake_percent, kShiftBrakePercent);
        if (actual_speed > kStopSpeedMps) {
            target.gear = actual_gear;
        } else if ((actual_gear == autonomous_proto::VehicleState_Gear_Mode_D &&
                    desired_gear == autonomous_proto::VehicleState_Gear_Mode_R) ||
                   (actual_gear == autonomous_proto::VehicleState_Gear_Mode_R &&
                    desired_gear == autonomous_proto::VehicleState_Gear_Mode_D)) {
            target.gear = autonomous_proto::VehicleState_Gear_Mode_N;
        }
    }

    return target;
}

uint8_t *send_brake_cmd() {
    static ucan_dbc_v3_21_adcu_brake_cmd_t msg{};
    static uint8_t counter = 0;
    static BrakeStopper fail_safe_brake(60.0, 15.0, 3.0);
    static const bool initialized = [] {
        return ucan_dbc_v3_21_adcu_brake_cmd_init(&msg) == 0;
    }();
    (void)initialized;

    auto target = make_longitudinal_target();
    const bool fail_safe_stop = platform_owns_control() && !control_allowed();
    //初步定义，只有在停车时候才触发制动，其他情况不触发制动；停车下发刹车逻辑在vehicle bridge补齐。
    target.brake_percent = std::max(
        target.brake_percent,
        fail_safe_brake.Get(get_now_ns(), fail_safe_stop));

    msg.adcu_brk_active = platform_requests_control() ? 1 : 0;
    msg.adcu_brk_ctrl_mode = 0;  // Brake pedal position mode.
    msg.adcu_brk_tgt_pedpos =
        ucan_dbc_v3_21_adcu_brake_cmd_adcu_brk_tgt_pedpos_encode(target.brake_percent);
    msg.adcu_brk_tgt_press =
        ucan_dbc_v3_21_adcu_brake_cmd_adcu_brk_tgt_press_encode(0.0);
    msg.adcu_brk_tgt_acc_spd =
        ucan_dbc_v3_21_adcu_brake_cmd_adcu_brk_tgt_acc_spd_encode(0.0);
    msg.adcu_slow_stop_cmd = 0;
    msg.adcu_brk_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.adcu_brk_cmd_checksum = 0;

    static uint8_t data[8];
    if (ucan_dbc_v3_21_adcu_brake_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.adcu_brk_cmd_checksum = checksum(data);
    ucan_dbc_v3_21_adcu_brake_cmd_pack(data, &msg, sizeof(data));
    global::final.brake = target.brake_percent;
    return data;
}

uint8_t *send_park_cmd() {
    static ucan_dbc_v3_21_adcu_park_cmd_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] {
        return ucan_dbc_v3_21_adcu_park_cmd_init(&msg) == 0;
    }();
    (void)initialized;

    const bool stopped = std::abs(global::report.v.load()) <= kStopSpeedMps;
    const bool request_park = stopped && (!control_allowed() ||
        requested_gear() == autonomous_proto::VehicleState_Gear_Mode_N);

    msg.adcu_prk_active = platform_requests_control() ? 1 : 0;
    msg.adcu_prk_enable = request_park ? 1 : 0;
    msg.adcu_prk_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.adcu_prk_cmd_checksum = 0;

    static uint8_t data[8];
    if (ucan_dbc_v3_21_adcu_park_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.adcu_prk_cmd_checksum = checksum(data);
    ucan_dbc_v3_21_adcu_park_cmd_pack(data, &msg, sizeof(data));
    return data;
}

uint8_t *send_steer_cmd() {
    static ucan_dbc_v3_21_adcu_steer_cmd_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] {
        return ucan_dbc_v3_21_adcu_steer_cmd_init(&msg) == 0;
    }();
    (void)initialized;

    const bool command_allowed = control_allowed();
    const double final_k = command_allowed ? global::control.k.load() : global::report.k.load();
    const double front_angle_rad = command_allowed
        ? std::atan(Config::wheel_base * final_k)
        : global::report.angle.load();
    const double front_angle_deg =
        kSteerSign * math_degrees(front_angle_rad) + kSteerOffsetDeg;

    msg.adcu_str_active = platform_requests_control() ? 1 : 0;
    msg.adcu_str_ctrl_mode = 0;  // Angle control mode; curvature mode is unsupported.
    msg.adcu_str_tgt_angle =
        ucan_dbc_v3_21_adcu_steer_cmd_adcu_str_tgt_angle_encode(
            std::clamp(front_angle_deg, -90.0, 237.675));
    msg.adcu_str_tgt_curvature =
        ucan_dbc_v3_21_adcu_steer_cmd_adcu_str_tgt_curvature_encode(0.0);
    msg.adcu_str_tgt_angle_spd =
        ucan_dbc_v3_21_adcu_steer_cmd_adcu_str_tgt_angle_spd_encode(
            std::clamp(kDefaultSteerSpeedDegps, 0.0, 51.0));
    msg.adcu_str_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.adcu_str_cmd_checksum = 0;

    static uint8_t data[8];
    if (ucan_dbc_v3_21_adcu_steer_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.adcu_str_cmd_checksum = checksum(data);
    ucan_dbc_v3_21_adcu_steer_cmd_pack(data, &msg, sizeof(data));
    global::final.k = final_k;
    return data;
}

uint8_t *send_drive_cmd() {
    static ucan_dbc_v3_21_adcu_drive_cmd0_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] {
        return ucan_dbc_v3_21_adcu_drive_cmd0_init(&msg) == 0;
    }();
    (void)initialized;

    const auto target = make_longitudinal_target();
    const double speed_limit_kph = std::clamp(Config::max_v * 3.6, 0.0, 100.0);

    msg.adcu_drv_active = platform_requests_control() ? 1 : 0;
    msg.adcu_drv_ctrl_mode = 1;  // Speed control mode.
    msg.adcu_drv_tgt_gear = gear_to_protocol(target.gear);
    msg.adcu_drv_tgt_pedpos =
        ucan_dbc_v3_21_adcu_drive_cmd0_adcu_drv_tgt_pedpos_encode(0.0);
    msg.adcu_drv_tgt_veh_spd0 =
        ucan_dbc_v3_21_adcu_drive_cmd0_adcu_drv_tgt_veh_spd0_encode(
            std::abs(target.speed_mps) * 3.6);
    msg.adcu_drv_tgt_veh_acc_spd =
        ucan_dbc_v3_21_adcu_drive_cmd0_adcu_drv_tgt_veh_acc_spd_encode(target.acc_mps2);
    msg.adcu_drv_veh_spd_limit =
        ucan_dbc_v3_21_adcu_drive_cmd0_adcu_drv_veh_spd_limit_encode(speed_limit_kph);
    msg.adcu_usr_cmd = 0;
    msg.adcu_drive_takeover_confirm = 0;
    msg.adcu_drv_cmd0_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.adcu_drv_cmd0_checksum = 0;

    static uint8_t data[8];
    if (ucan_dbc_v3_21_adcu_drive_cmd0_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.adcu_drv_cmd0_checksum = checksum(data);
    ucan_dbc_v3_21_adcu_drive_cmd0_pack(data, &msg, sizeof(data));

    global::final.v = target.speed_mps;
    global::final.acc = target.acc_mps2;
    global::final.gear = target.gear;
    global::report.gear_shifting = target.shifting;
    return data;
}

uint8_t brake_status_data[8];
void recv_brake_status() {
    if (!checksum_valid(brake_status_data)) {
        spdlog::warn("S120C CDCU_BrakeStatus checksum invalid");
        return;
    }
    ucan_dbc_v3_21_cdcu_brake_status_t msg{};
    if (ucan_dbc_v3_21_cdcu_brake_status_unpack(&msg, brake_status_data, sizeof(brake_status_data)) != 0) {
        return;
    }
    global::report.mode.brake = work_mode_to_report(msg.cdcu_ehb_work_mode);
    global::report.brake =
        ucan_dbc_v3_21_cdcu_brake_status_cdcu_ehb_brk_pedpos_decode(msg.cdcu_ehb_brk_pedpos);
}

uint8_t driver_operation_data[8];
void recv_driver_operation() {
    if (!checksum_valid(driver_operation_data)) {
        auto_button_request = false;
        spdlog::warn("S120C CDCU_DriverOperation checksum invalid");
        return;
    }

    auto_button_request = (driver_operation_data[3] & kAutoButtonMask) != 0u;
    driver_operation_last_ns = get_now_ns();
}

uint8_t park_status_data[8];
void recv_park_status() {
    if (!checksum_valid(park_status_data)) {
        spdlog::warn("S120C CDCU_ParkStatus checksum invalid");
        return;
    }
    ucan_dbc_v3_21_cdcu_park_status_t msg{};
    if (ucan_dbc_v3_21_cdcu_park_status_unpack(&msg, park_status_data, sizeof(park_status_data)) != 0) {
        return;
    }
    global::report.mode.park = work_mode_to_report(msg.cdcu_park_work_mode);
    global::report.park = msg.cdcu_park_st != 0;
}

uint8_t steer_status_data[8];
void recv_steer_status() {
    if (!checksum_valid(steer_status_data)) {
        spdlog::warn("S120C CDCU_SteerStatus checksum invalid");
        return;
    }
    ucan_dbc_v3_21_cdcu_steer_status_t msg{};
    if (ucan_dbc_v3_21_cdcu_steer_status_unpack(&msg, steer_status_data, sizeof(steer_status_data)) != 0) {
        return;
    }
    const double protocol_angle_deg =
        ucan_dbc_v3_21_cdcu_steer_status_cdcu_eps_str_whl_angle_decode(msg.cdcu_eps_str_whl_angle);
    const double front_angle_rad = math_radians((protocol_angle_deg - kSteerOffsetDeg) / kSteerSign);
    const double angle_speed_degps =
        ucan_dbc_v3_21_cdcu_steer_status_cdcu_eps_whl_spd_decode(msg.cdcu_eps_whl_spd);

    global::report.mode.steer = work_mode_to_report(msg.cdcu_eps_work_mode);
    global::report.angle = front_angle_rad;
    global::report.steer = front_angle_rad;
    global::report.k = std::tan(front_angle_rad) / Config::wheel_base;
    global::report.angle_velocity = math_radians(angle_speed_degps / kSteerSign);
    global::report.steer_speed = angle_speed_degps;
    global::report.steer_torque =
        ucan_dbc_v3_21_cdcu_steer_status_cdcu_eps_str_trq_decode(msg.cdcu_eps_str_trq);
}

uint8_t drive_status_data[8];
void recv_drive_status() {
    if (!checksum_valid(drive_status_data)) {
        spdlog::warn("S120C CDCU_DriveStatus checksum invalid");
        return;
    }
    ucan_dbc_v3_21_cdcu_drive_status_t msg{};
    if (ucan_dbc_v3_21_cdcu_drive_status_unpack(&msg, drive_status_data, sizeof(drive_status_data)) != 0) {
        return;
    }
    const auto mode = work_mode_to_report(msg.cdcu_mcu_work_mode);
    global::report.mode.speed = mode;
    global::report.mode.throttle = mode;
    global::report.mode.gear = mode;
    global::report.gear_mode = protocol_to_gear(msg.cdcu_mcu_gear_act);
    global::report.throttle =
        ucan_dbc_v3_21_cdcu_drive_status_cdcu_mcu_throt_act_decode(msg.cdcu_mcu_throt_act);
    global::report.engine.rpm =
        ucan_dbc_v3_21_cdcu_drive_status_cdcu_mcu_mtr_spd_decode(msg.cdcu_mcu_mtr_spd);
}

uint8_t vehicle_state_data[8];
void recv_vehicle_state() {
    if (!checksum_valid(vehicle_state_data)) {
        spdlog::warn("S120C CDCU_VehState checksum invalid");
        return;
    }
    ucan_dbc_v3_21_cdcu_veh_state_t msg{};
    if (ucan_dbc_v3_21_cdcu_veh_state_unpack(&msg, vehicle_state_data, sizeof(vehicle_state_data)) != 0) {
        return;
    }
    global::report.mode.vehicle = work_mode_to_report(msg.cdcu_veh_run_mode);
    severe_vehicle_fault = msg.cdcu_veh_err_level >= 3 ||
                           msg.cdcu_veh_emgcy_swh_st != 0 ||
                           msg.cdcu_ft_crash_st != 0 ||
                           msg.cdcu_rr_crash_st != 0 ||
                           msg.cdcu_can_bus_off_st != 0 ||
                           msg.cdcu_ad_emgcy_stop_st != 0;
    global::marker.platform_internal_error = severe_vehicle_fault.load();
}

uint8_t vehicle_dynamic_data[8];
void recv_vehicle_dynamic() {
    if (!checksum_valid(vehicle_dynamic_data)) {
        spdlog::warn("S120C CDCU_VehDyncState checksum invalid");
        return;
    }
    ucan_dbc_v3_21_cdcu_veh_dync_state_t msg{};
    if (ucan_dbc_v3_21_cdcu_veh_dync_state_unpack(&msg, vehicle_dynamic_data, sizeof(vehicle_dynamic_data)) != 0) {
        return;
    }
    global::report.v =
        ucan_dbc_v3_21_cdcu_veh_dync_state_cdcu_veh_longtdnal_spd_decode(
            msg.cdcu_veh_longtdnal_spd) / 3.6;
    global::report.acc =
        ucan_dbc_v3_21_cdcu_veh_dync_state_cdcu_veh_longtdnal_acc_spd_decode(
            msg.cdcu_veh_longtdnal_acc_spd);
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    vs.Clear();
    default_prepare_vs_basic(vs);
    default_prepare_vs_engine(vs);
    default_prepare_vs_info(vs, get_now_ns());
}

}  // namespace

int main(int argc, char **argv) {
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::communication_utilities);
    autonomous_log.Init(autonomous_config.communication);
    if (!Config::Load()) {
        spdlog::critical("S120C config load failed");
        return 0;
    }
    if (!EcuInterfaceCanet::Init()) {
        spdlog::critical("S120C ECU interface init failed");
        return 0;
    }
    if (!CommandServer::Init()) {
        spdlog::critical("S120C command server init failed");
        return 0;
    }

    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_BRAKE_STATUS_FRAME_ID,
        recv_brake_status, brake_status_data, kStatusTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_PARK_STATUS_FRAME_ID,
        recv_park_status, park_status_data, kStatusTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_STEER_STATUS_FRAME_ID,
        recv_steer_status, steer_status_data, kStatusTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_DRIVE_STATUS_FRAME_ID,
        recv_drive_status, drive_status_data, kStatusTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_DRIVER_OPERATION_ST_FRAME_ID,
        recv_driver_operation, driver_operation_data, kDriverOperationTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_VEH_STATE_FRAME_ID,
        recv_vehicle_state, vehicle_state_data, kStatusTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, UCAN_DBC_V3_21_CDCU_VEH_DYNC_STATE_FRAME_ID,
        recv_vehicle_dynamic, vehicle_dynamic_data, kStatusTimeoutMs);

    struct BrakeSender {};
    struct ParkSender {};
    struct SteerSender {};
    struct DriveSender {};
    EcuInterfaceCanet::RegisterSender<BrakeSender>(0x08, UCAN_DBC_V3_21_ADCU_BRAKE_CMD_FRAME_ID,
        send_brake_cmd, kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<ParkSender>(0x08, UCAN_DBC_V3_21_ADCU_PARK_CMD_FRAME_ID,
        send_park_cmd, kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<SteerSender>(0x08, UCAN_DBC_V3_21_ADCU_STEER_CMD_FRAME_ID,
        send_steer_cmd, kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<DriveSender>(0x08, UCAN_DBC_V3_21_ADCU_DRIVE_CMD0_FRAME_ID,
        send_drive_cmd, kControlCycleMs);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    MWInterface::Start(prepare_vs, s120c_logic_check);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

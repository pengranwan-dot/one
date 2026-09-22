#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "stopper.hpp"
#include "acc_smoother.hpp"
#include "p20_phev_chassis_r3_8_0506.h"

auto k_from_u(const double u) {
    constexpr double a3 = -3.74396135249772e-12;
    constexpr double a2 = 6.21739130434765e-08;
    constexpr double a1 = 0.000275617149758454;
    const auto u_abs = fabs(u);
    const auto u_abs2 = u_abs * u_abs;
    const auto u_abs3 = u_abs2 * u_abs;
    const auto k_abs = a3 * u_abs3 + a2 * u_abs2 + a1 * u_abs;
    return u > 0 ? k_abs : -k_abs;
}

auto u_from_k(const double k) {
    constexpr double b3 = 3347.65983197937;
    constexpr double b2 = -2823.67699360836;
    constexpr double b1 = 3625.0852484988;
    const auto k_abs = fabs(k);
    const auto k_abs2 = k_abs * k_abs;
    const auto k_abs3 = k_abs2 * k_abs;
    const auto u_abs = b3 * k_abs3 + b2 * k_abs2 + b1 * k_abs;
    return k > 0 ? u_abs : -u_abs;
}

uint8_t gwc_acu_recv_data[8];
void recv_gwc_acu() {
    static p20_phev_chassis_r3_8_0506_gwc_acu_t msg{};
    p20_phev_chassis_r3_8_0506_gwc_acu_unpack(&msg, gwc_acu_recv_data, sizeof(gwc_acu_recv_data));

    switch (const auto report_gear_raw = static_cast<int>(p20_phev_chassis_r3_8_0506_gwc_acu_gear_sel_disp_decode(msg.gear_sel_disp))) {
        case 0:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_P;
            break;
        case 5:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_D;
            break;
        case 6:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_N;
            break;
        case 7:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_R;
            break;
        default:
            global::report.gear_mode = autonomous_proto::VehicleState_Gear_Mode_unknown;
            break;
    }
}

uint8_t abs1_recv_data[8];
void recv_abs1() {
    static p20_phev_chassis_r3_8_0506_abs1_t msg{};
    p20_phev_chassis_r3_8_0506_abs1_unpack(&msg, abs1_recv_data, sizeof(abs1_recv_data));
    const auto abs_vehicle_speed = p20_phev_chassis_r3_8_0506_abs1_abs_vehicle_speed_decode(msg.abs_vehicle_speed) / 3.6;
    const auto acc = unreliable_acc(abs_vehicle_speed);
    global::report.v = abs_vehicle_speed;
    global::report.acc = acc;
}

uint8_t sas1_recv_data[8];
void recv_sas1() {
    static p20_phev_chassis_r3_8_0506_sas1_t msg{};
    p20_phev_chassis_r3_8_0506_sas1_unpack(&msg, sas1_recv_data, sizeof(sas1_recv_data));

    const auto steer_degree = -p20_phev_chassis_r3_8_0506_sas1_sas_steering_angle_decode(msg.sas_steering_angle);
    const auto steer = math_radians(steer_degree);
    // todo handle steer velocity
    const auto steer_velocity = p20_phev_chassis_r3_8_0506_sas1_sas_steering_angle_velocity_decode(msg.sas_steering_angle_velocity);
    global::report.steer = steer;
    global::report.steer_speed = steer_velocity;
    global::report.angle = steer / 18.885575;
    global::report.k = k_from_u(steer_degree);

    // const auto steer = -math_radians(p20_phev_chassis_r3_8_0506_sas1_sas_steering_angle_decode(msg.sas_steering_angle));
    // // todo handle steer velocity
    // const auto steer_velocity = p20_phev_chassis_r3_8_0506_sas1_sas_steering_angle_velocity_decode(msg.sas_steering_angle_velocity);
    // global::report.steer = steer;
    // global::report.steer_speed = steer_velocity;
    // global::report.angle = steer / 18.885575;
    // global::report.k = tan(global::report.angle) / Config::wheel_base;
}

uint8_t vcu1_recv_data[8];
void recv_vcu1() {
    static p20_phev_chassis_r3_8_0506_vcu1_t msg{};
    p20_phev_chassis_r3_8_0506_vcu1_unpack(&msg, vcu1_recv_data, sizeof(vcu1_recv_data));
    const auto throttle_pedal = p20_phev_chassis_r3_8_0506_vcu1_vcu_mot_pedal_pos_phy_decode(msg.vcu_mot_pedal_pos_phy);
    // todo this maybe not the real throttle
    global::report.throttle = throttle_pedal;
}

uint8_t abs2_recv_data[8];
void recv_abs2() {
    static p20_phev_chassis_r3_8_0506_abs2_t msg{};
    p20_phev_chassis_r3_8_0506_abs2_unpack(&msg, abs2_recv_data, sizeof(abs2_recv_data));
    const auto cylinder_pressure = p20_phev_chassis_r3_8_0506_abs2_esp_mc_pressure_decode(msg.esp_mc_pressure);
    // todo this maybe not the real brake
    global::report.brake = cylinder_pressure;
}

std::atomic<double> report_lat_acc{};
std::atomic<double> report_lon_acc{};
std::atomic<double> report_yaw_rate{};

uint8_t abs3_recv_data[8];
void recv_abs3() {
    static p20_phev_chassis_r3_8_0506_abs3_t msg{};
    p20_phev_chassis_r3_8_0506_abs3_unpack(&msg, abs3_recv_data, sizeof(abs3_recv_data));

    report_lat_acc = p20_phev_chassis_r3_8_0506_abs3_esp_lat_accel_decode(msg.esp_lat_accel);
    report_lon_acc = p20_phev_chassis_r3_8_0506_abs3_esp_long_accel_decode(msg.esp_long_accel);
    report_yaw_rate = p20_phev_chassis_r3_8_0506_abs3_esp_yaw_rate_decode(msg.esp_yaw_rate);
}

std::atomic_int report_eps1_lateral_status{};
uint8_t eps_recv_data[8];
void recv_eps() {
    static p20_phev_chassis_r3_8_0506_eps_t msg{};
    p20_phev_chassis_r3_8_0506_eps_unpack(&msg, eps_recv_data, sizeof(eps_recv_data));

    report_eps1_lateral_status = msg.eps1_lateral_control_sts;
}

std::atomic<double> atomic_final_degree{};

uint8_t* send_fcm1() {
    static p20_phev_chassis_r3_8_0506_fcm1_t msg{};
    static auto run_once = []() {
        p20_phev_chassis_r3_8_0506_fcm1_init(&msg);
        msg.fcs1_st_lka_function_status = p20_phev_chassis_r3_8_0506_fcm1_fcs1_st_lka_function_status_encode(2);
        msg.fcs1_st_ldw_function_status = p20_phev_chassis_r3_8_0506_fcm1_fcs1_st_ldw_function_status_encode(2);
        msg.fcs_stins_req = p20_phev_chassis_r3_8_0506_fcm1_fcs_stins_req_encode(1000);
        return true;
    }();

    auto final_k = global::control.k.load();
    if (not global::switcher.ecu_send_control.on(get_now_ns())) {
        final_k = 0.;
    }

    // const auto steer_degree = math_degrees(atan(final_k * Config::wheel_base)) * 18.885575;
    const auto steer_degree = u_from_k(final_k);
    // const auto steer_degree = final_k; // for calibration
    const auto cur_kph = global::report.v.load() * 3.6;
    auto max_steer_degree_delta = 0.;
    if (cur_kph < 20 - 0.1) {
        max_steer_degree_delta = 90. * 0.02; // 1.8
        max_steer_degree_delta = 270. * 0.02; // 5.4
    } else if (cur_kph < 40 - 0.1) {
        max_steer_degree_delta = 80. * 0.02; // 1.6
    } else if (cur_kph < 60 - 0.1) {
        max_steer_degree_delta = 70. * 0.02; // 1.4
    } else if (cur_kph < 80 - 0.1) {
        max_steer_degree_delta = 60. * 0.02; // 1.2
    } else if (cur_kph < 100 - 0.1) {
        max_steer_degree_delta = 50. * 0.02; // 1.0
    } else if (cur_kph < 120 - 0.1) {
        max_steer_degree_delta = 40. * 0.02; // 0.8
    }

    // todo current limit change rate
    // max_steer_degree_delta = 0.8;

    // todo
    max_steer_degree_delta *= 0.875;

    const auto report_steer_degree = math_degrees(global::report.steer.load());
    static auto last_issue_steer_degree = report_steer_degree;
    auto final_steer_degree = std::clamp(steer_degree, last_issue_steer_degree - max_steer_degree_delta, last_issue_steer_degree + max_steer_degree_delta);
    const auto final_steer_degree_by_report = std::clamp(steer_degree, report_steer_degree - max_steer_degree_delta, report_steer_degree + max_steer_degree_delta);
    if (report_eps1_lateral_status != 2 and report_eps1_lateral_status != 1) {
        final_steer_degree = final_steer_degree_by_report;
    }

    last_issue_steer_degree = final_steer_degree;
    atomic_final_degree = final_steer_degree;

    // todo final k logic fix
    global::final.k = final_k;

    msg.fcs3_cmd_lat_angle_req_direc = p20_phev_chassis_r3_8_0506_fcm1_fcs3_cmd_lat_angle_req_direc_encode(final_steer_degree >= 0? 0 : 1);
    msg.fcs3_cmd_lat_angle_req = p20_phev_chassis_r3_8_0506_fcm1_fcs3_cmd_lat_angle_req_encode(fabs(final_steer_degree));
    ++msg.fcm1_rolling_counter;

    if (report_eps1_lateral_status != 2 and report_eps1_lateral_status != 1) {
        msg.fcs3_st_angle_req_act = 0;
    } else {
        msg.fcs3_st_angle_req_act = 1;
    }

    static uint8_t data[8];
    p20_phev_chassis_r3_8_0506_fcm1_pack(data, &msg, sizeof(data));
    msg.fcm1_check_sum = std::accumulate(data, data + 7, 0) ^ 0xFF;
    p20_phev_chassis_r3_8_0506_fcm1_pack(data, &msg, sizeof(data));
    return data;
}

uint8_t* send_fcm2() {
    static p20_phev_chassis_r3_8_0506_fcm2_t msg{};
    static auto run_once = []() {
        p20_phev_chassis_r3_8_0506_fcm2_init(&msg);
        msg.frs3_st_acc_tgt_acceleration_req = p20_phev_chassis_r3_8_0506_fcm2_frs3_st_acc_tgt_acceleration_req_encode(1);
        msg.frs3_n_acc_tgt_accel_upper_band = p20_phev_chassis_r3_8_0506_fcm2_frs3_n_acc_tgt_accel_upper_band_encode(3.1);
        msg.frs3_n_acc_tgt_accel_lower_band = p20_phev_chassis_r3_8_0506_fcm2_frs3_n_acc_tgt_accel_lower_band_encode(3.1);
        msg.frs3_n_acc_tgt_accel_upper_lim = p20_phev_chassis_r3_8_0506_fcm2_frs3_n_acc_tgt_accel_upper_lim_encode(12.);
        msg.frs3_n_acc_tgt_accel_lower_lim = p20_phev_chassis_r3_8_0506_fcm2_frs3_n_acc_tgt_accel_lower_lim_encode(-12.);
        return true;
    }();
    // msg.frs3_st_acc_brake_preferred = 0;

    auto final_a = global::control.acc.load();
    if (not global::switcher.ecu_send_control.on(get_now_ns())) {
        final_a = -0.5;
        if (global::report.v > 0.05) {
            final_a = -2.0;
            // msg.frs3_st_acc_brake_preferred = 1;
        }
    }
    // final_a = std::max(final_a, 0.);
    global::final.acc = final_a;

    msg.frs3_n_acc_tgt_acceleration = p20_phev_chassis_r3_8_0506_fcm2_frs3_n_acc_tgt_acceleration_encode(final_a);
    msg.frs3_st_acc_brake_preferred = final_a < -0.6? 1 : 0;
    // msg.frs3_st_acc_brake_preferred=p20_phev_chassis_r3_8_0506_fcm2_frs3_st_acc_brake_preferred_encode(final_a <= 0? 1 : 0);
    // msg.frs3_st_acc_brake_preferred = 0;
    ++msg.fcm2_rolling_counter;

    static uint8_t data[8];
    p20_phev_chassis_r3_8_0506_fcm2_pack(data, &msg, sizeof(data));
    msg.fcm2_check_sum = std::accumulate(data, data + 7, 0) ^ 0xFF;
    p20_phev_chassis_r3_8_0506_fcm2_pack(data, &msg, sizeof(data));
    return data;
}

uint8_t* send_fcm4() {
    static p20_phev_chassis_r3_8_0506_fcm4_t msg{};
    static auto run_once = []() {
        p20_phev_chassis_r3_8_0506_fcm4_init(&msg);
        msg.frs2_st_acc_status=p20_phev_chassis_r3_8_0506_fcm4_frs2_st_acc_status_encode(2);
        return true;
    }();
    ++msg.fcm4_rolling_counter;
    static uint8_t data[8];
    p20_phev_chassis_r3_8_0506_fcm4_pack(data, &msg, sizeof(data));
    msg.fcm4_check_sum = std::accumulate(data, data + 7, 0) ^ 0xFF;
    p20_phev_chassis_r3_8_0506_fcm4_pack(data, &msg, sizeof(data));
    return data;
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    global::report.mode.vehicle = autonomous_proto::VehicleState_Mode_Enum_autonomous;
    vs.Clear();
    default_prepare_vs_basic(vs);
    vs.add_acc(report_lat_acc);
    vs.add_acc(report_lon_acc);
    vs.add_acc(report_yaw_rate);
    default_prepare_vs_engine(vs);
    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    fmt::print("steer degree: {}\n", math_degrees(global::report.steer));
    fmt::print("final issue steer degree: {}\n", atomic_final_degree);
    fmt::print("report_eps1_lateral_status: {}\n", report_eps1_lateral_status);

    // fmt::print("report lat acc: {}\n", report_lat_acc);
    // fmt::print("report lon acc: {}\n", report_lon_acc);
    // fmt::print("report yaw rate: {}\n", report_yaw_rate);
    //fmt::print("report lateral control status: {}\n", report_eps1_lateral_status);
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

    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_GWC_ACU_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_GWC_ACU_FRAME_ID,
                                      recv_gwc_acu,
                                      gwc_acu_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_GWC_ACU_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_ABS1_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_ABS1_FRAME_ID,
                                      recv_abs1,
                                      abs1_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_ABS1_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_SAS1_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_SAS1_FRAME_ID,
                                      recv_sas1,
                                      sas1_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_SAS1_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_VCU1_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_VCU1_FRAME_ID,
                                      recv_vcu1,
                                      vcu1_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_VCU1_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_ABS2_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_ABS2_FRAME_ID,
                                      recv_abs2,
                                      abs2_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_ABS2_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_ABS3_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_ABS3_FRAME_ID,
                                      recv_abs3,
                                      abs3_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_ABS3_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(P20_PHEV_CHASSIS_R3_8_0506_EPS_IS_EXTENDED ? 0x88 : 0x08,
                                      P20_PHEV_CHASSIS_R3_8_0506_EPS_FRAME_ID,
                                      recv_eps,
                                      eps_recv_data,
                                      P20_PHEV_CHASSIS_R3_8_0506_EPS_CYCLE_TIME_MS * 10);


    struct T1{};
    EcuInterfaceCanet::RegisterSender<T1>(P20_PHEV_CHASSIS_R3_8_0506_FCM1_IS_EXTENDED ? 0x88 : 0x08,
                                          P20_PHEV_CHASSIS_R3_8_0506_FCM1_FRAME_ID,
                                          send_fcm1,
                                          P20_PHEV_CHASSIS_R3_8_0506_FCM1_CYCLE_TIME_MS);
    struct T2{};
    EcuInterfaceCanet::RegisterSender<T2>(P20_PHEV_CHASSIS_R3_8_0506_FCM2_IS_EXTENDED ? 0x88 : 0x08,
                                          P20_PHEV_CHASSIS_R3_8_0506_FCM2_FRAME_ID,
                                          send_fcm2,
                                          P20_PHEV_CHASSIS_R3_8_0506_FCM2_CYCLE_TIME_MS);

    struct T4{};
    EcuInterfaceCanet::RegisterSender<T4>(P20_PHEV_CHASSIS_R3_8_0506_FCM4_IS_EXTENDED ? 0x88 : 0x08,
                                          P20_PHEV_CHASSIS_R3_8_0506_FCM4_FRAME_ID,
                                          send_fcm4,
                                          P20_PHEV_CHASSIS_R3_8_0506_FCM4_CYCLE_TIME_MS);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

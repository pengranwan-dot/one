#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "game_of_thrones.hpp"
#include "command_server.hpp"

std::atomic<double> final_issued_steer_speed_deg_s{0};

constexpr uint8_t transmission_request_N = 0x7D;
constexpr uint8_t transmission_request_D = 0xFC;
constexpr uint8_t transmission_request_R = 0xDF;

std::atomic_uint8_t transmission_requested_gear{transmission_request_N};

std::atomic<double> front_left_wheel_speed_1{0};
std::atomic<double> front_right_wheel_speed_2{0};
std::atomic<double> rear_left_wheel_speed_3{0};
std::atomic<double> rear_right_wheel_speed_4{0};

std::atomic<double> abs_hydraulic_brake_pressure_circuit_a{0};
std::atomic<double> abs_hydraulic_brake_pressure_circuit_b{0};
std::atomic<double> dbs_master_cylinder_pressure1{0};
std::atomic<double> dbs_master_cylinder_pressure2{0};

SteadySwitcher brake_pedal_release_switcher{10'000};
SteadySwitcher no_shifting_switcher{2500};
SteadySwitcher report_mode_vehicle_auto_switcher{200};

inline auto steer_ratio() {
    //// NOTE default is 25.0
    double steer_deg = math_degrees(GlobalData::report_steer);
    double p1 = 23.839981684902348;
    double p2 = -0.0006083959990826409;
    double p3 = 2.2703575640878446e-07;
    double p4 = -1.5069033558945052e-09;
    steer_deg = fabs(steer_deg);
    double ratio = p1 + p2 * steer_deg + p3 * pow(steer_deg, 2.) + p4 * pow(steer_deg, 3.);
    return ratio;
}

inline auto angle_ratio() {
    //// NOTE default is 25.0
    double angle = atan(GlobalData::control_k * Config::wheel_base);
    double angle_deg = math_degrees(angle);
    double p1 = 2.38371408e+01;
    double p2 = -1.30036770e-02;
    double p3 = -4.11170278e-05;
    double p4 = -1.40201428e-05;
    angle_deg = fabs(angle_deg);
    double ratio = p1 + p2 * angle_deg + p3 * pow(angle_deg, 2.) + p4 * pow(angle_deg, 3.);
    return ratio;
}

class AutoModeManager {
public:
    int64_t last_enable_ns{0};
    int64_t last_disable_ns{0};
    std::atomic_bool state{false};

    AutoModeManager& operator=(const bool &flag) {
        state = flag;
        state ? last_enable_ns = get_now_ns() : last_disable_ns = get_now_ns();
        return *this;
    }

    [[nodiscard]] bool on(const int64_t &now_ns = get_now_ns()) const {
        if (last_enable_ns > last_disable_ns) {
            return true;
        }
        return duration_ns(last_enable_ns, now_ns) % 10'000'000'000 > 7'000'000'000;
    }
};

AutoModeManager steer_mode_manager{};
AutoModeManager gear_mode_manager{};
AutoModeManager throttle_mode_manager{};
AutoModeManager brake_mode_manager{};

#pragma pack(1)
union ecu_send_ADU_APE_18FDB149_20_type {
    struct {
        uint8_t tmp1;
        uint8_t ADU_Electric_AccPedal;
        uint8_t tmp2[4];
        uint8_t tmp3: 3;
        uint8_t ADU_AutoDrive_Enable: 1;
        uint8_t tmp4: 4;
        uint8_t tmp5;
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_ADU_APE_18FDB149_20() {
    static ecu_send_ADU_APE_18FDB149_20_type c{};
    static auto run_once = [&]() {
        std::fill(std::begin(c.data), std::end(c.data), 0xFF);
        return true;
    }();

    if (not GlobalData::throne.can_control) {
        return nullptr;
    }
    if (not Markers::auto_enable or not Markers::speed_enable or not Markers::throttle_enable) {
        c.ADU_AutoDrive_Enable = 0;
        c.ADU_Electric_AccPedal = 0;
        return c.data;
    }
    if (not brake_pedal_release_switcher.on()) {
        c.ADU_AutoDrive_Enable = 0;
        c.ADU_Electric_AccPedal = 0;
        return c.data;
    }

    c.ADU_AutoDrive_Enable = throttle_mode_manager.on() ? 1 : 0;
    c.ADU_Electric_AccPedal = uint8_t(GlobalData::control_throttle * 2.);
    if (not Markers::ecu_send_control_switcher.on() or not no_shifting_switcher.on()) {
        c.ADU_Electric_AccPedal = 0;
    }
    return c.data;
}

#pragma pack(1)
union ecu_send_ADU_TCU_TC1_0C010306_100_type {
    struct {
        uint8_t tmp1: 6;
        uint8_t Transmission_Reverse_Gear_Shift_Inhibit_Request: 2;
        uint8_t tmp2;
        uint8_t Transmission_Requested_gear;
        uint8_t tmp3[2];
        uint8_t Transmission_mode_1: 2;
        uint8_t Transmission_mode_2: 2;
        uint8_t Transmission_mode_3: 2;
        uint8_t Transmission_mode_4: 2;
        uint8_t tmp4: 2;
        uint8_t Transmission_Requested_Launch_Gear: 4;
        uint8_t Transmission_Shift_Selector_Display_Mode_Switch: 2;
        uint8_t tmp5;
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_ADU_TCU_TC1_0C010306_100() {
    static ecu_send_ADU_TCU_TC1_0C010306_100_type c{};
    static auto run_once = [&]() {
        std::fill(std::begin(c.data), std::end(c.data), 0xFF);
        c.Transmission_Reverse_Gear_Shift_Inhibit_Request = 0;
        c.Transmission_mode_1 = 0;
        c.Transmission_mode_2 = 0;
        c.Transmission_mode_4 = 0;
        c.Transmission_mode_3 = 0;
        c.Transmission_Requested_Launch_Gear = 0;
        c.Transmission_Shift_Selector_Display_Mode_Switch = 1;
        return true;
    }();

    if (not GlobalData::throne.can_control) {
        no_shifting_switcher = true;
        return nullptr;
    }
    if (not Markers::auto_enable or not Markers::speed_enable or not Markers::gear_enable) {
        c.Transmission_mode_3 = 0;
        c.Transmission_Requested_gear = transmission_requested_gear;
        no_shifting_switcher = true;
        return c.data;
    }
    if (not brake_pedal_release_switcher.on()) {
        c.Transmission_mode_3 = 0;
        c.Transmission_Requested_gear = transmission_requested_gear;
        no_shifting_switcher = true;
        return c.data;
    }

    c.Transmission_mode_3 = gear_mode_manager.on() ? 1 : 0;
    auto target_gear = [&]() {
        if (not gear_mode_manager.on()) {
            return transmission_requested_gear.load();
        }
        if (not Markers::ecu_send_control_switcher.on()) {
            return transmission_request_N;
        }
        if (GlobalData::control_direction == autonomous_proto::Control_Direction_Value_forward) {
            return transmission_request_D;
        }
        if (GlobalData::control_direction == autonomous_proto::Control_Direction_Value_backward) {
            return transmission_request_R;
        }
        return transmission_request_N;
    }();
    if (target_gear == transmission_requested_gear) {
        c.Transmission_Requested_gear = target_gear;
        no_shifting_switcher = true;
        return c.data;
    }

    no_shifting_switcher = false;
    if (GlobalData::report_v < 0.01 and GlobalData::report_brake > 5) {
        c.Transmission_Requested_gear = target_gear;
        return c.data;
    }
    c.Transmission_Requested_gear = transmission_requested_gear;
    return c.data;
}

#pragma pack(1)
union ecu_send_ADU_CMD1_0CFF2588_20_type {
    struct {
        uint8_t tmp1: 3;
        uint8_t ADU_EPB_Parking_Req: 2;
        uint8_t tmp2: 3;
        uint8_t tmp3;
        uint16_t ADU_TargetSteeringAngle;
        uint8_t ADU_TargetSteeringAngleAcc;
        uint8_t ADU_DBS_BrakeDeceleration;
        uint8_t tmp4: 3;
        uint8_t ADU_AutoDrive_Enable: 1;
        uint8_t tmp5: 4;
        uint8_t ADU_CheckSum_ADU1;
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_ADU_CMD1_0CFF2588_20() {
    static ecu_send_ADU_CMD1_0CFF2588_20_type c{};
    static auto run_once = [&]() {
        std::fill(std::begin(c.data), std::end(c.data), 0xFF);
        c.ADU_AutoDrive_Enable = 0;
        c.ADU_TargetSteeringAngleAcc = 0;
        return true;
    }();

    auto brake_and_park = [&]() {
        static double last_stop_brake = 0.;
        if (Markers::auto_enable and Markers::speed_enable and Markers::brake_enable) {
            if (Markers::ecu_send_control_switcher.on()) {
                c.ADU_DBS_BrakeDeceleration = uint8_t(GlobalData::control_brake * 1.25 + 125);
                last_stop_brake = 0.;
            } else {
                if (GlobalData::report_v > 0.1) {
                    last_stop_brake += 0.4;
                    last_stop_brake = std::min(last_stop_brake, 30.);
                    last_stop_brake = std::max(last_stop_brake, 5.);
                } else {
                    last_stop_brake = 0;
                }
                c.ADU_DBS_BrakeDeceleration = uint8_t(last_stop_brake * 1.25 + 125);
            }
        } else {
            last_stop_brake = 0.;
        }
        if (Markers::auto_enable and Markers::speed_enable and Markers::park_enable) {
            if (Markers::ecu_send_control_switcher.on()) {
                c.ADU_EPB_Parking_Req = 1;
            } else {
                if (GlobalData::report_v > 0.1) {
                    c.ADU_EPB_Parking_Req = 1;
                } else {
                    c.ADU_EPB_Parking_Req = 2;
                }
            }
        }
    };
    auto xor_checksum = [&]() {
        c.ADU_CheckSum_ADU1 = std::accumulate(c.data, c.data + 7, 0, [](uint8_t sum, uint8_t &data) {
            return sum ^ data;
        });
    };

    if (not GlobalData::throne.can_control) {
        return nullptr;
    }
    if (not Markers::auto_enable or not Markers::steer_enable) {
        c.ADU_AutoDrive_Enable = 0;
        c.ADU_TargetSteeringAngle = 7500;
        c.ADU_TargetSteeringAngleAcc = 10;
        brake_and_park();
        xor_checksum();
        return c.data;
    }

    c.ADU_AutoDrive_Enable = steer_mode_manager.on() ? 1 : 0;
    if (not Markers::ecu_send_control_switcher.on()) {
        c.ADU_TargetSteeringAngle = 7500;
        c.ADU_TargetSteeringAngleAcc = 10;
        brake_and_park();
        xor_checksum();
        return c.data;
    }
    c.ADU_TargetSteeringAngle = uint16_t(7500. - atan(Config::wheel_base * GlobalData::control_k) * angle_ratio() * 1800. * M_1_PI);
    // angle: front wheel angle / rad
    // angle = atan(L * k)
    // angle_v = L * k_v
    // steer_v = angle_v * angle_ratio
    auto steer_speed_deg_s = fabs(math_degrees(Config::wheel_base * GlobalData::control_kv) * angle_ratio());
    if (fabs(GlobalData::control_kv) < std::numeric_limits<double>::epsilon()) {
        //// NOTE this means control_kv is not set, fallback to default strategy
        //// NOTE here we use a fake steer-angle ratio as 25.0
        double target_steer = atan(Config::wheel_base * GlobalData::control_k) * 25.;
        double cur_steer = GlobalData::report_steer;
        steer_speed_deg_s = std::clamp(300. * fabs(target_steer - cur_steer), 100., 540.);
    }
    steer_speed_deg_s = std::min(steer_speed_deg_s, 540.);
    final_issued_steer_speed_deg_s = steer_speed_deg_s;
    c.ADU_TargetSteeringAngleAcc = uint8_t(steer_speed_deg_s * 0.25);
    brake_and_park();
    if (no_shifting_switcher.off()) {
        if (c.ADU_DBS_BrakeDeceleration < 160) {
            c.ADU_DBS_BrakeDeceleration = 160;
        }
    }
    if (no_shifting_switcher.wait()) {
        if (c.ADU_DBS_BrakeDeceleration < 130) {
            c.ADU_DBS_BrakeDeceleration = 130;
        }
    }
    xor_checksum();
    return c.data;
}

#pragma pack(1)
union ecu_send_ADU_LAMP_18FF2688_200_type {
    struct {
        uint8_t ADU_LowBeamCtrlCmd: 3;
        uint8_t ADU_HighBeamCtrlCmd: 2;
        uint8_t ADU_BackFo: 2;
        uint8_t tmp1: 1;
        uint8_t ADU_frontFog: 2;
        uint8_t ADU_Position: 2;
        uint8_t ADU_Letfligt: 2;
        uint8_t ADU_Rightlight: 2;
        uint8_t ADU_Harzad: 2;
        uint8_t ADU_BrakeLa: 2;
        uint8_t ADU_Reversi: 2;
        uint8_t ADU_AlarmH: 2;
        uint8_t ADU_WorkS: 2;
        uint8_t tmp2: 6;
        uint8_t tmp3[4];
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_ADU_LAMP_18FF2688_200() {
    static ecu_send_ADU_LAMP_18FF2688_200_type c{};
    static auto run_once = [&]() {
        std::fill(std::begin(c.data), std::end(c.data), 0xFF);
        c.ADU_LowBeamCtrlCmd = 1;
        c.ADU_HighBeamCtrlCmd = 1;
        c.ADU_BackFo = 1;
        c.ADU_frontFog = 1;
        c.ADU_Position = 1;
        c.ADU_Letfligt = 1;
        c.ADU_Rightlight = 1;
        c.ADU_Harzad = 1;
        c.ADU_BrakeLa = 1;
        c.ADU_Reversi = 1;
        c.ADU_AlarmH = 1;
        c.ADU_WorkS = 3;
        return true;
    }();
    return c.data;
}

#pragma pack(1)
union ecu_send_ADU_EMS_EBC1_0CF00131_200_type {
    struct {
        uint8_t tmp1[3];
        uint8_t tmp2: 4;
        uint8_t ADU_EngineAuxShtdwnSw: 2;
        uint8_t tmp3: 2;
        uint8_t tmp4[4];
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_ADU_EMS_EBC1_0CF00131_200() {
    static ecu_send_ADU_EMS_EBC1_0CF00131_200_type c{};
    static auto run_once = [&]() {
        std::fill(std::begin(c.data), std::end(c.data), 0xFF);
        c.ADU_EngineAuxShtdwnSw = 0;
        return true;
    }();
    return c.data;
}

uint8_t* send_throne_143() {
    static throne_type t{};
    GlobalData::throne.GetSendThrone(t);
    return t.data;
}


#pragma pack(1)
union {
    struct {
        uint8_t EMS_EngineTorqueMode: 4;
        uint8_t APE_AccPedal_InterventEnable: 2;
        uint8_t tmp1: 2;
        uint8_t EMS_DriversDemandEnginePercentTorque;
        uint8_t EMS_ActualEnginePercentTorque;
        uint16_t EMS_EngineSpd;
        uint8_t EMS_EngineControllerSR;
        uint8_t tmp2;
        uint8_t EMS_EngineDemandPercentTorque;
    };
    uint8_t data[8];
} ecu_recv_EEC1_0CF00400_20;
#pragma pack()
void recv_EEC1_0CF00400_20() {
    GlobalData::driver_operation_throttle = ((int)ecu_recv_EEC1_0CF00400_20.EMS_DriversDemandEnginePercentTorque - 125) * 0.8;
    GlobalData::report_throttle = (ecu_recv_EEC1_0CF00400_20.EMS_ActualEnginePercentTorque - 125) * 0.8;
    GlobalData::report_engine_rpm = (double)ecu_recv_EEC1_0CF00400_20.EMS_EngineSpd * 0.125;
    GlobalData::report_engine_torque_demand = ((int)ecu_recv_EEC1_0CF00400_20.EMS_EngineDemandPercentTorque - 125) * 0.8;
    GlobalData::report_mode_throttle = ecu_recv_EEC1_0CF00400_20.APE_AccPedal_InterventEnable == 1 ?
                                       autonomous_proto::VehicleState_Mode_Enum_autonomous :
                                       autonomous_proto::VehicleState_Mode_Enum_unknown;
    throttle_mode_manager = GlobalData::report_mode_throttle == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1;
        uint8_t EMS_AcceleratorPedalPosition;
        uint8_t EMS_PercentLoadAtCurrentSpeed;
        uint8_t tmp2[5];
    };
    uint8_t data[8];
} ecu_recv_EEC2_0CF00300_50;
#pragma pack()
void recv_EEC2_0CF00300_50() {
    GlobalData::driver_operation_throttle_pedal = (double)ecu_recv_EEC2_0CF00300_50.EMS_AcceleratorPedalPosition * 0.4;
    GlobalData::report_engine_load = ecu_recv_EEC2_0CF00300_50.EMS_PercentLoadAtCurrentSpeed;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 2;
        uint8_t AmberWarningLampStatus: 2;
        uint8_t RedStopLampStatus: 2;
        uint8_t tmp2: 2;
        uint8_t tmp3;
        uint8_t SPN_L;
        uint8_t SPN_M;
        uint8_t FMI: 5;
        uint8_t SPN_H: 3;
        uint8_t OC: 7;
        uint8_t CM: 1;
        uint8_t tmp4[2];
    };
    uint8_t data[8];
} ecu_recv_EMS_DM1_18FECA00_1000;
#pragma pack()
void recv_EMS_DM1_18FECA00_1000() {
    if (ecu_recv_EMS_DM1_18FECA00_1000.RedStopLampStatus == 1 || ecu_recv_EMS_DM1_18FECA00_1000.AmberWarningLampStatus == 1) {
        spdlog::error("EMS_DM1_18FECA00_1000: vehicle hardware error");
    }
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 6;
        uint8_t Transmission_Reverse_Gear_Shift_Inhibit_Request: 2;
        uint8_t tmp2;
        uint8_t Transmission_Requested_gear;
        uint8_t tmp3[2];
        uint8_t Transmission_mode_1: 2;
        uint8_t Transmission_mode_2: 2;
        uint8_t Transmission_mode_3: 2;
        uint8_t Transmission_mode_4: 2;
        uint8_t tmp4: 2;
        uint8_t Transmission_Requested_Launch_Gear: 4;
        uint8_t Transmission_Shift_Selector_Display_Mode_Switch: 2;
        uint8_t tmp5;
    };
    uint8_t data[8];
} ecu_recv_TC1_0C010305_50;
#pragma pack()
void recv_TC1_0C010305_50() {}

#pragma pack(1)
union {
    struct {
        uint8_t Transmission_Selected_gear;
        uint16_t Transmission_Actual_gear_ratio;
        uint8_t Transmission_Current_gear;
        uint8_t tmp1[4];
    };
    uint8_t data[8];
} ecu_recv_ETC2_18F00503_100;
#pragma pack()
void recv_ETC2_18F00503_100() {
    GlobalData::report_gear_selection_ratio = (double)ecu_recv_ETC2_18F00503_100.Transmission_Actual_gear_ratio * 0.001;
    GlobalData::report_gear_selection = ecu_recv_ETC2_18F00503_100.Transmission_Current_gear - 125;
    GlobalData::report_gear_mode = [&]() {
        if (ecu_recv_ETC2_18F00503_100.Transmission_Current_gear == 124) {
            transmission_requested_gear = transmission_request_R;
            return autonomous_proto::VehicleState_Gear_Mode_R;
        }
        if (ecu_recv_ETC2_18F00503_100.Transmission_Current_gear == 125) {
            transmission_requested_gear = transmission_request_N;
            return autonomous_proto::VehicleState_Gear_Mode_N;
        }
        if (ecu_recv_ETC2_18F00503_100.Transmission_Current_gear >= 126 && ecu_recv_ETC2_18F00503_100.Transmission_Current_gear <= 131) {
            transmission_requested_gear = transmission_request_D;
            return autonomous_proto::VehicleState_Gear_Mode_D;
        }
        transmission_requested_gear = transmission_request_N;
        return autonomous_proto::VehicleState_Gear_Mode_unknown;
    }();
    GlobalData::driver_operation_gear_selection = ecu_recv_ETC2_18F00503_100.Transmission_Selected_gear - 125;
    GlobalData::driver_operation_gear_mode = [&]() {
        switch (int(ecu_recv_ETC2_18F00503_100.Transmission_Selected_gear - 125)) {
            case -1: {
                return autonomous_proto::VehicleState_Gear_Mode_R;
            }
            case 0: {
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            case 1: case 2: case 3: case 4: case 5: case 6: {
                return autonomous_proto::VehicleState_Gear_Mode_D;
            }
            default: {
                return autonomous_proto::VehicleState_Gear_Mode_unknown;
            }
        }
    }();
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 2;
        uint8_t Transmission_service_indicator: 2;
        uint8_t tmp2: 4;
        uint8_t tmp3;
        uint8_t tmp4: 2;
        uint8_t Transmission_mode_3_indicator: 2;
        uint8_t Transmission_mode_2_indicator: 2;
        uint8_t Transmission_mode_1_indicator: 2;
        uint8_t Transmission_requested_gear_feedback;
        uint8_t tmp5;
        uint8_t Transmission_Reverse_gear_shift_inhibit_status: 2;
        uint8_t Transmission_warning_indicator: 2;
        uint8_t tmp6: 4;
        uint8_t tmp7[2];
    };
    uint8_t data[8];
} ecu_recv_ETC7_18FE4A03_100;
#pragma pack()
void recv_ETC7_18FE4A03_100() {
    GlobalData::report_mode_gear = ecu_recv_ETC7_18FE4A03_100.Transmission_mode_3_indicator == 1 ?
                                   autonomous_proto::VehicleState_Mode_Enum_autonomous :
                                   autonomous_proto::VehicleState_Mode_Enum_unknown;
    gear_mode_manager = GlobalData::report_mode_gear == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 2;
        uint8_t AmberWarningLampStatus: 2;
        uint8_t RedStopLampStatus: 2;
        uint8_t tmp2: 2;
        uint8_t tmp3;
        uint8_t SPN_L;
        uint8_t SPN_M;
        uint8_t FMI: 5;
        uint8_t SPN_H: 3;
        uint8_t OC: 7;
        uint8_t CM: 1;
        uint8_t tmp4[2];
    };
    uint8_t data[8];
} ecu_recv_TCU_DM1_18FECA03_1000;
#pragma pack()
void recv_TCU_DM1_18FECA03_1000() {
    if (ecu_recv_TCU_DM1_18FECA03_1000.RedStopLampStatus == 1 || ecu_recv_TCU_DM1_18FECA03_1000.AmberWarningLampStatus == 1) {
        spdlog::error("TCU_DM1_18FECA03_1000: vehicle hardware error");
    }
}

#pragma pack(1)
union {
    struct {
        uint8_t DBS_DBSFaultWarning: 2;
        uint8_t tmp1: 2;
        uint8_t DBS_DriveModeRequestStatus: 2;
        uint8_t DBS_BrakeStatus: 2;
        uint8_t tmp2: 6;
        uint8_t DBS_BrakeLightsOnRequest: 2;
        uint8_t tmp3[4];
        uint8_t tmp4: 4;
        uint8_t DBS_BrakePedalPosition_Status: 2;
        uint8_t tmp5: 2;
        uint8_t DBS_BrakePedalPosition;
    };
    uint8_t data[8];
} ecu_recv_DBS_STATUS_18FF652D_100;
#pragma pack()
void recv_DBS_STATUS_18FF652D_100() {
    GlobalData::report_mode_brake = ecu_recv_DBS_STATUS_18FF652D_100.DBS_DriveModeRequestStatus == 2 ?
                                    autonomous_proto::VehicleState_Mode_Enum_autonomous :
                                    autonomous_proto::VehicleState_Mode_Enum_unknown;
    GlobalData::driver_operation_brake = ecu_recv_DBS_STATUS_18FF652D_100.DBS_BrakePedalPosition * 0.4;
    brake_mode_manager = GlobalData::report_mode_brake == autonomous_proto::VehicleState_Mode_Enum_autonomous;
    //// It seems brake pedal does not feedback correctly, using this for instead. I don't remember clearly.
    brake_pedal_release_switcher = GlobalData::driver_operation_brake < 5;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1;
        uint8_t DBS_MasterCylinder1Pressure;
        uint8_t DBS_MasterCylinder2Pressure;
        uint8_t tmp2[5];
    };
    uint8_t data[8];
} ecu_recv_DBS_PRESS_18FF662D_50;
#pragma pack()
void recv_DBS_PRESS_18FF662D_50() {
    dbs_master_cylinder_pressure1 = (double)ecu_recv_DBS_PRESS_18FF662D_50.DBS_MasterCylinder1Pressure * 0.1;
    dbs_master_cylinder_pressure2 = (double)ecu_recv_DBS_PRESS_18FF662D_50.DBS_MasterCylinder2Pressure * 0.1;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 2;
        uint8_t EHBDM1_AmberWamingLampStatus: 2;
        uint8_t EHBDM1_RedStopLampStatus: 2;
        uint8_t tmp2: 2;
        uint8_t tmp3;
        uint8_t EHBDM1_SPN_L;
        uint8_t EHBDM1_SPN_M;
        uint8_t EHBDM1_FMI: 5;
        uint8_t EHBDM1_SPN_H: 3;
        uint8_t EHBDM1_OC: 7;
        uint8_t EHBDM1_CM: 1;
        uint8_t tmp4[2];
    };
    uint8_t data[8];
} ecu_recv_DBS_DM1_18FECA2D_1000;
#pragma pack()
void recv_DBS_DM1_18FECA2D_1000() {
    if (ecu_recv_DBS_DM1_18FECA2D_1000.EHBDM1_RedStopLampStatus == 1 || ecu_recv_DBS_DM1_18FECA2D_1000.EHBDM1_AmberWamingLampStatus == 1) {
        spdlog::error("DBS_DM1_18FECA2D_1000: vehicle hardware error");
    }
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1[4];
        uint16_t DBS_BrakePedalRod: 12;
        uint16_t tmp2: 4;
        uint8_t tmp3[2];
    };
    uint8_t data[8];
} ecu_recv_DBS_PRESS_18FF672D_50;
#pragma pack()
void recv_DBS_PRESS_18FF672D_50() {
    GlobalData::driver_operation_brake_pedal = (double)ecu_recv_DBS_PRESS_18FF672D_50.DBS_BrakePedalRod * 0.1;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1;
        uint8_t EPB_EPBStatus: 3;
        uint8_t EPB_EPBSwitchStaticsValidity: 1;
        uint8_t EPB_EPBSwitchStatics: 2;
        uint8_t EPB_EPBSystemStIndicationReq: 2;
        uint8_t EPB_StepOnBrakeToReveaseParkBrake: 2;
        uint8_t EPB_EPBBrakeLightsReq: 2;
        uint8_t tmp2: 4;
        uint8_t EPB_EPBDisplayMessageReq2: 4;
        uint8_t tmp3: 4;
        uint8_t tmp4[4];
    };
    uint8_t data[8];
} ecu_recv_EPB_18FF6050_100;
#pragma pack()
void recv_EPB_18FF6050_100() {
    GlobalData::report_park = ecu_recv_EPB_18FF6050_100.EPB_EPBStatus;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 2;
        uint8_t ABS_ASR_brake_control_active: 2;
        uint8_t ABS_ABSActive: 2;
        uint8_t ABS_EBSBrakeSwitch: 2;
        uint8_t tmp2[4];
        uint8_t tmp3: 4;
        uint8_t ABS_ABS_W_Lstatus: 2;
        uint8_t tmp4: 2;
        uint8_t tmp5[2];
    };
    uint8_t data[8];
} ecu_recv_EBC1_18F0010B_100;
#pragma pack()
void recv_EBC1_18F0010B_100() {}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1[6];
        uint16_t ABS_VelSpeed;
    };
    uint8_t data[8];
} ecu_recv_TC01_0CFE6C0B_50;
#pragma pack()
void recv_TC01_0CFE6C0B_50() {
    GlobalData::report_v = ecu_recv_TC01_0CFE6C0B_50.ABS_VelSpeed * 0.00390625 / 3.6;
    GlobalData::report_acc = unreliable_acc(GlobalData::report_v);
}

#pragma pack(1)
union {
    struct {
        uint16_t ABS_FrontAxleLeftWheelSpeed;
        uint16_t ABS_FrontAxleRightWheelSpeed;
        uint16_t ABS_RearAxleLeftWheelSpeed;
        uint16_t ABS_RearAxleRightWheelSpeed;
    };
    uint8_t data[8];
} ecu_recv_HRW_08FE6E0B_20;
#pragma pack()
void recv_HRW_08FE6E0B_20() {
    constexpr double wheel_speed_ratio = 0.00390625 / 3.6;
    front_left_wheel_speed_1 = ecu_recv_HRW_08FE6E0B_20.ABS_FrontAxleLeftWheelSpeed * wheel_speed_ratio;
    front_right_wheel_speed_2 = ecu_recv_HRW_08FE6E0B_20.ABS_FrontAxleRightWheelSpeed * wheel_speed_ratio;
    rear_left_wheel_speed_3 = ecu_recv_HRW_08FE6E0B_20.ABS_RearAxleLeftWheelSpeed * wheel_speed_ratio;
    rear_right_wheel_speed_4 = ecu_recv_HRW_08FE6E0B_20.ABS_RearAxleRightWheelSpeed * wheel_speed_ratio;
}

#pragma pack(1)
union {
    struct {
        uint8_t ABS_FLWheelSpeedValid: 2;
        uint8_t ABS_FRWheelSpeedValid: 2;
        uint8_t ABS_RLWheelSpeedValid: 2;
        uint8_t ABS_RRWheelSpeedValid: 2;
        uint8_t ABS_FLPulseCounterValid: 2;
        uint8_t ABS_FRPulseCounterValid: 2;
        uint8_t ABS_RLPulseCounterValid: 2;
        uint8_t ABS_RRPulseCounterValid: 2;
        uint8_t ABS_FLPulseCounter;
        uint8_t ABS_FRPulseCounter;
        uint8_t ABS_RLPulseCounter;
        uint8_t ABS_RRPulseCounter;
        uint8_t tmp1[2];
    };
    uint8_t data[8];
} ecu_recv_ABS_VALID_18FF6A0B_10;
#pragma pack()
void recv_ABS_VALID_18FF6A0B_10() {}

#pragma pack(1)
union {
    struct {
        uint8_t ABS_HydraulicBrakePressureCircuitA;
        uint8_t ABS_HydraulicBrakePressureCircuitB;
        uint8_t tmp1[6];
    };
    uint8_t data[8];
} ecu_recv_HBS_0CFDE60B_100;
#pragma pack()
void recv_HBS_0CFDE60B_100() {
    double tmp_brake = (ecu_recv_HBS_0CFDE60B_100.ABS_HydraulicBrakePressureCircuitA + ecu_recv_HBS_0CFDE60B_100.ABS_HydraulicBrakePressureCircuitB) * 0.5;
    if (tmp_brake > 100) {
        tmp_brake = 100;
    }
    GlobalData::report_brake = tmp_brake;
    abs_hydraulic_brake_pressure_circuit_a = (double)ecu_recv_HBS_0CFDE60B_100.ABS_HydraulicBrakePressureCircuitA * 0.1;
    abs_hydraulic_brake_pressure_circuit_b = (double)ecu_recv_HBS_0CFDE60B_100.ABS_HydraulicBrakePressureCircuitB * 0.1;
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1: 2;
        uint8_t AmberWarningLampStatus: 2;
        uint8_t RedStopLampStatus: 2;
        uint8_t tmp2: 2;
        uint8_t tmp3;
        uint8_t SPN_L;
        uint8_t SPN_M;
        uint8_t FMI: 5;
        uint8_t SPN_H: 3;
        uint8_t OccurrenceCount: 7;
        uint8_t SPN_conversion_method: 1;
        uint8_t tmp4[2];
    };
    uint8_t data[8];
} ecu_recv_ABS_DM1_18FECA0B_1000;
#pragma pack()
void recv_ABS_DM1_18FECA0B_1000() {
    if (ecu_recv_ABS_DM1_18FECA0B_1000.RedStopLampStatus == 1 || ecu_recv_ABS_DM1_18FECA0B_1000.AmberWarningLampStatus == 1) {
        spdlog::error("ABS_DM1_18FECA0B_1000: vehicle hardware error");
    }
}

#pragma pack(1)
union {
    struct {
        uint8_t tmp1;
        uint8_t EPS_ECU_MODE: 4;
        uint8_t EPS_state: 1;
        uint8_t EPS_Steering_valid_State: 1;
        uint8_t tmp2: 2;
        uint16_t EPS_CurSteeringAngle;
        uint8_t EPS_CurSteeringAngleAcc;
        uint8_t EPS_SAS_Torque_Steering;
        uint8_t EPS_Faild_Code;
        uint8_t EPS_ASSMotRealCurrent;
    };
    uint8_t data[8];
} ecu_recv_EPS_CMD_18FF8213_20;
#pragma pack()
void recv_EPS_CMD_18FF8213_20() {
    GlobalData::report_steer = M_PI * (7500. - ecu_recv_EPS_CMD_18FF8213_20.EPS_CurSteeringAngle) / 1800.;
    GlobalData::report_steer_speed = M_PI * ecu_recv_EPS_CMD_18FF8213_20.EPS_CurSteeringAngleAcc / 45.;
    GlobalData::report_steer_torque = 22.425 - ecu_recv_EPS_CMD_18FF8213_20.EPS_SAS_Torque_Steering * 0.1794;
    GlobalData::report_angle = GlobalData::report_steer / steer_ratio();
    GlobalData::report_angle_velocity = GlobalData::report_steer_speed / steer_ratio();
    GlobalData::report_mode_steer = ecu_recv_EPS_CMD_18FF8213_20.EPS_ECU_MODE == 2 ?
                                    autonomous_proto::VehicleState_Mode_Enum_autonomous :
                                    autonomous_proto::VehicleState_Mode_Enum_unknown;
    steer_mode_manager = GlobalData::report_mode_steer == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

#pragma pack(1)
union {
    struct {
        uint8_t BCM_Lamp_St: 1;
        uint8_t BCM_LowBeam_St: 1;
        uint8_t BCM_HighBeam_St: 1;
        uint8_t BCM_LaserLamp_St: 1;
        uint8_t BCM_AuxiliaryLamp_St: 1;
        uint8_t BCM_LeftTurnLamp_St: 1;
        uint8_t BCM_RightTurnlLamp_St: 1;
        uint8_t BCM_FrontFogLamp_St: 1;
        uint8_t BCM_RearFogLamp_St: 1;
        uint8_t BCM_BlackoutLamp_St: 1;
        uint8_t BCM_BlackoutBrakeLamp_St: 1;
        uint8_t BCM_WiperMotorWrok_St: 2;
        uint8_t tmp1: 3;
        uint8_t tmp2: 4;
        uint8_t BCM_EngineStartTip: 2;
        uint8_t BCM_GlassHeatingWrok_St: 1;
        uint8_t BCM_Positio: 1;
        uint8_t tmp3[5];
    };
    uint8_t data[8];
} ecu_recv_BCM_OutState_18FF1121_100;
#pragma pack()
void recv_BCM_OutState_18FF1121_100() {}

throne_type recv_throne{};
void recv_throne_00000077() {
    static auto run_once = [&]() {
        recv_throne.id_data = 0x77000000;
        return true;
    }();
    GlobalData::throne.FacingOthers(recv_throne);
}


void prepare_vs(autonomous_proto::VehicleState &vs) {
    static autonomous_proto::VehicleState_Gear vs_gear{};
    static autonomous_proto::VehicleState_Engine vs_engine{};
    static autonomous_proto::VehicleState_Battery vs_battery{};
    vs.Clear();
    vs_gear.Clear();
    vs_engine.Clear();
    vs_battery.Clear();

    GlobalData::report_mode_speed = (not Markers::gear_enable or GlobalData::report_mode_gear) and
                                    (not Markers::throttle_enable or GlobalData::report_mode_throttle) and
                                    (not Markers::brake_enable or GlobalData::report_mode_brake) and
                                    Markers::speed_enable;
    report_mode_vehicle_auto_switcher = (not Markers::speed_enable or GlobalData::report_mode_speed) and
                                        (not Markers::steer_enable or GlobalData::report_mode_steer) and
                                        Markers::auto_enable;
    GlobalData::report_mode_vehicle = report_mode_vehicle_auto_switcher.on();
    vs.mutable_mode()->set_vehicle((autonomous_proto::VehicleState_Mode_Enum)(int)(GlobalData::report_mode_vehicle));
    vs.mutable_mode()->set_steer((autonomous_proto::VehicleState_Mode_Enum)(int)(GlobalData::report_mode_steer));
    vs.mutable_mode()->set_speed((autonomous_proto::VehicleState_Mode_Enum)(int)(GlobalData::report_mode_speed));
    vs.mutable_mode()->set_gear((autonomous_proto::VehicleState_Mode_Enum)(int)(GlobalData::report_mode_gear));
    vs.mutable_mode()->set_throttle((autonomous_proto::VehicleState_Mode_Enum)(int)(GlobalData::report_mode_throttle));
    vs.mutable_mode()->set_brake((autonomous_proto::VehicleState_Mode_Enum)(int)(GlobalData::report_mode_brake));

    vs.mutable_driver_operation()->mutable_steer()->set_value(GlobalData::driver_operation_steer);
    vs.mutable_driver_operation()->mutable_throttle()->set_value(GlobalData::driver_operation_throttle);
    vs.mutable_driver_operation()->mutable_brake()->set_value(GlobalData::driver_operation_brake);
    vs.mutable_driver_operation()->mutable_gear()->set_mode((autonomous_proto::VehicleState_Gear_Mode)(int)(GlobalData::driver_operation_gear_mode));
    vs.mutable_driver_operation()->mutable_gear()->mutable_selection()->set_value(GlobalData::driver_operation_gear_selection);
    vs.mutable_driver_operation()->mutable_throttle_pedal()->set_value(GlobalData::driver_operation_throttle_pedal);
    vs.mutable_driver_operation()->mutable_brake_pedal()->set_value(GlobalData::driver_operation_brake_pedal);

    vs.mutable_park()->set_value(GlobalData::report_park);
    vs.mutable_angle()->Add(GlobalData::report_angle);
    vs.mutable_angle_velocity()->Add(GlobalData::report_angle_velocity);
    vs.mutable_v()->Add(GlobalData::report_v);
    vs.mutable_v()->Add(front_left_wheel_speed_1);
    vs.mutable_v()->Add(front_right_wheel_speed_2);
    vs.mutable_v()->Add(rear_left_wheel_speed_3);
    vs.mutable_v()->Add(rear_right_wheel_speed_4);
    vs.mutable_acc()->Add(GlobalData::report_acc);
    vs.mutable_throttle()->Add(GlobalData::report_throttle);
    vs.mutable_brake()->Add(GlobalData::report_brake);
    vs.mutable_brake()->Add(abs_hydraulic_brake_pressure_circuit_a);
    vs.mutable_brake()->Add(abs_hydraulic_brake_pressure_circuit_b);
    vs.mutable_brake()->Add(dbs_master_cylinder_pressure1);
    vs.mutable_brake()->Add(dbs_master_cylinder_pressure2);

    //// todo including vehicle state errors

    vs_gear.set_mode((autonomous_proto::VehicleState_Gear_Mode)(int)(GlobalData::report_gear_mode));
    vs_gear.mutable_selection()->set_value(GlobalData::report_gear_selection);
    vs_gear.mutable_selection_ratio()->set_value(GlobalData::report_gear_selection_ratio);
    GlobalData::report_gear_shifting = not no_shifting_switcher.on();
    vs_gear.mutable_shifting()->set_value(GlobalData::report_gear_shifting);
    vs.mutable_gear()->Add(std::move(vs_gear));

    vs_engine.mutable_rpm()->set_value(GlobalData::report_engine_rpm);
    vs_engine.mutable_torque_demand()->set_value(GlobalData::report_engine_torque_demand);
    vs_engine.mutable_load()->set_value(GlobalData::report_engine_load);
    vs.mutable_engine()->Add(std::move(vs_engine));

    vs.mutable_steer()->Add(GlobalData::report_steer);
    vs.mutable_steer_speed()->Add(GlobalData::report_steer_speed);
    vs.mutable_steer_torque()->Add(GlobalData::report_steer_torque);

    static int64_t count = 0;
    vs.mutable_header()->mutable_count()->set_value(++count);
    vs.mutable_header()->set_module_name(autonomous_proto::MessageInfo_ModuleName_Value_communication_utilities);
    vs.mutable_header()->set_topic_name(autonomous_proto::MessageInfo_TopicName_Value_vehicle_state);
    vs.mutable_header()->mutable_timestamp()->set_value(get_now_ns());
}

void add_on_display() {
    spdlog::info("report mode vehicle: {}", GlobalData::report_mode_vehicle);
    spdlog::info("report mode steer:   {}", GlobalData::report_mode_steer);
    spdlog::info("report mode speed:   {}", GlobalData::report_mode_speed);
    spdlog::info("report mode gear:    {}", GlobalData::report_mode_gear);
    spdlog::info("report mode throttle:{}", GlobalData::report_mode_throttle);
    spdlog::info("report mode brake:   {}", GlobalData::report_mode_brake);

    if (not brake_pedal_release_switcher.on()) {
        if (int64_t off_ms = 0; brake_pedal_release_switcher.off(get_now_ns(), off_ms)) {
            spdlog::warn("brake pedal is pressed : {:>6.3f}s", (double)off_ms * 1e-3);
        }
        if (int64_t wait_ms = 0; brake_pedal_release_switcher.wait(get_now_ns(), wait_ms)) {
            spdlog::warn("brake pedal is released: {:>6.3f} / {:>6.3f}s",
                         (double)wait_ms * 1e-3,
                         (double)brake_pedal_release_switcher.steady_ms * 1e-3);
        }
    }
    if (not no_shifting_switcher.on()) {
        if (int64_t off_ms = 0; no_shifting_switcher.off(get_now_ns(), off_ms)) {
            spdlog::warn("shifting : {:>6.3f}s", (double)off_ms * 1e-3);
        }
        if (int64_t wait_ms = 0; no_shifting_switcher.wait(get_now_ns(), wait_ms)) {
            spdlog::warn("shifted  : {:>6.3f} / {:>6.3f}s",
                         (double)wait_ms * 1e-3,
                         (double)no_shifting_switcher.steady_ms * 1e-3);
        }
    }

    if (true or duration_check(Markers::last_control_recv_ns, 200)) {
        spdlog::info("control: k: {}  kv: {} steer_speed: {}°/s",
                     GlobalData::control_k,
                     GlobalData::control_kv,
                     final_issued_steer_speed_deg_s);
        spdlog::info("control: angle: {} / {}°",
                     atan(GlobalData::control_k * Config::wheel_base),
                     math_degrees(atan(GlobalData::control_k * Config::wheel_base)));
        spdlog::info("control: direction: {} throttle: {:>5.1f} brake: {:>5.1f}",
                     GlobalData::control_direction,
                     GlobalData::control_throttle,
                     GlobalData::control_brake);
    }
    if (Markers::vehicle_state_pub_switcher.on()) {
        spdlog::info("report : direction: {} throttle: {:>5.1f} brake: {:>5.1f}",
                     autonomous_proto::vehicle_state_gear_string((autonomous_proto::VehicleState_Gear_Mode)(int)GlobalData::report_gear_mode),
                     GlobalData::report_throttle,
                     GlobalData::report_brake);
    }
}

int main(int argc, char **argv) {
    GlobalData::throne.want_to_control = true;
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
    EcuInterfaceCanet::RegisterRecver(0x88, 0x0CF00400, recv_EEC1_0CF00400_20,          ecu_recv_EEC1_0CF00400_20.data,          200);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x0CF00300, recv_EEC2_0CF00300_50,          ecu_recv_EEC2_0CF00300_50.data,          500);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FECA00, recv_EMS_DM1_18FECA00_1000,     ecu_recv_EMS_DM1_18FECA00_1000.data,     0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x0C010305, recv_TC1_0C010305_50,           ecu_recv_TC1_0C010305_50.data,           500);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18F00503, recv_ETC2_18F00503_100,         ecu_recv_ETC2_18F00503_100.data,         1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FE4A03, recv_ETC7_18FE4A03_100,         ecu_recv_ETC7_18FE4A03_100.data,         1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FECA03, recv_TCU_DM1_18FECA03_1000,     ecu_recv_TCU_DM1_18FECA03_1000.data,     0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF652D, recv_DBS_STATUS_18FF652D_100,   ecu_recv_DBS_STATUS_18FF652D_100.data,   1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF662D, recv_DBS_PRESS_18FF662D_50,     ecu_recv_DBS_PRESS_18FF662D_50.data,     500);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FECA2D, recv_DBS_DM1_18FECA2D_1000,     ecu_recv_DBS_DM1_18FECA2D_1000.data,     0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF672D, recv_DBS_PRESS_18FF672D_50,     ecu_recv_DBS_PRESS_18FF672D_50.data,     500);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF6050, recv_EPB_18FF6050_100,          ecu_recv_EPB_18FF6050_100.data,          1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18F0010B, recv_EBC1_18F0010B_100,         ecu_recv_EBC1_18F0010B_100.data,         1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x0CFE6C0B, recv_TC01_0CFE6C0B_50,          ecu_recv_TC01_0CFE6C0B_50.data,          500);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x08FE6E0B, recv_HRW_08FE6E0B_20,           ecu_recv_HRW_08FE6E0B_20.data,           200);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF6A0B, recv_ABS_VALID_18FF6A0B_10,     ecu_recv_ABS_VALID_18FF6A0B_10.data,     100);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x0CFDE60B, recv_HBS_0CFDE60B_100,          ecu_recv_HBS_0CFDE60B_100.data,          1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FECA0B, recv_ABS_DM1_18FECA0B_1000,     ecu_recv_ABS_DM1_18FECA0B_1000.data,     0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF8213, recv_EPS_CMD_18FF8213_20,       ecu_recv_EPS_CMD_18FF8213_20.data,       200);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18FF1121, recv_BCM_OutState_18FF1121_100, ecu_recv_BCM_OutState_18FF1121_100.data, 1000);
    EcuInterfaceCanet::RegisterRecver(0x08, 0x00000077, recv_throne_00000077,           recv_throne.data,                        0);

    EcuInterfaceCanet::RegisterSender<ecu_send_ADU_APE_18FDB149_20_type>      (0x88, 0x18FDB149, send_ADU_APE_18FDB149_20,       20);
    EcuInterfaceCanet::RegisterSender<ecu_send_ADU_TCU_TC1_0C010306_100_type> (0x88, 0x0C010306, send_ADU_TCU_TC1_0C010306_100,  100);
    EcuInterfaceCanet::RegisterSender<ecu_send_ADU_CMD1_0CFF2588_20_type>     (0x88, 0x0CFF2588, send_ADU_CMD1_0CFF2588_20,      20);
    EcuInterfaceCanet::RegisterSender<ecu_send_ADU_LAMP_18FF2688_200_type>    (0x88, 0x18FF2688, send_ADU_LAMP_18FF2688_200,     200);
    EcuInterfaceCanet::RegisterSender<ecu_send_ADU_EMS_EBC1_0CF00131_200_type>(0x88, 0x0CF00131, send_ADU_EMS_EBC1_0CF00131_200, 200);
    EcuInterfaceCanet::RegisterSender<throne_type>                            (0x08, 0x00000077, send_throne_143,                143);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    MWInterface::prepare_vs = prepare_vs;
    MWInterface::add_on_display = add_on_display;
    MWInterface::Start();
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}
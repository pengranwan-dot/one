#include <numeric>
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "command_server.hpp"
#include "stopper.hpp"

std::atomic<double> left_speed{};
std::atomic<double> right_speed{};

#pragma pack(1)
union ecu_send_control_18C4D2D0_type {
    struct {
        uint64_t gear: 4;
        uint64_t v: 16;
        int64_t steer: 16;
        uint64_t brake: 8;
        uint64_t tmp1: 8;
        uint64_t alive: 4;
        uint64_t check_bcc: 8;
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_control_18C4D2D0() {
    static ecu_send_control_18C4D2D0_type control{};
    static auto run_once = [&]() {
        std::fill(std::begin(control.data), std::end(control.data), 0);
        return true;
    }();

    const auto now_ns = get_now_ns();

    auto final_k = global::control.k.load();
    auto final_v = global::control.v.load();
    auto final_gear = autonomous_proto::control_direction_to_state_gear(global::control.direction.load());
    auto final_b = global::control.brake.load();
    if (not global::switcher.ecu_send_control.on(now_ns)) {
        static BrakeStopper stopper(45, 15, 3);
        auto almost_stop = global::report.v <= 0.1;
        final_v = 0;
        final_gear = almost_stop ? autonomous_proto::VehicleState_Gear_Mode_P : autonomous_proto::VehicleState_Gear_Mode_N;
        final_b = stopper.Get(now_ns, global::report.gear_mode.load() != autonomous_proto::VehicleState_Gear_Mode_P);
    }

    auto protocol_k = [](double k) {
        return int16_t(atan(k * Config::wheel_base) * 18000. * M_1_PI);
    };
    auto protocol_v = [](double v) {
        return uint16_t(v * 1000.);
    };
    auto protocol_g = [](autonomous_proto::VehicleState_Gear_Mode g) {
        constexpr int P = 1, R = 2, N = 3, D = 4;
        switch (g) {
            case autonomous_proto::VehicleState_Gear_Mode_D:
                return D;
            case autonomous_proto::VehicleState_Gear_Mode_R:
                return R;
            case autonomous_proto::VehicleState_Gear_Mode_N:
                return N;
            default:
                return P;
        }
    };
    auto protocol_b = [](double b) {
        return uint8_t(b);
    };

    global::final.k = final_k;
    global::final.v = final_v;
    global::final.gear = final_gear;
    global::final.brake = final_b;

    control.steer = protocol_k(final_k);
    control.v = protocol_v(final_v);
    control.gear = protocol_g(final_gear);
    control.brake = protocol_b(final_b);

    ++control.alive;
    control.check_bcc = std::accumulate(control.data, control.data + 7, 0, [](uint8_t sum, uint8_t &data) {
        return sum ^ data;
    });
    return control.data;
}

#pragma pack(1)
union ecu_send_io_18C4D7D0_type {
    struct {
        uint64_t IO_switch: 1;
        uint64_t tmp1: 9;
        uint64_t turn_signal: 2;
        uint64_t tmp2: 1;
        uint64_t side_lamps: 1;
        uint64_t tmp3: 2;
        uint64_t speaker: 1;
        uint64_t tmp4: 23;
        uint64_t force_charge: 1;
        uint64_t tmp5: 11;
        uint64_t alive: 4;
        uint64_t check_bcc: 8;
    };
    uint8_t data[8];
};
#pragma pack()
uint8_t* send_io_18C4D7D0() {
    static ecu_send_io_18C4D7D0_type io{};
    static auto run_once = [&]() {
        std::fill(std::begin(io.data), std::end(io.data), 0);
        return true;
    }();

    const auto now_ns = get_now_ns();

    io.IO_switch = 1;
    io.turn_signal = 0;
    const auto k = global::control.k.load();
    if (k > 0.06) { io.turn_signal = 1; }
    if (k < -0.06) { io.turn_signal = 2; }
    io.side_lamps = not global::switcher.ecu_send_control.on(now_ns);
    ++io.alive;
    io.check_bcc = std::accumulate(io.data, io.data + 7, 0, [](uint8_t sum, uint8_t &data) {
        return sum ^ data;
    });
    return io.data;
}

#pragma pack(1)
union {
    struct {
        uint64_t gear: 4;
        uint64_t v: 16;
        int64_t steer: 16;
        uint64_t brake: 8;
        uint64_t mode: 2;
        uint64_t tmp1: 6;
        uint64_t alive: 4;
        uint64_t check_bcc: 8;
    };
    uint8_t data[8];
} ecu_recv_control_18C4D2EF;
#pragma pack()
void recv_control_18C4D2EF() {
    const double v = ecu_recv_control_18C4D2EF.v * 0.001;
    const double angle = ecu_recv_control_18C4D2EF.steer * 0.01 / 180 * M_PI;
    const auto brake = double(ecu_recv_control_18C4D2EF.brake);
    const auto gear_mode = [&]() {
        switch (ecu_recv_control_18C4D2EF.gear) {
            case 1: {
                return autonomous_proto::VehicleState_Gear_Mode_P;
            }
            case 2: {
                return autonomous_proto::VehicleState_Gear_Mode_R;
            }
            case 3: {
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            case 4: {
                return autonomous_proto::VehicleState_Gear_Mode_D;
            }
            default: {
                return autonomous_proto::VehicleState_Gear_Mode_unknown;
            }
        }
    }();
    const auto mode_vehicle = [&]() {
        switch (ecu_recv_control_18C4D2EF.mode) {
            case 0: {
                return autonomous_proto::VehicleState_Mode_Enum_autonomous;
            }
            case 1: {
                return autonomous_proto::VehicleState_Mode_Enum_remote_controller;
            }
            default: {
                return autonomous_proto::VehicleState_Mode_Enum_unknown;
            }
        }
    }();
    global::report.v = v;
    global::report.acc = unreliable_acc(v);
    global::report.angle = angle;
    global::report.k = tan(angle) / Config::wheel_base;
    global::report.brake = brake;
    global::report.gear_mode = gear_mode;
    global::report.mode.vehicle = mode_vehicle;
}

#pragma pack(1)
union {
    struct {
        int16_t speed;
        uint64_t tmp: 48;
    };
    uint8_t data[8];
} ecu_recv_lr_wheel_fb_18C4D7EF;
#pragma pack()
void recv_lr_wheel_fb_18C4D7EF() {
    left_speed = ecu_recv_lr_wheel_fb_18C4D7EF.speed * 0.001;
}

#pragma pack(1)
union {
    struct {
        int16_t speed;
        uint64_t tmp: 48;
    };
    uint8_t data[8];
} ecu_recv_rr_wheel_fb_18C4D8EF;
#pragma pack()
void recv_rr_wheel_fb_18C4D8EF() {
    right_speed = ecu_recv_rr_wheel_fb_18C4D8EF.speed * 0.001;
}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_io_fb_18C4DAEF;
#pragma pack()
void recv_io_fb_18C4DAEF() {}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_odo_fb_18C4DEEF;
#pragma pack()
void recv_odo_fb_18C4DEEF() {}

#pragma pack(1)
union {
    struct {
        uint64_t V: 16;
        int64_t A: 16;
        uint64_t Ah: 16;
        uint64_t tmp1: 16;
    };
    uint8_t data[8];
} ecu_recv_bms_18C4E1EF;
#pragma pack()
void recv_bms_18C4E1EF() {
    global::report.battery.voltage = ecu_recv_bms_18C4E1EF.V * 0.01;
    global::report.battery.current = ecu_recv_bms_18C4E1EF.A * 0.01;
    global::report.battery.remain_capacity = ecu_recv_bms_18C4E1EF.Ah * 10;
}

#pragma pack(1)
union {
    struct {
        uint64_t battery_condition: 8;
        uint64_t tmp1: 44;
        uint64_t alive: 4;
        uint64_t check_bcc: 8;
    };
    uint8_t data[8];
} ecu_recv_battery_18C4E2EF;
#pragma pack()
void recv_battery_18C4E2EF() {
    global::report.battery.soc = double(ecu_recv_battery_18C4E2EF.battery_condition);
}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_Drive_fb_MCUEcoder_18C4DCEF;
#pragma pack()
void recv_Drive_fb_MCUEcoder_18C4DCEF() {}

#pragma pack(1)
union {
    struct {
        uint8_t VehicleFaultLevel : 4;
        uint8_t AutoCtrlCANCommError : 1;
        uint8_t AutoIOCtrlCANCommError : 1;
        uint8_t tmp1: 2;
        uint8_t EPSDropoutFault : 1;
        uint8_t EPSFault : 1;
        uint8_t EPSMOSFETOverTemp : 1;
        uint8_t EPSWarningFault : 1;
        uint8_t EPSOperationFault : 1;
        uint8_t EPSOverCurrentFault : 1;
        uint8_t tmp2: 6;
        uint8_t EHBSysECUFault : 1;
        uint8_t EHBDisconnectFault : 1;
        uint8_t EHBModeFault : 1;
        uint8_t EHBEnablementFault : 1;
        uint8_t EHBAngleSensorFault : 1;
        uint8_t EHBECUOverTempFault : 2;
        uint8_t EHBPowerFault : 1;
        uint8_t EHBTrustSensorAnomaly : 1;
        uint8_t EHBMotorFault : 1;
        uint8_t EHBOilPressureSensorFault : 1;
        uint8_t EHBPipeFault : 1;
        uint8_t DriveMotorCtrlDropoutFault : 1;
        uint8_t DriveMotorCtrlOverheatFault : 1;
        uint8_t DriveMotorCtrlOverVoltageFault : 1;
        uint8_t DriveMotorCtrlUnderVoltageFault : 1;
        uint8_t DriveMotorCtrlShortCircuitFault : 1;
        uint8_t DriveMotorCtrlEmergencyFault : 1;
        uint8_t DriveMotorHallSensorFault : 1;
        uint8_t DriveMotorCtrlMOSFEFFault : 1;
        uint8_t DriveCtrlRunawayFault : 1;
        uint8_t tmp3: 3;
        uint8_t BMSCANCommDropoutFault : 1;
        uint8_t EmergencyStopFault : 1;
        uint8_t RemoteShutdownWarning : 1;
        uint8_t RemoteReceiverDropoutFault : 1;
        uint8_t tmp4: 4;
        uint8_t AliveRollingCounter: 4;
        uint8_t CheckBCC: 8;
    };
    uint8_t data[8];
} ecu_recv_Veh_fb_Diag_18C4EAEF;
#pragma pack()

std::unordered_map<std::string, std::string> faults_code = {
        {"VehicleFaultLevel",                  "整车故障等级"},
        {"AutoCtrlCANCommError",               "Auto控制CAN通信错误"},
        {"AutoIOCtrlCANCommError",             "AutoIO控制CAN通信错误"},
        {"EPSDropoutFault",                    "EPS掉线故障"},
        {"EPSFault",                           "EPS故障"},
        {"EPSMOSFETOverTemp",                  "EPS_MOSFET过温"},
        {"EPSWarningFault",                    "EPS报警故障"},
        {"EPSOperationFault",                  "EPS工作故障"},
        {"EPSOverCurrentFault",                "EPS超流故障"},
        {"EHBSysECUFault",                     "EHB系统ECU故障"},
        {"EHBDisconnectFault",                 "EHB掉线故障"},
        {"EHBModeFault",                       "EHB运行模式故障"},
        {"EHBEnablementFault",                 "EHB未使能故障"},
        {"EHBAngleSensorFault",                "EHB角度传感器故障"},
        {"EHBECUOverTempFault",                "EHB_ECU超温故障"},
        {"EHBPowerFault",                      "EHB电源故障"},
        {"EHBTrustSensorAnomaly",              "EHB传感器可信度异常"},
        {"EHBMotorFault",                      "EHB电机故障"},
        {"EHBOilPressureSensorFault",          "EHB油压传感器故障"},
        {"EHBPipeFault",                       "EHB油管故障"},
        {"DriveMotorCtrlDropoutFault",         "驱动电机控制器掉线故障"},
        {"DriveMotorCtrlOverheatFault",        "驱动电机控制器过热故障"},
        {"DriveMotorCtrlOverVoltageFault",     "驱动电机控制器过压故障"},
        {"DriveMotorCtrlUnderVoltageFault",    "驱动电机控制器欠压故障"},
        {"DriveMotorCtrlShortCircuitFault",    "驱动电机控制器短路故障"},
        {"DriveMotorCtrlEmergencyFault",       "驱动电机控制器急停故障"},
        {"DriveMotorHallSensorFault",          "驱动电机霍尔传感器故障"},
        {"DriveMotorCtrlMOSFEFFault",          "驱动电机控制器MOSFET故障"},
        {"DriveCtrlRunawayFault",              "驱动器失控故障"},
        {"BMSCANCommDropoutFault",             "BMS_CAN通信掉线故障"},
        {"EmergencyStopFault",                 "急停故障"},
        {"RemoteShutdownWarning",              "遥控器关闭警告"},
        {"RemoteReceiverDropoutFault",         "遥控器接收机掉线故障"},
};
#define FAULT_CODE(fault) \
    if (ecu_recv_Veh_fb_Diag_18C4EAEF.fault) { \
        spdlog::error("{}: {}", faults_code[#fault], (int)ecu_recv_Veh_fb_Diag_18C4EAEF.fault); \
    }
void recv_Veh_fb_Diag_18C4EAEF() {
    global::marker.platform_internal_error = ecu_recv_Veh_fb_Diag_18C4EAEF.VehicleFaultLevel != 0;
    if (ecu_recv_Veh_fb_Diag_18C4EAEF.VehicleFaultLevel != 0) {
        spdlog::error("platform internal error");
        spdlog::error("error data as following:");
        spdlog::error("{:02X}", fmt::join(ecu_recv_Veh_fb_Diag_18C4EAEF.data, ecu_recv_Veh_fb_Diag_18C4EAEF.data + 8, " "));
        FAULT_CODE(VehicleFaultLevel)
        FAULT_CODE(AutoCtrlCANCommError)
        FAULT_CODE(AutoIOCtrlCANCommError)
        FAULT_CODE(EPSDropoutFault)
        FAULT_CODE(EPSFault)
        FAULT_CODE(EPSMOSFETOverTemp)
        FAULT_CODE(EPSWarningFault)
        FAULT_CODE(EPSOperationFault)
        FAULT_CODE(EPSOverCurrentFault)
        FAULT_CODE(EHBSysECUFault)
        FAULT_CODE(EHBDisconnectFault)
        FAULT_CODE(EHBModeFault)
        FAULT_CODE(EHBEnablementFault)
        FAULT_CODE(EHBAngleSensorFault)
        FAULT_CODE(EHBECUOverTempFault)
        FAULT_CODE(EHBPowerFault)
        FAULT_CODE(EHBTrustSensorAnomaly)
        FAULT_CODE(EHBMotorFault)
        FAULT_CODE(EHBOilPressureSensorFault)
        FAULT_CODE(EHBPipeFault)
        FAULT_CODE(DriveMotorCtrlDropoutFault)
        FAULT_CODE(DriveMotorCtrlOverheatFault)
        FAULT_CODE(DriveMotorCtrlOverVoltageFault)
        FAULT_CODE(DriveMotorCtrlUnderVoltageFault)
        FAULT_CODE(DriveMotorCtrlShortCircuitFault)
        FAULT_CODE(DriveMotorCtrlEmergencyFault)
        FAULT_CODE(DriveMotorHallSensorFault)
        FAULT_CODE(DriveMotorCtrlMOSFEFFault)
        FAULT_CODE(DriveCtrlRunawayFault)
        FAULT_CODE(BMSCANCommDropoutFault)
        FAULT_CODE(EmergencyStopFault)
        FAULT_CODE(RemoteShutdownWarning)
        FAULT_CODE(RemoteReceiverDropoutFault)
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

void prepare_vs(autonomous_proto::VehicleState &vs) {
    vs.Clear();
    default_prepare_vs_basic(vs);
    default_prepare_vs_battery(vs);
    default_prepare_vs_info(vs, get_now_ns());
}

void add_on_display() {
    const auto &b = global::report.battery;
    fmt::print("battery: {:6.3f}V  {:7.3f}A  {:>4.1f}%  {:.0f}mAh\n",
               b.voltage, b.current, b.soc, b.remain_capacity);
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

    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4D2EF, recv_control_18C4D2EF,            ecu_recv_control_18C4D2EF.data,            100);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4D7EF, recv_lr_wheel_fb_18C4D7EF,        ecu_recv_lr_wheel_fb_18C4D7EF.data,        0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4D8EF, recv_rr_wheel_fb_18C4D8EF,        ecu_recv_rr_wheel_fb_18C4D8EF.data,        0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4DAEF, recv_io_fb_18C4DAEF,              ecu_recv_io_fb_18C4DAEF.data,              0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4DEEF, recv_odo_fb_18C4DEEF,             ecu_recv_odo_fb_18C4DEEF.data,             0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4E1EF, recv_bms_18C4E1EF,                ecu_recv_bms_18C4E1EF.data,                1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4E2EF, recv_battery_18C4E2EF,            ecu_recv_battery_18C4E2EF.data,            1000);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4DCEF, recv_Drive_fb_MCUEcoder_18C4DCEF, ecu_recv_Drive_fb_MCUEcoder_18C4DCEF.data, 0);
    EcuInterfaceCanet::RegisterRecver(0x88, 0x18C4EAEF, recv_Veh_fb_Diag_18C4EAEF,        ecu_recv_Veh_fb_Diag_18C4EAEF.data,        0);

    EcuInterfaceCanet::RegisterSender<ecu_send_control_18C4D2D0_type>(0x88, 0x18C4D2D0, send_control_18C4D2D0, 10);
    EcuInterfaceCanet::RegisterSender<ecu_send_io_18C4D7D0_type>     (0x88, 0x18C4D7D0, send_io_18C4D7D0,      50);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}

#include <numeric>
#include "ecu_interface_canet.hpp"
//#include "mw_interface.hpp"
//#include "command_server.hpp"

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
    constexpr int P = 1, R = 2, N = 3, D = 4;
    control.v = uint16_t(GlobalData::control_v * 1000.);
    control.steer = int16_t(atan(GlobalData::control_k * Config::wheel_base) * 18000. * M_1_PI);
    if (GlobalData::control_direction == 1) { control.gear = D; }
    if (GlobalData::control_direction == -1) { control.gear = R; }
    control.brake = 0;
    if (not Markers::ecu_send_control_switcher.on()) {
        control.v = 0;
        control.steer = 0;
        auto almost_stop = GlobalData::report_v <= 0.1;
        control.gear = almost_stop ? P : N;
        control.brake = almost_stop ? 0 : 30;
    }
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
    io.IO_switch = 1;
    io.turn_signal = 0;
    if (GlobalData::control_k > 0.06) { io.turn_signal = 1; }
    if (GlobalData::control_k < -0.06) { io.turn_signal = 2; }
    io.side_lamps = not Markers::ecu_send_control_switcher.on();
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
    GlobalData::report_v = ecu_recv_control_18C4D2EF.v * 0.001;
    GlobalData::report_acc = unreliable_acc(GlobalData::report_v);
    GlobalData::report_angle= ecu_recv_control_18C4D2EF.steer * 0.01 / 180 * M_PI;
    GlobalData::report_brake = double(ecu_recv_control_18C4D2EF.brake);
    GlobalData::report_gear_mode = [&]() {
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
    GlobalData::report_mode_vehicle = [&]() {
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
}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_lr_wheel_fb_18C4D7EF;
#pragma pack()
void recv_lr_wheel_fb_18C4D7EF() {}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_rr_wheel_fb_18C4D8EF;
#pragma pack()
void recv_rr_wheel_fb_18C4D8EF() {}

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
    GlobalData::report_battery_voltage = ecu_recv_bms_18C4E1EF.V * 0.01;
    GlobalData::report_battery_current = ecu_recv_bms_18C4E1EF.A * 0.01;
    GlobalData::report_battery_remain_capacity = ecu_recv_bms_18C4E1EF.Ah * 10;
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
    GlobalData::report_battery_soc = double(ecu_recv_battery_18C4E2EF.battery_condition);
}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_Drive_fb_MCUEcoder_18C4DCEF;
#pragma pack()
void recv_Drive_fb_MCUEcoder_18C4DCEF() {}

#pragma pack(1)
union {
    uint8_t data[8];
} ecu_recv_Veh_fb_Diag_18C4EAEF;
#pragma pack()
void recv_Veh_fb_Diag_18C4EAEF() {}

int main(int argc, char **argv) {
//    if (not Config::Load()) {
//        return 0;
//    }
//    AutonomousLog::Init(Config::log_file_level, Config::log_console_level);
//    if (not EcuInterfaceCanet::Init(0x88)) {
//        spdlog::critical("error: ecu init failed");
//        return 0;
//    }
//    if (not CommandServer::Init()) {
//        spdlog::critical("error: command server init failed");
//        return 0;
//    }
//
//    EcuInterfaceCanet::RegisterRecver(0x18C4D2EF, recv_control_18C4D2EF, ecu_recv_control_18C4D2EF.data, 100);
//    EcuInterfaceCanet::RegisterRecver(0x18C4D7EF, recv_lr_wheel_fb_18C4D7EF, ecu_recv_lr_wheel_fb_18C4D7EF.data, 0);
//    EcuInterfaceCanet::RegisterRecver(0x18C4D8EF, recv_rr_wheel_fb_18C4D8EF, ecu_recv_rr_wheel_fb_18C4D8EF.data, 0);
//    EcuInterfaceCanet::RegisterRecver(0x18C4DAEF, recv_io_fb_18C4DAEF, ecu_recv_io_fb_18C4DAEF.data, 0);
//    EcuInterfaceCanet::RegisterRecver(0x18C4DEEF, recv_odo_fb_18C4DEEF, ecu_recv_odo_fb_18C4DEEF.data, 0);
//    EcuInterfaceCanet::RegisterRecver(0x18C4E1EF, recv_bms_18C4E1EF, ecu_recv_bms_18C4E1EF.data, 1000);
//    EcuInterfaceCanet::RegisterRecver(0x18C4E2EF, recv_battery_18C4E2EF, ecu_recv_battery_18C4E2EF.data, 1000);
//    EcuInterfaceCanet::RegisterRecver(0x18C4DCEF, recv_Drive_fb_MCUEcoder_18C4DCEF, ecu_recv_Drive_fb_MCUEcoder_18C4DCEF.data, 0);
//    EcuInterfaceCanet::RegisterRecver(0x18C4EAEF, recv_Veh_fb_Diag_18C4EAEF, ecu_recv_Veh_fb_Diag_18C4EAEF.data, 0);
//
//    EcuInterfaceCanet::RegisterSender<ecu_send_control_18C4D2D0_type>(0x18C4D2D0, send_control_18C4D2D0, 10);
//    EcuInterfaceCanet::RegisterSender<ecu_send_io_18C4D7D0_type>(0x18C4D7D0, send_io_18C4D7D0, 50);
//
//    EcuInterfaceCanet::Start();

    boost::asio::io_service xx_io_context{};
    udp_communication::UDPCommunication xx_udp{};
    std::string local_host = "127.0.0.1";
    std::string local_port = "8050";
    std::string remote_host = "127.0.0.1";
    std::string remote_port{};
    auto xx_init_result = xx_udp.Init(xx_io_context, local_host, local_port, remote_host, remote_port, [&](const boost::system::error_code& ec, std::size_t recv_size) {
        spdlog::error("[{}]", fmt::join(xx_udp.recv_buffer, xx_udp.recv_buffer + recv_size, " "));
    });
    if (not xx_init_result) {
        spdlog::error("xx_udp_init failed");
        return 0;
    }
    xx_udp.Recv();
    xx_io_context.run();


//    EcuInterfaceCanet::Stop();
//    AutonomousLog::Shutdown();
    return 0;
}

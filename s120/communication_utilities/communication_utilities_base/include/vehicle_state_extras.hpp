#ifndef COMMUNICATION_UTILITIES_VEHICLE_STATE_EXTRAS_HPP
#define COMMUNICATION_UTILITIES_VEHICLE_STATE_EXTRAS_HPP

// VehicleState 里的 repeated double 数组当 list 用：index 0 保持原语义
// （见 default_prepare_vs_basic），扩展数据只允许在尾部追加，禁止复用已发布下标。
// 写入端 prepare_vs（haima_w10 main.cpp main(21) 起在文件内直接按本顺序写入）
// 与解析端（bridge/上位机）必须共用本索引表，改表后两端需同步重编译。

namespace autonomous_proto {
namespace vehicle_state_extras {

enum VIndex {
    v_wheel_front_left = 1, // km/h
    v_wheel_front_right = 2, // km/h
    v_wheel_rear_left = 3, // km/h
    v_wheel_rear_right = 4, // km/h
    v_wheel_front_left_valid = 5, // 0/1
    v_wheel_front_right_valid = 6, // 0/1
    v_wheel_rear_left_valid = 7, // 0/1
    v_wheel_rear_right_valid = 8, // 0/1
    v_gear_cmd = 9, // VehicleState_Gear_Mode: N=1 D=2 R=3, 命令值对比用
    v_gear_actual = 10, // VehicleState_Gear_Mode, 底盘反馈
    v_gear_shifting = 11, // 0/1
    v_remain_mileage = 12, // km
    v_total_odo_meter = 13, // km
};

enum ThrottleIndex {
    throttle_cmd = 1, // %, 命令值对比用
    throttle_torque_peak = 2, // Nm, 电机峰值扭矩
    throttle_torque_rated = 3, // Nm, 电机额定扭矩
};

enum BrakeIndex {
    brake_cmd = 1, // %, 命令值对比用
    brake_ehb_brk_presur = 2, // bar
    brake_park_engaged = 3, // 0/1
    brake_epb_work_mode = 4, // 原值 0..3
    brake_ehb_work_mode = 5, // 原值 0..3
    brake_tire_fl_temperature = 6, // C
    brake_tire_fr_temperature = 7, // C
    brake_tire_rl_temperature = 8, // C
    brake_tire_rr_temperature = 9, // C
    brake_tire_fl_pressure = 10, // kPa
    brake_tire_fr_pressure = 11, // kPa
    brake_tire_rl_pressure = 12, // kPa
    brake_tire_rr_pressure = 13, // kPa
};

enum AccIndex {
    acc_tcs_function_st = 1, // 原值 0..3
    acc_abs_function_st = 2, // 原值 0..3
    acc_acost_optic_work_mode = 3,
    acc_head_lamp = 4,
    acc_dbl_flash_lamp = 5,
    acc_turn_l_lamp = 6,
    acc_turn_r_lamp = 7,
    acc_back_lamp = 8,
    acc_run_lamp = 9,
    acc_brk_lamp = 10,
    acc_fog_lamp = 11,
    acc_width_lamp = 12,
    acc_high_beam_lamp = 13,
    acc_auto_lamp = 14,
    acc_exhbtn_mode = 15,
    acc_mcu_work_mode = 16, // 原值 0..3
    acc_eps_work_mode = 17, // 原值 0..3
    acc_veh_run_mode = 18, // 原值 0..3
    acc_fault_longitudinal = 19,
    acc_fault_steering = 20,
    acc_fault_park = 21,
    acc_charge_interlock = 22,
    acc_fault_severe = 23,
};

}
}

#endif //COMMUNICATION_UTILITIES_VEHICLE_STATE_EXTRAS_HPP

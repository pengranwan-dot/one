#ifndef COMMUNICATION_UTILITIES_GLOBAL_DATA_HPP
#define COMMUNICATION_UTILITIES_GLOBAL_DATA_HPP

#include <atomic>
#include <chrono>
#include <deque>
#include "autonomous_utilities.hpp"
#include "autonomous_proto.hpp"
#include "autonomous_log.hpp"
#include "game_of_thrones.hpp"

inline auto unreliable_acc = [](const double &cur_v) {
    static std::deque<std::pair<int64_t, double>> v_history;
    v_history.emplace_back(get_now_ns(), cur_v);
    for (auto &v : v_history) {
        if (duration_check(v.first, 1000)) {
            break;
        } else {
            v_history.pop_front();
        }
    }
    const auto duration_s = static_cast<double>(duration_ns(v_history.front().first, v_history.back().first)) * 1e-9;
    return duration_s > 0.75 ? (v_history.back().second - v_history.front().second) / duration_s : 0.;
};

namespace global {

inline class AtomicControl {
public:
    std::atomic_int mode{autonomous_proto::Control_Mode_Value_standby};
    std::atomic_int direction{autonomous_proto::Control_Direction_Value_neutral};
    std::atomic<double_t> k{};
    std::atomic<double_t> kv{};
    std::atomic<double_t> v{};
    std::atomic<double_t> acc{};
    std::atomic<double_t> throttle{};
    std::atomic<double_t> brake{};
} control{};

inline class AtomicFinal {
public:
    std::atomic_int gear{autonomous_proto::VehicleState_Gear_Mode_N};
    std::atomic<double_t> k{};
    std::atomic<double_t> kv{};
    std::atomic<double_t> v{};
    std::atomic<double_t> acc{};
    std::atomic<double_t> throttle{};
    std::atomic<double_t> brake{};
} final{};

inline class AtomicReport {
public:
    class Mode {
    public:
        std::atomic_int vehicle{autonomous_proto::VehicleState_Mode_Enum_unknown};
        std::atomic_int steer{autonomous_proto::VehicleState_Mode_Enum_unknown};
        std::atomic_int speed{autonomous_proto::VehicleState_Mode_Enum_unknown};
        std::atomic_int gear{autonomous_proto::VehicleState_Mode_Enum_unknown};
        std::atomic_int throttle{autonomous_proto::VehicleState_Mode_Enum_unknown};
        std::atomic_int brake{autonomous_proto::VehicleState_Mode_Enum_unknown};
        std::atomic_int park{autonomous_proto::VehicleState_Mode_Enum_unknown};
    } mode{};
    class Engine {
    public:
        std::atomic<double> rpm{};
        std::atomic<double> rpm_demand{};
        std::atomic<double> torque{};
        std::atomic<double> torque_demand{};
        std::atomic<double> load{};
    } engine{};
    class Battery {
    public:
        std::atomic<double> voltage{};
        std::atomic<double> current{};
        std::atomic<double> power{};
        std::atomic<double> temperature{};
        std::atomic<double> soc{};
        std::atomic<double> remain_capacity{};
    } battery{};
    class Driver {
    public:
        std::atomic<double> steer{};
        std::atomic<double> steer_torque{};
        std::atomic<double> steer_speed{};
        std::atomic<double> v{};
        std::atomic<double> acc{};
        std::atomic<double> throttle{};
        std::atomic<double> brake{};
        std::atomic_int gear_mode{};
        std::atomic_int gear_selection{};
        std::atomic<double> gear_selection_ratio{};
        std::atomic<double> throttle_pedal{};
        std::atomic<double> brake_pedal{};
    } driver{};

    std::atomic<double> k{};
    std::atomic<double> v{};
    std::atomic<double> acc{};
    std::atomic<double> throttle{};
    std::atomic<double> brake{};

    std::atomic_bool park{};

    std::atomic_int gear_mode{};
    std::atomic_int gear_selection{};
    std::atomic<double> gear_selection_ratio{};
    std::atomic_bool gear_shifting{};

    std::atomic<double> angle{};
    std::atomic<double> angle_velocity{};

    std::atomic<double> steer{};
    std::atomic<double> steer_speed{};
    std::atomic<double> steer_torque{};

    class WheelSpeed {
    public:
        std::atomic<double> front_left{};
        std::atomic<double> front_right{};
        std::atomic<double> rear_left{};
        std::atomic<double> rear_right{};
        std::atomic_bool front_valid{false};
        std::atomic_bool rear_valid{false};
    } wheel_speed{};

    class Tire {
    public:
        std::atomic<double> pressure{}; // kPa
        std::atomic<double> temperature{}; // C
    };
    class TireState {
    public:
        Tire front_left{};
        Tire front_right{};
        Tire rear_left{};
        Tire rear_right{};
    } tire_state{};

    class BodyStatus {
    public:
        std::atomic_int acost_optic_work_mode{};
        std::atomic_bool head_lamp{false};
        std::atomic_bool dbl_flash_lamp{false};
        std::atomic_bool turn_l_lamp{false};
        std::atomic_bool turn_r_lamp{false};
        std::atomic_bool back_lamp{false};
        std::atomic_bool run_lamp{false};
        std::atomic_bool brk_lamp{false};
        std::atomic_bool fog_lamp{false};
        std::atomic_bool width_lamp{false};
        std::atomic_bool high_beam_lamp{false};
        std::atomic_bool auto_lamp{false};
        std::atomic_bool exhbtn_mode{false};
    } body_status{};

    std::atomic<double> remain_mileage{};
    std::atomic<double> total_odo_meter{};
} report{};

inline class Marker {
public:
    class Enable {
    public:
        std::atomic_bool autonomous{false};
        std::atomic_bool steer{true};
        std::atomic_bool speed{true};
        std::atomic_bool gear{true};
        std::atomic_bool throttle{true};
        std::atomic_bool brake{true};
        std::atomic_bool park{true};
    } enable{};

    std::atomic_bool ecu_send{true};
    std::atomic_bool platform_internal_error{false};

    int64_t last_control_recv_ns{0};
    bool all_ecu_recv_normal{false};
    bool control_recv_normal{false};
} marker{};

inline class Switcher {
public:
    SteadySwitcher vehicle_state_pub{0};
    SteadySwitcher ecu_send_control{500};
} switcher{};

inline class Priority {
public:
    PriorityManager mode{200};
    PriorityManager direction{200};
    PriorityManager k{200};
    PriorityManager kv{200};
    PriorityManager v{200};
    PriorityManager acc{200};
    PriorityManager throttle{200};
    PriorityManager brake{200};

    auto last_update_pass_ns() {
        return std::min({mode.last_update_pass_ns,
                         direction.last_update_pass_ns,
                         k.last_update_pass_ns,
                         kv.last_update_pass_ns,
                         v.last_update_pass_ns,
                         acc.last_update_pass_ns,
                         throttle.last_update_pass_ns,
                         brake.last_update_pass_ns});
    }
} priority{};

inline GameOfThrones throne{GameOfThrones::DeviceType::autonomous, 1, 7};

}

#endif //COMMUNICATION_UTILITIES_GLOBAL_DATA_HPP

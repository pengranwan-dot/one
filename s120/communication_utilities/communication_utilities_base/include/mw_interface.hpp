#ifndef COMMUNICATION_UTILITIES_MW_INTERFACE_HPP
#define COMMUNICATION_UTILITIES_MW_INTERFACE_HPP

#include "mw_api.hpp"
#include "autonomous_proto.hpp"
#include "global_data.hpp"
#include "ecu_interface_canet.hpp"
#include "display.hpp"
#include "logic_check.hpp"

inline void default_prepare_vs_basic(autonomous_proto::VehicleState &vs) {
    const auto &r = global::report;

    vs.add_k(r.k);
    vs.add_v(r.v);
    vs.add_acc(r.acc);
    vs.add_throttle(r.throttle);
    vs.add_brake(r.brake);

    vs.mutable_park()->set_value(r.park);

    static autonomous_proto::VehicleState_Gear vs_gear{};
    vs_gear.Clear();
    vs_gear.set_mode(static_cast<autonomous_proto::VehicleState_Gear_Mode>(r.gear_mode.load()));
    vs_gear.mutable_selection()->set_value(r.gear_selection);
    vs_gear.mutable_selection_ratio()->set_value(r.gear_selection_ratio);
    vs_gear.mutable_shifting()->set_value(r.gear_shifting);
    vs.mutable_gear()->Add(std::move(vs_gear));

    vs.add_angle(r.angle);
    vs.add_angle_velocity(r.angle_velocity);
    vs.add_steer(r.steer);
    vs.add_steer_speed(r.steer_speed);
    vs.add_steer_torque(r.steer_torque);

    using VSMode = autonomous_proto::VehicleState_Mode_Enum;
    auto *mode = vs.mutable_mode();
    mode->set_vehicle(static_cast<VSMode>(r.mode.vehicle.load()));
    mode->set_steer(static_cast<VSMode>(r.mode.steer.load()));
    mode->set_speed(static_cast<VSMode>(r.mode.speed.load()));
    mode->set_gear(static_cast<VSMode>(r.mode.gear.load()));
    mode->set_throttle(static_cast<VSMode>(r.mode.throttle.load()));
    mode->set_brake(static_cast<VSMode>(r.mode.brake.load()));
    mode->set_park(static_cast<VSMode>(r.mode.park.load()));
}

inline void default_prepare_vs_engine(autonomous_proto::VehicleState &vs) {
    const auto &r = global::report;

    static autonomous_proto::VehicleState_Engine vs_engine{};
    vs_engine.Clear();
    vs_engine.mutable_rpm()->set_value(r.engine.rpm);
    vs_engine.mutable_rpm_demand()->set_value(r.engine.rpm_demand);
    vs_engine.mutable_torque()->set_value(r.engine.torque);
    vs_engine.mutable_torque_demand()->set_value(r.engine.torque_demand);
    vs_engine.mutable_load()->set_value(r.engine.load);
    vs.mutable_engine()->Add(std::move(vs_engine));
}

inline void default_prepare_vs_battery(autonomous_proto::VehicleState &vs) {
    const auto &r = global::report;

    static autonomous_proto::VehicleState_Battery vs_battery{};
    vs_battery.Clear();
    vs_battery.mutable_voltage()->set_value(r.battery.voltage);
    vs_battery.mutable_current()->set_value(r.battery.current);
    vs_battery.mutable_power()->set_value(r.battery.power);
    vs_battery.mutable_temperature()->set_value(r.battery.temperature);
    vs_battery.mutable_soc()->set_value(r.battery.soc);
    vs_battery.mutable_remain_capacity()->set_value(r.battery.remain_capacity);
    vs.mutable_battery()->Add(std::move(vs_battery));
}

inline void default_prepare_vs_driver(autonomous_proto::VehicleState &vs) {
    const auto &r = global::report;

    auto *driver = vs.mutable_driver_operation();
    driver->mutable_steer()->set_value(r.driver.steer);
    driver->mutable_steer_torque()->set_value(r.driver.steer_torque);
    driver->mutable_steer_speed()->set_value(r.driver.steer_speed);
    driver->mutable_v()->set_value(r.driver.v);
    driver->mutable_acc()->set_value(r.driver.acc);
    driver->mutable_throttle()->set_value(r.driver.throttle);
    driver->mutable_brake()->set_value(r.driver.brake);
    driver->mutable_gear()->set_mode(static_cast<autonomous_proto::VehicleState_Gear_Mode>(r.driver.gear_mode.load()));
    driver->mutable_gear()->mutable_selection()->set_value(r.driver.gear_selection);
    driver->mutable_gear()->mutable_selection_ratio()->set_value(r.driver.gear_selection_ratio);
    driver->mutable_throttle_pedal()->set_value(r.driver.throttle_pedal);
    driver->mutable_brake_pedal()->set_value(r.driver.brake_pedal);
}

inline void default_prepare_vs_info(autonomous_proto::VehicleState &vs, const int64_t &now_ns) {
    static int64_t count = 0;
    autonomous_proto::set_info(vs, ++count, now_ns,
                               autonomous_proto::MessageInfo_ModuleName_Value_communication_utilities,
                               autonomous_proto::MessageInfo_TopicName_Value_vehicle_state);
}

inline void default_prepare_vs(autonomous_proto::VehicleState &vs) {
    vs.Clear();
    default_prepare_vs_basic(vs);
    default_prepare_vs_engine(vs);
    default_prepare_vs_battery(vs);
    default_prepare_vs_driver(vs);
    default_prepare_vs_info(vs, get_now_ns());
}

template<typename AddonDisplayFuncT>
class DefaultDisplay {
public:
    static AddonDisplayFuncT addon_display;
    static void SetAddonDisplay(AddonDisplayFuncT &&in_addon_display) {
        addon_display = std::forward<AddonDisplayFuncT>(in_addon_display);
    }
    static void Run() {
        static Display dis{};
        [[maybe_unused]] static auto dis_init = dis.Init();
        CycleScreenClear::Clear();
        dis.Play();
        addon_display();
    }
};
template <typename AddonDisplayFuncT>
AddonDisplayFuncT DefaultDisplay<AddonDisplayFuncT>::addon_display = []() {};

class MWInterface {
public:
    static void ControlCallBack(const UInt8MultiArrayConstPtrT &msg) {
        static autonomous_proto::Control control_proto{};
        control_proto.Clear();
        if (not control_proto.ParseFromArray(msg->data.data(), msg->data.size())) {
            return;
        }

        const auto now_ns = get_now_ns();
        autonomous_proto::set_info(control_proto, now_ns);

        auto &p = global::priority;
        p.mode.Update(control_proto.priority().mode().value(), now_ns);
        p.direction.Update(control_proto.priority().direction().value(), now_ns);
        p.k.Update(control_proto.priority().k().value(), now_ns);
        p.kv.Update(control_proto.priority().kv().value(), now_ns);
        p.v.Update(control_proto.priority().v().value(), now_ns);
        p.acc.Update(control_proto.priority().acc().value(), now_ns);
        p.throttle.Update(control_proto.priority().throttle().value(), now_ns);
        p.brake.Update(control_proto.priority().brake().value(), now_ns);

        if (p.mode.pass) {
            global::control.mode = control_proto.mode();
        }
        if (p.direction.pass and not control_proto.direction().empty()) {
            global::control.direction = control_proto.direction(0);
        }
        if (p.k.pass and not control_proto.k().empty()) {
            global::control.k = control_proto.k(0);
        }
        if (p.kv.pass and not control_proto.kv().empty()) {
            global::control.kv = control_proto.kv(0);
        }
        if (p.v.pass and not control_proto.v().empty()) {
            global::control.v = std::min(control_proto.v(0), Config::max_v);
        }
        if (p.acc.pass and not control_proto.acc().empty()) {
            global::control.acc = control_proto.acc(0);
        }

        do {
            if (p.brake.pass and not control_proto.brake().empty()) {
                const auto brake = std::clamp(control_proto.brake(0), 0., Config::max_brake);
                global::control.brake = brake;
                if (brake > 0) {
                    global::control.throttle = 0;
                    break;
                }
            }
            if (p.throttle.pass and not control_proto.throttle().empty()) {
                if (global::control.brake > 0) {
                    global::control.throttle = 0;
                    break;
                }
                global::control.throttle = std::clamp(control_proto.throttle(0), 0., Config::max_throttle);
            }
        } while (false);

        global::marker.last_control_recv_ns = p.last_update_pass_ns();
    }

    static void Start(void(*prepare_vs_func)(autonomous_proto::VehicleState &vs) = default_prepare_vs,
                      void (*logic_check_func)() = communication_default_logic_check) {
        mw_init("communication_utilities", autonomous_config.domain_id);
        mw_master_check
        auto nh = mw_nh("communication_utilities");
        auto c_sub = mw_subscribe(UInt8MultiArrayT, autonomous_config.control_topic_name, ControlCallBack);
        auto vs_pub = mw_advertise(UInt8MultiArrayT, autonomous_config.vehicle_state_topic_name);
        auto vs_pub_timer = mw_create_timer(0.01, [&]() {
            static autonomous_proto::VehicleState vs{};
            static UInt8MultiArrayT vs_msg{};
            const auto now_ns = get_now_ns();
            if (not global::switcher.vehicle_state_pub.on(now_ns)) {
                return;
            }
            prepare_vs_func(vs);
            vs_msg.data.clear();
            vs_msg.data.resize(vs.ByteSizeLong());
            vs.SerializeToArray(vs_msg.data.data(), vs_msg.data.size());
            vs_pub->publish(vs_msg);
        });
        auto logic_check_timer = mw_create_timer(0.015, logic_check_func);
        auto display_timer = mw_create_timer(0.01, DefaultDisplay<void(*)()>::Run);
        mw_spin;
        mw_shutdown;
    }
};

#endif //COMMUNICATION_UTILITIES_MW_INTERFACE_HPP

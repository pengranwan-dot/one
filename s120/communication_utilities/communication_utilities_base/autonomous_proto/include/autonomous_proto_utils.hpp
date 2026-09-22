#ifndef AUTONOMOUS_PROTO_UTILS_HPP
#define AUTONOMOUS_PROTO_UTILS_HPP

#include "autonomous_proto_pb.hpp"

namespace autonomous_proto {

inline auto control_direction_to_state_gear(int direction) {
    switch (direction) {
        case autonomous_proto::Control_Direction_Value_forward:
            return VehicleState_Gear_Mode_D;
        case autonomous_proto::Control_Direction_Value_backward:
            return VehicleState_Gear_Mode_R;
        case autonomous_proto::Control_Direction_Value_neutral:
            return VehicleState_Gear_Mode_N;
        default:
            return VehicleState_Gear_Mode_unknown;
    }
}

template <typename Target, typename... Source>
inline auto add_source(Target &target, const Source &...sources) {
    ((*target.mutable_header()->mutable_sources()->Add() = sources.header().info()), ...);
}

template <typename Target>
inline auto set_info(Target &target,
                     const int64_t &count,
                     const int64_t &timestamp,
                     const autonomous_proto::MessageInfo_ModuleName_Value module_name = autonomous_proto::MessageInfo_ModuleName_Value::MessageInfo_ModuleName_Value_undefined,
                     const autonomous_proto::MessageInfo_TopicName_Value topic_name = autonomous_proto::MessageInfo_TopicName_Value::MessageInfo_TopicName_Value_undefined) {
    target.mutable_header()->mutable_info()->set_module_name(module_name);
    target.mutable_header()->mutable_info()->set_topic_name(topic_name);
    target.mutable_header()->mutable_info()->mutable_count()->set_value(count);
    target.mutable_header()->mutable_info()->mutable_timestamp()->set_value(timestamp);
}

template <typename Target>
inline auto set_info(Target &target, const int64_t &arrive_time) {
    target.mutable_header()->mutable_info()->mutable_arrive_time()->set_value(arrive_time);
}

template <typename Target>
inline auto transfer_ns(const Target &target) {
    return target.header().info().arrive_time().value() - target.header().info().timestamp().value();
}

}

#endif //AUTONOMOUS_PROTO_UTILS_HPP

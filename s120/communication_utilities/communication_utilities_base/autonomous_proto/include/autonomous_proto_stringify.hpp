#ifndef AUTONOMOUS_PROTO_STRINGIFY_HPP
#define AUTONOMOUS_PROTO_STRINGIFY_HPP

#include "autonomous_proto_pb.hpp"

namespace autonomous_proto {

#define STRINGFY(x) \
    case x: \
        return #x

inline std::string vehicle_state_gear_string(const VehicleState_Gear_Mode &gear_mode) {
    switch (gear_mode) {
        STRINGFY(VehicleState_Gear_Mode_unknown);
        STRINGFY(VehicleState_Gear_Mode_N);
        STRINGFY(VehicleState_Gear_Mode_D);
        STRINGFY(VehicleState_Gear_Mode_R);
        STRINGFY(VehicleState_Gear_Mode_P);
        STRINGFY(VehicleState_Gear_Mode_spin);
        STRINGFY(VehicleState_Gear_Mode_r_spin);
        STRINGFY(VehicleState_Gear_Mode_halt);
        STRINGFY(VehicleState_Gear_Mode_undefined);
        STRINGFY(VehicleState_Gear_Mode_VehicleState_Gear_Mode_INT_MIN_SENTINEL_DO_NOT_USE_);
        STRINGFY(VehicleState_Gear_Mode_VehicleState_Gear_Mode_INT_MAX_SENTINEL_DO_NOT_USE_);
    }
    return "";
}

inline std::string control_direction_string(const Control_Direction_Value &direction) {
    switch (direction) {
        STRINGFY(Control_Direction_Value_unknown);
        STRINGFY(Control_Direction_Value_forward);
        STRINGFY(Control_Direction_Value_backward);
        STRINGFY(Control_Direction_Value_neutral);
        STRINGFY(Control_Direction_Value_Control_Direction_Value_INT_MIN_SENTINEL_DO_NOT_USE_);
        STRINGFY(Control_Direction_Value_Control_Direction_Value_INT_MAX_SENTINEL_DO_NOT_USE_);
    }
    return "";
}

inline std::string control_mode_string(const Control_Mode_Value &mode) {
    switch (mode) {
        STRINGFY(Control_Mode_Value_unknown);
        STRINGFY(Control_Mode_Value_autonomous);
        STRINGFY(Control_Mode_Value_standby);
        STRINGFY(Control_Mode_Value_Control_Mode_Value_INT_MIN_SENTINEL_DO_NOT_USE_);
        STRINGFY(Control_Mode_Value_Control_Mode_Value_INT_MAX_SENTINEL_DO_NOT_USE_);
    }
    return "";
}

inline std::string vehicle_state_mode_string(const VehicleState_Mode_Enum &mode) {
    switch (mode) {
        STRINGFY(VehicleState_Mode_Enum_unknown);
        STRINGFY(VehicleState_Mode_Enum_autonomous);
        STRINGFY(VehicleState_Mode_Enum_manual_driving);
        STRINGFY(VehicleState_Mode_Enum_remote_controller);
        STRINGFY(VehicleState_Mode_Enum_undefined);
        STRINGFY(VehicleState_Mode_Enum_VehicleState_Mode_Enum_INT_MIN_SENTINEL_DO_NOT_USE_);
        STRINGFY(VehicleState_Mode_Enum_VehicleState_Mode_Enum_INT_MAX_SENTINEL_DO_NOT_USE_);
    }
    return "";
}

#undef STRINGFY

}

#endif //AUTONOMOUS_PROTO_STRINGIFY_HPP

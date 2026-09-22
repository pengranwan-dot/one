#pragma once

#include "long_dynamics.h"

#include <cmath>
#include <vector>

#include "autonomous_log.hpp"
#include "autonomous_utilities.hpp"

double calculateMotorTorqueSimple(
    double ref_acc, 
    double m=mass_default,
    double ratio=7.3125, 
    double efficiency=0.88, 
    double wheel_radius=0.5206
) {
    double Fd = m * ref_acc;
    return Fd * wheel_radius / ratio / efficiency;
}

double calculateMotorTorque(
    double ref_acc,
    double pitch,
    double vel_x,
    double m=mass_default,
    double ratio=7.3125, 
    double efficiency=0.88, 
    double wheel_radius=0.5206
) {
    // Get Fd from longitudinal dynamics - TODO: double check, and consider adaptive mass
    double Ff = Ff_func(pitch, vel_x, m); // slope is pitch, from navigation
    double Fi = Fi_func(pitch, m);
    double Fw = Fw_func(vel_x);
    double Fa = Fa_func(ref_acc, m);
    double Fd = Ff + Fi + Fw + Fa;

    return Fd * wheel_radius / ratio / efficiency;
}

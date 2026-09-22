#pragma once

#include "long_dynamics.h"

#include <cmath>
#include <vector>

#include "autonomous_log.hpp"
#include "autonomous_utilities.hpp"

// 15% brake = 127.5 kPa, -4.0 m/s^2, brake_acc_ratio = 0.0296
// 25% brake = 212.5 kPa, -6.285 m/s^2, brake_acc_ratio = 0.0314
// use brake_acc_ratio = 0.03 - 5000 kg

const double brake_pressure_max = 850.0; // unit: kPa
const double brake_acc_ratio = 0.03;  // dec_acc / brake_pressure
const double brake_cmd_ratio = 8.5; // cmd 1% = 8.5 kPa

double calculateBrakeSimple(double ref_dec, double m=mass_default) {
    // brake_dec = brake_acc_ratio * pressure, where brake_dec = Fb / m, instead of Fa / m
    double actual_brake_acc_ratio = brake_acc_ratio * 5000 / m;
    double desired_pressure = ref_dec / actual_brake_acc_ratio;
    if (desired_pressure > brake_pressure_max) desired_pressure = brake_pressure_max;
    return desired_pressure / brake_cmd_ratio; // braking pedal cmd
}

double calculateBrake(
    double ref_dec,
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
    double Fa = Fa_func(-ref_dec, m);
    double Fb = - Ff - Fi - Fw - Fa;
    double actual_brake_acc_ratio = brake_acc_ratio * 5000 / m;
    double desired_pressure = Fb / m / actual_brake_acc_ratio;
    if (desired_pressure > brake_pressure_max) desired_pressure = brake_pressure_max;
    return desired_pressure / brake_cmd_ratio; // braking pedal cmd
}

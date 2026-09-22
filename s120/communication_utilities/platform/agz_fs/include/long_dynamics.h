#pragma once

#include <cmath>
#include <vector>

#include "autonomous_log.hpp"
#include "autonomous_utilities.hpp"

const double mass_default = 5000;
const double g = 9.8015;

double Fd_func(double motor_torque, double ratio=7.3125, double efficiency=0.88, double wheel_radius=0.5206) {
    // default ratio = 1.5 * 4.875
    // default efficiency = 0.98 * 0.95 * 0.95
    return motor_torque * ratio * efficiency / wheel_radius;
}

double Fw_func(double u, double rho=1.2258, double Cd=0.54, double A=7.764) {
    // TODO: calculate A = vehicle width (known) x height (unknown)
    // unit of u (vel_x): m/s
    // can also use: Cd * A * pow(u * 3.6, 2) / 21.5;
    return (1./2) * Cd * A * rho * pow(u, 2);
}

double Fi_func(double slope, double m=mass_default, double g=g) {
    // unit of m: kg
    return m * g * sin(-slope); // positive value for pitch goes down
}

double Fa_func(double a, double m=mass_default, double ratio_a=1.2) {
    return ratio_a * m * a;
}

double Ff_func(double slope, double u, double m=mass_default, std::vector<double> f_params={0.0076, 0.000056}, double g=g) {
    
    // set to 0 for really low speed
    if (u < 0.5) return 0.;

    double f0 = f_params[0]; // default f_params comes from book
    double f1 = f1 = f_params[1];
    double f = f0 + f1 * u;
    return f * m * g * cos(slope);
}

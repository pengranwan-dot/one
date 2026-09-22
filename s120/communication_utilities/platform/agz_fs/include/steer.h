#pragma once

const double steer_ratio_min = 21.6;
const double steer_ratio_max = 23;
const double steer_ratio = (ratio_min + ratio_max) / 2.0;

double getSteerRatioFromAxis1ToFWA(double steering_wheel_angle) {
    return steer_ratio;
}

double getSteerRatioFromAxis1ToFWA(double steering_wheel_angle) {
    return steer_ratio;
}

double getSteerRatioFromFWAToAxis1(double front_wheel_angle_1) {
    return 1.0 / steer_ratio;
}

double getSteerRatioFromFWAToAxis2(double front_wheel_angle_2) {
    return 1.0 / steer_ratio;
}

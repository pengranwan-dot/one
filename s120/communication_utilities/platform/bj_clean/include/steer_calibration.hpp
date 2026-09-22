#ifndef COMMUNICATION_UTILITIES_BJ_CLEAN_STEER_CALIBRATION_HPP
#define COMMUNICATION_UTILITIES_BJ_CLEAN_STEER_CALIBRATION_HPP

#include <algorithm>

namespace steer_calibration {

// 方向盘转角 s [rad]（底盘：左负右正）↔ 曲率 k [1/m]（控制：左正）
// 一次拟合：k = slope * s + bias；k→s 为其解析逆
// 系数取自原三次标定的一次项，零曲率点 s0 = -bias/slope ≈ -0.134 rad ≈ -7.70°
inline constexpr double slope = -0.01112104;
inline constexpr double bias = -0.00152705;

// DBC 物理量程 ±900°
inline constexpr double steer_rad_max = 900.0 * 3.14159265358979323846 / 180.0;

inline double steer_to_k(const double steer_rad) {
    return slope * steer_rad + bias;
}

inline double k_to_steer(const double k) {
    const double steer = (k - bias) / slope;
    return std::clamp(steer, -steer_rad_max, steer_rad_max);
}

}  // namespace steer_calibration

#endif  // COMMUNICATION_UTILITIES_BJ_CLEAN_STEER_CALIBRATION_HPP

#ifndef AUTONOMOUS_UTILITIES_UTILS_HPP
#define AUTONOMOUS_UTILITIES_UTILS_HPP

#include <cfloat>
#include <cmath>
#include <chrono>
#include <deque>
#include <tuple>
#include <numeric>
#include <atomic>
#include <algorithm>

inline constexpr int64_t ns_per_ms = 1'000'000;

inline auto get_now_ns = []() -> int64_t {
    return std::chrono::high_resolution_clock::now().time_since_epoch().count();
};

inline auto duration_ns = [](const int64_t &start_ns, const int64_t &end_ns = get_now_ns()) -> int64_t {
    return end_ns - start_ns;
};

inline auto duration_check = [](const int64_t &last_ns,
                                const int64_t &max_duration_ms,
                                const int64_t &now_ns = get_now_ns()) -> bool {
    return max_duration_ms <= 0 or now_ns - last_ns < max_duration_ms * ns_per_ms;
};

template <typename T>
inline T math_degrees(const T &rad) {
    constexpr double deg_per_rad = 180. / M_PI;
    return rad * deg_per_rad;
}

template <typename T>
inline T math_radians(const T &deg) {
    constexpr double rad_per_deg = M_PI / 180.;
    return deg * rad_per_deg;
}

inline void yaw_normalize(double &yaw) {
    while (yaw > M_PI) { yaw -= 2. * M_PI; }
    while (yaw < -M_PI) { yaw += 2. * M_PI; }
}

[[nodiscard]] inline auto rotate(double theta, double x, double y) {
    const auto Cos = cos(theta);
    const auto Sin = sin(theta);
    return std::make_pair(x * Cos - y * Sin, x * Sin + y * Cos);
}

[[nodiscard]] inline auto transform_forward(double transform_x, double transform_y, double transform_yaw,
                                            double x, double y, double yaw) {
    const auto dx = x - transform_x;
    const auto dy = y - transform_y;
    auto [child_x, child_y] = rotate(-transform_yaw, dx, dy);
    auto child_yaw = yaw - transform_yaw;
    yaw_normalize(child_yaw);
    return std::make_tuple(child_x, child_y, child_yaw);
}

[[nodiscard]] inline auto transform_inverse(double transform_x, double transform_y, double transform_yaw,
                                            double child_x, double child_y, double child_yaw) {
    auto [x, y] = rotate(transform_yaw, child_x, child_y);
    x += transform_x;
    y += transform_y;
    auto yaw = child_yaw + transform_yaw;
    yaw_normalize(yaw);
    return std::make_tuple(x, y, yaw);
}

#endif //AUTONOMOUS_UTILITIES_UTILS_HPP

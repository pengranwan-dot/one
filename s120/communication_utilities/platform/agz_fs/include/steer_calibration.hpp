#ifndef COMMUNICATION_UTILITIES_STEER_CALIBRATION_HPP
#define COMMUNICATION_UTILITIES_STEER_CALIBRATION_HPP

namespace steer_calibration {

inline double steer_offset_degree = 5;

inline auto assist_calculate(const double x1, const double x2, const double y1, const double y2,
                             const double x) {
    const auto ratio = (x - x1) / (x2 - x1);
    return ratio * (y2 - y1) + y1;
}

// as steer_degree is 820, the k is 0.08234
// as steer_degree is -820, the k is 0.0952
inline auto k_from_steer_degree(const double steer_degree) {
    if (steer_degree >= steer_offset_degree) {
        if (steer_degree <= 100) {
            return assist_calculate(steer_offset_degree, 100., 0., 0.009, steer_degree);
        }
        if (steer_degree <= 300) {
            return assist_calculate(100., 300., 0.009, 0.02991, steer_degree);
        }
        if (steer_degree <= 500) {
            return assist_calculate(300., 500., 0.02991, 0.0503, steer_degree);
        }
        if (steer_degree <= 750) {
            return assist_calculate(500., 750., 0.0503, 0.0783, steer_degree);
        }
        if (steer_degree <= 840) {
            return assist_calculate(750., 840., 0.0783, 0.0835, steer_degree);
        }
    } else {
        if (steer_degree >= -100) {
            return assist_calculate(steer_offset_degree, -100., 0., -0.00982, steer_degree);
        }
        if (steer_degree >= -300) {
            return assist_calculate(-100., -300., -0.00982, -0.03218, steer_degree);
        }
        if (steer_degree >= -500) {
            return assist_calculate(-300., -500., -0.03218, -0.05646, steer_degree);
        }
        if (steer_degree >= -750) {
            return assist_calculate(-500., -750., -0.05646, -0.0898, steer_degree);
        }
        if (steer_degree >= -860) {
            return assist_calculate(-750., -860., -0.0898, -0.09829, steer_degree);
        }
    }
    return 0.;
}

inline auto steer_degree_from_k(const double k) {
    if (k >= 0.) {
        if (k <= 0.009) {
            return assist_calculate(0., 0.009, steer_offset_degree, 100., k);
        }
        if (k <= 0.02991) {
            return assist_calculate(0.009, 0.02991, 100., 300., k);
        }
        if (k <= 0.0503) {
            return assist_calculate(0.02991, 0.0503, 300., 500., k);
        }
        if (k <= 0.0783) {
            return assist_calculate(0.0503, 0.0783, 500., 750., k);
        }
        if (k <= 0.0835) {
            return assist_calculate(0.0783, 0.0835, 750., 840., k);
        }
    } else {
        if (k >= -0.00982) {
            return assist_calculate(0., -0.00982, steer_offset_degree, -100., k);
        }
        if (k >= -0.03218) {
            return assist_calculate(-0.00982, -0.03218, -100., -300., k);
        }
        if (k >= -0.05646) {
            return assist_calculate(-0.03218, -0.05646, -300., -500., k);
        }
        if (k >= -0.0898) {
            return assist_calculate(-0.05646, -0.0898, -500., -750., k);
        }
        if (k >= -0.09829) {
            return assist_calculate(-0.0898, -0.09829, -750., -860., k);
        }
    }
    return 0.;
}

}  // namespace steer_calibration

#endif  // COMMUNICATION_UTILITIES_STEER_CALIBRATION_HPP

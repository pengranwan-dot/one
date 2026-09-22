#ifndef COMMUNICATION_UTILITIES_STOPPER_HPP
#define COMMUNICATION_UTILITIES_STOPPER_HPP

#include <cmath>
#include <vector>

class BrakeStopper {
public:
    class Param {
    public:
        double max{};
        double speed{};
        double reset_time{};
    } param{};
    std::vector<std::pair<int64_t, double>> last{};
    BrakeStopper(double max, double speed, double reset_time) {
        param.max = max;
        param.speed = speed;
        param.reset_time = reset_time;
    }
    auto Get(int64_t now_ns, bool need_stop = true) {
        double value{};
        if (not need_stop) {
            value = 0.;
            last.clear();
            return value;
        }
        if (last.empty()) {
            value = 0.;
            last.emplace_back(now_ns, value);
            return value;
        }
        const double duration = double(now_ns - last.back().first) * 1e-9;
        if (duration < 0 or duration > param.reset_time) {
            value = 0.;
            last.emplace_back(now_ns, value);
            return value;
        }
        value = std::min(param.max, last.back().second + param.speed * duration);
        last.clear();
        last.emplace_back(now_ns, value);
        return value;
    }
};

#endif //COMMUNICATION_UTILITIES_STOPPER_HPP

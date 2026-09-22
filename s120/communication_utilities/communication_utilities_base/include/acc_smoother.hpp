#ifndef COMMUNICATION_UTILITIES_ACC_SMOOTHER_HPP
#define COMMUNICATION_UTILITIES_ACC_SMOOTHER_HPP

#include <deque>
#include <cmath>
#include "autonomous_utilities.hpp"

class AccSmoother {
public:
    class Param {
    public:
        double horizon{0.5};
        double start_weight{0.5};
        double end_weight{1.};
    } param{};
    std::deque<std::pair<int64_t, double>> history{};
    auto Get(int64_t now_ns, double in_a) {
        static auto horizon_ms = static_cast<int64_t>(param.horizon * 1000.);
        while (not history.empty() and
               not duration_check(history.front().first, horizon_ms, now_ns)) {
            history.pop_front();
        }
        history.emplace_back(now_ns, in_a);
        if (history.size() < 2) {
            return in_a;
        }
        const auto size_1 = history.size() - 1;
        double total_weight{0};
        double total_a{0};
        for (int i = 0; i < history.size(); ++i) {
            const auto weight = (param.start_weight * static_cast<double>(size_1 - i) + param.end_weight * i) / static_cast<double>(size_1);
            total_weight += weight;
            total_a += history[i].second * weight;
        }
        return total_a / total_weight;
    }
};

#endif //COMMUNICATION_UTILITIES_ACC_SMOOTHER_HPP

#ifndef AUTONOMOUS_UTILITIES_BASIC_STATISTICS_HPP
#define AUTONOMOUS_UTILITIES_BASIC_STATISTICS_HPP

#include "utils.hpp"

class BasicStatistics {
public:
    //// Thread unsafe

    class Param {
    public:
        int64_t size_max{1000};
        int64_t keep_ms_max{1000};
        bool mean{false};
        bool var{false};
        bool min{false};
        bool max{false};

        Param() = default;
        explicit Param(int64_t size_max, int64_t keep_ms_max, bool mean, bool var, bool min, bool max)
                : size_max(size_max), keep_ms_max(keep_ms_max), mean(mean), var(var), min(min), max(max) {}
    } param{};

    std::deque<std::pair<int64_t, double>> data{};
    double value{}, mean{}, var{}, min{}, max{};

    auto Init(const Param &in_param = Param(1000, 1000, true, true, true, true)) {
        param = in_param;
    }

    auto Reset() {
        data.clear();
        value = 0;
        mean = 0;
        var = 0;
        min = 0;
        max = 0;
    }

    auto Update(const int64_t &now_ns) {
        while (data.size() > param.size_max) {
            data.pop_front();
        }
        while (not data.empty() and not duration_check(data.front().first, param.keep_ms_max, now_ns)) {
            data.pop_front();
        }
        if (data.empty()) {
            Reset();
            return;
        }

        if (param.mean or param.var) {
            mean = std::accumulate(data.begin(), data.end(), 0., [](double sum, const auto &p) {
                return sum + p.second;
            }) / static_cast<double>(data.size());
        }
        if (param.var) {
            var = std::accumulate(data.begin(), data.end(), 0., [this](double sum, const auto &p) {
                return sum + (p.second - mean) * (p.second - mean);
            }) / static_cast<double>(data.size());
        }
        if (param.min) {
            min = std::min_element(data.begin(), data.end(), [](const auto &p1, const auto &p2) {
                return p1.second < p2.second;
            })->second;
        }
        if (param.max) {
            max = std::max_element(data.begin(), data.end(), [](const auto &p1, const auto &p2) {
                return p1.second < p2.second;
            })->second;
        }
    }

    auto Add(const double &in_value, const int64_t &now_ns, bool update = true) {
        value = in_value;
        data.emplace_back(now_ns, value);
        if (update) {
            Update(now_ns);
        }
    }
};

#endif //AUTONOMOUS_UTILITIES_BASIC_STATISTICS_HPP

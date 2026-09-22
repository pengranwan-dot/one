#ifndef AUTONOMOUS_UTILITIES_TRAIL_HPP
#define AUTONOMOUS_UTILITIES_TRAIL_HPP

#include "basic_statistics.hpp"

class Trail {
public:
    class Param {
    public:
        double yaw_scale_factor{1};
        double s_scale_factor{1};
        double track_width{1};
    } param{};
    class States {
    public:
        BasicStatistics k{.param = BasicStatistics::Param(1000, 300, true, false, false, false)};
        BasicStatistics v{.param = BasicStatistics::Param(1000, 300, true, false, false, false)};
        BasicStatistics vl{.param = BasicStatistics::Param(1000, 300, true, false, false, false)};
        BasicStatistics vr{.param = BasicStatistics::Param(1000, 300, true, false, false, false)};
        void Add(const int64_t &stamp_ns, const double &in_k, const double &in_v, const double &in_vl, const double &in_vr) {
            k.Add(in_k, stamp_ns, false);
            v.Add(in_v, stamp_ns, false);
            vl.Add(in_vl, stamp_ns, false);
            vr.Add(in_vr, stamp_ns, false);
        }
        void Update(const int64_t &stamp_ns) {
            k.Update(stamp_ns);
            v.Update(stamp_ns);
            vl.Update(stamp_ns);
            vr.Update(stamp_ns);
        }
        void Reset() {
            k.Reset();
            v.Reset();
            vl.Reset();
            vr.Reset();
        }
    } states{};
    class Infer {
    public:
        int64_t stamp_ns{0};
        double x{0}, y{0}, yaw{0};
        double s{0};
    } diff{}, ackermann{};

    [[nodiscard]] auto GetDelta(const double &dt, const double &in_k, const double &in_v) const {
        Infer delta{};
        delta.s = in_v * dt * param.s_scale_factor;
        delta.yaw = delta.s * in_k * param.yaw_scale_factor;
        if (fabs(in_k) < 1e-9) {
            delta.x = delta.s;
            delta.y = 0;
            return delta;
        }
        const auto R = 1. / in_k;
        delta.x = R * sin(delta.yaw);
        delta.y = R - R * cos(delta.yaw);
        return delta;
    }

    static auto Step(const Infer &delta, Infer &infer) {
        std::tie(infer.x, infer.y, infer.yaw) = transform_inverse(infer.x, infer.y, infer.yaw, delta.x, delta.y, delta.yaw);
        infer.s += delta.s;
    }

    [[nodiscard]] auto Diff2Ackermann(const double &vl, const double &vr) const {
        return std::make_pair((vl + vr) * 0.5, fabs(vl + vr) < 0.001? 0. : 2. / param.track_width * (vr - vl) / (vr + vl));
    }

    static auto Dt(Infer &infer, const int64_t &stamp_ns) {
        if (infer.stamp_ns <= 0) {
            infer.stamp_ns = stamp_ns;
            return 0.;
        }
        const auto dt_ns = stamp_ns - infer.stamp_ns;
        if (dt_ns < 0) {
            return 0.;
        }
        return static_cast<double>(dt_ns) * 1e-9;
    }

    void Update(const int64_t &stamp_ns) {
        states.Update(stamp_ns);

        const auto ackermann_dt = Dt(ackermann, stamp_ns);
        Step(GetDelta(ackermann_dt, states.k.mean, states.v.mean), ackermann);
        ackermann.stamp_ns = stamp_ns;

        const auto diff_dt = Dt(diff, stamp_ns);
        auto [diff_v, diff_k] = Diff2Ackermann(states.vl.mean, states.vr.mean);
        Step(GetDelta(diff_dt, diff_k, diff_v), diff);
        diff.stamp_ns = stamp_ns;
    }

    void Update(const int64_t &stamp_ns, const double &in_k, const double &in_v, const double &in_vl, const double &in_vr) {
        states.Add(stamp_ns, in_k, in_v, in_vl, in_vr);
        Update(stamp_ns);
    }
};

#endif //AUTONOMOUS_UTILITIES_TRAIL_HPP

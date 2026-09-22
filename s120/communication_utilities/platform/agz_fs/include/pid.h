#pragma once

#include <algorithm>
#include "autonomous_utilities.hpp"

class PID {
public:
    double kp{0}, ki{0}, kd{0};
    double min{0}, max{0};
    double integral{0};
    double last_error{0};
    int64_t last_ns{0};
    double u_kp{0}, u_ki{0}, u_kd{0};

    PID(double kp, double ki, double kd, double min, double max) : kp(kp), ki(ki), kd(kd), min(min), max(max) {}

    double calculate(double error, int64_t now_ns = get_now_ns()) {
        if (not duration_check(last_ns, 300, now_ns)) {
            integral = 0;
            last_error = error;
            last_ns = now_ns;
            return 0;
        }
        int64_t dt_ns = duration_ns(last_ns, now_ns);
        if (dt_ns < 1) {
            return 0;
        }
        double dt = (double)dt_ns * 1e-9;
        integral += error * dt;
        double derivative = (error - last_error) / dt;
        last_error = error;
        last_ns = now_ns;
        u_kp = kp * error;
        u_ki = ki * integral;
        u_kd = kd * derivative;
        return std::clamp(u_kp + u_ki + u_kd, min, max);
    }

    void reset() {
        integral = 0;
        last_error = 0;
        last_ns = 0;
    }
};

class CPID {
public:
    double kp{0}, ki{0}, kd{0};
    double min{0}, max{0};
    double error0{0}, error1{0}, error2{0};
    double ctrl_last{0};
    int64_t last_ns{0};

    CPID() = delete;

    CPID(double kp, double ki, double kd, double min, double max): kp(kp), ki(ki), kd(kd), min(min), max(max) {}

    double calculate(double error, int64_t now_ns = get_now_ns()) {
        if (not duration_check(last_ns, 300, now_ns)) {
            error2 = error1;
            error1 = error0;
            error0 = error;
            last_ns = now_ns;
            return 0;
        }
        int64_t dt_ns = duration_ns(last_ns, now_ns);
        if (dt_ns < 1) {
            return 0;
        }
        // double dt = (double)dt_ns * 1e-9;
        // integral += error * dt;
        // double derivative = (error - last_error) / dt;
        // last_error = error;
        // return std::clamp(kp * error + ki * integral + kd * derivative, min, max);
        
        double u_p = kp * (error0 - error1);
        double u_i = ki * error0;
        double u_d = kd * (error0 - 2 * error1 + error2);
        double delta_U = u_p + u_i + u_d;
        double U = delta_U + ctrl_last;

        error2 = error1;
        error1 = error0;
        ctrl_last = U;
        return std::clamp(U, min, max);
    }

    void reset() {
        error0 = 0;
        error1 = 0;
        error2 = 0;
        last_ns = 0;
    }
};

#ifndef AUTONOMOUS_UTILITIES_STEADY_SWITCHER_HPP
#define AUTONOMOUS_UTILITIES_STEADY_SWITCHER_HPP

#include "utils.hpp"

class SteadySwitcher {
public:
    enum class Type {
        off = 0,
        wait = 1,
        on = 2,
    };

    std::atomic<Type> type{Type::off};
    std::atomic_bool state{false};
    int64_t last_true_ns{0};
    int64_t last_false_ns{0};
    int64_t steady_ms{0};
    int64_t steady_ns{0};

    static auto TypeString(const Type &t) {
        switch (t) {
            case Type::off:
                return "off";
            case Type::wait:
                return "wait";
            case Type::on:
                return "on";
        }
        return "";
    }

    explicit SteadySwitcher(const int64_t &in_steady_ms) : steady_ms(in_steady_ms), steady_ns(in_steady_ms * ns_per_ms) {}

    void reset(const int &in_steady_ms) {
        steady_ms = in_steady_ms;
        steady_ns = in_steady_ms * ns_per_ms;
    }

    void set_state(const bool &flag, const int64_t &now_ns) {
        state = flag;
        state ? last_true_ns = now_ns : last_false_ns = now_ns;
    }

    void update(const int64_t &now_ns) {
        if (not state or last_true_ns < last_false_ns) {
            type = Type::off;
            return;
        }
        if (now_ns - last_false_ns < steady_ns) {
            type = Type::wait;
            return;
        }
        type = Type::on;
    }

    [[nodiscard]] bool on(const int64_t &now_ns) {
        update(now_ns);
        return type == Type::on;
    }

    [[nodiscard]] bool off(const int64_t &now_ns) {
        update(now_ns);
        return type == Type::off;
    }

    [[nodiscard]] bool off(const int64_t &now_ns, int64_t &off_ms) {
        update(now_ns);
        if (type == Type::off) {
            off_ms = duration_ns(last_true_ns, now_ns) / ns_per_ms;
            return true;
        } else {
            off_ms = 0;
            return false;
        }
    }

    [[nodiscard]] bool wait(const int64_t &now_ns) {
        update(now_ns);
        return type == Type::wait;
    }

    [[nodiscard]] bool wait(const int64_t &now_ns, int64_t &wait_ms) {
        update(now_ns);
        if (type == Type::wait) {
            wait_ms = duration_ns(last_false_ns, now_ns) / ns_per_ms;
            return true;
        } else {
            wait_ms = 0;
            return false;
        }
    }
};

#endif //AUTONOMOUS_UTILITIES_STEADY_SWITCHER_HPP

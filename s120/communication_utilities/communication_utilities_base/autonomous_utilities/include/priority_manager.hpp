#ifndef AUTONOMOUS_UTILITIES_PRIORITY_MANAGER_HPP
#define AUTONOMOUS_UTILITIES_PRIORITY_MANAGER_HPP

#include "utils.hpp"

class PriorityManager {
public:
    int32_t maintained{0};
    bool pass{false};
    int64_t last_update_pass_ns{0};
    int64_t expire_reset_ms{0};

    explicit PriorityManager(int64_t expire_reset_ms = 0) : expire_reset_ms(expire_reset_ms) {};

    bool Update(const int32_t &priority, const int64_t &now_ns) {
        if (not duration_check(last_update_pass_ns, expire_reset_ms, now_ns)) {
            maintained = 0;
        }
        if (priority < 0) {
            pass = false;
            return pass;
        }
        if (priority >= maintained) {
            maintained = priority;
            pass = true;
            last_update_pass_ns = now_ns;
            return pass;
        }
        pass = false;
        return pass;
    }
};

#endif //AUTONOMOUS_UTILITIES_PRIORITY_MANAGER_HPP

#ifndef AUTONOMOUS_UTILITIES_CYCLE_SCREEN_CLEAR_HPP
#define AUTONOMOUS_UTILITIES_CYCLE_SCREEN_CLEAR_HPP

#include "autonomous_log.hpp"

class CycleScreenClear {
public:
    static std::atomic_bool pause;

    static void Clear(const int max_cycle = 1) {
        if (pause) {
            return;
        }
        static int64_t cycle{0};
        if (++cycle >= max_cycle) {
            cycle = 0;
            fmt::print("\033[H\033[2J\033[3J");
        }
    }
    static void Pause() {
        pause = true;
    }
    static void Resume() {
        pause = false;
    }
};

inline std::atomic_bool CycleScreenClear::pause{false};

#endif //AUTONOMOUS_UTILITIES_CYCLE_SCREEN_CLEAR_HPP

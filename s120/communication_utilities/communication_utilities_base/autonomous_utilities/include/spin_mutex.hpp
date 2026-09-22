#ifndef AUTONOMOUS_UTILITIES_SPIN_LOCK_HPP
#define AUTONOMOUS_UTILITIES_SPIN_LOCK_HPP

#include <atomic>

class SpinMutex {
public:
    std::atomic_flag flag = ATOMIC_FLAG_INIT;
    void lock() {
        while (flag.test_and_set(std::memory_order_acquire)) {}
    }
    void unlock() {
        flag.clear(std::memory_order_release);
    }
};

#endif //AUTONOMOUS_UTILITIES_SPIN_LOCK_HPP

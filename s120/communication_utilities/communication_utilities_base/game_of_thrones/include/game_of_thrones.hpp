#ifndef GAME_OF_THRONES_GAME_OF_THRONES_HPP
#define GAME_OF_THRONES_GAME_OF_THRONES_HPP

#include <algorithm>
#include <cassert>
#include <atomic>
#include <deque>
#include <numeric>
#include <mutex>

//// NOTICE: send throne should be 5~10Hz

#define THRONE_IDENTIFIER 0x9C1FE000
#define THRONE_CAN_ID 0x00000077

#pragma pack(1)
union throne_type {
    struct {
        union {
            uint8_t id_bytes[4];
            uint32_t id_data;
        };
        union {
            struct {
                uint8_t device_type: 4;
                uint8_t device_id: 4;
                uint8_t throne_state: 2;
                uint8_t priority: 6;
                uint32_t identifier;
                uint8_t heartbeat;
                uint8_t xor_checksum;
            };
            uint8_t data[8];
        };
    };
    uint8_t frame[12];
    bool operator==(const throne_type& other) const {
        return std::equal(frame, frame + 12, other.frame);
    }
};
#pragma pack()

namespace throne_internal {
inline auto get_now = []()->uint64_t {
    return std::chrono::high_resolution_clock::now().time_since_epoch().count();
};

inline auto duration_ns = [](const uint64_t &start_ns, const uint64_t &end_ns = throne_internal::get_now()) {
    return end_ns >= start_ns ? end_ns - start_ns : 0;
};
}

class GameOfThrones {
public:
    enum class DeviceType {
        undefined = 0x0,
        autonomous = 0xA,
        remote_controller = 0xB,
    };

    enum class ThroneState {
        standby = 0,
        request = 1,
        in_power = 2,
    };

    struct ThroneInfo {
        throne_type throne{};
        uint8_t night_king_identify;
        uint64_t time;
        ThroneInfo(const throne_type &in_throne,
                   const uint8_t &in_night_king_identify,
                   const uint64_t &in_time)
                : throne(in_throne), night_king_identify(in_night_king_identify), time(in_time) {}
    };

    GameOfThrones(const DeviceType &device_type, const uint8_t &device_id, const uint8_t &priority) {
        std::lock_guard<std::mutex> lock(mutex);
        night_kings.clear();
        std::fill_n(send_throne.frame, 12, 0);
        send_throne.id_data = THRONE_CAN_ID;
        std::reverse(send_throne.id_bytes, send_throne.id_bytes + 4);
        send_throne.device_type = static_cast<uint8_t>(device_type);
        assert(device_id < 16);
        send_throne.device_id = device_id;
        send_throne.throne_state = static_cast<uint8_t>(ThroneState::standby);
        assert(priority < 64);
        send_throne.priority = priority;
        send_throne.identifier = THRONE_IDENTIFIER;
        send_throne.heartbeat = 0;
        send_throne.xor_checksum = 0;
        throne_for_contrast = send_throne;
        receives.emplace_back(throne_type{}, 1, throne_internal::get_now());
    }

    std::atomic_bool want_to_control{false};
    std::atomic_bool can_control{false};

    void SetNightKing(const throne_type &in_throne) {
        std::lock_guard<std::mutex> lock(mutex);
        night_kings.emplace_back(in_throne);
    };

    bool FacingOthers(const throne_type &in_throne) {
        std::lock_guard<std::mutex> lock(mutex);
        while (receives.size() > max_size) {
            receives.pop_front();
        }
        if (std::find(night_kings.begin(), night_kings.end(), in_throne) != night_kings.end()) {
            receives.emplace_back(throne_type{}, 1, throne_internal::get_now());
            can_control = false;
            return can_control;
        }
        if ((in_throne.id_data != throne_for_contrast.id_data) || (in_throne.identifier != THRONE_IDENTIFIER)) {
            return can_control;
        }
        receives.emplace_back(in_throne, 0, throne_internal::get_now());
        if ((in_throne.throne_state == static_cast<uint8_t>(ThroneState::in_power)) or
            (in_throne.priority >= throne_for_contrast.priority and in_throne.throne_state != static_cast<uint8_t>(ThroneState::standby))) {
            can_control = false;
        }
        return can_control;
    };

    bool GetSendThrone(throne_type &out_throne) {
        std::lock_guard<std::mutex> lock(mutex);
        bool tmp_time_exceed = false;
        do {
            if (receives.empty()) { break; }
            if (tmp_time_exceed) { receives.pop_front(); }
            tmp_time_exceed = throne_internal::duration_ns(receives.front().time) > 1'000'000'000;
        } while (tmp_time_exceed);

        auto I_can_control_when_I_want = [&]() {
            if (std::accumulate(receives.begin(), receives.end(), 0, [](const uint32_t sum, const ThroneInfo &throne_info) {
                return sum + throne_info.night_king_identify;
            })) {
                return false;
            }
            if (std::any_of(receives.begin(), receives.end(), [&](const auto& tmp) {
                return (tmp.throne.throne_state == static_cast<uint8_t>(ThroneState::in_power)) or
                       (tmp.throne.priority >= throne_for_contrast.priority and
                        tmp.throne.throne_state != static_cast<uint8_t>(ThroneState::standby));
            })) {
                return false;
            }
            return true;
        };

        if (want_to_control) {
            can_control = I_can_control_when_I_want();
            send_throne.throne_state = can_control ? static_cast<uint8_t>(ThroneState::in_power) : static_cast<uint8_t>(ThroneState::request);
        } else {
            can_control = false;
            send_throne.throne_state = static_cast<uint8_t>(ThroneState::standby);
        }
        send_throne.xor_checksum = std::accumulate(send_throne.data, send_throne.data + 7, 0, [](const uint8_t sum, const uint8_t &data) {
            return sum ^ data;
        });
        out_throne = send_throne;
        ++send_throne.heartbeat;
        return can_control;
    };

private:
    std::mutex mutex{};

    throne_type throne_for_contrast{};
    throne_type send_throne{};

    std::vector<throne_type> night_kings;

    std::deque<ThroneInfo> receives;
    size_t max_size = 500;
};

#endif //GAME_OF_THRONES_GAME_OF_THRONES_HPP

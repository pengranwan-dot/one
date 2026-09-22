#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iomanip>
#include <iostream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <mutex>
#include <net/if.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

#include "autonomous_config.hpp"
#include "config.hpp"
#include "mw_api.hpp"
#include "ucan_dbc_v3_21.h"

namespace {

constexpr uint32_t kVehicleStateId = 0x240;
constexpr uint32_t kBodyCommandId = 0x115;
constexpr uint32_t kSweeperCommandId = 0x470;
constexpr uint32_t kIdcuFaultStatusId = 0x471;
constexpr uint32_t kSweeperStatusId = 0x475;
constexpr int64_t kVehicleStateTimeoutNs = 200'000'000;
constexpr int64_t kSweeperStatusTimeoutNs = 200'000'000;
constexpr int64_t kCommandTimeoutNs = 500'000'000;
constexpr int64_t kLogPeriodNs = 1'000'000'000;

uint8_t checksum(const uint8_t *data) {
    uint8_t sum = 0;
    for (size_t i = 0; i < 7; ++i) {
        sum = static_cast<uint8_t>(sum + data[i]);
    }
    return static_cast<uint8_t>(sum ^ 0xffu);
}

bool checksum_valid(const can_frame &frame) {
    return frame.can_dlc == 8 && frame.data[7] == checksum(frame.data);
}

int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void print_frame(const char *name, uint32_t id, const uint8_t *data) {
    std::cerr << "[s120c_body_controller] TX " << name
              << " id=0x" << std::hex << id << std::dec << " data=";
    for (int i = 0; i < 8; ++i) {
        std::cerr << std::hex << std::setw(2) << std::setfill('0')
                  << static_cast<unsigned>(data[i]) << (i == 7 ? "" : " ");
    }
    std::cerr << std::dec << std::setfill(' ') << '\n';
}

uint8_t get_bits(const uint8_t *data, unsigned start_bit, unsigned length) {
    uint8_t value = 0;
    for (unsigned i = 0; i < length; ++i) {
        const unsigned bit = start_bit + i;
        value |= static_cast<uint8_t>(((data[bit / 8u] >> (bit % 8u)) & 1u) << i);
    }
    return value;
}

void set_bits(uint8_t *data, unsigned start_bit, unsigned length, uint8_t value) {
    for (unsigned i = 0; i < length; ++i) {
        const unsigned bit = start_bit + i;
        const uint8_t mask = static_cast<uint8_t>(1u << (bit % 8u));
        if (((value >> i) & 1u) != 0u) {
            data[bit / 8u] |= mask;
        } else {
            data[bit / 8u] &= static_cast<uint8_t>(~mask);
        }
    }
}

bool level2_or_higher(uint8_t value) {
    return value >= 2u;
}

bool vehicle_has_blocking_fault(const uint8_t *data) {
    return level2_or_higher(data[0] & 0x03u) ||
           (data[1] & 0xe0u) != 0u ||
           level2_or_higher((data[1] >> 1u) & 0x03u) ||
           level2_or_higher((data[2] >> 6u) & 0x03u) ||
           level2_or_higher((data[2] >> 4u) & 0x03u) ||
           level2_or_higher((data[2] >> 2u) & 0x03u) ||
           level2_or_higher(data[2] & 0x03u) ||
           level2_or_higher((data[3] >> 6u) & 0x03u) ||
           level2_or_higher((data[3] >> 4u) & 0x03u) ||
           (data[3] & 0x03u) != 0u ||
           (data[4] & 0x08u) != 0u ||
           level2_or_higher(data[5] & 0x03u) ||
           level2_or_higher((data[6] >> 6u) & 0x03u) ||
           level2_or_higher((data[6] >> 4u) & 0x03u);
}

class CanSocket {
public:
    ~CanSocket() { Stop(); }

    bool Init(const std::string &name, const std::function<void(const can_frame &)> &recv) {
        fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) {
            return false;
        }
        struct ifreq ifr{};
        std::strncpy(ifr.ifr_name, name.c_str(), IFNAMSIZ - 1);
        if (ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
            Stop();
            return false;
        }
        struct sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
            Stop();
            return false;
        }
        recv_ = recv;
        running_ = true;
        receiver_ = std::thread([this] {
            while (running_) {
                can_frame frame{};
                const auto size = read(fd_, &frame, sizeof(frame));
                if (size != static_cast<ssize_t>(sizeof(frame))) {
                    if (running_) {
                        continue;
                    }
                    break;
                }
                if (recv_) {
                    recv_(frame);
                }
            }
        });
        return true;
    }

    bool Send(uint32_t id, const uint8_t *data) const {
        if (fd_ < 0) {
            return false;
        }
        can_frame frame{};
        frame.can_id = id;
        frame.can_dlc = 8;
        std::memcpy(frame.data, data, 8);
        return write(fd_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
    }

    void Stop() {
        if (fd_ < 0) {
            return;
        }
        running_ = false;
        shutdown(fd_, SHUT_RDWR);
        close(fd_);
        fd_ = -1;
        if (receiver_.joinable()) {
            receiver_.join();
        }
    }

private:
    int fd_{-1};
    std::atomic_bool running_{false};
    std::thread receiver_{};
    std::function<void(const can_frame &)> recv_{};
};

struct BodyCommand {
    std::array<uint8_t, 13> values{};
    int64_t update_ns{0};
};

struct SweeperCommand {
    // one-key, operation mode, fan gear, nozzle, fan, sweep plate,
    // plate lift, dustbin-door lift (2-bit), dustbin lift (2-bit),
    // spray boom, jaw plate,
    // diaphragm pump, water pump, jaw gear, sweep gear, water-pump gear.
    std::array<uint8_t, 16> values{};
    int64_t update_ns{0};
};

struct SweeperStatus {
    // control state, one-key, operation mode, fan gear, nozzle, fan,
    // sweep plate, plate lift, dustbin door, dustbin lift, spray boom,
    // jaw plate, diaphragm pump, door closed, clean-water level,
    // sewage level, water pump, jaw gear, sweep gear, water-pump gear.
    std::array<uint8_t, 20> values{};
    int64_t update_ns{0};
};

class S120CBodyController {
public:
    bool Init() {
        if (!Config::Load()) {
            std::cerr << "[s120c_body_controller] Config::Load failed\n";
            return false;
        }

        mw_init("s120c_body_controller", autonomous_config.domain_id);
        mw_master_check
        nh = mw_nh("s120c_body_controller");

        const auto body_topic = autonomous_config.communication["body_command_topic"].as<std::string>(
            "/s120c/body_command");
        const auto sweeper_command_topic =
            autonomous_config.communication["sweeper_command_topic"].as<std::string>(
                "/s120c/sweeper_command");
        const auto sweeper_status_topic =
            autonomous_config.communication["sweeper_status_topic"].as<std::string>(
                "/s120c/sweeper_status");

        body_sub_ = mw_subscribe(UInt8MultiArrayT, body_topic,
            std::bind(&S120CBodyController::OnBodyCommand, this, std::placeholders::_1));
        sweeper_sub_ = mw_subscribe(UInt8MultiArrayT, sweeper_command_topic,
            std::bind(&S120CBodyController::OnSweeperCommand, this, std::placeholders::_1));
        sweeper_status_pub_ = mw_advertise(UInt8MultiArrayT, sweeper_status_topic);

        std::cerr << "[s120c_body_controller] CAN interface: " << Config::can_name << '\n'
                  << "[s120c_body_controller] body command: " << body_topic << " -> 0x115\n"
                  << "[s120c_body_controller] sweeper command: " << sweeper_command_topic
                  << " -> 0x470\n"
                  << "[s120c_body_controller] IDCU fault status: normal -> 0x471\n"
                  << "[s120c_body_controller] sweeper status: 0x475 -> "
                  << sweeper_status_topic << '\n'
                  << "[s120c_body_controller] sweeper permission: valid, fresh, fault-free 0x240\n";

        if (!can_.Init(Config::can_name, [this](const can_frame &frame) { OnCan(frame); })) {
            std::cerr << "[s120c_body_controller] CAN init failed\n";
            return false;
        }

        timer_ = mw_create_timer(0.01, [this] { Tick(); });
        return true;
    }

    void Run() {
        mw_spin;
        timer_stop(timer_);
        SendSafeStop();
        mw_shutdown;
    }

private:
    void OnCan(const can_frame &frame) {
        const uint32_t id = frame.can_id & CAN_EFF_MASK;
        if (frame.can_dlc != 8) {
            return;
        }

        if (id == kVehicleStateId) {
            OnVehicleState(frame);
        } else if (id == kSweeperStatusId) {
            OnSweeperStatus(frame);
        }
    }

    void OnVehicleState(const can_frame &frame) {
        if (!checksum_valid(frame)) {
            return;
        }
        const bool permitted = !vehicle_has_blocking_fault(frame.data);
        const bool old = chassis_permission_.exchange(permitted);
        if (old != permitted) {
            std::cerr << "[s120c_body_controller] vehicle health "
                      << (permitted ? "ENABLED" : "DISABLED") << '\n';
        }
        last_vehicle_state_ns_ = now_ns();
    }

    void OnSweeperStatus(const can_frame &frame) {
        // The project document specifies a checksum, but the current vehicle
        // sends zero in byte 7. Accept zero until the BCU contract is clarified.
        if (frame.data[7] != 0u && !checksum_valid(frame)) {
            return;
        }

        SweeperStatus status{};
        status.values = {
            get_bits(frame.data, 0, 2),
            get_bits(frame.data, 2, 1),
            get_bits(frame.data, 3, 2),
            get_bits(frame.data, 5, 2),
            get_bits(frame.data, 7, 1),
            get_bits(frame.data, 8, 1),
            get_bits(frame.data, 9, 1),
            get_bits(frame.data, 10, 2),
            get_bits(frame.data, 12, 1),
            get_bits(frame.data, 13, 1),
            get_bits(frame.data, 14, 1),
            get_bits(frame.data, 15, 1),
            get_bits(frame.data, 16, 1),
            get_bits(frame.data, 17, 1),
            get_bits(frame.data, 18, 1),
            get_bits(frame.data, 19, 1),
            get_bits(frame.data, 20, 1),
            get_bits(frame.data, 21, 2),
            get_bits(frame.data, 23, 2),
            get_bits(frame.data, 25, 2),
        };
        status.update_ns = now_ns();

        std::lock_guard lock(mutex_);
        sweeper_status_ = status;
        status_dirty_ = true;
    }

    void OnBodyCommand(const UInt8MultiArrayConstPtrT &msg) {
        if (msg->data.size() != body_.values.size()) {
            std::cerr << "[s120c_body_controller] body command size must be 13\n";
            return;
        }
        BodyCommand next{};
        for (size_t i = 0; i < 12; ++i) {
            next.values[i] = std::min<uint8_t>(msg->data[i], 1u);
        }
        next.values[12] = std::min<uint8_t>(msg->data[12], 2u);
        next.update_ns = now_ns();
        std::lock_guard lock(mutex_);
        body_ = next;
    }

    void OnSweeperCommand(const UInt8MultiArrayConstPtrT &msg) {
        if (msg->data.size() != sweeper_.values.size()) {
            std::cerr << "[s120c_body_controller] sweeper command size must be 16\n";
            return;
        }
        static constexpr std::array<uint8_t, 16> limits{
            1, 3, 3, 1, 1, 1, 2, 2, 2, 1, 1, 1, 1, 3, 3, 3};
        SweeperCommand next{};
        for (size_t i = 0; i < next.values.size(); ++i) {
            next.values[i] = std::min(msg->data[i], limits[i]);
        }
        next.update_ns = now_ns();
        std::lock_guard lock(mutex_);
        sweeper_ = next;
    }

    bool SendAllowed() const {
        const auto now = now_ns();
        return chassis_permission_.load() &&
               now - last_vehicle_state_ns_.load() < kVehicleStateTimeoutNs;
    }

    void Tick() {
        ++tick_;
        const bool allowed = SendAllowed();
        if (allowed != was_allowed_) {
            std::cerr << "[s120c_body_controller] control "
                      << (allowed ? "ENABLED" : "DISABLED") << '\n';
            if (!allowed) {
                SendBody(false);
                SendSweeper(true);
            }
            was_allowed_ = allowed;
        }

        if ((tick_ % 2u) == 0u) {
            SendSweeper(false);
            SendIdcuFaultStatus();
        }
        if (allowed && (tick_ % 10u) == 0u) {
            SendBody(true);
        }
        PublishSweeperStatus();
    }

    void SendBody(bool active) {
        BodyCommand command{};
        {
            std::lock_guard lock(mutex_);
            command = body_;
        }
        if (now_ns() - command.update_ns >= kCommandTimeoutNs) {
            command.values.fill(0);
        }

        ucan_dbc_v3_21_adcu_body_cmd_t msg{};
        msg.adcu_lamp_cmd_active = active ? 1 : 0;
        msg.adcu_head_lamp_cmd = command.values[0];
        msg.adcu_dbl_flash_lamp_cmd = command.values[1];
        msg.adcu_turn_l_lamp_cmd = command.values[2];
        msg.adcu_turn_r_lamp_cmd = command.values[3];
        msg.adcu_back_lamp_cmd = command.values[4];
        msg.adcu_buzzer_cmd = command.values[5];
        msg.adcu_horn_cmd = command.values[6];
        msg.adcu_run_lamp_cmd = command.values[7];
        msg.adcu_brk_lamp_cmd = command.values[8];
        msg.adcu_fog_lamp_cmd = command.values[9];
        msg.adcu_width_lamp_cmd = command.values[10];
        msg.adcu_wiper_cmd = command.values[11];
        msg.adcu_charge_cover_cmd = command.values[12];
        msg.adcu_lamp_cmd_roll_cnt = body_counter_++ & 0x0fu;

        std::array<uint8_t, 8> data{};
        ucan_dbc_v3_21_adcu_body_cmd_pack(data.data(), &msg, data.size());
        data[7] = checksum(data.data());
        can_.Send(kBodyCommandId, data.data());
        if (!active || now_ns() - last_body_log_ns_ >= kLogPeriodNs) {
            print_frame("body", kBodyCommandId, data.data());
            last_body_log_ns_ = now_ns();
        }
    }

    void SendSweeper(bool force_disable) {
        SweeperCommand command{};
        SweeperStatus status{};
        {
            std::lock_guard lock(mutex_);
            command = sweeper_;
            status = sweeper_status_;
        }

        const int64_t now = now_ns();
        const bool command_fresh = now - command.update_ns < kCommandTimeoutNs;
        const bool status_fresh = status.update_ns != 0 &&
                                  now - status.update_ns < kSweeperStatusTimeoutNs;
        const bool enabled = !force_disable && SendAllowed() && command_fresh;
        if (!enabled) {
            command.values.fill(0);
        }

        std::array<uint8_t, 8> data{};
        set_bits(data.data(), 0, 2, enabled ? 1u : 0u);
        set_bits(data.data(), 2, 1, command.values[0]);
        set_bits(data.data(), 3, 2, command.values[1]);
        set_bits(data.data(), 5, 2, command.values[2]);
        set_bits(data.data(), 7, 1, command.values[3]);
        set_bits(data.data(), 8, 1, command.values[4]);
        set_bits(data.data(), 9, 1, command.values[5]);
        set_bits(data.data(), 10, 2, command.values[6]);

        // Corrected protocol layout:
        //   bits 12..13: dustbin-door lift
        //   bits 14..15: dustbin lift
        // Direction-aware dustbin interlock. Commands:
        //   door:    0=no action, 1=close, 2=raise/open
        //   dustbin: 0=no action, 1=lower, 2=raise
        // Feedback (0x475):
        //   bit 12: door,    0=closed, 1=open
        //   bit 13: dustbin, 0=raised, 1=lowered
        // Never move the door and dustbin in the same frame. A close request
        // accompanying a lower request is deferred until the dustbin is down.
        uint8_t dustbin_door_lift = 0u;
        uint8_t dustbin_lift = 0u;
        if (status_fresh) {
            const bool dustbin_door_open = status.values[8] == 1u;
            const bool dustbin_lowered = status.values[9] == 1u;
            const uint8_t requested_door = command.values[7];
            const uint8_t requested_dustbin = command.values[8];

            if (requested_dustbin == 2u) {
                // Raise: open the door first, then raise the dustbin.
                if (!dustbin_lowered) {
                    // Already raised: no actuator command is needed.
                } else if (!dustbin_door_open) {
                    dustbin_door_lift = 2u;
                } else {
                    dustbin_lift = 2u;
                }
            } else if (requested_dustbin == 1u) {
                // Lower: keep/open the door, lower the dustbin, then honor a
                // simultaneous close request only after lower feedback arrives.
                if (!dustbin_lowered) {
                    if (!dustbin_door_open) {
                        dustbin_door_lift = 2u;
                    } else {
                        dustbin_lift = 1u;
                    }
                } else if (requested_door == 1u && dustbin_door_open) {
                    dustbin_door_lift = 1u;
                }
            } else if (requested_door == 2u) {
                if (!dustbin_door_open) {
                    dustbin_door_lift = 2u;
                }
            } else if (requested_door == 1u) {
                // Closing is allowed only while the dustbin is fully lowered.
                if (dustbin_lowered && dustbin_door_open) {
                    dustbin_door_lift = 1u;
                }
            }
        }
        set_bits(data.data(), 12, 2, dustbin_door_lift);
        set_bits(data.data(), 14, 2, dustbin_lift);
        set_bits(data.data(), 16, 1, command.values[9]);
        set_bits(data.data(), 17, 1, command.values[10]);
        set_bits(data.data(), 18, 1, command.values[11]);
        set_bits(data.data(), 20, 1, command.values[12]);
        set_bits(data.data(), 21, 2, command.values[13]);
        set_bits(data.data(), 23, 2, command.values[14]);
        set_bits(data.data(), 25, 2, command.values[15]);
        data[6] = sweeper_counter_++;
        data[7] = checksum(data.data());

        can_.Send(kSweeperCommandId, data.data());
        if (force_disable || now_ns() - last_sweeper_log_ns_ >= kLogPeriodNs) {
            print_frame("sweeper", kSweeperCommandId, data.data());
            last_sweeper_log_ns_ = now_ns();
        }
    }

    void SendIdcuFaultStatus() {
        // IDCUtoBCU_2 (0x471), 20 ms heartbeat. Until a real diagnostic
        // source is connected, report all defined fault fields as normal:
        // level=0, count=0, code=0, AD system fault=0, BCU CAN fault=0.
        std::array<uint8_t, 8> data{};
        data[6] = idcu_fault_counter_++;
        data[7] = checksum(data.data());

        can_.Send(kIdcuFaultStatusId, data.data());
        if (now_ns() - last_idcu_fault_log_ns_ >= kLogPeriodNs) {
            print_frame("IDCU fault status", kIdcuFaultStatusId, data.data());
            last_idcu_fault_log_ns_ = now_ns();
        }
    }

    void PublishSweeperStatus() {
        SweeperStatus status{};
        {
            std::lock_guard lock(mutex_);
            if (!status_dirty_) {
                return;
            }
            status = sweeper_status_;
            status_dirty_ = false;
        }

        UInt8MultiArrayT msg{};
        msg.data.assign(status.values.begin(), status.values.end());
        sweeper_status_pub_->publish(msg);
    }

    void SendSafeStop() {
        SendBody(false);
        for (int i = 0; i < 3; ++i) {
            SendSweeper(true);
            SendIdcuFaultStatus();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    mw_nh_type nh{};
    mw_sub_type(UInt8MultiArrayT) body_sub_{};
    mw_sub_type(UInt8MultiArrayT) sweeper_sub_{};
    mw_pub_type(UInt8MultiArrayT) sweeper_status_pub_{};
    mw_timer_type timer_{};
    CanSocket can_{};
    std::mutex mutex_{};
    BodyCommand body_{};
    SweeperCommand sweeper_{};
    SweeperStatus sweeper_status_{};
    bool status_dirty_{false};
    std::atomic_bool chassis_permission_{false};
    std::atomic_int64_t last_vehicle_state_ns_{0};
    bool was_allowed_{false};
    uint64_t tick_{0};
    uint8_t body_counter_{0};
    uint8_t sweeper_counter_{0};
    uint8_t idcu_fault_counter_{0};
    int64_t last_body_log_ns_{0};
    int64_t last_sweeper_log_ns_{0};
    int64_t last_idcu_fault_log_ns_{0};
};

} // namespace

int main(int argc, char **argv) {
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::communication_utilities);
    S120CBodyController controller{};
    if (!controller.Init()) {
        return 1;
    }
    controller.Run();
    return 0;
}


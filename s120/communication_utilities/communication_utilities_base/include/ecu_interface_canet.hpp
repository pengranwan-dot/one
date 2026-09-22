#ifndef COMMUNICATION_UTILITIES_ECU_INTERFACE_CANET_HPP
#define COMMUNICATION_UTILITIES_ECU_INTERFACE_CANET_HPP

#include <thread>
#include <boost/version.hpp>
#include "udp_communication.hpp"
#include "can_communication.hpp"
#include "config.hpp"

#if BOOST_VERSION >= 106600
using timer_type = boost::asio::high_resolution_timer;
#define ms_duration(ms) boost::asio::chrono::milliseconds(ms)
#else
using timer_type = boost::asio::deadline_timer;
#define ms_duration(ms) boost::posix_time::milliseconds(ms)
#define expires_after expires_from_now
#define expiry expires_at
#endif

class EcuInterfaceCanet {
public:
    struct Sender {
        int sender_id{0};
        std::function<uint8_t*()> send{nullptr};
        uint8_t canet_frame_info{};
        uint32_t can_id{0};
        int cycle_ms{0};
        std::shared_ptr<timer_type> timer{nullptr};
        std::atomic_int64_t sent_count{0};
        uint8_t send_data[13]{};
        can_frame frame{};

        explicit Sender(const int sender_id,
                        const std::function<uint8_t *()> &send,
                        uint8_t canet_frame_info,
                        uint32_t can_id,
                        int cycle_ms) :
                sender_id(sender_id),
                send(send),
                canet_frame_info(canet_frame_info),
                can_id(can_id),
                cycle_ms(cycle_ms),
                timer(std::make_shared<timer_type>(io_context)) {
            send_data[0] = canet_frame_info;
            memcpy(send_data + 1, &can_id, 4);
            frame.can_id = can_id;
            if (frame.can_id > 0x7FF) {
                frame.can_id |= CAN_EFF_FLAG;
            }
            frame.can_dlc = 8;
            std::reverse(send_data + 1, send_data + 5);
        };

        Sender(Sender&& other) noexcept :
                sender_id(other.sender_id),
                send(std::move(other.send)),
                canet_frame_info(other.canet_frame_info),
                can_id(other.can_id),
                cycle_ms(other.cycle_ms),
                timer(std::move(other.timer)),
                sent_count(other.sent_count.load()),
                frame(other.frame) {
            memcpy(send_data, other.send_data, 13);
        }

        Sender& operator=(Sender&& other) noexcept {
            sender_id = other.sender_id;
            send = std::move(other.send);
            canet_frame_info = other.canet_frame_info;
            can_id = other.can_id;
            cycle_ms = other.cycle_ms;
            timer = std::move(other.timer);
            sent_count.store(other.sent_count.load());
            memcpy(send_data, other.send_data, 13);
            frame = other.frame;
            return *this;
        }

        Sender(const Sender&) = delete;
        Sender& operator=(const Sender&) = delete;
    };

    struct Recver {
        int recver_id{0};
        std::function<void()> recv{nullptr};
        uint8_t* recv_data;
        uint8_t canet_frame_info{};
        uint32_t can_id{0};
        int max_duration_ms{0};
        std::atomic_int64_t recv_count{0};
        std::atomic_int64_t last_ns{0};
        bool check_pass{false};
        uint8_t can_id_bytes[4]{};

        explicit Recver(const int recver_id,
                        const std::function<void()> &recv,
                        uint8_t* recv_data,
                        uint8_t canet_frame_info,
                        uint32_t can_id,
                        int max_duration_ms) :
                recver_id(recver_id),
                recv(recv),
                recv_data(recv_data),
                canet_frame_info(canet_frame_info),
                can_id(can_id),
                max_duration_ms(max_duration_ms) {
            memcpy(can_id_bytes, &can_id, 4);
            std::reverse(can_id_bytes, can_id_bytes + 4);
            if (can_id > 0x7FF) {
                this->can_id |= CAN_EFF_FLAG;
            }
        };

        Recver(Recver&& other) noexcept :
                recver_id(other.recver_id),
                recv(std::move(other.recv)),
                recv_data(other.recv_data),
                canet_frame_info(other.canet_frame_info),
                can_id(other.can_id),
                max_duration_ms(other.max_duration_ms),
                recv_count(other.recv_count.load()),
                last_ns(other.last_ns.load()),
                check_pass(other.check_pass) {
            memcpy(can_id_bytes, other.can_id_bytes, 4);
        }

        Recver& operator=(Recver&& other) noexcept {
            recver_id = other.recver_id;
            recv = std::move(other.recv);
            recv_data = other.recv_data;
            canet_frame_info = other.canet_frame_info;
            can_id = other.can_id;
            max_duration_ms = other.max_duration_ms;
            recv_count.store(other.recv_count.load());
            last_ns.store(other.last_ns.load());
            check_pass = other.check_pass;
            memcpy(can_id_bytes, other.can_id_bytes, 4);
            return *this;
        }

        Recver(const Recver&) = delete;
        Recver& operator=(const Recver&) = delete;
    };

    static enum class Method {
        unknown,
        canet,
        can,
    } method;

    static boost::asio::io_service io_context;
    static udp_communication::UDPCommunication udp;
    static can_communication::CanCommunication can;
    static std::vector<Recver> recvers;
    static std::vector<Sender> senders;
    static std::thread t;

    [[nodiscard]] static bool Init() {
        if (Config::ecu_interface == "canet") {
            method = Method::canet;
        }
        if (Config::ecu_interface == "can") {
            method = Method::can;
        }
        try {
            switch (method) {
                case Method::unknown:
                    return false;
                    break;
                case Method::canet:
                    if (not udp.Init(io_context,
                                     Config::local_host, Config::local_port,
                                     Config::remote_host, Config::remote_port,
                                     RecvHandle)) {
                        return false;
                    }
                    break;
                case Method::can:
                    if (not can.Init(io_context, Config::can_name, RecvHandle)) {
                        return false;
                    }
                    break;
            }
        } catch (const std::exception &e) {
            spdlog::error("ECU interface init failed: {}", e.what());
            return false;
        } catch (...) {
            spdlog::error("ECU interface init failed: unknown exception");
            return false;
        }
        return true;
    }

    static void RegisterRecver(const uint8_t canet_frame_info, const uint32_t &can_id, const std::function<void()> &recv, uint8_t* recv_data, const int &max_duration_ms) {
        auto id = recvers.size();
        recvers.emplace_back(id, recv, recv_data, canet_frame_info, can_id, max_duration_ms);
    }

    template<typename data_T>
    static void RegisterSender(const uint8_t canet_frame_info, const uint32_t &can_id, const std::function<uint8_t*()> &send, const int &cycle_ms) {
        auto id = senders.size();
        senders.emplace_back(id, send, canet_frame_info, can_id, cycle_ms);
        senders[id].timer->expires_after(ms_duration(cycle_ms));
        StartSend<data_T>(id);
    }

    static void RecvHandle(const boost::system::error_code &ec, std::size_t size) {
        if (ec) {
            spdlog::error("ecu recv error: {}", ec.message());
            return;
        }
        bool recognized = false;
        auto handle_canet = [&]() {
            if (size != 13) {
                spdlog::error("canet recv size illegal: {}", size);
                return;
            }
            for (auto &recver : recvers) {
                if (memcmp(udp.recv_buffer + 1, recver.can_id_bytes, 4) != 0 or
                    recver.canet_frame_info != udp.recv_buffer[0]) {
                    continue;
                }
                ++recver.recv_count;
                recver.last_ns = get_now_ns();
                memcpy(recver.recv_data, udp.recv_buffer + 5, 8);
                recver.recv();
                recognized = true;
                break;
            }
        };
        auto handle_can = [&]() {
            if (size != 16) {
                spdlog::error("can recv size illegal: {}", size);
                return;
            }
            for (auto &recver : recvers) {
                if (can.can.can_id != recver.can_id) {
                    continue;
                }
                ++recver.recv_count;
                recver.last_ns = get_now_ns();
                memcpy(recver.recv_data, can.can.data, 8);
                recver.recv();
                recognized = true;
                break;
            }
        };
        switch (method) {
            case Method::unknown:
                break;
            case Method::canet:
                handle_canet();
                break;
            case Method::can:
                handle_can();
                break;
        }
        if (not recognized) {
            switch (method) {
                case Method::unknown:
                    break;
                case Method::canet:
                    spdlog::warn("ecu recv unrecognized data: [{:02X}]", fmt::join(udp.recv_buffer, udp.recv_buffer + 13, " "));
                    break;
                case Method::can:
                    spdlog::warn("can recv unrecognized data: {:08X} [{:02X}]", can.can.can_id, fmt::join(can.can.data, can.can.data + can.can.len, " "));
                    break;
            }
        }
    }

    template<typename data_T>
    static void StartSend(int id) {
        senders[id].timer->async_wait([id](const boost::system::error_code &ec) {
            if (ec) {
                spdlog::error("sender {} timer error: {}", senders[id].sender_id, ec.message());
            }
            auto data = senders[id].send();
            if (data == nullptr or not global::marker.ecu_send) {
                senders[id].timer->expires_at(senders[id].timer->expiry() + ms_duration(senders[id].cycle_ms));
                StartSend<data_T>(id);
                return;
            }
            auto handle_canet = [&]() {
                memcpy(senders[id].send_data + 5, data, 8);
                udp.Send(senders[id].send_data, 13);
            };
            auto handle_can = [&]() {
                memcpy(senders[id].frame.data, data, 8);
                can.Send(senders[id].frame);
            };
            switch (method) {
                case Method::unknown:
                    break;
                case Method::canet:
                    handle_canet();
                    break;
                case Method::can:
                    handle_can();
                    break;
            }
            ++senders[id].sent_count;
            senders[id].timer->expires_at(senders[id].timer->expiry() + ms_duration(senders[id].cycle_ms));
            StartSend<data_T>(id);
        });
    }

    static void Start() {
        switch (method) {
            case Method::unknown:
                break;
            case Method::canet:
                udp.Recv();
                break;
            case Method::can:
                can.Recv();
                break;
        }
        t = std::thread ([&](){ io_context.run(); });
    }

    static void Stop() {
        for (auto &sender : senders) {
            sender.timer->cancel();
        }
        udp.Stop();
        can.Stop();
        io_context.stop();
        if (t.joinable()) { t.join(); }
    }
};

inline EcuInterfaceCanet::Method EcuInterfaceCanet::method{EcuInterfaceCanet::Method::unknown};

inline boost::asio::io_service EcuInterfaceCanet::io_context{};
inline udp_communication::UDPCommunication EcuInterfaceCanet::udp{};
inline can_communication::CanCommunication EcuInterfaceCanet::can{};
inline std::vector<EcuInterfaceCanet::Recver> EcuInterfaceCanet::recvers{};
inline std::vector<EcuInterfaceCanet::Sender> EcuInterfaceCanet::senders{};
inline std::thread EcuInterfaceCanet::t;

#undef ms_duration
#undef expires_after
#undef expiry

#endif //COMMUNICATION_UTILITIES_ECU_INTERFACE_CANET_HPP

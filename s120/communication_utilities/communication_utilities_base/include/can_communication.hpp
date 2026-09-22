#ifndef CAN_COMMUNICATION_HPP
#define CAN_COMMUNICATION_HPP

#include <linux/can/raw.h>
#include <linux/can.h>
#include <boost/asio.hpp>

namespace can_communication {

using Handle = std::function<void(const boost::system::error_code&, std::size_t)>;

class CanCommunication {
public:
    std::shared_ptr<boost::asio::posix::stream_descriptor> socket_stream;
    can_frame can{};

    std::atomic_bool recv_on{true};
    std::atomic_bool send_on{true};

    Handle recv_handle{};
    Handle send_handle = [](const boost::system::error_code &ec, std::size_t size) {
        if (ec) {
            spdlog::debug("send handle error: {} {}", ec.message(), size);
        }
    };

    [[nodiscard]] bool Init(boost::asio::io_service &io_context, const std::string &name,
                            const Handle &recv, const Handle &send = nullptr) {
        recv_handle = recv;
        if (send != nullptr) {
            send_handle = send;
        }

        const auto sock_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (sock_fd < 0) {
            throw std::runtime_error("Failed to open CAN socket");
        }
        struct ifreq ifr{};
        std::strncpy(ifr.ifr_name, name.c_str(), IFNAMSIZ);
        if (ioctl(sock_fd, SIOCGIFINDEX, &ifr) < 0) {
            throw std::runtime_error("Failed to get CAN interface index");
        }
        struct sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(sock_fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
            throw std::runtime_error("Failed to bind CAN socket");
        }
        socket_stream = std::make_shared<boost::asio::posix::stream_descriptor>(io_context);
        socket_stream->assign(sock_fd);
        return true;
    }

    void Send(const can_frame &data) {
        if (not send_on) {
            send_handle(boost::asio::error::operation_aborted, 0);
            return;
        }
        boost::asio::async_write(*socket_stream, boost::asio::buffer(&data, sizeof(data)), send_handle);
        spdlog::trace("can send raw: {:08X} [{:02X}]", data.can_id, fmt::join(data.data, data.data + data.len, " "));
    }

    void Recv() {
        boost::asio::async_read(*socket_stream, boost::asio::buffer(&can, sizeof(can_frame)),
                   [this](boost::system::error_code ec, std::size_t recv_size) {
            recv_handle(ec, recv_size);
            spdlog::trace("can recv raw: {:08X} [{:02X}]", can.can_id, fmt::join(can.data, can.data + can.len, " "));
            Recv();
        });
    }

    void Stop() {
        recv_on = false;
        send_on = false;
        if (socket_stream and socket_stream->is_open()) { socket_stream->close(); }
        socket_stream.reset();
    }
};

}

#endif //CAN_COMMUNICATION_HPP

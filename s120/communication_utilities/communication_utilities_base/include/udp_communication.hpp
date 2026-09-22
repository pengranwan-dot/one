#ifndef COMMUNICATION_UTILITIES_UDP_COMMUNICATION_HPP
#define COMMUNICATION_UTILITIES_UDP_COMMUNICATION_HPP

#include <boost/asio.hpp>
#include "autonomous_log.hpp"

namespace udp_communication {

using Handle = std::function<void(const boost::system::error_code&, std::size_t)>;
using boost::asio::ip::udp;

class UDPCommunication {
public:
    std::unique_ptr<boost::asio::ip::udp::socket> socket{nullptr};
    udp::endpoint local_endpoint{};
    udp::endpoint remote_endpoint{};
    udp::endpoint client_endpoint{};

    std::atomic_bool recv_on{true};
    std::atomic_bool send_on{true};

    uint8_t recv_buffer[1024]{};
    Handle recv_handle{};
    Handle send_handle = [](const boost::system::error_code &ec, std::size_t size) {
        if (ec) {
            spdlog::debug("send handle error: {} {}", ec.message(), size);
        }
    };

    [[nodiscard]] bool Init(boost::asio::io_service &io_context,
                            const std::string& local_host, const std::string& local_port,
                            const std::string& remote_host, const std::string& remote_port,
                            const Handle &recv, const Handle &send = nullptr) {
        try {
            udp::resolver resolver(io_context);
            local_endpoint = *resolver.resolve({udp::v4(), local_host, local_port});
            remote_endpoint = *resolver.resolve({udp::v4(), remote_host, remote_port});
            socket = std::make_unique<boost::asio::ip::udp::socket>(io_context, local_endpoint);
            recv_handle = recv;
            if (send != nullptr) {
                send_handle = send;
            }
        } catch (std::exception& e) {
            spdlog::critical("UDPCommunication Init error: {}", e.what());
            return false;
        }
        return true;
    }

    void Send(const uint8_t* data, const size_t size) {
        if (data == nullptr or size == 0) {
            send_handle(boost::asio::error::invalid_argument, 0);
            return;
        }
        if (not send_on) {
            send_handle(boost::asio::error::operation_aborted, 0);
            return;
        }
        auto data_ptr = std::make_shared<std::vector<uint8_t>>(data, data + size);
        socket->async_send_to(boost::asio::buffer(*data_ptr), remote_endpoint, send_handle);
        spdlog::trace("udp send raw: [{:02X}]", fmt::join(data_ptr->begin(), data_ptr->end(), " "));
    }

    void Reply(const uint8_t* data, const size_t size) {
        if (data == nullptr or size == 0) {
            send_handle(boost::asio::error::invalid_argument, 0);
            return;
        }
        if (not send_on) {
            send_handle(boost::asio::error::operation_aborted, 0);
            return;
        }
        auto data_ptr = std::make_shared<std::vector<uint8_t>>(data, data + size);
        socket->async_send_to(boost::asio::buffer(*data_ptr), client_endpoint, send_handle);
        spdlog::trace("udp send raw: [{:02X}]", fmt::join(data_ptr->begin(), data_ptr->end(), " "));
    }

    void Recv() {
        socket->async_receive_from(boost::asio::buffer(recv_buffer, 1024),
                                   client_endpoint,
                                   [&](boost::system::error_code ec, std::size_t recv_size) {
            recv_handle(ec, recv_size);
            spdlog::trace("udp recv raw: [{:02X}]", fmt::join(recv_buffer, recv_buffer + recv_size, " "));
            if (recv_on) { Recv(); }
        });
    }

    void Stop() {
        recv_on = false;
        send_on = false;
        if (socket and socket->is_open()) { socket->close(); }
        socket.reset(nullptr);
    }
};

}

#endif //COMMUNICATION_UTILITIES_UDP_COMMUNICATION_HPP

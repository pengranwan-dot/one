#ifndef COMMUNICATION_UTILITIES_COMMAND_SERVER_HPP
#define COMMUNICATION_UTILITIES_COMMAND_SERVER_HPP

#include "udp_communication.hpp"
#include "config.hpp"

class CommandServer {
public:
    static boost::asio::io_service io_context;
    static udp_communication::UDPCommunication udp;
    static udp_communication::Handle recv_handle;
    static std::thread t;

    [[nodiscard]] static bool Init() {
        try {
            if (not udp.Init(io_context,
                             Config::command_server_host, Config::command_server_port,
                             Config::command_client_host, Config::command_client_port,
                             recv_handle)) {
                return false;
            }
        } catch (...) {
            return false;
        }
        return true;
    }

    static void Start() {
        udp.Recv();
        t = std::thread ([&](){ io_context.run(); });
    }

    static void Stop() {
        udp.Stop();
        io_context.stop();
        if (t.joinable()) { t.join(); }
    }
};

inline boost::asio::io_service CommandServer::io_context{};
inline udp_communication::UDPCommunication CommandServer::udp{};
inline std::thread CommandServer::t;

inline udp_communication::Handle CommandServer::recv_handle = [](const boost::system::error_code &ec, std::size_t size) {
    if (ec or size == 0) {
        spdlog::debug("communication command server recv handle error: {} {}", ec.message(), size);
    }
    static autonomous_proto::CommunicationCommand_Command command{};
    command.Clear();
    if (not command.ParseFromArray(udp.recv_buffer, static_cast<int>(size))) {
        spdlog::error("communication command server parse command error");
        return;
    }
    if (command.markers().has_ecu_send_on()) {
        global::marker.ecu_send = command.markers().ecu_send_on().value();
    }
    if (command.markers().has_auto_enable()) {
        global::marker.enable.autonomous = command.markers().auto_enable().value();
    }
    if (command.markers().has_steer_enable()) {
        global::marker.enable.steer = command.markers().steer_enable().value();
    }
    if (command.markers().has_speed_enable()) {
        global::marker.enable.speed = command.markers().speed_enable().value();
    }
    if (command.markers().has_gear_enable()) {
        global::marker.enable.gear = command.markers().gear_enable().value();
    }
    if (command.markers().has_throttle_enable()) {
        global::marker.enable.throttle = command.markers().throttle_enable().value();
    }
    if (command.markers().has_brake_enable()) {
        global::marker.enable.brake = command.markers().brake_enable().value();
    }
    if (command.markers().has_park_enable()) {
        global::marker.enable.park = command.markers().park_enable().value();
    }
    static autonomous_proto::CommunicationCommand_Response response{};
    response.Clear();
    response.mutable_markers()->mutable_ecu_send_on()->set_value(global::marker.ecu_send);
    response.mutable_markers()->mutable_auto_enable()->set_value(global::marker.enable.autonomous);
    response.mutable_markers()->mutable_steer_enable()->set_value(global::marker.enable.steer);
    response.mutable_markers()->mutable_speed_enable()->set_value(global::marker.enable.speed);
    response.mutable_markers()->mutable_gear_enable()->set_value(global::marker.enable.gear);
    response.mutable_markers()->mutable_throttle_enable()->set_value(global::marker.enable.throttle);
    response.mutable_markers()->mutable_brake_enable()->set_value(global::marker.enable.brake);
    response.mutable_markers()->mutable_park_enable()->set_value(global::marker.enable.park);
    static std::vector<uint8_t> response_vector{};
    response_vector.resize(response.ByteSizeLong());
    response.SerializeToArray(response_vector.data(), static_cast<int>(response_vector.size()));
    udp.Reply(response_vector.data(), response_vector.size());
};

#endif //COMMUNICATION_UTILITIES_COMMAND_SERVER_HPP

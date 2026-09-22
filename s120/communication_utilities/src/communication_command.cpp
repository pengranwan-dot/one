#include <iostream>
#include <boost/program_options.hpp>
#include <fmt/fmt.h>
#include "autonomous_proto.hpp"
#include "udp_communication.hpp"
#include "config.hpp"

std::string USAGE = R"(
    1. binary auto_enable true/false
    2. binary expert ecu_send_on true/false
    3. binary expert steer_enable true/false
    4. binary expert speed_enable true/false
    5. binary expert gear_enable true/false
    6. binary expert throttle_enable true/false
    7. binary expert brake_enable true/false
    8. binary expert park_enable true/false
    9. binary auto_enable true/false expert steer_enable true/false speed_enable true/false

Available options)";

boost::program_options::variables_map vm;
[[nodiscard]] bool set_program_options(int argc, char **argv) {
    using namespace boost::program_options;
    std::vector<std::string> args(argv, argv + argc);
    std::vector<const char*> c_args;
    std::vector<std::string> args_command{"auto_enable", "expert", "steer_enable", "speed_enable", "gear_enable", "throttle_enable", "brake_enable", "park_enable", "ecu_send_on"};
    for (auto &a : args) {
        if (std::find(args_command.begin(), args_command.end(), a) != args_command.end()) {
            a.insert(0, "--");
        }
        c_args.emplace_back(a.c_str());
    }
    std::string placeholder = "binary";
    while (USAGE.find("binary") != std::string::npos) {
        USAGE.replace(USAGE.find("binary"), placeholder.length(), argv[0]);
    }
    options_description od(USAGE);
    od.add_options()("expert", "specify if you are expert")
                    ("auto_enable", value<bool>(), "set auto_enable true/false")
                    ("steer_enable", value<bool>(), "set steer_enable true/false")
                    ("speed_enable", value<bool>(), "set speed_enable true/false")
                    ("gear_enable", value<bool>(), "set gear_enable true/false")
                    ("throttle_enable", value<bool>(), "set throttle_enable true/false")
                    ("brake_enable", value<bool>(), "set brake_enable true/false")
                    ("park_enable", value<bool>(), "set park_enable true/false")
                    ("ecu_send_on", value<bool>(), "set ecu_send_on true/false")
                    ("help,h", "show help information");
    try {
        store(command_line_parser(static_cast<int>(c_args.size()), c_args.data())
        .options(od)
        .style(command_line_style::unix_style | command_line_style::allow_long_disguise)
        .run(), vm);
        notify(vm);
    } catch (std::exception &e) {
        fmt::print("input arguments illegal, read instructions as following:\n");
        std::cout << od << std::endl;
        fmt::print("{}\n", e.what());
        return false;
    }
    if (vm.count("help")) { std::cout << od << std::endl; return false; }
    return true;
}

#define command_handle(KEY) \
    if (vm.count(#KEY)) { \
        command.mutable_markers()->mutable_##KEY()->set_value(vm[#KEY].as<bool>()); \
        fmt::print("set " #KEY " to {}\n", vm[#KEY].as<bool>()); \
        ++command_count; \
    }

#define print_response(KEY) \
    if (response.markers().has_##KEY()) { \
        fmt::print("response " #KEY ": {}\n", response.markers().KEY().value()); \
    }

int main(int argc, char **argv) {
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::undefined);
    if (not Config::Load()) {
        fmt::print("config load error.\n");
        return 0;
    }
    const auto command_response_timeout_ms = static_cast<int>(autonomous_config.communication["command_response_timeout"].as<double>(3.) * 1000.);

    boost::asio::io_service io_context{};
    udp_communication::UDPCommunication udp{};

    std::atomic_bool response_received = false;

    if (not udp.Init(io_context,
                     Config::command_client_host, Config::command_client_port,
                     Config::command_server_host, Config::command_server_port,
                     [&](boost::system::error_code ec, std::size_t size) {
        if (ec or size == 0) {
//            fmt::print("receive response error: no data.\n");
            return;
        }
        autonomous_proto::CommunicationCommand_Response response{};
        if (not response.ParseFromArray(udp.recv_buffer, static_cast<int>(size))) {
            fmt::print("parse response error.\n");
            return;
        }
        fmt::print("\n"
                   "-------------\n"
                   "response mode only represent current mode command in communication_utilities\n"
                   "it does not mean actual mode\n"
                   "since mode change may need some time depends on platform\n"
                   "\n");
        print_response(auto_enable)
        print_response(steer_enable)
        print_response(speed_enable)
        print_response(gear_enable)
        print_response(throttle_enable)
        print_response(brake_enable)
        print_response(park_enable)
        print_response(ecu_send_on)
        response_received = true;
    })) {
        fmt::print("udp init error.\n");
        return 0;
    }
    if (not set_program_options(argc, argv)) { return 0; }
    if (vm.count("expert")) {
        if (not vm.count("ecu_send_on") and
            not vm.count("steer_enable") and
            not vm.count("speed_enable") and
            not vm.count("gear_enable") and
            not vm.count("throttle_enable") and
            not vm.count("brake_enable") and
            not vm.count("park_enable")) {
            fmt::print("command rules must be followed.\n");
            fmt::print("nothing will be done since you obey the rules.\n");
            return 0;
        }
    }
    int command_count = 0;
    autonomous_proto::CommunicationCommand_Command command{};
    fmt::print("-------------\n");
    command_handle(auto_enable)
    if (vm.count("expert")) {
        command_handle(steer_enable)
        command_handle(speed_enable)
        command_handle(gear_enable)
        command_handle(throttle_enable)
        command_handle(brake_enable)
        command_handle(park_enable)
        command_handle(ecu_send_on)
    }

    std::vector<uint8_t> command_data(command.ByteSizeLong());
    command.SerializeToArray(command_data.data(), static_cast<int>(command_data.size()));

    udp.Recv();
    auto t = std::thread([&](){ io_context.run(); });

    udp.socket->send_to(boost::asio::buffer(command_data), udp.remote_endpoint);
    auto send_time_ns = get_now_ns();

    while (not response_received and duration_check(send_time_ns, command_response_timeout_ms)) {
        usleep(100000);
    }
    if (not response_received) {
        fmt::print("receive response timeout.\n");
    }

    udp.Stop();
    io_context.stop();
    if (t.joinable()) { t.join(); }

    return 0;
}

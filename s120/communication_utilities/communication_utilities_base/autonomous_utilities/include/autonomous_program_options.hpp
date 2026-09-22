#ifndef AUTONOMOUS_PROGRAM_OPTIONS_HPP
#define AUTONOMOUS_PROGRAM_OPTIONS_HPP

#include <boost/program_options.hpp>
#include <iostream>
#include "console_display.hpp"

class AutonomousProgramOptions {
public:
    boost::program_options::variables_map vm{};
    std::shared_ptr<boost::program_options::options_description> od{nullptr};
    boost::program_options::positional_options_description pod{};

    explicit AutonomousProgramOptions(char **argv, std::string USAGE = "") {
        using namespace boost::program_options;
        if (not argv or not argv[0]) {
            yellow_print("invalid argv[0] for program options\n");
            exit(1);
        }
        const std::string program_name = argv[0];
        const std::string placeholder = "binary";
        auto pos = USAGE.find(placeholder);
        while (pos != std::string::npos) {
            USAGE.replace(pos, placeholder.length(), program_name);
            pos = USAGE.find(placeholder, pos + program_name.length());
        }
        od = std::make_shared<options_description>(USAGE);
    }

    void ParseWithoutPod(const int argc, char **argv) {
        using namespace boost::program_options;
        try {
            store(command_line_parser(argc, argv)
                  .options(*od)
                  .style(command_line_style::unix_style | command_line_style::allow_long_disguise)
                  .allow_unregistered()
                  .run(), vm);
            notify(vm);
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while parsing program options\n");
            std::cout << od << std::endl;
            exit(1);
        }
    }

    void Parse(const int argc, char **argv) {
        using namespace boost::program_options;
        try {
            store(command_line_parser(argc, argv)
                  .options(*od)
                  .positional(pod)
                  .style(command_line_style::unix_style | command_line_style::allow_long_disguise)
                  .run(), vm);
            notify(vm);
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while parsing program options\n");
            std::cout << od << std::endl;
            exit(1);
        }
    }

    void PrintHelp() const {
        std::cout << od << std::endl;
    }
};

#endif //AUTONOMOUS_PROGRAM_OPTIONS_HPP

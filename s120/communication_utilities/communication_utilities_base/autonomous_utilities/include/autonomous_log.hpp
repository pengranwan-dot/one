#ifndef MOTION_CONTROL_LOG_HPP
#define MOTION_CONTROL_LOG_HPP

#ifndef SPDLOG_HEADER_ONLY
#define SPDLOG_HEADER_ONLY
#endif
#define SPDLOG_ACTIVE_LEVEL SPDLOG_LEVEL_TRACE

#include <fstream>
#include <boost/filesystem.hpp>
#include <fmt/chrono.h>
#include <spdlog/spdlog.h>
#include <spdlog/async.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/sinks/basic_file_sink.h>
#include "autonomous_config.hpp"
#include "console_display.hpp"

class AutonomousLog {
public:
    boost::filesystem::path log_file_path{};
    std::shared_ptr<spdlog::sinks::stdout_color_sink_mt> console_sink{nullptr};
    std::shared_ptr<spdlog::sinks::basic_file_sink_mt> file_sink{nullptr};
    std::shared_ptr<spdlog::async_logger> default_logger{nullptr};

    static auto Level(const std::string &level_name) {
        static const std::unordered_map<std::string, spdlog::level::level_enum> level_map = {
            {"trace", spdlog::level::trace},
            {"debug", spdlog::level::debug},
            {"info", spdlog::level::info},
            {"warn", spdlog::level::warn},
            {"err", spdlog::level::err},
            {"error", spdlog::level::err},
            {"critical", spdlog::level::critical},
            {"off", spdlog::level::off}
        };
        const auto iter = level_map.find(level_name);
        return iter != level_map.end() ? iter->second : spdlog::level::off;
    }

    void SetLogFilePath(const std::string &log_contained_folder = "") {
        boost::filesystem::path path{"/tmp/autonomous_log"};
        path /= log_contained_folder;
        if (not boost::filesystem::exists(path) or not boost::filesystem::is_directory(path)) {
            if (not boost::filesystem::create_directories(path)) {
                yellow_print("create log directory: " + path.string() + " failed\n");
                exit(1);
            }
        }
        std::ifstream cmdline("/proc/self/cmdline");
        std::string cmdline_full_path{};
        std::getline(cmdline, cmdline_full_path, '\0');
        boost::filesystem::path cmdline_path(cmdline_full_path);
        log_file_path = path / fmt::format("{:%Y_%m_%d_%H_%M_%S}_{}",
                                             fmt::localtime(std::time(nullptr)),
                                             cmdline_path.filename().string());
    }

    void Init(const spdlog::level::level_enum &log_console_level = spdlog::level::off,
              const spdlog::level::level_enum &log_file_level = spdlog::level::off,
              const std::string &log_contained_folder = "") {
        SetLogFilePath(log_contained_folder);
        spdlog::init_thread_pool(8192, 1);
        console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
        file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(log_file_path.string(), true);
        console_sink->set_level(log_console_level);
        file_sink->set_level(log_file_level);
        // %^[%L]%$ [%E.%F] [%s:%#] [%!] [%m-%d %T.%e] %v
        console_sink->set_pattern("%^[%L]%$ [%T.%e] %v");
        file_sink->set_pattern("[%L] [%E.%F] [%m-%d %T.%e] %v");
        default_logger = std::make_shared<spdlog::async_logger>("default_logger",
                                                                spdlog::sinks_init_list{file_sink, console_sink},
                                                                spdlog::thread_pool(),
                                                                spdlog::async_overflow_policy::overrun_oldest);
        default_logger->set_level(file_sink->level() > console_sink->level() ? console_sink->level() : file_sink->level());
        spdlog::set_default_logger(default_logger);
    }
    void Init(const YAML::Node &node) {
        const auto console_level = Level(AutonomousConfig::GetLogConsoleLevel(node));
        const auto file_level = Level(AutonomousConfig::GetLogFileLevel(node));
        Init(console_level, file_level, autonomous_config.log_contained_folder);
    }

    static void Shutdown() {
        spdlog::shutdown();
    }
};

inline AutonomousLog autonomous_log{};

#endif //MOTION_CONTROL_LOG_HPP

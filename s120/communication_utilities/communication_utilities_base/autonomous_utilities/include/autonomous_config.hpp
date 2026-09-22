#ifndef AUTONOMOUS_CONFIG_AUTONOMOUS_CONFIG_HPP
#define AUTONOMOUS_CONFIG_AUTONOMOUS_CONFIG_HPP

#include <optional>
#include <yaml-cpp/yaml.h>
#include <boost/filesystem.hpp>
#include <fmt/fmt.h>
#include "autonomous_program_options.hpp"

inline auto merge_config_node(const YAML::Node& base, const YAML::Node& advance) {
    if (not base or not advance) {
        if (base) { return YAML::Clone(base); }
        if (advance) { return YAML::Clone(advance); }
        return YAML::Node{};
    }
    if (base.IsNull() or advance.IsNull()) {
        if (not base.IsNull()) { return YAML::Clone(base); }
        if (not advance.IsNull()) { return YAML::Clone(advance); }
        return YAML::Node{};
    }
    if (not base.IsMap() or not advance.IsMap()) {
        return YAML::Clone(advance);
    }
    auto merge = YAML::Clone(base);
    for (const auto &node : advance) {
        const auto key = node.first.as<std::string>();
        if (not merge[key]) {
            merge[key] = node.second;
            continue;
        }
        merge[key] = merge_config_node(merge[node.first.as<std::string>()], node.second);
    }
    return merge;
}

inline auto get_config_node(const boost::filesystem::path &path) {
    if (not boost::filesystem::exists(path)) {
        return YAML::Node{};
    }
    if (not boost::filesystem::is_regular_file(path)) {
        yellow_print("config: " + path.string() + " is not a regular file\n");
        exit(1);
    }
    return YAML::LoadFile(path.string());
}

/// config logic
/// commander or test_commander if enable_test
/// if value of key(entrypoint) exists, replace the commander
/// check target, command line set target take precedence over target config
/// if target is not empty, replace the commander
class AutonomousConfig {
public:
    enum class Mode {
        free = -1,
        unknown = 0,
        normal = 1,
        control = 2,
        copycat = 3,
        copycat_control = 4,
    };
    enum class Module {
        undefined = -1,
        unknown = 0,
        motion_control = 1,
        communication_utilities = 2,
        local_roadnet = 3,
        artisan_sync = 4,
        copycat = 5,
        msg_converter = 6,
    };
    [[nodiscard]] static std::string mode_str(const Mode &in_mode) {
        switch (in_mode) {
            case Mode::free:
                return "free";
            case Mode::unknown:
                return "unknown";
            case Mode::normal:
                return "normal";
            case Mode::control:
                return "control";
            case Mode::copycat:
                return "copycat";
            case Mode::copycat_control:
                return "copycat_control";
        }
        return "unknown";
    }
    [[nodiscard]] static std::string module_str(const Module &module) {
        switch (module) {
            case Module::undefined:
                return "undefined";
            case Module::unknown:
                return "unknown";
            case Module::motion_control:
                return "motion_control";
            case Module::communication_utilities:
                return "communication_utilities";
            case Module::local_roadnet:
                return "local_roadnet";
            case Module::artisan_sync:
                return "artisan_sync";
            case Module::copycat:
                return "copycat";
            case Module::msg_converter:
                return "msg_converter";
        }
        return "unknown";
    }

    std::unordered_map<Module, bool> normal_mode_modules {
            {Module::undefined, true},
            {Module::motion_control, true},
            {Module::communication_utilities, true},
            {Module::local_roadnet, false},
            {Module::artisan_sync, false},
            {Module::copycat, false},
            {Module::msg_converter, true},
    };
    std::unordered_map<Module, bool> control_mode_modules {
            {Module::undefined, true},
            {Module::motion_control, true},
            {Module::communication_utilities, true},
            {Module::local_roadnet, true},
            {Module::artisan_sync, false},
            {Module::copycat, false},
            {Module::msg_converter, true},
    };
    std::unordered_map<Module, bool> copycat_mode_modules {
            {Module::undefined, true},
            {Module::motion_control, true},
            {Module::communication_utilities, true},
            {Module::local_roadnet, false},
            {Module::artisan_sync, true},
            {Module::copycat, true},
            {Module::msg_converter, true},
    };
    std::unordered_map<Module, bool> copycat_control_mode_modules {
            {Module::undefined, true},
            {Module::motion_control, true},
            {Module::communication_utilities, true},
            {Module::local_roadnet, true},
            {Module::artisan_sync, true},
            {Module::copycat, true},
            {Module::msg_converter, true},
    };
    std::unordered_map<Module, bool> free_mode_modules {
            {Module::undefined, true},
            {Module::motion_control, true},
            {Module::communication_utilities, true},
            {Module::local_roadnet, true},
            {Module::artisan_sync, true},
            {Module::copycat, true},
            {Module::msg_converter, true},
    };

    boost::filesystem::path ac_folder{};
    YAML::Node commander{};
    std::string entrypoint{};
    std::string target{};

    std::string platform{};
    boost::filesystem::path base_config_folder{};
    boost::filesystem::path config_folder{};
    Mode mode{Mode::unknown};
    std::unordered_map<Module, bool> mode_modules{};
    std::string log_contained_folder{};

    std::optional<int> domain_id{std::nullopt};
    std::string topic_prefix{};

    std::string vehicle_state_topic_name{};
    std::string navigation_topic_name{};
    std::string control_topic_name{};
    std::string local_path_topic_name{};
    std::string control_limits_topic_name{};
    std::string copycat_path_topic_name{};
    std::string navigation_path_topic_name{};

    YAML::Node communication{};
    YAML::Node control{};
    YAML::Node docker{};
    YAML::Node joystick{};
    YAML::Node msg_converter{};
    YAML::Node vehicle{};

    void SelectCommanderFile() {
        ac_folder = boost::filesystem::path(getenv("HOME")) / "autonomous/autonomous_config";
        try {
            commander = get_config_node(ac_folder / "commander.yaml");
            if (const auto test_commander = get_config_node(ac_folder / "test_commander.yaml");
                test_commander["enable_test"].as<bool>(false)) {
                commander = YAML::Clone(test_commander);
                yellow_print(""
                             "----------------------\n"
                             "test commander enabled\n"
                             "----------------------\n");
                sleep(1);
            }
            if (const auto real_commander_str = commander["real_commander"].as<std::string>("");
                not real_commander_str.empty()) {
                auto real_commander_path = (ac_folder / real_commander_str).replace_extension("yaml");
                // always force complete path relative to 'ac_folder'
                // if (true or not boost::filesystem::exists(real_commander_path)) {
                //     real_commander_path = (ac_folder / "commanders" / real_commander_str).replace_extension("yaml");
                // }
                commander = get_config_node(real_commander_path);
            }
        } catch(std::exception& e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while select commander file\n");
            exit(1);
        }
    }
    void CheckEntrypoint() {
        entrypoint = commander["entrypoint"].as<std::string>("");
        if (entrypoint.empty()) {
            return;
        }
        if (not commander[entrypoint]) {
            yellow_print("entrypoint is defined in commander while corresponding config entry not defined\n");
            exit(1);
        }
        commander = commander[entrypoint];
    }
    void CheckTarget(const int argc, char **argv) {
        target = commander["target"].as<std::string>("");
        AutonomousProgramOptions apo(argv);
        apo.od->add_options()("target", boost::program_options::value<std::string>()->default_value(""));
        apo.ParseWithoutPod(argc, argv);
        try {
            if (const auto cli_target = apo.vm["target"].as<std::string>();
                not cli_target.empty()) {
                target = cli_target;
            }
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while handle cli target\n");
            exit(1);
        }
        if (target.empty()) {
            return;
        }
        if (not commander[target]) {
            yellow_print("seek for target: " + target + "failed in commander\n");
            exit(1);
        }
        commander = commander[target];
    }
    void HandleCommander() {
        auto handle_platform = [&]() {
            platform = commander["platform"].as<std::string>("");
            if (platform.empty()) {
                yellow_print("platform is empty\n");
                exit(1);
            }
        };
        auto handle_config_folder = [&]() {
            base_config_folder = ac_folder / ".base";
            if (const auto base_config_folder_str = commander["base_config_folder"].as<std::string>("");
                not base_config_folder_str.empty()) {
                base_config_folder = ac_folder / base_config_folder_str;
            }
            // if (not boost::filesystem::exists(base_config_folder) || not boost::filesystem::is_directory(base_config_folder)) {
            //     yellow_print("base config folder corrupt\n");
            //     exit(1);
            // }
            config_folder = commander["config_folder"].as<std::string>("");
            config_folder = [&]() {
                if (config_folder.string()[0] == '~') {
                    return boost::filesystem::path(getenv("HOME")) / config_folder.string().substr(1);
                }
                if (config_folder.string()[0] != '/') {
                    return ac_folder / config_folder;
                }
                return config_folder;
            }();
            if (not boost::filesystem::exists(config_folder) || not boost::filesystem::is_directory(config_folder)) {
                yellow_print("config folder: " + config_folder.string() + " is not a valid path\n");
                exit(1);
            }
        };
        auto handle_mode = [&]() {
            if (const auto mode_str = commander["mode"].as<std::string>("normal");
                mode_str == "normal") {
                mode = Mode::normal;
                mode_modules = normal_mode_modules;
            } else if (mode_str == "control") {
                mode = Mode::control;
                mode_modules = control_mode_modules;
            } else if (mode_str == "copycat") {
                mode = Mode::copycat;
                mode_modules = copycat_mode_modules;
            } else if (mode_str == "copycat_control") {
                mode = Mode::copycat_control;
                mode_modules = copycat_control_mode_modules;
            } else if (mode_str == "free") {
                mode = Mode::free;
                mode_modules = free_mode_modules;
            } else {
                mode = Mode::unknown;
                yellow_print("unknown mode\n");
                exit(1);
            }
        };
        auto handle_log_contained_folder = [&]() {
            log_contained_folder = commander["log_contained_folder"].as<std::string>("");
        };
        auto handle_domain_id = [&]() {
            if (commander["domain_id"]) {
                domain_id = commander["domain_id"].as<int>(0);
            }
        };
        auto handle_topic_prefix = [&]() {
            topic_prefix = commander["topic_prefix"].as<std::string>("");
        };
        auto handle_topic_name = [&]() {
            const boost::filesystem::path path{topic_prefix};
            vehicle_state_topic_name = commander["vehicle_state_topic_name"].as<std::string>("vehicle_state");
            vehicle_state_topic_name = (path / vehicle_state_topic_name).string();
            navigation_topic_name = commander["navigation_topic_name"].as<std::string>("navigation");
            navigation_topic_name = (path / navigation_topic_name).string();
            control_topic_name = commander["control_topic_name"].as<std::string>("control");
            control_topic_name = (path / control_topic_name).string();
            local_path_topic_name = commander["local_path_topic_name"].as<std::string>("local_path");
            local_path_topic_name = (path / local_path_topic_name).string();
            control_limits_topic_name = commander["control_limits_topic_name"].as<std::string>("control_limits");
            control_limits_topic_name = (path / control_limits_topic_name).string();
            copycat_path_topic_name = commander["copycat_path_topic_name"].as<std::string>("copycat_path");
            copycat_path_topic_name = (path / copycat_path_topic_name).string();
            navigation_path_topic_name = commander["navigation_path_topic_name"].as<std::string>("navigation_path");
            navigation_path_topic_name = (path / navigation_path_topic_name).string();
        };
        try {
            handle_platform();
            handle_config_folder();
            handle_mode();
            handle_log_contained_folder();
            handle_domain_id();
            handle_topic_prefix();
            handle_topic_name();
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while handle commander\n");
            exit(1);
        }
    }
    void CheckSelfRun(const Module &self_module = Module::undefined) {
        if (mode_modules[self_module]) {
            return;
        }
        yellow_print("module: " + module_str(self_module) + " should not run in this configuration\n");
        exit(1);
    }
    void GetConfigs() {
        auto get_config = [&](const std::string &config_name) {
            const auto base_path = (base_config_folder / config_name).replace_extension("yaml");
            const auto advance_path = (config_folder / config_name).replace_extension("yaml");
            return merge_config_node(get_config_node(base_path), get_config_node(advance_path));
        };
        try {
            communication = get_config("communication_config");
            control = get_config("control_config");
            docker = get_config("docker_config");
            joystick = get_config("joystick_config");
            msg_converter = get_config("msg_converter_config");
            vehicle = get_config("vehicle_config");
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while getting config\n");
            exit(1);
        }
    }

    void Init(const int argc, char **argv, const Module &self_module) {
        SelectCommanderFile();
        CheckEntrypoint();
        CheckTarget(argc, argv);
        HandleCommander();
        CheckSelfRun(self_module);
        GetConfigs();
    }

    AutonomousConfig() = default;
    AutonomousConfig(const int argc, char **argv, const Module &self_module) {
        Init(argc, argv, self_module);
    }

    static auto GetLogConsoleLevel(const YAML::Node &node) {
        try {
            return node["log_console_level"].as<std::string>("off");
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while getting log console level\n");
            exit(1);
        }
    }
    static auto GetLogFileLevel(const YAML::Node &node) {
        try {
            return node["log_file_level"].as<std::string>("off");
        } catch (std::exception &e) {
            yellow_print(e.what() + std::string("\n"));
            yellow_print("something went wrong while getting log file level\n");
            exit(1);
        }
    }
};

inline AutonomousConfig autonomous_config{};

#endif //AUTONOMOUS_CONFIG_AUTONOMOUS_CONFIG_HPP

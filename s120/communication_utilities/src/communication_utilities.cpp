#include "autonomous_config.hpp"
#include "autonomous_log.hpp"
#include "autonomous_version.hpp"

int main(int argc, char **argv) {
    version_printer(argc, argv);
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::communication_utilities);
    const std::string executable = "communication_utilities_" + autonomous_config.platform;
    execvp(executable.c_str(), argv);
    fmt::print("execvp error: {}\n", strerror(errno));
    return 0;
}

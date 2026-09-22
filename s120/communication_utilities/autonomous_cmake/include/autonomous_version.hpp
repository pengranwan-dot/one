#ifndef AUTONOMOUS_VERSION_HPP
#define AUTONOMOUS_VERSION_HPP

#include <iostream>
#include "version.hpp"

inline void version_printer(int argc, char **argv) {
    if (argc == 2 && std::string(argv[1]) == "--version") {
        std::cout << "Version: " << PROJECT_VERSION << std::endl;
        std::cout << "Build Date: " << BUILD_DATE << std::endl;
        exit(0);
    }
}

#endif //AUTONOMOUS_VERSION_HPP

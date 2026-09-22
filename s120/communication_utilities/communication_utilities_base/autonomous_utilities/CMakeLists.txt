cmake_minimum_required(VERSION 3.10)
project(autonomous_utilities)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(yaml-cpp-0.8.0)

# Eigen3
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
if(Eigen3_FOUND)
    message(STATUS "Eigen3 found!")
    message(STATUS "Found Eigen3 version: ${Eigen3_VERSION}")
else()
    message(FATAL_ERROR "Eigen3 not found!")
endif()

# Boost
find_package(Boost REQUIRED COMPONENTS system thread filesystem program_options)
if(Boost_FOUND)
    message(STATUS "Boost found!")
    message(STATUS "Found Boost version: ${Boost_VERSION}")
    message(STATUS "Found Boost include dirs: ${Boost_INCLUDE_DIRS}")
    message(STATUS "Found Boost libraries: ${Boost_LIBRARIES}")
else()
    message(FATAL_ERROR "Boost not found!")
endif()

#set(CMAKE_FIND_LIBRARY_SUFFIXES ".a")
#find_library(yaml-cpp_LIBRARIES NAMES yaml-cpp)
#set(CMAKE_FIND_LIBRARY_SUFFIXES ".so;.a")

add_library(autonomous_utilities INTERFACE)

#target_compile_definitions(autonomous_utilities INTERFACE SPDLOG_HEADER_ONLY)

target_include_directories(autonomous_utilities INTERFACE
        include/spdlog
        include
        ${Boost_INCLUDE_DIRS}
)

target_link_libraries(autonomous_utilities INTERFACE
        Eigen3::Eigen
#        ${yaml-cpp_LIBRARIES}
        yaml-cpp::yaml-cpp
        ${Boost_LIBRARIES}
)

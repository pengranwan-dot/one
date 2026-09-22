cmake_minimum_required(VERSION 3.14)
project(autoware_vehicle_bridge VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(AUTOWARE_ENABLE_DEBIAN_SHLIBDEPS
  "Run dpkg-shlibdeps while generating the Debian package" OFF)

# The Debian package is relocatable only at the package-root level.  Keep the
# two applications isolated below /opt/autoware so they can be installed and
# upgraded independently.
set(AUTOWARE_PACKAGE_PREFIX "/opt/autoware" CACHE PATH
  "Root directory used by the generated Debian package")
set(AUTOWARE_BRIDGE_PACKAGE_PREFIX
  "${AUTOWARE_PACKAGE_PREFIX}/${PROJECT_NAME}")
set(AUTOWARE_BRIDGE_CONFIG_FILE
  "${AUTOWARE_BRIDGE_PACKAGE_PREFIX}/share/${PROJECT_NAME}/config/msg_converter_config.yaml")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(autoware_control_msgs REQUIRED)
find_package(autoware_adapi_v1_msgs REQUIRED)
find_package(autoware_vehicle_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tier4_vehicle_msgs REQUIRED)

set(
  COMMUNICATION_UTILITIES_BASE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../communication_utilities/communication_utilities_base"
  CACHE PATH "Path to communication_utilities_base"
)

if(NOT EXISTS "${COMMUNICATION_UTILITIES_BASE_DIR}/autonomous_utilities/CMakeLists.txt")
  message(FATAL_ERROR "communication_utilities_base not found at: ${COMMUNICATION_UTILITIES_BASE_DIR}")
endif()

if(NOT TARGET communication_utilities_base)
  add_subdirectory(
    "${COMMUNICATION_UTILITIES_BASE_DIR}/autonomous_utilities"
    "${CMAKE_BINARY_DIR}/cu_autonomous_utilities"
  )
  add_subdirectory(
    "${COMMUNICATION_UTILITIES_BASE_DIR}/autonomous_proto"
    "${CMAKE_BINARY_DIR}/cu_autonomous_proto"
  )
  add_subdirectory(
    "${COMMUNICATION_UTILITIES_BASE_DIR}/mw_api"
    "${CMAKE_BINARY_DIR}/cu_mw_api"
  )

  find_package(Boost REQUIRED COMPONENTS filesystem system thread program_options)

  add_library(communication_utilities_base INTERFACE)
  target_include_directories(communication_utilities_base INTERFACE
    "${COMMUNICATION_UTILITIES_BASE_DIR}/game_of_thrones/include"
    "${COMMUNICATION_UTILITIES_BASE_DIR}/include"
    "${COMMUNICATION_UTILITIES_BASE_DIR}/autonomous_utilities/include"
  )
  target_link_libraries(communication_utilities_base INTERFACE
    autonomous_utilities
    autonomous_proto
    mw_api
    Boost::filesystem
    Boost::system
    Boost::thread
    Boost::program_options
  )
endif()

file(GLOB AUTONOMOUS_PROTO_SRCS
  "${COMMUNICATION_UTILITIES_BASE_DIR}/autonomous_proto/proto/cpp_out/*.pb.cc"
)

add_executable(${PROJECT_NAME}_node
  src/main.cpp
  src/vehicle_bridge_node.cpp
)

target_include_directories(${PROJECT_NAME}_node PRIVATE
  include
  "${COMMUNICATION_UTILITIES_BASE_DIR}/include"
  "${COMMUNICATION_UTILITIES_BASE_DIR}/game_of_thrones/include"
  "${COMMUNICATION_UTILITIES_BASE_DIR}/autonomous_utilities/include"
)

target_compile_definitions(${PROJECT_NAME}_node PRIVATE
  AUTOWARE_VEHICLE_BRIDGE_CONFIG_FILE="${AUTOWARE_BRIDGE_CONFIG_FILE}"
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  std_msgs
  autoware_control_msgs
  autoware_adapi_v1_msgs
  autoware_vehicle_msgs
  builtin_interfaces
  tier4_vehicle_msgs
)

target_link_libraries(${PROJECT_NAME}_node
  communication_utilities_base
)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_shift_interlock test/test_shift_interlock.cpp)
  target_include_directories(test_shift_interlock PRIVATE include)
  add_test(NAME shift_interlock COMMAND test_shift_interlock)
endif()

if(AUTONOMOUS_PROTO_SRCS)
  target_sources(${PROJECT_NAME}_node PRIVATE ${AUTONOMOUS_PROTO_SRCS})
else()
  message(WARNING "autonomous_proto .pb.cc files not found. Configure communication_utilities_base first.")
endif()

install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

# ament installs files relative to CMAKE_INSTALL_PREFIX.  CPack applies this
# separate prefix while assembling the .deb, so the package contains
# /opt/autoware/autoware_vehicle_bridge/... without changing the ROS build
# environment used to compile the target.
set(CPACK_GENERATOR "DEB")
set(CPACK_PACKAGE_NAME "autoware-vehicle-bridge")
set(CPACK_DEBIAN_PACKAGE_NAME "autoware-vehicle-bridge")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Autoware Maintainers <maintainers@autoware.org>")
set(CPACK_DEBIAN_PACKAGE_DESCRIPTION
  "Autoware vehicle bridge with statically linked Protobuf")
set(CPACK_DEBIAN_PACKAGE_SECTION "misc")
if (AUTOWARE_ENABLE_DEBIAN_SHLIBDEPS)
  find_program(_AUTOWARE_FILE_COMMAND file)
  find_program(_AUTOWARE_DPKG_SHLIBDEPS_COMMAND dpkg-shlibdeps)
endif()
if (AUTOWARE_ENABLE_DEBIAN_SHLIBDEPS AND
    _AUTOWARE_FILE_COMMAND AND _AUTOWARE_DPKG_SHLIBDEPS_COMMAND)
  set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
else()
  set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS OFF)
endif()
set(CPACK_PACKAGE_VENDOR "Autoware")
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_PACKAGE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(CPACK_PACKAGE_FILE_NAME
  "autoware-vehicle-bridge_${PROJECT_VERSION}_${CMAKE_SYSTEM_PROCESSOR}")
set(CPACK_PACKAGING_INSTALL_PREFIX "${AUTOWARE_BRIDGE_PACKAGE_PREFIX}")
set(CPACK_OUTPUT_FILE_PREFIX "${CMAKE_BINARY_DIR}/packages")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/packages")
include(CPack)

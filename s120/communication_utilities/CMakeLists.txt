cmake_minimum_required(VERSION 3.10)
project(communication_utilities VERSION 2.2.5)

# Keep Debian package generation independent of the optional dpkg-shlibdeps
# tooling.  Protobuf is statically linked; the target system already provides
# the ROS/Boost runtime dependencies.
option(AUTOWARE_ENABLE_DEBIAN_SHLIBDEPS
        "Run dpkg-shlibdeps while generating the Debian package" OFF)

include(autonomous_cmake/autonomous.cmake)
add_subdirectory(autonomous_cmake)

find_package(fastcdr QUIET)
find_package(fastrtps QUIET)

add_subdirectory(communication_utilities_base)

add_executable(communication_command
        src/communication_command.cpp
)
autonomous_set_target(communication_command)
autonomous_print_target_info(communication_command)
target_link_libraries(communication_command PRIVATE
        communication_utilities_base
)
install(TARGETS communication_command
        RUNTIME DESTINATION bin
        COMPONENT app
)

add_executable(communication_utilities
        src/communication_utilities.cpp
)
autonomous_set_target(communication_utilities)
autonomous_print_target_info(communication_utilities)
target_link_libraries(communication_utilities PRIVATE
        autonomous_version
        autonomous_utilities
)
install(TARGETS communication_utilities
        RUNTIME DESTINATION bin
        COMPONENT app
)

add_executable(s120c_body_controller
        src/s120c_body_controller.cpp
        platform/s120c/src/ucan_dbc_v3_21.c
)
autonomous_set_target(s120c_body_controller)
autonomous_print_target_info(s120c_body_controller)
target_include_directories(s120c_body_controller PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/platform/s120c/include
        ${Boost_INCLUDE_DIRS}
)
target_link_libraries(s120c_body_controller PRIVATE
        communication_utilities_base
        autonomous_utilities
        autonomous_proto
        mw_api
        ${Boost_LIBRARIES}
)
install(TARGETS s120c_body_controller
        RUNTIME DESTINATION bin
        COMPONENT app
)

set(PLATFORM_ADDED FALSE CACHE BOOL "PLATFORM_ADDED init value" FORCE)
function(add_platform_executable platform_name)
    if (PLATFORM_ADDED)
#        message(FATAL_ERROR "add_platform_executable can only be called once!")
    endif()
    set(PLATFORM_ADDED TRUE CACHE BOOL "PLATFORM_ADDED" FORCE)
    file(GLOB_RECURSE PLATFORM_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/platform/${platform_name}/src/*.cpp)
    file(GLOB_RECURSE PLATFORM_C_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/platform/${platform_name}/src/*.c)
    add_executable(communication_utilities_${platform_name}
            ${PLATFORM_SOURCES}
            ${PLATFORM_C_SOURCES}
    )
    autonomous_set_target(communication_utilities_${platform_name})
    autonomous_print_target_info(communication_utilities_${platform_name})
    target_include_directories(communication_utilities_${platform_name} PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/game_of_thrones/include
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/platform/${platform_name}/include
            ${Boost_INCLUDE_DIRS}
    )
    target_link_libraries(communication_utilities_${platform_name} PRIVATE
            communication_utilities_base
            autonomous_utilities
            autonomous_proto
            mw_api
            ${Boost_LIBRARIES}
    )
    install(TARGETS communication_utilities_${platform_name}
            RUNTIME DESTINATION bin
            COMPONENT app
    )

    message(STATUS
            "Installing platform executable communication_utilities_${platform_name} to bin")

endfunction()

# NOTICE: add_platform_executable can only be called once!
# NOTICE: this means that only one platform can be built at a time
# NOTICE: uncomment the platform you want to build, or add your own platform
#add_platform_executable(yhs_fr07)
#add_platform_executable(yhs_fr09)
#add_platform_executable(warrior_crossing_obstacles)
#add_platform_executable(xinxiang_fr07)
#add_platform_executable(cw45)
#add_platform_executable(yc0145)
#add_platform_executable(nissan_z9)
add_platform_executable(haima_w10)
#add_platform_executable(zbzn_2506)
#add_platform_executable(zcw01)
#add_platform_executable(c90)
#add_platform_executable(agz_dy)
#add_platform_executable(agz_fs)
#add_platform_executable(s120c)

if (NOT TARGET communication_utilities_haima_w10)
    message(FATAL_ERROR "HAIMA_W10 executable target communication_utilities_haima_w10 was not created")
endif()

# Debian packaging is configured here instead of inside the platform helper so
# every executable installed above is part of the same package.  Keep shared
# library dependency scanning opt-in: minimal build images may not provide the
# `file`/`dpkg-shlibdeps` utilities, and Protobuf itself is statically linked.
set(AUTOWARE_PACKAGE_PREFIX "/opt/autoware" CACHE PATH
        "Root directory used by the generated Debian package")
set(CPACK_PACKAGING_INSTALL_PREFIX
        "${AUTOWARE_PACKAGE_PREFIX}/communication_utilities")
set(CPACK_GENERATOR "DEB")
set(CPACK_PACKAGE_NAME "communication-utilities")
set(CPACK_DEBIAN_PACKAGE_NAME "communication-utilities")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER
        "Autoware Maintainers <maintainers@autoware.org>")
set(CPACK_DEBIAN_PACKAGE_DESCRIPTION
        "S120 vehicle communication utilities with statically linked Protobuf")
set(CPACK_DEBIAN_PACKAGE_SECTION "utils")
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
        "communication-utilities_${PROJECT_VERSION}_${CMAKE_SYSTEM_PROCESSOR}")
set(CPACK_OUTPUT_FILE_PREFIX "${CMAKE_BINARY_DIR}/packages")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/packages")
set(CPACK_DEB_COMPONENT_INSTALL ON)
set(CPACK_COMPONENTS_ALL app)
set(CPACK_COMPONENTS_ALL_IN_ONE_PACKAGE ON)
include(CPack)
#add_platform_executable(bj_clean)


# ------------------------------------------------------------------------------
# NOTICE: do not put any code after this check
# NOTICE: add_platform_executable should be called before this check
if (NOT PLATFORM_ADDED)
    message(WARNING "add_platform_executable was not called!")
endif()
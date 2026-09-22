cmake_minimum_required(VERSION 3.10)
project(communication_utilities_base)

add_subdirectory(autonomous_utilities)
add_subdirectory(autonomous_proto)
add_subdirectory(mw_api)

add_library(communication_utilities_base INTERFACE)
target_include_directories(communication_utilities_base INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/game_of_thrones/include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${Boost_INCLUDE_DIRS}
)
target_link_libraries(communication_utilities_base INTERFACE
        autonomous_utilities
        autonomous_proto
        mw_api
        ${Boost_LIBRARIES}
)

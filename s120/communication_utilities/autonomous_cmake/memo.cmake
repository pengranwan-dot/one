# General code for autonomous project, uncomment to enable debug mode
include(autonomous_cmake/autonomous.cmake)
#set(CMAKE_BUILD_TYPE DEBUG)

set(TARGET target)
target_compile_options(${TARGET} PRIVATE -O3)
target_compile_options(${TARGET} PRIVATE -g0)
target_compile_options(${TARGET} PRIVATE -DNDEBUG)
target_compile_options(${TARGET} PRIVATE -ffunction-sections -fdata-sections)
target_link_libraries(${TARGET} PRIVATE "-Wl,--gc-sections")
target_link_libraries(${TARGET} PRIVATE "-Wl,--strip-all")
target_link_libraries(${TARGET} PRIVATE "-flto")

# Boost
find_package(Boost REQUIRED COMPONENTS filesystem system thread program_options)
if(Boost_FOUND)
    message(STATUS "Boost found!")
    message(STATUS "Found Boost version: ${Boost_VERSION}")
    message(STATUS "Found Boost include dirs: ${Boost_INCLUDE_DIRS}")
    message(STATUS "Found Boost libraries: ${Boost_LIBRARIES}")
else()
    message(FATAL_ERROR "Boost not found!")
endif()

# Eigen3
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
if(Eigen3_FOUND)
    message(STATUS "Eigen3 found!")
    message(STATUS "Found Eigen3 version: ${Eigen3_VERSION}")
else()
    message(FATAL_ERROR "Eigen3 not found!")
endif()

# GeographicLib
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};/usr/share/cmake/geographiclib")
find_package(GeographicLib REQUIRED)
if(GeographicLib_FOUND)
    message(STATUS "GeographicLib found!")
    message(STATUS "Found GeographicLib include dirs: ${GeographicLib_INCLUDE_DIRS}")
    message(STATUS "Found GeographicLib libraries: ${GeographicLib_LIBRARIES}")
else()
    message(FATAL_ERROR "GeographicLib not found!")
endif()

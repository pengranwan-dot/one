cmake_minimum_required(VERSION 3.10)
project(autonomous_proto)

if (POLICY CMP0074)
    cmake_policy(SET CMP0074 NEW)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use the package config so that the compiler, headers and library all come
# from the same Protobuf installation.  The old FindProtobuf module can find
# the system 3.12 library even when a newer protoc is installed elsewhere.
set(Protobuf_ROOT "${Protobuf_ROOT}" CACHE PATH
        "Root of the Protobuf installation (or set PROTOBUF_ROOT)")
if (NOT Protobuf_ROOT AND DEFINED ENV{PROTOBUF_ROOT})
    set(Protobuf_ROOT "$ENV{PROTOBUF_ROOT}")
endif()
if (Protobuf_ROOT)
    list(PREPEND CMAKE_PREFIX_PATH "${Protobuf_ROOT}")
endif()

find_package(Protobuf 3.21.5 CONFIG REQUIRED)
if(Protobuf_FOUND)
    message(STATUS "Protobuf found!")
else()
    message(FATAL_ERROR "Protobuf not found!")
endif()

# The runtime is shipped inside the application DEBs.  Fail at configure time
# if the selected Protobuf package exports a shared library, otherwise the
# package would still depend on libprotobuf.so at runtime.
if (NOT TARGET protobuf::libprotobuf)
    message(FATAL_ERROR "Protobuf package does not provide protobuf::libprotobuf")
endif()
get_target_property(_protobuf_type protobuf::libprotobuf TYPE)
if (NOT _protobuf_type STREQUAL "STATIC_LIBRARY")
    message(FATAL_ERROR
            "Static Protobuf is required, but protobuf::libprotobuf has type '${_protobuf_type}'. "
            "Reinstall Protobuf with -Dprotobuf_BUILD_SHARED_LIBS=OFF.")
endif()
message(STATUS "Using static Protobuf target: protobuf::libprotobuf")
# Do not inherit a stale /usr/bin/protoc from CMake's cache.  The generated
# sources must be produced by the compiler belonging to the package above.
if (Protobuf_ROOT)
    set(_protobuf_prefix "${Protobuf_ROOT}")
elseif (Protobuf_DIR)
    get_filename_component(_protobuf_prefix
            "${Protobuf_DIR}/../../.." ABSOLUTE)
endif()
if (_protobuf_prefix AND EXISTS "${_protobuf_prefix}/bin/protoc")
    set(Protobuf_PROTOC_EXECUTABLE "${_protobuf_prefix}/bin/protoc"
            CACHE FILEPATH "Protobuf compiler" FORCE)
else()
    find_program(Protobuf_PROTOC_EXECUTABLE protoc REQUIRED)
endif()
message(STATUS "Using Protobuf Compiler: ${Protobuf_PROTOC_EXECUTABLE}")
message(STATUS "Using Protobuf Version: ${Protobuf_VERSION}")

set(PROTO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/proto)
file(GLOB_RECURSE PROTO_FILES ${PROTO_DIR}/*.proto)
message(STATUS "PROTO_FILES: ${PROTO_FILES}")

set(CPP_OUT_DIR ${PROTO_DIR}/cpp_out)
file(MAKE_DIRECTORY ${CPP_OUT_DIR})
foreach(proto_file IN LISTS PROTO_FILES)
    EXECUTE_PROCESS(COMMAND ${Protobuf_PROTOC_EXECUTABLE} --proto_path=${PROTO_DIR} --cpp_out=${CPP_OUT_DIR} ${proto_file})
endforeach()

set(PYTHON_OUT_DIR ${PROTO_DIR}/python_out)
file(MAKE_DIRECTORY ${PYTHON_OUT_DIR})
foreach(proto_file IN LISTS PROTO_FILES)
    EXECUTE_PROCESS(COMMAND ${Protobuf_PROTOC_EXECUTABLE} --proto_path=${PROTO_DIR} --python_out=${PYTHON_OUT_DIR} ${proto_file})
endforeach()

#if (CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
#    file(GLOB_RECURSE PROTO_CPP_SRC ${CPP_OUT_DIR}/*.pb.cc)
#    add_library(autonomous_proto_static STATIC
#            ${PROTO_CPP_SRC}
#    )
#    set(TARGET autonomous_proto_static)
#    target_compile_options(${TARGET} PRIVATE -O3)
#    target_compile_options(${TARGET} PRIVATE -g0)
#    target_compile_options(${TARGET} PRIVATE -DNDEBUG)
#    target_compile_options(${TARGET} PRIVATE -ffunction-sections -fdata-sections)
#    target_link_libraries(${TARGET} PRIVATE "-Wl,--gc-sections")
#    target_link_libraries(${TARGET} PRIVATE "-Wl,--strip-all")
#    target_link_libraries(${TARGET} PRIVATE "-flto")
#    target_include_directories(autonomous_proto_static PUBLIC
#            ${CMAKE_CURRENT_SOURCE_DIR}/include
#            ${CPP_OUT_DIR}
#            ${Protobuf_INCLUDE_DIRS}
#    )
#    target_link_libraries(autonomous_proto_static PUBLIC
#            protobuf::libprotobuf
#    )
#    install(TARGETS autonomous_proto_static DESTINATION ${CMAKE_CURRENT_SOURCE_DIR}/lib)
#endif ()

add_library(autonomous_proto INTERFACE)

file(GLOB_RECURSE PROTO_CPP_SRC ${CPP_OUT_DIR}/*.pb.cc)
target_sources(autonomous_proto INTERFACE ${PROTO_CPP_SRC})

target_include_directories(autonomous_proto INTERFACE
        include
        ${CPP_OUT_DIR}
        ${Protobuf_INCLUDE_DIRS}
)

target_link_libraries(autonomous_proto INTERFACE
        protobuf::libprotobuf
)

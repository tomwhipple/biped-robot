# bipedd: the biped's bus adapter, the single commander of the control board's link
# (pi/bipedd/README.md). Needs robo-control (core/ and schemas/), zenoh-cpp with the zenoh-c
# backend, protobuf, and the generated command envelope (`make envelope`: build/policy/deployed).
# mk/bipedd.mk drives it; `make bipedd` is the way in.
cmake_minimum_required(VERSION 3.16)
project(bipedd LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

get_filename_component(_biped_root "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ROBO_CONTROL_DIR "${_biped_root}/../robo-control" CACHE PATH "robo-control checkout")
set(BIPEDD_ENVELOPE_DIR "${_biped_root}/build/policy/deployed" CACHE PATH
    "the generated policy set whose linkproto/cmd_envelope.h the link is clamped to")
option(ROBO_SANITIZE "Build with ASan and UBSan" OFF)
option(BIPEDD_UNITS_ONLY "Build only the unit tests (no bus: zenoh-cpp and protobuf not needed)" OFF)

if(NOT EXISTS "${BIPEDD_ENVELOPE_DIR}/linkproto/cmd_envelope.h")
  message(FATAL_ERROR "${BIPEDD_ENVELOPE_DIR}/linkproto/cmd_envelope.h is missing: run `make envelope`")
endif()

if(ROBO_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

# The repository's warning flags (firmware/host/Makefile).
set(_warn -Wall -Wextra -Werror -Wshadow -Wconversion -Wsign-conversion)

# The link: the firmware's own codec, byte for byte, and bipedd's pure half. No bus.
set(_linkproto "${_biped_root}/firmware/components/linkproto")
# The Wi-Fi CLI's codec and session logic, the firmware's own (CLI lines for a board on UDP).
set(_wcli "${_biped_root}/firmware/components/wcli")
# The flight recorder's wire format: its packet size limit, and the encoder the tests' sender uses.
set(_flightrec "${_biped_root}/firmware/components/flightrec")
add_library(bipedd_link STATIC
  "${_linkproto}/protocol.cpp" "${_linkproto}/watchdog.cpp" "${_linkproto}/framing.cpp"
  "${_linkproto}/leg_pose.cpp"
  src/link_rules.cpp src/conf.cpp src/instance_lock.cpp src/transport.cpp src/beacon_stream.cpp
  src/cli_rules.cpp src/wcli_client.cpp src/flight.cpp
  "${_wcli}/wcli.cpp" "${_wcli}/sha256.cpp" "${_wcli}/policy.cpp")
target_include_directories(bipedd_link PUBLIC src "${_linkproto}/include" "${_wcli}/include" "${BIPEDD_ENVELOPE_DIR}"
  "${_flightrec}/include")
target_compile_options(bipedd_link PRIVATE ${_warn})

enable_testing()
add_executable(bipedd_units tests/test_units.cpp)
target_compile_options(bipedd_units PRIVATE ${_warn})
target_link_libraries(bipedd_units PRIVATE bipedd_link)
add_test(NAME bipedd_units COMMAND bipedd_units)

# The Wi-Fi CLI's robot half on a loopback UDP socket, the real session logic with a fake CLI
# (firmware/host/wcli_twin.cpp): the board's Wi-Fi CLI for tests/test_cli.py. Firmware code, its own flags.
find_package(Threads REQUIRED)
add_executable(wcli_twin "${_biped_root}/firmware/host/wcli_twin.cpp"
  "${_wcli}/wcli.cpp" "${_wcli}/sha256.cpp" "${_wcli}/policy.cpp")
target_include_directories(wcli_twin PRIVATE "${_wcli}/include")
target_link_libraries(wcli_twin PRIVATE Threads::Threads)

# A board's flight recorder on a loopback UDP socket: real packets from the firmware's own encoder
# (tests/frec_sender.cpp), for tests/test_flight.py. The link twin sends no flight records.
add_executable(frec_sender tests/frec_sender.cpp "${_flightrec}/record.cpp")
target_include_directories(frec_sender PRIVATE "${_flightrec}/include")

if(BIPEDD_UNITS_ONLY)
  return()
endif()

if(NOT EXISTS "${ROBO_CONTROL_DIR}/core/CMakeLists.txt")
  message(FATAL_ERROR "ROBO_CONTROL_DIR=${ROBO_CONTROL_DIR} has no core/CMakeLists.txt")
endif()
add_subdirectory("${ROBO_CONTROL_DIR}/core" robo_core)
if(NOT TARGET robo_bus)
  message(FATAL_ERROR "zenoh-cpp with the zenoh-c backend is required (robo_bus not defined)")
endif()

# Protobuf: its CMake package where installed (recent releases), else CMake's FindProtobuf.
find_package(Protobuf CONFIG QUIET)
if(NOT Protobuf_FOUND)
  find_package(Protobuf REQUIRED)
endif()
if(TARGET protobuf::protoc)
  set(BIPEDD_PROTOC $<TARGET_FILE:protobuf::protoc>)
else()
  set(BIPEDD_PROTOC ${Protobuf_PROTOC_EXECUTABLE})
endif()

set(_proto "${ROBO_CONTROL_DIR}/schemas/robo_v1.proto")
set(_gen "${CMAKE_CURRENT_BINARY_DIR}/gen")
file(MAKE_DIRECTORY "${_gen}")
add_custom_command(
  OUTPUT "${_gen}/robo_v1.pb.cc" "${_gen}/robo_v1.pb.h"
  COMMAND ${BIPEDD_PROTOC} -I "${ROBO_CONTROL_DIR}/schemas" --cpp_out "${_gen}" "${_proto}"
  DEPENDS "${_proto}"
  COMMENT "protoc robo_v1.proto"
  VERBATIM)

# The generated headers alone (clang-tidy reads them, compiles nothing): `make tidy-bipedd`.
add_custom_target(robo_v1_gen DEPENDS "${_gen}/robo_v1.pb.cc" "${_gen}/robo_v1.pb.h")

# Generated code is compiled without the warning flags.
add_library(robo_v1_proto STATIC "${_gen}/robo_v1.pb.cc")
target_include_directories(robo_v1_proto SYSTEM PUBLIC "${_gen}")
target_link_libraries(robo_v1_proto PUBLIC protobuf::libprotobuf)
if(ROBO_SANITIZE)
  # Under ASan, protobuf's generated code calls has-bit checks inside libprotobuf that crash
  # against a library not built with ASan. UBSan stays on.
  target_compile_options(robo_v1_proto PRIVATE -fno-sanitize=address)
endif()

# The build's `git describe`, rewritten on every build and only when it changed. Where the source
# tree has no git (the cross-build's container), BIPEDD_GIT_DESCRIBE gives it.
set(BIPEDD_GIT_DESCRIBE "" CACHE STRING "bipedd's version when the source tree has no git (pi/cross passes it)")
add_custom_target(bipedd_version
  COMMAND ${CMAKE_COMMAND} -DSRC=${_biped_root} -DOUT=${_gen}/bipedd_version.h -DDESCRIBE=${BIPEDD_GIT_DESCRIBE}
          -P "${CMAKE_CURRENT_SOURCE_DIR}/version.cmake"
  BYPRODUCTS "${_gen}/bipedd_version.h"
  COMMENT "bipedd version"
  VERBATIM)

add_executable(bipedd src/main.cpp src/bipedd.cpp)
add_dependencies(bipedd bipedd_version)
# robo-control's headers are its own: its warnings are not ours to fix.
target_include_directories(bipedd SYSTEM PRIVATE "${ROBO_CONTROL_DIR}/core/include")
target_compile_options(bipedd PRIVATE ${_warn})
target_link_libraries(bipedd PRIVATE bipedd_link robo_core robo_bus robo_v1_proto)

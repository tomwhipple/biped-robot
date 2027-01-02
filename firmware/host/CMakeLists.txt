# Host build of the firmware's pure modules, for CI (`cmake -S . -B build &&
# cmake --build build && ctest --test-dir build --output-on-failure`).
#
# The Makefile beside this file is still the target that is run day to day
# (a stock macOS has clang++ but not cmake); keep the two in step. Both were
# verified on 2026-07-30.
cmake_minimum_required(VERSION 3.16)
project(bimo_firmware_host CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(COMPONENTS ${CMAKE_CURRENT_SOURCE_DIR}/../components)

# The policy set, as the Makefile's POLICY (tools/policy_profile.py): empty
# builds the deployed policy; a name builds that policy profile. Their headers
# are generated into the repo's build/policy/<set>/ (`make policy` at the repo
# root), and the protocol vectors into build/host/vectors/ (`make vectors`).
# One profile per build directory.
set(BIMO_POLICY "" CACHE STRING
    "policy profile in firmware/deployed/policies.txt (empty: the deployed policy)")
set(BIMO_GEN ${CMAKE_CURRENT_SOURCE_DIR}/../../build)
if(BIMO_POLICY)
    set(BIMO_POLICY_DIR ${BIMO_GEN}/policy/${BIMO_POLICY})
else()
    set(BIMO_POLICY_DIR ${BIMO_GEN}/policy/deployed)
endif()
foreach(_gen ${BIMO_POLICY_DIR}/obs/obs_spec.h
             ${BIMO_GEN}/host/vectors/protocol_vectors.h)
    if(NOT EXISTS ${_gen})
        message(FATAL_ERROR "${_gen} is missing: it is generated -- run "
                "`make policy vectors` at the repo root")
    endif()
endforeach()
include_directories(BEFORE ${BIMO_POLICY_DIR})
if(BIMO_POLICY)
    string(TOUPPER "${BIMO_POLICY}" _bimo_policy_uc)
    add_compile_definitions(BIMO_POLICY_OVERLAY
                            BIMO_POLICY_PROFILE_${_bimo_policy_uc})
endif()

add_compile_options(-Wall -Wextra -Werror -Wshadow -Wconversion
                    -Wsign-conversion -g -O1 -ffp-contract=off)

# The sanitizers are attached per target rather than globally: the SIL shared
# library must NOT have them (see the ctrl_sil target at the bottom).
set(SAN_COMPILE -fsanitize=address,undefined -fno-omit-frame-pointer)
set(SAN_LINK -fsanitize=address,undefined)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${BIMO_GEN}/host
    ${COMPONENTS}/scsbus/include
    ${COMPONENTS}/linkproto/include
    ${COMPONENTS}/obs/include
    ${COMPONENTS}/policy/include
    ${COMPONENTS}/imu/include
    ${COMPONENTS}/battguard/include
    ${COMPONENTS}/fallguard/include
    ${COMPONENTS}/flailguard/include
    ${COMPONENTS}/getup/include
    ${COMPONENTS}/railguard/include
    ${COMPONENTS}/cmdslew/include
    ${COMPONENTS}/benchloop/include
    ${COMPONENTS}/legodom/include
    ${COMPONENTS}/walkref/include
    ${COMPONENTS}/balance/include
    ${COMPONENTS}/gaitplay/include
    ${COMPONENTS}/flightrec/include
    ${COMPONENTS}/wcli/include)

enable_testing()

function(bimo_test name)
    add_executable(${name} ${ARGN})
    target_compile_options(${name} PRIVATE ${SAN_COMPILE})
    target_link_options(${name} PRIVATE ${SAN_LINK})
    add_test(NAME ${name} COMMAND ${name})
endfunction()

bimo_test(test_protocol test_protocol.cpp
          ${COMPONENTS}/linkproto/protocol.cpp
          ${COMPONENTS}/linkproto/watchdog.cpp
          ${COMPONENTS}/linkproto/framing.cpp
          ${COMPONENTS}/linkproto/leg_pose.cpp)

# The console core shared by bimo_tui and bimo_gui: the intent, the
# frame-length rule, the keymap file format and the MJPEG stream parser. No
# GLFW and no ImGui here on purpose -- the gate stays "a laptop with a C++
# compiler".
bimo_test(test_client test_client.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../../link/client.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../../link/keymap.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../../link/mjpeg.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../../link/bench.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../../link/recorder.cpp
          ${COMPONENTS}/linkproto/protocol.cpp
          ${COMPONENTS}/linkproto/watchdog.cpp
          ${COMPONENTS}/linkproto/framing.cpp
          ${COMPONENTS}/linkproto/leg_pose.cpp)
target_include_directories(test_client PRIVATE
                           ${CMAKE_CURRENT_SOURCE_DIR}/../../link)

bimo_test(test_scsbus test_scsbus.cpp
          ${COMPONENTS}/scsbus/packet.cpp
          ${COMPONENTS}/scsbus/bus.cpp
          ${COMPONENTS}/scsbus/gains.cpp)

# cal_store.cpp lives in main/ but its pack/unpack half is plain data (the NVS
# half is behind #ifdef ESP_PLATFORM), and test_obs.cpp exercises it. The
# Makefile has always linked it; this file did not, so the cmake build did not
# link at all until 2026-07-30.
bimo_test(test_obs test_obs.cpp
          ${COMPONENTS}/obs/assembler.cpp
          ${COMPONENTS}/obs/actuation.cpp
          ${COMPONENTS}/imu/imu.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../main/cal_store.cpp)

bimo_test(test_policy test_policy.cpp ${COMPONENTS}/policy/mlp.cpp
          ${COMPONENTS}/policy/q8.cpp)

bimo_test(test_battguard test_battguard.cpp ${COMPONENTS}/battguard/guard.cpp
          ${COMPONENTS}/battguard/pack.cpp)

bimo_test(test_roll_pi test_roll_pi.cpp ${COMPONENTS}/balance/roll_pi.cpp)

bimo_test(test_stance_trim test_stance_trim.cpp ${COMPONENTS}/balance/stance_trim.cpp)

bimo_test(test_gaitplay test_gaitplay.cpp ${COMPONENTS}/gaitplay/track.cpp)
bimo_test(test_lift_gate test_lift_gate.cpp ${COMPONENTS}/gaitplay/lift_gate.cpp)

bimo_test(test_fallguard test_fallguard.cpp ${COMPONENTS}/fallguard/fallguard.cpp ${COMPONENTS}/imu/imu.cpp)

bimo_test(test_flailguard test_flailguard.cpp ${COMPONENTS}/flailguard/flailguard.cpp)

bimo_test(test_getup test_getup.cpp ${COMPONENTS}/getup/getup.cpp ${COMPONENTS}/imu/imu.cpp)

bimo_test(test_railguard test_railguard.cpp ${COMPONENTS}/railguard/railguard.cpp)

bimo_test(test_cmdslew test_cmdslew.cpp ${COMPONENTS}/cmdslew/cmdslew.cpp)

# The leg odometry, and what the firmware's loops feed it (main/leg_odom_feed.h).
bimo_test(test_legodom test_legodom.cpp ${COMPONENTS}/obs/actuation.cpp
          ${COMPONENTS}/imu/imu.cpp ${COMPONENTS}/imu/fusion.cpp
          ${COMPONENTS}/linkproto/protocol.cpp ${COMPONENTS}/linkproto/leg_pose.cpp)

# The analytic walking reference (analytic9; analytic7 without the range), replayed against the Python's
# golden traces (vectors/walkref_golden.bin, vectors/walkref_golden_v9.bin, tools/gen_walkref_golden.py)
bimo_test(test_walkref test_walkref.cpp walkref_sil.cpp ${COMPONENTS}/walkref/walkref.cpp
          ${COMPONENTS}/walkref/player.cpp)
target_compile_definitions(test_walkref PRIVATE
    WALKREF_GOLDEN="${CMAKE_CURRENT_SOURCE_DIR}/vectors/walkref_golden.bin"
    WALKREF_GOLDEN_V9="${CMAKE_CURRENT_SOURCE_DIR}/vectors/walkref_golden_v9.bin")

# The flight recorder's wire format, against vectors from tools/flightrec.py.
bimo_test(test_flightrec test_flightrec.cpp ${COMPONENTS}/flightrec/record.cpp)

# The Wi-Fi CLI's pure half, and the same logic on a UDP socket for the
# Python client's end-to-end tests (tests/test_wcli.py).
set(WCLI_SRC ${COMPONENTS}/wcli/sha256.cpp
             ${COMPONENTS}/wcli/wcli.cpp
             ${COMPONENTS}/wcli/policy.cpp)
bimo_test(test_wcli test_wcli.cpp ${WCLI_SRC})
add_executable(wcli_twin wcli_twin.cpp ${WCLI_SRC})
target_compile_options(wcli_twin PRIVATE ${SAN_COMPILE} -fno-exceptions -fno-rtti)
target_link_options(wcli_twin PRIVATE ${SAN_LINK})
find_package(Threads REQUIRED)
target_link_libraries(wcli_twin PRIVATE Threads::Threads)

# The bench loop's own task (#297): the reply hold and the loop's text ring,
# with threads standing in for the two tasks.
bimo_test(test_benchloop test_benchloop.cpp ${COMPONENTS}/benchloop/benchloop.cpp)
target_link_libraries(test_benchloop PRIVATE Threads::Threads)

# The observation dump: main/, but ESP-IDF-free on purpose (see obs_dump.h).
bimo_test(test_obsdump test_obsdump.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/../main/obs_dump.cpp)

# -- software in the loop (docs/sil-harness.md) -----------------------------
set(SIL_SRC ${CMAKE_CURRENT_SOURCE_DIR}/sil_lib.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/sil_net.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/sil_gait.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/sil_odom.cpp)
set(SIL_DEPS ${COMPONENTS}/obs/assembler.cpp
             ${COMPONENTS}/obs/actuation.cpp
             ${COMPONENTS}/policy/mlp.cpp
             ${COMPONENTS}/policy/q8.cpp
             ${COMPONENTS}/balance/stance_trim.cpp
             ${COMPONENTS}/balance/roll_pi.cpp
             ${COMPONENTS}/gaitplay/track.cpp
             ${COMPONENTS}/gaitplay/lift_gate.cpp
             ${COMPONENTS}/linkproto/protocol.cpp
             ${COMPONENTS}/linkproto/leg_pose.cpp
             ${COMPONENTS}/imu/imu.cpp
             ${COMPONENTS}/getup/getup.cpp
             ${COMPONENTS}/walkref/walkref.cpp
             ${COMPONENTS}/walkref/player.cpp
             ${COMPONENTS}/fallguard/fallguard.cpp
             ${COMPONENTS}/flailguard/flailguard.cpp)

bimo_test(test_sil test_sil.cpp ${SIL_SRC} ${SIL_DEPS})
bimo_test(test_sil_golden test_sil_golden.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/sil_net.cpp ${SIL_DEPS})

# ctest runs from the build directory; test_sil writes its fixtures into the
# cwd. test_sil_golden reads the set's own golden files (the Makefile's
# GOLDEN_ENV).
set_tests_properties(test_sil test_sil_golden PROPERTIES
                     WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(test_sil_golden PROPERTIES ENVIRONMENT
    "SIL_GOLDEN_DIR=${BIMO_POLICY_DIR}/golden")

# The dylib/so python loads with ctypes. NO SANITIZERS, deliberately: an
# ASan-instrumented shared library dlopen()ed into a stock python aborts with
# "interceptors not installed" unless the whole interpreter is launched under
# DYLD_INSERT_LIBRARIES, which a pytest suite cannot reasonably require. The
# same translation units are compiled WITH both sanitizers into test_sil
# above, so the parsers are still covered where it matters.
add_library(ctrl_sil SHARED ${SIL_SRC} ${SIL_DEPS})
set_target_properties(ctrl_sil PROPERTIES
                      POSITION_INDEPENDENT_CODE ON
                      OUTPUT_NAME ctrl_sil)
add_custom_target(sil DEPENDS ctrl_sil)

# The walking reference alone behind a C ABI (walkref_sil.cpp; tools/walkref_sil_compare.py runs the CPU
# referee's walk_ref through it). No sanitizers, for the reason above.
add_library(walkref_sil SHARED ${CMAKE_CURRENT_SOURCE_DIR}/walkref_sil.cpp ${COMPONENTS}/walkref/walkref.cpp)
set_target_properties(walkref_sil PROPERTIES
                      POSITION_INDEPENDENT_CODE ON
                      OUTPUT_NAME walkref_sil)

# The operator's console (link/tui.cpp) -- the firmware's own linkproto plus
# ncurses; a tool, so no sanitizers. Optional: skipped where curses is absent.
set(LINK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../link)
set(LINKPROTO_SRC ${COMPONENTS}/linkproto/protocol.cpp
                  ${COMPONENTS}/linkproto/watchdog.cpp
                  ${COMPONENTS}/linkproto/framing.cpp
                  ${COMPONENTS}/linkproto/leg_pose.cpp)

find_package(Curses QUIET)
if(CURSES_FOUND)
    add_executable(bimo_tui ${LINK_DIR}/tui.cpp ${LINK_DIR}/client.cpp
                   ${LINKPROTO_SRC})
    target_include_directories(bimo_tui PRIVATE ${CURSES_INCLUDE_DIRS}
                               ${LINK_DIR})
    target_link_libraries(bimo_tui PRIVATE ${CURSES_LIBRARIES})
    add_custom_target(tui DEPENDS bimo_tui)
endif()

# The windowed console (link/gui.cpp). Optional twice over: it needs GLFW AND
# the pinned Dear ImGui that `make -C firmware/host deps` fetches into a
# gitignored third_party/, so a checkout that has run neither still configures
# and still builds every test. Third-party sources are a target of their own
# with warnings off -- none of them survive -Werror -Wconversion.
set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party)
find_package(glfw3 QUIET)
if(glfw3_FOUND AND EXISTS ${THIRD_PARTY}/imgui/imgui.cpp
   AND EXISTS ${THIRD_PARTY}/stb_image.h AND APPLE)
    add_library(bimo_imgui STATIC
        ${THIRD_PARTY}/imgui/imgui.cpp
        ${THIRD_PARTY}/imgui/imgui_draw.cpp
        ${THIRD_PARTY}/imgui/imgui_tables.cpp
        ${THIRD_PARTY}/imgui/imgui_widgets.cpp
        ${THIRD_PARTY}/imgui/backends/imgui_impl_glfw.cpp
        ${THIRD_PARTY}/imgui/backends/imgui_impl_opengl3.cpp
        ${LINK_DIR}/stb_impl.cpp)
    target_include_directories(bimo_imgui PUBLIC ${THIRD_PARTY}
                               ${THIRD_PARTY}/imgui
                               ${THIRD_PARTY}/imgui/backends ${LINK_DIR})
    target_compile_options(bimo_imgui PRIVATE -w)
    target_compile_definitions(bimo_imgui PUBLIC GL_SILENCE_DEPRECATION)
    target_link_libraries(bimo_imgui PUBLIC glfw)

    add_executable(bimo_gui ${LINK_DIR}/gui.cpp ${LINK_DIR}/client.cpp
                   ${LINK_DIR}/keymap.cpp ${LINK_DIR}/recorder.cpp
                   ${LINK_DIR}/mjpeg.cpp ${LINK_DIR}/simproc.cpp ${LINK_DIR}/bench.cpp
                   ${LINKPROTO_SRC})
    target_include_directories(bimo_gui PRIVATE ${LINK_DIR})
    target_link_libraries(bimo_gui PRIVATE bimo_imgui
                          "-framework OpenGL" "-framework Cocoa"
                          "-framework IOKit" "-framework CoreVideo")
    add_custom_target(gui DEPENDS bimo_gui)
endif()

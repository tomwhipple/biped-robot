# ESP-IDF project for the Waveshare "General Driver for Robots" board (ESP32).
#
#   . $IDF_PATH/export.sh
#   idf.py set-target esp32
#   idf.py build
#
# Verified against ESP-IDF v5.4 on macos-arm64, 2026-07-26. Flashing stays a
# deliberately user-gated step (the board is on the bench). The host test
# target (firmware/host/Makefile) remains the hardware-free gate.
cmake_minimum_required(VERSION 3.16)

# project.cmake FIRST -- it is what defines idf_build_set_property. Calling
# the property setters above this line is a hard configure error ("Unknown
# CMake command"); they must sit between the include and project().
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# House rules from docs/firmware-design.md section 2: everything is warnings-
# as-errors, and C++ runs without exceptions or RTTI so the control loop has no
# hidden allocation or unwinding paths.
idf_build_set_property(COMPILE_OPTIONS "-Wall;-Wextra;-Werror" APPEND)
idf_build_set_property(CXX_COMPILE_OPTIONS
                       "-std=gnu++17;-fno-exceptions;-fno-rtti" APPEND)

# Which compiled-in policy the image carries (tools/policy_profile.py).
# Empty: the DEPLOYED policy. A profile name (`idf.py -B build/firmware-v6legs
# -DBIMO_POLICY=v6legs build`, or `make firmware POLICY=v6legs`) selects that
# policy profile instead. Either way the set's headers are GENERATED into the
# repo's build/policy/<set>/ (`make policy`, which `make firmware` runs first);
# the obs, policy and linkproto components put that directory first on their
# include paths, and a profile's definitions arm the generated headers' #error
# guards, so a wrong include order cannot build the wrong policy. It is a CMake
# cache variable -- it sticks to its build directory, so give each profile its
# own (-B).
set(BIMO_POLICY "" CACHE STRING
    "policy profile in firmware/deployed/policies.txt (empty: the deployed policy)")
if(BIMO_POLICY)
    set(BIMO_POLICY_DIR "${CMAKE_CURRENT_LIST_DIR}/../build/policy/${BIMO_POLICY}")
else()
    set(BIMO_POLICY_DIR "${CMAKE_CURRENT_LIST_DIR}/../build/policy/deployed")
endif()
get_filename_component(BIMO_POLICY_DIR "${BIMO_POLICY_DIR}" ABSOLUTE)
if(NOT EXISTS "${BIMO_POLICY_DIR}/obs/obs_spec.h")
    message(FATAL_ERROR "${BIMO_POLICY_DIR}/obs/obs_spec.h is missing: the "
            "policy headers are generated -- run `make policy` (or `make "
            "firmware`) at the repo root")
endif()
if(BIMO_POLICY)
    string(TOUPPER "${BIMO_POLICY}" _bimo_policy_uc)
    idf_build_set_property(COMPILE_DEFINITIONS
        "BIMO_POLICY_OVERLAY;BIMO_POLICY_PROFILE_${_bimo_policy_uc}" APPEND)
    message(STATUS "bimo: policy profile ${BIMO_POLICY}")
endif()

# Power lite (pcb/power-lite/README.md, main/power_rail.h): the servo rail behind
# SERVO_EN, ESTOP_N and RAIL_V. OFF unless asked for (`make firmware POWER_LITE=1`):
# on a robot without the board, IO4 is the WS2812 net and IO16 goes nowhere, and an
# image that wants ESTOP_N low to arm would never arm. A cache variable like
# BIMO_POLICY, so it too sticks to its build directory: give it its own -B.
option(BIMO_POWER_LITE "the robot has the power-lite board" OFF)
if(BIMO_POWER_LITE)
    idf_build_set_property(COMPILE_DEFINITIONS "BIMO_POWER_LITE=1" APPEND)
    message(STATUS "bimo: power lite")
endif()

# The leg odometry in the control loop (main/leg_odom.h, #88). OFF unless asked for
# (`make firmware LEG_ODOM=1`): its cost on the ESP32 is not measured yet. Off, the
# image is the same as one without it. Its own -B, like the two above.
option(BIMO_LEG_ODOM "run the leg odometry on every servo read" OFF)
if(BIMO_LEG_ODOM)
    idf_build_set_property(COMPILE_DEFINITIONS "BIMO_LEG_ODOM=1" APPEND)
    message(STATUS "bimo: leg odometry")
endif()

project(bimo_firmware)

if(BIMO_POWER_LITE)
    # A panic or a CPU reset drops SERVO_EN first: a CPU reset leaves the GPIOs as
    # they are, and the bootloader does not touch them (main/power_rail.cpp).
    target_link_libraries(${CMAKE_PROJECT_NAME}.elf PRIVATE
        "-Wl,--wrap=esp_panic_handler" "-Wl,--wrap=esp_restart_noos")
endif()

# The partition table is partitions.csv (3 MB app, NVS at its stock offset).
# sdkconfig is gitignored and sdkconfig.defaults only seeds a NEW one, so a
# checkout configured before the table changed would silently keep the old
# 1 MB app partition and fail later on size. Refuse here, with the fix.
if(NOT CONFIG_PARTITION_TABLE_CUSTOM OR
   NOT CONFIG_PARTITION_TABLE_CUSTOM_FILENAME STREQUAL "partitions.csv")
    message(FATAL_ERROR
        "firmware/sdkconfig predates the custom partition table "
        "(firmware/partitions.csv). Delete firmware/sdkconfig and build "
        "again: it is regenerated from sdkconfig.defaults. NVS is not moved, "
        "so no calibration is lost.")
endif()

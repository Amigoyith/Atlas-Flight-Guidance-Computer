cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Atlas)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
option(ATLAS_BRINGUP "Build the non-actuating PCB diagnostic application" OFF)
option(ATLAS_SERVO_BENCH "Allow bounded, explicitly enabled servo tests (pyro inhibited)" OFF)
option(ATLAS_STAB_USE_MAGNETOMETER "Feed the MMC5983MA to the stabilization estimator for pre-launch heading (axis map and hard-iron offset must be verified first)" OFF)
option(ATLAS_USE_BNO085 "Probe, sample and require the BNO085 (off: not used by any function)" OFF)
option(ATLAS_CANARD_ROLL_TEST "ServoBench stabilization drives the canard roll-rate damp-and-hold test instead of gravity pointing" OFF)
option(ATLAS_FLIGHT_ROLL_CONTROL "Flight image moves the four fin tabs to stop the roll in COAST (off: tabs held at 0 deg; everything else unchanged)" ON)
option(ATLAS_FIN_GROUND_TEST "Flight image becomes the control ground test: no flight stages, control armed after calibration, stand-in inputs, fixed 100 m/s airspeed" OFF)
set(ATLAS_FIN_COMPUTE_STRESS 1 CACHE STRING "Flight image: synthetic active fin-control steps run every 10 ms to measure compute headroom (1 = one, as a cost probe)")
if(ATLAS_SERVO_BENCH AND NOT ATLAS_BRINGUP)
    message(FATAL_ERROR "ServoBench requires ATLAS_BRINGUP=ON")
endif()
if(ATLAS_CANARD_ROLL_TEST AND NOT ATLAS_SERVO_BENCH)
    message(FATAL_ERROR "ATLAS_CANARD_ROLL_TEST requires ATLAS_SERVO_BENCH=ON")
endif()

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Build Atlas replacements of generated files that have no USER CODE hooks
include(cmake/atlas_cube_overrides.cmake)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/drivers/sensors/atlas_adxl375.c
    App/drivers/peripherals/atlas_analog.c
    App/drivers/peripherals/atlas_ble.c
    App/platform/atlas_board.c
    App/platform/atlas_boot.c
    App/bench/atlas_bringup.c
    App/bench/atlas_bringup_protocol.c
    App/drivers/peripherals/atlas_buzzer.c
    App/control/atlas_attitude_controller.c
    App/control/atlas_ekf.c
    App/control/atlas_fin_control.c
    App/control/atlas_fin_model.c
    App/flight/atlas_canard.c
    App/flight/atlas_canard_fusion.c
    App/common/atlas_clock_map.c
    App/drivers/sensors/atlas_gnss.c
    App/platform/atlas_imu_stream.c
    App/drivers/peripherals/atlas_expansion.c
    App/flight/atlas_flight.c
    App/flight/atlas_flight_app.c
    App/flight/atlas_flight_estimator.c
    App/platform/atlas_io.c
    App/drivers/peripherals/atlas_led.c
    App/drivers/sensors/atlas_lsm6dsv16b.c
    App/drivers/sensors/atlas_mmc5983ma.c
    App/drivers/sensors/atlas_ms5611.c
    App/platform/atlas_pyro_policy.c
    App/drivers/peripherals/atlas_rfd900x.c
    App/link/atlas_radio_link.c
    App/link/atlas_telemetry.c
    App/link/atlas_telemetry_boot.c
    App/platform/atlas_rtos.c
    App/platform/atlas_rtos_policy.c
    App/common/atlas_sample_ring.c
    App/drivers/peripherals/atlas_sd.c
    App/drivers/transport/atlas_spi_device.c
    App/common/atlas_status.c
    App/bench/atlas_stabilization.c
    App/platform/atlas_storage.c
    App/common/atlas_time.c
    App/drivers/transport/atlas_uart_transport.c
    App/platform/atlas_usb.c
    App/drivers/peripherals/atlas_usb_cdc.c
    ThirdParty/Fusion/Fusion/FusionAhrs.c
    ThirdParty/FreeRTOS-Kernel/list.c
    ThirdParty/FreeRTOS-Kernel/queue.c
    ThirdParty/FreeRTOS-Kernel/stream_buffer.c
    ThirdParty/FreeRTOS-Kernel/tasks.c
    ThirdParty/FreeRTOS-Kernel/portable/GCC/ARM_CM7/r0p1/port.c
)

# BNO085 driver and CEVA SH-2 stack only when the BNO085 is enabled (no code or RAM otherwise)
if(ATLAS_USE_BNO085)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        App/drivers/sensors/atlas_bno085.c
        ThirdParty/CEVA/sh2/sh2.c
        ThirdParty/CEVA/sh2/sh2_SensorValue.c
        ThirdParty/CEVA/sh2/sh2_util.c
        ThirdParty/CEVA/sh2/shtp.c
    )
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App/common
    App/drivers/transport
    App/drivers/sensors
    App/drivers/peripherals
    App/platform
    App/link
    App/flight
    App/control
    App/bench
    ThirdParty/CEVA/sh2
    ThirdParty/Fusion/Fusion
    ThirdParty/FreeRTOS-Kernel/include
    ThirdParty/FreeRTOS-Kernel/portable/GCC/ARM_CM7/r0p1
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ATLAS_USE_FREERTOS=1
    ATLAS_BRINGUP=$<BOOL:${ATLAS_BRINGUP}>
    ATLAS_SERVO_BENCH=$<BOOL:${ATLAS_SERVO_BENCH}>
    ATLAS_STAB_USE_MAGNETOMETER=$<BOOL:${ATLAS_STAB_USE_MAGNETOMETER}>
    ATLAS_CANARD_ROLL_TEST=$<BOOL:${ATLAS_CANARD_ROLL_TEST}>
    ATLAS_FLIGHT_ROLL_CONTROL=$<BOOL:${ATLAS_FLIGHT_ROLL_CONTROL}>
    ATLAS_FIN_COMPUTE_STRESS=${ATLAS_FIN_COMPUTE_STRESS}
    ATLAS_FIN_GROUND_TEST=$<BOOL:${ATLAS_FIN_GROUND_TEST}>
    ATLAS_USE_BNO085=$<BOOL:${ATLAS_USE_BNO085}>
)

if(ATLAS_SERVO_BENCH)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME "Atlas-ServoBench")
    set(ATLAS_PROFILE_NAME "servo_bench")
elseif(ATLAS_BRINGUP)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME "Atlas-Bringup")
    set(ATLAS_PROFILE_NAME "bringup")
else()
    set(ATLAS_PROFILE_NAME "normal")
endif()

# Program the generated HEX (embedded addresses) or BIN at 0x08000000, never the .ioc.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/$<TARGET_FILE_BASE_NAME:${CMAKE_PROJECT_NAME}>.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/$<TARGET_FILE_BASE_NAME:${CMAKE_PROJECT_NAME}>.bin
    COMMAND ${CMAKE_COMMAND}
        -DIMAGE=$<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        -DPROFILE=${ATLAS_PROFILE_NAME}
        -DBUILD_TYPE=${CMAKE_BUILD_TYPE}
        -P ${CMAKE_SOURCE_DIR}/cmake/stamp_firmware.cmake
    VERBATIM
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

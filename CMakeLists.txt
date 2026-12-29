cmake_minimum_required(VERSION 3.21.1)

file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" PWRBLOCK_VERSION)
string(STRIP "${PWRBLOCK_VERSION}" PWRBLOCK_VERSION)

project(
    power_block
    C
    CXX
    ASM
)

include(cmake/gcc-arm-none-eabi.cmake)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

set(USB_MODE
    "tmc"
    CACHE STRING "Select USB device class (cdc or tmc)"
)

# External libraries
add_subdirectory(lib)

# Main app
add_executable(power_block)
option(Q10_COMMISSIONING "Cold Q10 start with monitored terminal discharge (1126002)" ON)
if(Q10_COMMISSIONING)
    target_compile_definitions(power_block PRIVATE Q10_COMMISSIONING)
endif()
option(DIV_TRACE_ISOLATED "Inhibit Q10 for the attended divider trace" OFF)
if(DIV_TRACE_ISOLATED)
    target_compile_definitions(power_block PRIVATE DIV_TRACE_ISOLATED)
endif()
option(BENCH_80R "1126002 attended 80 ohm shunt transfer" OFF)
option(BENCH_80R_50MA "Use 50 mA with 5.5 V OVP for the attended 80 ohm test" OFF)
if(BENCH_80R_50MA AND NOT BENCH_80R)
    message(FATAL_ERROR "The 50 mA profile requires BENCH_80R")
endif()
option(BENCH_25R "1126002 attended 25 ohm, fixed 20 mOhm, 300 mA" OFF)
option(BENCH_30R "1126002 attended 30 ohm, fixed 20 mOhm, 300 mA" OFF)
if((BENCH_80R AND BENCH_25R) OR (BENCH_30R AND (BENCH_25R OR BENCH_80R)))
    message(FATAL_ERROR "Select only one resistor test")
endif()
set(BENCH_30R_CC_MA "0" CACHE STRING "Attended 30 ohm transfer to 220 mOhm, mA or 0 for disabled")
if(NOT BENCH_30R_CC_MA MATCHES "^(0|150|200|250|279|280)$")
    message(FATAL_ERROR "Unsupported 30 ohm transfer setpoint")
endif()
if(BENCH_30R_CC_MA AND (BENCH_80R OR BENCH_25R OR BENCH_30R))
    message(FATAL_ERROR "Select only one resistor test")
endif()
option(BENCH_30R_SCPI "1126002 attended 30 ohm CC with SCPI setpoints" OFF)
option(BENCH_10R_SCPI "1126002 attended 10 ohm CC sweep, fixed 20 mOhm" OFF)
option(BENCH_SCPI "Attended CC capture with SCPI settings, fixed 20 mOhm" OFF)
if(BENCH_6R_SCPI)
    message(FATAL_ERROR "The 6 ohm profile was retired. Use a fresh build with BENCH_SCPI and check the load on the host.")
endif()
if(BENCH_SCPI AND BENCH_10R_SCPI)
    message(FATAL_ERROR "Select a single fixed-shunt mode")
endif()
if(BENCH_SCPI)
    # Share the fixed-shunt worker, its interlocks and its independent timeout.
    target_compile_definitions(power_block PRIVATE BENCH_SCPI)
endif()
if(BENCH_10R_SCPI OR BENCH_SCPI)
    if(BENCH_30R_SCPI)
        message(FATAL_ERROR "Select a single SCPI load")
    endif()
    # Reuse the SCPI dispatcher and the guarded resistor worker.
    set(BENCH_30R_SCPI ON)
    target_compile_definitions(power_block PRIVATE BENCH_10R_SCPI)
    # Keep the attended sweep within the 88-page programming window.
    # Leave regulator and interrupt timing unchanged.
    set_source_files_properties(src/control/control.c src/control/protection_control.c
                                PROPERTIES COMPILE_OPTIONS "-Os")
endif()
if(BENCH_30R_SCPI AND (BENCH_80R OR BENCH_25R OR BENCH_30R OR BENCH_30R_CC_MA))
    message(FATAL_ERROR "Select a single test profile")
endif()
if(BENCH_80R OR BENCH_25R OR BENCH_30R OR BENCH_30R_CC_MA OR BENCH_30R_SCPI)
    if(NOT Q10_COMMISSIONING OR DIV_TRACE_ISOLATED)
        message(FATAL_ERROR "Resistor test needs Q10_COMMISSIONING and an active output path")
    endif()
    if(BENCH_30R_SCPI)
        target_compile_definitions(power_block PRIVATE BENCH_30R_SCPI)
    elseif(BENCH_30R_CC_MA)
        target_compile_definitions(power_block PRIVATE BENCH_30R_CC_MA=${BENCH_30R_CC_MA})
    elseif(BENCH_80R_50MA)
        target_compile_definitions(power_block PRIVATE BENCH_80R_50MA)
    elseif(BENCH_25R)
        target_compile_definitions(power_block PRIVATE BENCH_25R)
    elseif(BENCH_30R)
        target_compile_definitions(power_block PRIVATE BENCH_30R)
    endif()
    # BENCH_80R also gates the shared commissioning path and USB FIFO.
    target_compile_definitions(power_block PRIVATE BENCH_80R)
    target_compile_definitions(tinyusb PRIVATE BENCH_80R)
elseif(Q10_COMMISSIONING AND NOT DIV_TRACE_ISOLATED)
    # Regular OUTP and button control. No capture worker, CC wait or pulse timer.
    target_compile_definitions(power_block PRIVATE Q10_CONTINUOUS)
    target_compile_definitions(tinyusb PRIVATE Q10_CONTINUOUS)
endif()
include_directories(power_block src)

set(FIRMWARE_VERSION
    "${PWRBLOCK_VERSION}"
    CACHE STRING "Firmware version string"
)
message(STATUS "Firmware version: ${FIRMWARE_VERSION}")
target_compile_definitions(power_block PRIVATE FIRMWARE_VERSION=\"${FIRMWARE_VERSION}\")

if("${CMAKE_BUILD_TYPE}" STREQUAL "Debug")
    target_compile_definitions(power_block PRIVATE DEBUG)
endif()

add_subdirectory(src)

# Add extra config for hex/bin/list files generation
if("${CMAKE_BUILD_TYPE}" STREQUAL "Debug")
    message("Debug: will create asm listing.")

    set(CMAKE_OBJDUMP ${TOOLCHAIN_PREFIX}objdump)

    add_custom_command(
        TARGET ${CMAKE_PROJECT_NAME}
        POST_BUILD
        COMMAND ${CMAKE_OBJDUMP} -h -S $<TARGET_FILE:${CMAKE_PROJECT_NAME}> >
                "${CMAKE_PROJECT_NAME}.list"
        VERBATIM
    )
endif()

add_custom_command(
    TARGET ${PROJECT_NAME}
    POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.elf
            ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary -S
            ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.elf
            ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.bin
    COMMENT "Generating .bin and .hex files for ${PROJECT_NAME}"
)

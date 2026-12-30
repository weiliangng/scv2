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
set(CMAKE_PROJECT_NAME test)


# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        Core/Src/task_dbg_over_usb.c)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# The 50 kHz ADC1 DMA ISR and its energy helper are latency-critical; leave all
# other sources at the selected preset's optimization level.
set_source_files_properties(Core/Src/stm32g4xx_it.c Core/Src/capacitor_monitor.c PROPERTIES COMPILE_OPTIONS "-O2")

set_source_files_properties(Core/Src/scap_referee.c Core/Src/scap_io_owner.c Core/Src/telemetry_slow_adc_task.c PROPERTIES COMPILE_OPTIONS "-fstack-usage")

set_source_files_properties(Core/Src/scap_referee.c PROPERTIES COMPILE_OPTIONS "-fstack-usage")
set_source_files_properties(Core/Src/app_diagnostics.c Core/Src/crash_journal.c Core/Src/crash_journal_flash.c PROPERTIES COMPILE_OPTIONS "-fstack-usage")
set_source_files_properties(Core/Src/main.c Core/Src/scap_readonly_telemetry.c PROPERTIES COMPILE_OPTIONS "-fstack-usage")

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/shared_state.c
    Core/Src/capacitor_monitor.c
    Core/Src/command_inputs.c
    Core/Src/can_protocol.c
    Core/Src/app_constants.c
    Core/Src/embedded_cli.c
    Core/Src/usb_cli.c
    Core/Src/telemetry_uart.c
    Core/Src/telemetry_rtt.c
    ThirdParty/SEGGER_RTT/SEGGER_RTT.c
    Core/Src/scap_readonly_telemetry.c
    Core/Src/telemetry_slow_adc_task.c
    Core/Src/referee_uart.c
    Core/Src/scap_power_policy.c
    Core/Src/scap_referee.c
    Core/Src/scap_energy_pi.c
    Core/Src/scap_lt8708.c
    Core/Src/scap_lt8708_math.c
    Core/Src/lt8708_dual_estimator.c
    Core/Src/scap_io_owner.c
    Core/Src/nvm_eeprom.c
    Core/Src/app_diagnostics.c
    Core/Src/crash_journal.c
    Core/Src/crash_journal_flash.c
    Core/Src/app_watchdog.c
    Middlewares/ST/EEPROM_Emul/Core/eeprom_emul.c
    Middlewares/ST/EEPROM_Emul/Porting/STM32G4/flash_interface.c
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-Wl,--build-id=sha1")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_SOURCE_DIR}/Middlewares/ST/EEPROM_Emul/Core
    ${CMAKE_SOURCE_DIR}/Middlewares/ST/EEPROM_Emul/Porting/STM32G4
    ${CMAKE_SOURCE_DIR}/ThirdParty/SEGGER_RTT
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Preserve stack-frame evidence for the merged communications owner.
set_source_files_properties(Core/Src/usb_cli.c Core/Src/task_dbg_over_usb.c Core/Src/telemetry_uart.c Core/Src/referee_uart.c PROPERTIES COMPILE_OPTIONS "-fstack-usage")

# Stack evidence for the replacement; same MinSizeRel optimization.
set_source_files_properties(Core/Src/scap_lt8708.c Core/Src/scap_lt8708_math.c Core/Src/lt8708_dual_estimator.c PROPERTIES COMPILE_OPTIONS "-fstack-usage")

# Referenced from the FreeRTOS PendSV assembly string; retain across LTO.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-Wl,--undefined=vTaskSwitchContext")

if(CMAKE_BUILD_TYPE STREQUAL "MinSizeRel")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -flto=1 -save-temps=obj -fstack-usage)
endif()

# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(Solar_Tracking_Stuff C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(Solar_Tracking_Stuff 
    Solar_Tracking_Stuff.c 
    rtc_timer.c 
    sun_position.c 
    IMU.c 
    servo.c 
    INA219.c
    logger.c )

pico_set_program_name(Solar_Tracking_Stuff "Solar_Tracking_Stuff")
pico_set_program_version(Solar_Tracking_Stuff "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(Solar_Tracking_Stuff 0)
pico_enable_stdio_usb(Solar_Tracking_Stuff 1)

# Add the standard library to the build
target_link_libraries(Solar_Tracking_Stuff
        pico_stdlib 
        hardware_pwm 
        hardware_flash  
        pico_flash )

# Add the standard include files to the build
target_include_directories(Solar_Tracking_Stuff PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# Add any user requested libraries
target_link_libraries(Solar_Tracking_Stuff 
        hardware_i2c
        )

pico_add_extra_outputs(Solar_Tracking_Stuff)


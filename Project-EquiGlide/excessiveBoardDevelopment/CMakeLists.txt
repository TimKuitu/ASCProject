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
set(CMAKE_PROJECT_NAME F407aTB6612-2)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/attitude.c
    Core/Src/console.c
    Core/Src/encoder.c
    Core/Src/encoder_test.c
    Core/Src/i2c.c
    Core/Src/imu.c
    Core/Src/motor.c
    Core/Src/motor_control.c
    Core/Src/mpu6500.c
    Core/Src/serial_port.c
    Core/Src/speed_pid.c
    Core/Src/studio_telemetry.c
    Core/Src/vofa_telemetry.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

option(STUDIO_TELEMETRY "Send SmartCar Studio telemetry instead of VOFA" ON)

if(STUDIO_TELEMETRY)
    set(VOFA_TELEMETRY_DEFAULT OFF)
else()
    set(VOFA_TELEMETRY_DEFAULT ON)
endif()
option(VOFA_TELEMETRY "Send 12-channel FireWater text telemetry (STUDIO_TELEMETRY must be OFF)" ${VOFA_TELEMETRY_DEFAULT})

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    STUDIO_TELEMETRY=$<BOOL:${STUDIO_TELEMETRY}>
    VOFA_TELEMETRY=$<BOOL:${VOFA_TELEMETRY}>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

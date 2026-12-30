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
set(CMAKE_PROJECT_NAME 32H723)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        bsp/Inc/buzzer.h
        bsp/Src/buzzer.c
        bsp/Inc/uart.h
        bsp/Src/uart.c
        components/Src/command.c
        components/Inc/command.h
        bsp/Inc/ws2812_h723.h
        bsp/Src/ws2812_h723.c
        bsp/Src/bsp_can.c
        bsp/Inc/bsp_can.h
        bsp/Src/bsp_imu.c
        bsp/Inc/bsp_imu.h
        app/Src/pid.c
        components/Src/gm6020.c
        components/Inc/gm6020.h
        components/Src/DMj430p.c
        components/Inc/DMj430p.h
        app/Inc/pid.h
        components/Src/dr16.c
        components/Inc/dr16.h
        app/Src/attitude.c
        app/Inc/attitude.h
        app/Src/vofa.c
        app/Inc/vofa.h
        app/Src/motor_control.c
        app/Inc/motor_control.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        bsp/Src/ws2812_h723.c
        bsp/Src/buzzer.c
        bsp/Src/uart.c
        components/Src/command.c
        bsp/Src/bsp_can.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    app/Inc
    bsp/Inc
    components/Inc
    bsp/buzzer
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# printf 输出浮点数（newlib-nano 默认关闭）
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

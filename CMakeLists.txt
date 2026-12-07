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
set(CMAKE_PROJECT_NAME Motor_IM6014)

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
    01_APP/task_sched.c
    01_APP/task_sched.h
    02_Module/motor_im6014/im6014_protocol.c
    02_Module/motor_im6014/im6014_protocol.h
    02_Module/motor_im6014/im6014_bus.c
    02_Module/motor_im6014/im6014_bus.h
    02_Module/motor_im6014/im6014_drv.c
    02_Module/motor_im6014/im6014_drv.h
    03_BSP/rs485_uart/rs485_uart.c
    03_BSP/rs485_uart/rs485_uart.h
    03_BSP/uart_it/uart_it.c
    03_BSP/uart_it/uart_it.h
    03_BSP/time_base/time_base.c
    03_BSP/time_base/time_base.h

)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    01_APP
    02_Module/motor_im6014
    03_BSP/rs485_uart
    03_BSP/uart_it   
    03_BSP/time_base
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

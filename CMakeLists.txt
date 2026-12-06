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
set(CMAKE_PROJECT_NAME groy)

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
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/imu.c
)

# Standalone IMU layers: BSP -> APP, plus the unmodified upstream Fusion library.
file(GLOB_RECURSE IMU_MODULE_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Bsp/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/Fusion/*.c"
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${IMU_MODULE_SOURCES})

file(GLOB_RECURSE IMU_MODULE_HEADERS
    "${CMAKE_CURRENT_SOURCE_DIR}/Bsp/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/Fusion/*.h"
)
set(IMU_MODULE_INCLUDE_DIRS "")
foreach(f ${IMU_MODULE_HEADERS})
    get_filename_component(d ${f} DIRECTORY)
    list(APPEND IMU_MODULE_INCLUDE_DIRS ${d})
endforeach()
list(REMOVE_DUPLICATES IMU_MODULE_INCLUDE_DIRS)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${IMU_MODULE_INCLUDE_DIRS})

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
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

# 编译后自动生成 Intel HEX 与 raw BIN,供串口(系统 Bootloader)/脱机烧录器使用
if(CMAKE_OBJCOPY)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
        COMMAND ${CMAKE_SIZE}   $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex / ${CMAKE_PROJECT_NAME}.bin"
    )
else()
    message(WARNING "CMAKE_OBJCOPY not found - skipping .hex/.bin generation")
endif()

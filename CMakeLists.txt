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

# Build and start FreeRTOS after peripheral initialization.
# ON  = 默认工程形态，main() 调用 freertos_start() 启动调度器
# OFF = 裸机调试形态，不编译内核、不链接 FreeRTOS，main() 停在 while(1)
option(BR_START_FREERTOS "Build and start FreeRTOS after peripheral initialization" ON)

# Set the project name
set(CMAKE_PROJECT_NAME BR)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})
message("Start FreeRTOS: " ${BR_START_FREERTOS})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# FreeRTOS kernel as a static library, see FreeRTOS/CMakeLists.txt
if(BR_START_FREERTOS)
    add_subdirectory(FreeRTOS)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BR_START_FREERTOS)
endif()

# User application layer, see User/CMakeLists.txt
add_subdirectory(User)

# Standalone bring-up tests (isolated executables under Test/), off by default.
# 打开后会在同一构建目录里额外生成 Test/ 下的 ELF，不影响主固件。
option(BR_BUILD_TESTS "Build standalone bring-up tests under Test/" OFF)
if(BR_BUILD_TESTS)
    add_subdirectory(Test)
endif()

# Relink when the GNU linker script changes.
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723xG_flash.ld"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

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

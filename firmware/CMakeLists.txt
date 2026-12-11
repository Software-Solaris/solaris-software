cmake_minimum_required(VERSION 3.20)

# Target platform
set(PICO_PLATFORM rp2350-arm-s)
set(PICO_BOARD pico2)

# Pico SDK
set(PICO_SDK_PATH "${CMAKE_CURRENT_LIST_DIR}/pico-sdk")
include(pico_sdk_import.cmake)

# Project configuration
project(solaris C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

pico_sdk_init()

# SPP
add_subdirectory(compiler/pico-sdk/spp)
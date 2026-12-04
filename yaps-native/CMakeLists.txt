# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later

cmake_minimum_required(VERSION 3.24)
project(yaps_native LANGUAGES C CXX)

option(YAPS_ENABLE_MUJOCO "Link against MuJoCo 4.1+ C SDK when available" OFF)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(yaps_native SHARED
    src/yaps_mujoco_backend.cpp
)

target_include_directories(yaps_native
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_compile_definitions(yaps_native PRIVATE YAPS_NATIVE_BUILD_SHARED=1)

# Strict IEEE-754 floating-point determinism flags (never -ffast-math).
if(MSVC)
    target_compile_options(yaps_native PRIVATE /W4 /WX /fp:precise)
else()
    target_compile_options(yaps_native PRIVATE -Wall -Wextra -Werror -Wpedantic -ffp-contract=off)
endif()

if(YAPS_ENABLE_MUJOCO)
    find_package(mujoco REQUIRED)
    target_compile_definitions(yaps_native PRIVATE YAPS_WITH_MUJOCO=1)
    target_link_libraries(yaps_native PRIVATE mujoco::mujoco)
endif()

enable_testing()
add_executable(yaps_abi_smoke_test tests/yaps_abi_smoke_test.c)
target_link_libraries(yaps_abi_smoke_test PRIVATE yaps_native)
if(NOT MSVC)
    target_compile_options(yaps_abi_smoke_test PRIVATE -Wall -Wextra -Werror -Wpedantic -ffp-contract=off)
endif()
add_test(NAME yaps_abi_smoke_test COMMAND yaps_abi_smoke_test)

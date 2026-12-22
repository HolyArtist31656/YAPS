# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later

cmake_minimum_required(VERSION 3.24)
project(yaps_native LANGUAGES C CXX)

option(YAPS_ENABLE_MUJOCO "Link against MuJoCo 4.1+ C SDK when available" OFF)
set(YAPS_MUJOCO_DIR "" CACHE PATH "Root directory of extracted MuJoCo 4.1+ SDK")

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
    if(NOT YAPS_MUJOCO_DIR)
        message(FATAL_ERROR "YAPS_ENABLE_MUJOCO=ON requires -DYAPS_MUJOCO_DIR=<path>")
    endif()
    target_compile_definitions(yaps_native PRIVATE YAPS_WITH_MUJOCO=1)

    if(APPLE)
        set(MUJOCO_FRAMEWORK "${YAPS_MUJOCO_DIR}/mujoco.framework")
        target_include_directories(yaps_native PRIVATE "${MUJOCO_FRAMEWORK}/Headers")
        target_link_libraries(yaps_native PRIVATE "${MUJOCO_FRAMEWORK}")
        # Ship MuJoCo beside yaps_native, as on Linux and Windows. GradleRIO extracts every library
        # into one flat folder, so the framework's nested path would not exist there.
        file(GLOB MUJOCO_DYLIB "${MUJOCO_FRAMEWORK}/Versions/A/libmujoco.*.dylib")
        list(LENGTH MUJOCO_DYLIB MUJOCO_DYLIB_COUNT)
        if(NOT MUJOCO_DYLIB_COUNT EQUAL 1)
            message(FATAL_ERROR "Expected one libmujoco.*.dylib in ${MUJOCO_FRAMEWORK}/Versions/A")
        endif()
        get_filename_component(MUJOCO_DYLIB_NAME "${MUJOCO_DYLIB}" NAME)
        add_custom_command(TARGET yaps_native POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${MUJOCO_DYLIB}"
                "$<TARGET_FILE_DIR:yaps_native>/"
            COMMAND ${CMAKE_INSTALL_NAME_TOOL} -change
                "@rpath/mujoco.framework/Versions/A/${MUJOCO_DYLIB_NAME}"
                "@loader_path/${MUJOCO_DYLIB_NAME}"
                "$<TARGET_FILE:yaps_native>"
            COMMAND codesign --force --sign - "$<TARGET_FILE:yaps_native>"
            VERBATIM
        )
    elseif(WIN32)
        target_include_directories(yaps_native PRIVATE "${YAPS_MUJOCO_DIR}/include")
        target_link_libraries(yaps_native PRIVATE "${YAPS_MUJOCO_DIR}/lib/mujoco.lib")
        add_custom_command(TARGET yaps_native POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${YAPS_MUJOCO_DIR}/bin/mujoco.dll"
                "$<TARGET_FILE_DIR:yaps_native>/mujoco.dll"
        )
    else()
        target_include_directories(yaps_native PRIVATE "${YAPS_MUJOCO_DIR}/include")
        target_link_libraries(yaps_native PRIVATE "${YAPS_MUJOCO_DIR}/lib/libmujoco.so")
        set_target_properties(yaps_native PROPERTIES
            BUILD_RPATH "$ORIGIN;${YAPS_MUJOCO_DIR}/lib"
            INSTALL_RPATH "$ORIGIN"
        )
        file(GLOB MUJOCO_LINUX_LIBS "${YAPS_MUJOCO_DIR}/lib/libmujoco.so*")
        foreach(MJ_LIB ${MUJOCO_LINUX_LIBS})
            add_custom_command(TARGET yaps_native POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${MJ_LIB}"
                    "$<TARGET_FILE_DIR:yaps_native>/"
            )
        endforeach()
    endif()
endif()

enable_testing()
add_executable(yaps_abi_smoke_test tests/yaps_abi_smoke_test.c)
target_link_libraries(yaps_abi_smoke_test PRIVATE yaps_native)
if(NOT MSVC)
    target_compile_options(yaps_abi_smoke_test PRIVATE -Wall -Wextra -Werror -Wpedantic -ffp-contract=off)
endif()
if(YAPS_ENABLE_MUJOCO AND UNIX AND NOT APPLE)
    set_target_properties(yaps_abi_smoke_test PROPERTIES BUILD_RPATH "$ORIGIN;${YAPS_MUJOCO_DIR}/lib")
endif()
add_test(NAME yaps_abi_smoke_test COMMAND yaps_abi_smoke_test)

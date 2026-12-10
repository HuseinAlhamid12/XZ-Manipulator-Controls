cmake_minimum_required(VERSION 3.20)
project(xz_firmware_host_tests LANGUAGES C)

# Standalone host (x86_64) CTest suite for the pure C11 XZ-Firmware core.
# Configure:  cmake -S <this dir> -B <build dir> -G Ninja
# Run:        ctest --test-dir <build dir> --output-on-failure

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(CheckCCompilerFlag)
include(CTest)

get_filename_component(XZ_APP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

# Strict warning set from CODING_STANDARD.md section 1.1 (host subset).
set(XZ_STRICT_FLAGS
    -Wall -Wextra -Werror -Wpedantic
    -Wshadow -Wconversion -Wsign-conversion -Wdouble-promotion
    -Wundef -Wstrict-prototypes -Wmissing-prototypes -Wold-style-definition
    -Wswitch-enum -Wswitch-default
    -Wvla -Wcast-qual -Wformat=2
    -Werror=implicit-function-declaration
    -fno-common -fno-math-errno)

# Flags whose spelling differs between GCC and Clang are added only when accepted.
foreach(flag IN ITEMS -Wnull-dereference -Wimplicit-fallthrough=3 -Wimplicit-fallthrough)
    string(MAKE_C_IDENTIFIER "XZ_HAS${flag}" flag_var)
    check_c_compiler_flag("${flag}" ${flag_var})
    if(${flag_var})
        list(APPEND XZ_STRICT_FLAGS "${flag}")
        if(flag STREQUAL "-Wimplicit-fallthrough=3")
            break()
        endif()
    endif()
endforeach()

set(XZ_CORE_SOURCES
    ${XZ_APP_DIR}/Src/xz_config.c
    ${XZ_APP_DIR}/Src/xz_safety_io.c
    ${XZ_APP_DIR}/Src/xz_kinematics.c
    ${XZ_APP_DIR}/Src/xz_protocol.c
    ${XZ_APP_DIR}/Src/xz_watchdog.c
    ${XZ_APP_DIR}/Src/xz_sequencer.c)

add_library(xz_core STATIC ${XZ_CORE_SOURCES})
target_include_directories(xz_core PUBLIC ${XZ_APP_DIR}/Inc)
target_compile_options(xz_core PRIVATE ${XZ_STRICT_FLAGS})

foreach(name IN ITEMS config protocol safety_io kinematics watchdog sequencer)
    add_executable(test_xz_${name} test_xz_${name}.c)
    target_link_libraries(test_xz_${name} PRIVATE xz_core)
    target_include_directories(test_xz_${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_options(test_xz_${name} PRIVATE ${XZ_STRICT_FLAGS})
    add_test(NAME xz_${name} COMMAND test_xz_${name})
endforeach()

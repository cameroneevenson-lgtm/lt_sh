# prph_core: portable C++17 core of the ESP32 port (docs/ESP32_PORT_PLAN.md).
# Standalone: cmake -S prph_core -B prph_core/build -G Ninja  (tools/build_core.py does it).
# As an ESP-IDF component: the firmware's components/prph_core points here; only this first block is IDF.

set(PRPH_SRCS src/fft.cpp src/core.cpp src/interpolator.cpp src/output.cpp)

if(ESP_PLATFORM)
    idf_component_register(SRCS ${PRPH_SRCS} INCLUDE_DIRS include .)
    target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    return()
endif()

cmake_minimum_required(VERSION 3.20)
project(prph_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PRPH_WERROR "Treat warnings as errors" OFF)
# Parity first: no fused multiply-add and no fast-math, so x86-64 and Xtensa agree. "off" is the default;
# "fast" lets the compiler contract (only to measure what contraction changes).
set(PRPH_FP_CONTRACT "off" CACHE STRING "-ffp-contract mode: off|on|fast")

# GCC and Clang only (Clang is untested here: no clang on the build PC). MSVC is not supported.
set(PRPH_FP_FLAGS -O2 -fno-fast-math -ffp-contract=${PRPH_FP_CONTRACT})
set(PRPH_WARN_FLAGS -Wall -Wextra -Wdouble-promotion)
if(PRPH_WERROR)
    list(APPEND PRPH_WARN_FLAGS -Werror)
endif()

add_library(prph_core STATIC ${PRPH_SRCS})
target_include_directories(prph_core PUBLIC include .)
target_compile_options(prph_core PRIVATE ${PRPH_FP_FLAGS} ${PRPH_WARN_FLAGS})

add_executable(prph_run src/prph_run.cpp)
target_link_libraries(prph_run PRIVATE prph_core)
target_compile_options(prph_run PRIVATE ${PRPH_FP_FLAGS} -Wall -Wextra)

add_executable(prph_tests tests/test_main.cpp)
target_link_libraries(prph_tests PRIVATE prph_core)
target_compile_options(prph_tests PRIVATE ${PRPH_FP_FLAGS} -Wall -Wextra)

if(MINGW)
    target_link_options(prph_run PRIVATE -static)
    target_link_options(prph_tests PRIVATE -static)
endif()

enable_testing()
add_test(NAME prph_tests COMMAND prph_tests)

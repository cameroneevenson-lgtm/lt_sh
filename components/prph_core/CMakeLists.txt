# prph_core: portable C++17 core of the ESP32 port (docs/ESP32_PORT_PLAN.md).
# Standalone: cmake -S prph_core -B prph_core/build -G Ninja  (tools/build_core.py does it).
# As an ESP-IDF component: the firmware's components/prph_core points here; only this first block is IDF.
# Modules are picked up by name, so a port adds files and never edits this one: every src/*.cpp except
# prph_run.cpp joins the library, and every tests/test_<name>.cpp except test_main.cpp becomes test_<name>
# (tools/build_core.py runs it after tools/unit_vectors/<name>.py writes its reference).

# IDF also runs this file in script mode, where CONFIGURE_DEPENDS is an error: only the desktop build takes it.
if(ESP_PLATFORM)
    file(GLOB PRPH_SRCS "${CMAKE_CURRENT_LIST_DIR}/src/*.cpp")
else()
    file(GLOB PRPH_SRCS CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/src/*.cpp")
endif()
list(FILTER PRPH_SRCS EXCLUDE REGEX "/prph_run\.cpp$")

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

function(prph_exe name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE prph_core)
    target_compile_options(${name} PRIVATE ${PRPH_FP_FLAGS} -Wall -Wextra)
    if(MINGW)
        target_link_options(${name} PRIVATE -static)
    endif()
endfunction()

prph_exe(prph_run src/prph_run.cpp)
prph_exe(prph_tests tests/test_main.cpp)

enable_testing()
add_test(NAME prph_tests COMMAND prph_tests)

file(GLOB PRPH_UNIT_TESTS CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/tests/test_*.cpp")
list(FILTER PRPH_UNIT_TESTS EXCLUDE REGEX "/test_main\.cpp$")
foreach(test_src ${PRPH_UNIT_TESTS})
    get_filename_component(test_name ${test_src} NAME_WE)
    prph_exe(${test_name} ${test_src})
    add_test(NAME ${test_name} COMMAND ${test_name} WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/..)
endforeach()

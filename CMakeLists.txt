# lt_sh: standalone ESP-IDF firmware for the prph_strk show (prph_strk/docs/ESP32_PORT_PLAN.md).
# Build with tools/build.py (local, no CI). ESP-IDF is pinned to exactly 5.5.6 below.
cmake_minimum_required(VERSION 3.16)

# The app version is the lt_sh commit (+ "-dirty"). Set explicitly: this repo's history carries WLED's tags,
# so IDF's default `git describe --tags` would name a WLED release.
execute_process(COMMAND git rev-parse --short=10 HEAD WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                OUTPUT_VARIABLE LT_SH_SHA OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE git_rc)
if(NOT git_rc EQUAL 0 OR LT_SH_SHA STREQUAL "")
    set(LT_SH_SHA "nogit")
endif()
execute_process(COMMAND git status --porcelain --untracked-files=no WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                OUTPUT_VARIABLE LT_SH_DIRTY OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT LT_SH_DIRTY STREQUAL "")
    set(LT_SH_SHA "${LT_SH_SHA}-dirty")
endif()
set(PROJECT_VER "${LT_SH_SHA}")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(LT_SH_IDF_VERSION "5.5.6")
if(NOT "${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}.${IDF_VERSION_PATCH}" STREQUAL LT_SH_IDF_VERSION)
    message(FATAL_ERROR "lt_sh is pinned to ESP-IDF ${LT_SH_IDF_VERSION}; IDF_PATH is "
                        "${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}.${IDF_VERSION_PATCH}")
endif()

project(lt_sh)

# prph_core is vendored and never edited here: its FFT backend is chosen from outside (PUBLIC: main sees the same header).
# Every lt_sh build runs esp-dsp's FFT (backend 1, main/fft_backend.cpp); main/fft_check.cpp guards it at boot.
# PRPH_GLOW_COLOUR=0 leaves the coloured melody glow out (3.9 KB of Buffers): there is no melody_glow_colour setting any more,
# and 0 means the always-drawn melody glow is warm white.
# PUBLIC for both: sizeof(Buffers), which main allocates, must be the library's.
idf_component_get_property(lt_sh_prph_lib prph_core COMPONENT_LIB)
target_compile_definitions(${lt_sh_prph_lib} PUBLIC PRPH_FFT_BACKEND=1 PRPH_GLOW_COLOUR=0)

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

# prph_core is vendored and never edited here. Since prph_core M6 (one analysis) it has no FFT: the resonator bank is the
# whole analysis, so there is no FFT backend to choose and no esp-dsp.
# The melody glow is coloured, as on the PC (PRPH_GLOW_COLOUR left at its default; 2026-11-03).
# PUBLIC for both: sizeof(Buffers), which main allocates, must be the library's.
idf_component_get_property(lt_sh_prph_lib prph_core COMPONENT_LIB)

# The home build compiles its own microphone curve (curves/home/prph_mic_curve.h, written by prph_strk's
# tools/mic_calibrate.py --header against the home unit's own mic). BEFORE: it shadows the vendored copy for prph_core
# and, through PUBLIC, for main (status reports its hash).
if(CONFIG_PRPH_HOME)
    target_include_directories(${lt_sh_prph_lib} BEFORE PUBLIC ${CMAKE_CURRENT_LIST_DIR}/curves/home)
endif()

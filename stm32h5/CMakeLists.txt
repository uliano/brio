# ============================================================================
#  stm32h5/CMakeLists.txt - the STM32H5 build: brio's eleventh hardware
#  target and its first Cortex-M33 from ST, a SIBLING CMake project (own
#  toolchain file, own presets) like the other families' - one configure =
#  one compiler.
#
#  WHAT THIS FILE HOLDS is the discovery of the apps kept in this tree.
#  How one image is built - the flags, the crt, the link, the upload - is
#  cmake/family.cmake, the family's recipe, which this file includes and
#  which an application kept outside the tree gets through
#  ../cmake/brio.cmake: one recipe, so both are built alike.
#
#  One executable target per app: every stm32h5/src/apps/*.cpp with a
#  main() is discovered at configure time (CONFIGURE_DEPENDS) from its own
#  "// build:" header comment, the same grammar as the other projects. One
#  configure targets exactly ONE part (STM32H5_MCU cache var, one value per
#  configurePreset): the STM32H562RG (the WeAct 64-pin core board), the
#  STM32H562VG (the WeAct 100-pin core board) and the STM32H523CE (the
#  WeAct 48-pin core board) have presets; every other
#  header of the pack is compile-checked by brio check stm32h5. What the
#  part decides - the device define, the crt, the linker script, the board
#  type, the package - is cmake/stm32h5-parts.cmake's table.
# ============================================================================

cmake_minimum_required(VERSION 3.21)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/toolchain-arm.cmake")
endif()

project(brio_stm32h5 CXX C ASM)

include(cmake/family.cmake)   # the recipe: flags, crt, link, stm32h5_add_app()

# Its board file, ../boards/<board type>/board.hpp: the board type is the
# part's (one board per part on this desk); the recipe puts the directory
# on every image's include path.
set(BRIO_BOARD_DIR "${BRIO_ROOT}/boards/${STM32H5_BOARD}")

# --- App discovery: every stm32h5/src/apps/<app>.cpp - plus every
#     ../experiments/*/stm32h5/<app>.cpp - becomes a target, gated by its
#     own "// build: boards = ..." header comment (default: the three
#     board types this project serves).
file(GLOB APP_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/src/apps/*.cpp"
    "${CMAKE_SOURCE_DIR}/../experiments/*/stm32h5/*.cpp")

set(_manifest_entries "")

foreach(_app_path IN LISTS APP_SOURCES)
    get_filename_component(_app "${_app_path}" NAME_WE)

    set(_boards h562rg h562vg h523ce)
    set(_monitor_speed "")

    file(STRINGS "${_app_path}" _build_lines REGEX "^// build:")
    foreach(_line IN LISTS _build_lines)
        if(_line MATCHES "^// build:[ \t]*([A-Za-z_]+)[ \t]*=[ \t]*(.+)$")
            set(_key "${CMAKE_MATCH_1}")
            string(STRIP "${CMAKE_MATCH_2}" _value)
            if(_key STREQUAL "boards")
                string(REPLACE "," ";" _boards_raw "${_value}")
                set(_boards "")
                foreach(_b IN LISTS _boards_raw)
                    string(STRIP "${_b}" _b)
                    list(APPEND _boards "${_b}")
                endforeach()
            elseif(_key STREQUAL "monitor_speed")
                set(_monitor_speed "${_value}")
            endif()
        endif()
    endforeach()

    if(_monitor_speed STREQUAL "")
        set(_speed_json "null")
    else()
        set(_speed_json "${_monitor_speed}")
    endif()
    set(_boards_json "")
    foreach(_b IN LISTS _boards)
        if(_boards_json STREQUAL "")
            set(_boards_json "\"${_b}\"")
        else()
            set(_boards_json "${_boards_json},\"${_b}\"")
        endif()
    endforeach()
    set(_entry "\"${_app}\":{\"boards\":[${_boards_json}],\"monitor_speed\":${_speed_json}}")
    if(_manifest_entries STREQUAL "")
        set(_manifest_entries "${_entry}")
    else()
        set(_manifest_entries "${_manifest_entries},\n    ${_entry}")
    endif()

    if(STM32H5_BOARD IN_LIST _boards)
        stm32h5_add_app(${_app} ${_app_path})
    endif()
endforeach()

# This project's app roster for bin/brio (apps_stm32h5.json): a
# separate file because app names collide across the trees.
file(WRITE "${CMAKE_SOURCE_DIR}/../build-cmake/apps_stm32h5.json"
    "{\n  \"apps\": {\n    ${_manifest_entries}\n  }\n}\n")

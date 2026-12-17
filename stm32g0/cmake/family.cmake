# ============================================================================
#  family.cmake - the STM32G0 family's build recipe: how ONE image is built
#  for an STM32G0 part - the flags, the crt and the runtime every image
#  compiles, the link, the .bin/.hex and the listing, the -upload target.
#
#  Included after project() by this directory's CMakeLists.txt (the apps
#  kept in this tree) and by ../../cmake/brio.cmake (an application kept
#  outside it): both are built by stm32_add_app() below, so the same source
#  gives the same image in both. Every path is taken from this file's own
#  place, never from the including project's. BRIO_BOARD_DIR, when whoever
#  includes this file sets it, is the directory of the board file an image
#  reads as "board.hpp".
#
#  The part is STM32G0_MCU. What the part decides - the device-select
#  define ST's umbrella header stm32g0xx.h dispatches on (STM32G0B1xx), the
#  crt (per device header: src/glue/startup_stm32g0b1.cpp), the linker
#  script (per part: ld/stm32g0b1re.ld), the board type, the package and
#  the flash size - is stm32g0-parts.cmake's table, beside this file.
#
#  Flash/debug: OpenOCD and target/stm32g0x.cfg, over the Nucleo's
#  on-board ST-LINK/V2.1 unless BRIO_PROBE names another probe; the probe
#  and its USB serial are cmake/probe.cmake's.
#
#  The NVHEAP build-id defsym is a property of util/nv_heap.hpp: an image
#  that never names an NvHeap never references the symbol.
# ============================================================================

include_guard(GLOBAL)

get_filename_component(BRIO_FAMILY_DIR "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
get_filename_component(BRIO_ROOT "${BRIO_FAMILY_DIR}/.." ABSOLUTE)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

foreach(lang C CXX)
    set(CMAKE_${lang}_FLAGS_RELEASE "" CACHE STRING "" FORCE)
    set(CMAKE_${lang}_FLAGS_DEBUG "" CACHE STRING "" FORCE)
endforeach()

# --- Which part this configure targets: the full part number in lower
#     case (stm32g0b1re). The table derives the device-select define, the
#     crt, the board type, the package and the flash size; the linker
#     script is ld/<part>.ld.
include(${CMAKE_CURRENT_LIST_DIR}/stm32g0-parts.cmake)
set(STM32G0_MCU "stm32g0b1re" CACHE STRING "target STM32G0 part, e.g. stm32g0b1re")
stm32g0_part_facts("${STM32G0_MCU}" STM32G0_DEFINE STM32G0_STARTUP STM32G0_BOARD
                   STM32G0_PACKAGE_PINS STM32G0_FLASH_KB)
set(STM32G0_STARTUP "${BRIO_FAMILY_DIR}/${STM32G0_STARTUP}")   # the table names it from the family's directory

set(BRIO_COMMON_FLAGS
    -mcpu=cortex-m0plus
    -mthumb
    -mfloat-abi=soft
    -D${STM32G0_DEFINE}
    -DBRIO_STM32G0_PACKAGE_PINS=${STM32G0_PACKAGE_PINS}
    -DBRIO_STM32G0_FLASH_KB=${STM32G0_FLASH_KB}
    -Wall -Wextra -Werror
    -ffunction-sections -fdata-sections
)

find_program(ARM_OBJCOPY arm-none-eabi-objcopy PATHS "${ARM_TOOLCHAIN_DIR}/bin" NO_DEFAULT_PATH)
find_program(ARM_SIZE arm-none-eabi-size PATHS "${ARM_TOOLCHAIN_DIR}/bin" NO_DEFAULT_PATH)
find_program(ARM_OBJDUMP arm-none-eabi-objdump PATHS "${ARM_TOOLCHAIN_DIR}/bin" NO_DEFAULT_PATH)
find_program(ARM_GDB arm-none-eabi-gdb PATHS "${ARM_TOOLCHAIN_DIR}/bin" NO_DEFAULT_PATH)
# The vector needs guard (cli/vector_needs.py) runs on every image right
# after its link: Python alone, no package beyond the standard library.
find_program(BRIO_PYTHON python3 REQUIRED)

set(STM32G0_OPENOCD "/sw/openocd/bin/openocd" CACHE FILEPATH "OpenOCD with ST-LINK + stm32g0x support")
# The probe is cmake/probe.cmake's: BRIO_PROBE picks its kind (the
# ST-LINK when empty), BRIO_PROBE_SERIAL one probe of several, and
# STM32G0_INTERFACE is the interface part of the OpenOCD command line. The
# OpenOCD binary above and the target script, target/stm32g0x.cfg, are this
# family's. bin/brio names the probe from its manifest instead. A Black
# Magic Probe (bmp) is driven by the toolchain's gdb, not by OpenOCD.
include("${BRIO_ROOT}/cmake/probe.cmake")
brio_probe_select(DEFAULT stlink KINDS cmsis-dap atmelice jlink bmp)
if(BRIO_PROBE_KIND STREQUAL "bmp")
    if(NOT ARM_GDB)
        message(FATAL_ERROR "brio: BRIO_PROBE=bmp needs arm-none-eabi-gdb, not found in ${ARM_TOOLCHAIN_DIR}/bin")
    endif()
else()
    brio_probe_openocd(STM32G0_INTERFACE)
endif()

set(STM32G0_NVHEAP_BUILD_ID 0)
file(GLOB_RECURSE _nvheap_id_sources CONFIGURE_DEPENDS
    "${BRIO_ROOT}/brio/*.cpp" "${BRIO_ROOT}/brio/*.hpp"
    "${BRIO_ROOT}/brio/*.c"   "${BRIO_ROOT}/brio/*.h"
    "${BRIO_ROOT}/brio/*.S"
    "${BRIO_FAMILY_DIR}/src/glue/*.cpp" "${BRIO_FAMILY_DIR}/src/glue/*.S"
    "${CMAKE_SOURCE_DIR}/*.cpp" "${CMAKE_SOURCE_DIR}/*.hpp"
    "${CMAKE_SOURCE_DIR}/*.c"   "${CMAKE_SOURCE_DIR}/*.h"
    "${CMAKE_SOURCE_DIR}/*.S"
)
foreach(_f IN LISTS _nvheap_id_sources)
    # A build directory kept inside the source directory is not source.
    string(FIND "${_f}" "${CMAKE_BINARY_DIR}/" _in_build)
    if(_in_build EQUAL 0 OR _f MATCHES "/CMakeFiles/")
        continue()
    endif()
    file(TIMESTAMP "${_f}" _ts "%s")
    if(_ts GREATER STM32G0_NVHEAP_BUILD_ID)
        set(STM32G0_NVHEAP_BUILD_ID "${_ts}")
    endif()
endforeach()

# --- One app -> one executable target, one .bin/.hex, one -upload target.
function(stm32_add_app name)
    add_executable(${name}
        ${STM32G0_STARTUP}
        ${BRIO_ROOT}/brio/rt/rt.cpp
        ${ARGN}
    )

    target_include_directories(${name} PRIVATE
        ${BRIO_ROOT}/brio
        ${BRIO_ROOT}/third_party/cmsis-device-g0/Include
        ${BRIO_ROOT}/third_party/cmsis-core
    )
    # A board file, when the includer names one: an app writes
    # #include "board.hpp" and reads the facts of that assembly.
    if(BRIO_BOARD_DIR AND EXISTS ${BRIO_BOARD_DIR})
        target_include_directories(${name} PRIVATE ${BRIO_BOARD_DIR})
    endif()

    target_compile_options(${name} PRIVATE
        ${BRIO_COMMON_FLAGS}
        $<$<CONFIG:Release>:-Os -g -DNDEBUG>  # NDEBUG: no debug check (util/stream.hpp)
        $<$<CONFIG:Debug>:-Og -g3 -ggdb3 -fno-inline>
        $<$<COMPILE_LANGUAGE:C>:-std=gnu11>
        $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++23>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-threadsafe-statics>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-use-cxa-atexit>
    )

    # The link takes brio's runtime and libgcc and nothing else
    # (design/runtime.md): -nostartfiles because the crt is ours,
    # -nodefaultlibs so that no C library and no syscall layer reach the
    # link - an accidental printf or malloc fails here with its own name -
    # and libgcc named below, after the objects.
    target_link_options(${name} PRIVATE
        ${BRIO_COMMON_FLAGS}
        $<$<CONFIG:Release>:-Os -g>
        -nostartfiles
        -nodefaultlibs
        -T${BRIO_FAMILY_DIR}/ld/${STM32G0_MCU}.ld
        -Wl,--gc-sections
        -Wl,--no-warn-rwx-segments   # .data carries .fast_text, the code a program places in SRAM: code copied there is a writable, executable segment (ld/)
        -Wl,-Map,$<TARGET_FILE_DIR:${name}>/firmware-${name}.map
        -Wl,--defsym,__nvheap_build_id=${STM32G0_NVHEAP_BUILD_ID}
    )
    target_link_libraries(${name} PRIVATE gcc)
    set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS
        ${BRIO_FAMILY_DIR}/ld/${STM32G0_MCU}.ld)

    set_target_properties(${name} PROPERTIES SUFFIX ".elf")

    # First the vector needs guard (cli/vector_needs.py, util/vector_need.hpp):
    # every input the link map shows linked is judged - a C++ unit must carry
    # the recipe's -g in its debug information - or named in the program's
    # BRIO_UNJUDGED target property, and every line a driver of the image
    # states (on this stratum the SPI host's with engines, today) must be
    # bound. The last build's .bin and .hex go first, so that a refused
    # image - its build failed, its -upload target never run - leaves nothing
    # stale beside it to flash.
    add_custom_command(TARGET ${name} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E rm -f $<TARGET_FILE_DIR:${name}>/${name}.bin $<TARGET_FILE_DIR:${name}>/${name}.hex
        COMMAND ${BRIO_PYTHON} ${BRIO_ROOT}/cli/vector_needs.py --units --quiet
            "--unjudged=$<JOIN:$<TARGET_PROPERTY:${name},BRIO_UNJUDGED>,,>" $<TARGET_FILE:${name}>
        COMMAND ${ARM_OBJCOPY} -O binary
            $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.bin
        COMMAND ${ARM_OBJCOPY} -O ihex
            $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.hex
        COMMAND ${ARM_SIZE} -A -d $<TARGET_FILE:${name}>
        COMMAND ${ARM_OBJDUMP} -h -S $<TARGET_FILE:${name}> > $<TARGET_FILE_DIR:${name}>/${name}.lst
        COMMENT "${name}.bin/.hex + size + ${name}.lst"
        VERBATIM
    )

    # The DHCSR write after the reset is the samc21 lesson (a core left with
    # C_DEBUGEN set HALTS on BKPT instead of faulting): every panic ends in
    # a BKPT, and a flashing session must not leave the board deaf to it.
    # On a Black Magic Probe the upload target is gdb's scripted load
    # (cmake/probe.cmake, brio_probe_bmp()), and none of the OpenOCD steps
    # below runs: no target script, no brio_start_image, no DHCSR write.
    if(BRIO_PROBE_KIND STREQUAL "bmp")
        brio_probe_bmp(_bmp_prepare _upload ${name} "${ARM_GDB}" "$<TARGET_FILE:${name}>")
        add_custom_target(${name}-upload
            COMMAND ${_bmp_prepare}
            COMMAND ${_upload}
            DEPENDS ${name}
            VERBATIM
        )
    else()
        brio_end_legs(_legs_prepare _legs_args ${name} $<TARGET_FILE:${name}>)
        add_custom_target(${name}-upload
            COMMAND ${_legs_prepare}
            COMMAND ${STM32G0_OPENOCD}
                ${STM32G0_INTERFACE}
                -f target/stm32g0x.cfg
                -c "[target current] configure -work-area-backup 1"   # keep the RAM: docs/probes/README.md, "What survives a flash"
                -c "reset_config srst_only srst_nogate connect_assert_srst"   # an image in Stop is examined only under reset
                ${_legs_args}
                -c "program $<TARGET_FILE:${name}> verify"
                -c "brio_end_legs"   # a flash ends every leg: cmake/end_legs.tcl
                -c "brio_start_image stm32g0"   # the last reset, DBGMCU_CR down: cmake/end_legs.tcl
                -c "mww 0xE000EDF0 0xA05F0000"
                -c "exit"
            DEPENDS ${name}
            VERBATIM
        )
    endif()
endfunction()

# The name every family's recipe answers to, which is the one an
# application kept outside the tree calls:
#
#     brio_add_app(<name> <source>...)
function(brio_add_app name)
    stm32_add_app(${name} ${ARGN})
endfunction()

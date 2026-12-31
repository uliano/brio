# ============================================================================
#  family.cmake - the STM32H5 family's build recipe: how ONE image is built
#  for an STM32H5 part - the flags, the crt and the runtime every image
#  compiles, the link, the .bin/.hex and the listing, the -upload target.
#
#  Included after project() by this directory's CMakeLists.txt (the apps
#  kept in this tree) and by ../../cmake/brio.cmake (an application kept
#  outside it): both are built by stm32h5_add_app() below, so the same
#  source gives the same image in both. Every path is taken from this
#  file's own place, never from the including project's. BRIO_BOARD_DIR,
#  when whoever includes this file sets it, is the directory of the board
#  file an image reads as "board.hpp".
#
#  The part is STM32H5_MCU. What the part decides - the device define, the
#  crt, the linker script, the board type, the package - is
#  stm32h5-parts.cmake's table, beside this file.
#
#  THE CORE AND ITS FPU. -mcpu=cortex-m33 -mfpu=fpv5-sp-d16
#  -mfloat-abi=hard: the STM32H5's Cortex-M33 carries the single-precision
#  floating-point unit (PM0264 4.6, the FPv5 single-precision variant), and
#  the coprocessor is used, not carried - brio has no floats today, so the
#  hard ABI costs nothing and a later program that wants one pays no ABI
#  break; the crt enables CP10/CP11 before a line of C++ runs. No -mcmse:
#  the image is built for the Non-secure aliases the device header selects
#  by default, which is what a part with TrustZone disabled in its option
#  bytes runs (docs/stm32h5/README.md).
#
#  Flash/debug: OpenOCD with ST's target/st/stm32h5x.cfg, over a CMSIS-DAP
#  probe (the WeAct MiniDebug on this desk) unless BRIO_PROBE names another;
#  the probe and its USB serial are cmake/probe.cmake's. The OpenOCD binary
#  is a build of its own (STM32H5_OPENOCD below): no other OpenOCD on this
#  machine knows the H5's flash.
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
#     case (stm32h562rg). The table derives the device-select define, the
#     crt, the board type, the package and the flash size; the linker
#     script is ld/<part>.ld.
include(${CMAKE_CURRENT_LIST_DIR}/stm32h5-parts.cmake)
set(STM32H5_MCU "stm32h562rg" CACHE STRING "target STM32H5 part, e.g. stm32h562rg")
stm32h5_part_facts("${STM32H5_MCU}" STM32H5_DEFINE STM32H5_STARTUP STM32H5_BOARD STM32H5_PACKAGE_PINS
                   STM32H5_FLASH_KB)
set(STM32H5_STARTUP "${BRIO_FAMILY_DIR}/${STM32H5_STARTUP}")   # the table names it from the family's directory

set(BRIO_COMMON_FLAGS
    -mcpu=cortex-m33
    -mthumb
    -mfpu=fpv5-sp-d16
    -mfloat-abi=hard
    -D${STM32H5_DEFINE}
    -DBRIO_STM32H5_PACKAGE_PINS=${STM32H5_PACKAGE_PINS}
    -DBRIO_STM32H5_FLASH_KB=${STM32H5_FLASH_KB}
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

set(STM32H5_OPENOCD "/sw/openocd-h5-0967bbd-nocache/bin/openocd" CACHE FILEPATH
    "OpenOCD that knows the STM32H5's flash (target/st/stm32h5x.cfg)")
# The probe is cmake/probe.cmake's: BRIO_PROBE picks its kind (CMSIS-DAP
# when empty), BRIO_PROBE_SERIAL one probe of several, and
# STM32H5_INTERFACE is the interface part of the OpenOCD command line. The
# OpenOCD binary above and the target script are this family's. bin/brio
# names the probe from its manifest instead. A Black Magic Probe (bmp) is
# driven by the toolchain's gdb, not by OpenOCD.
include("${BRIO_ROOT}/cmake/probe.cmake")
brio_probe_select(DEFAULT cmsis-dap KINDS stlink jlink bmp)
if(BRIO_PROBE_KIND STREQUAL "bmp")
    if(NOT ARM_GDB)
        message(FATAL_ERROR "brio: BRIO_PROBE=bmp needs arm-none-eabi-gdb, not found in ${ARM_TOOLCHAIN_DIR}/bin")
    endif()
else()
    brio_probe_openocd(STM32H5_INTERFACE)
endif()

set(STM32H5_NVHEAP_BUILD_ID 0)
file(GLOB_RECURSE _nvheap_id_sources CONFIGURE_DEPENDS
    "${BRIO_ROOT}/brio/*.cpp" "${BRIO_ROOT}/brio/*.hpp"
    "${BRIO_ROOT}/brio/*.c"   "${BRIO_ROOT}/brio/*.h"
    "${BRIO_ROOT}/brio/*.S"
    "${BRIO_FAMILY_DIR}/src/glue/*.cpp" "${BRIO_FAMILY_DIR}/src/glue/*.S"
    "${CMAKE_SOURCE_DIR}/*.cpp" "${CMAKE_SOURCE_DIR}/*.hpp"
    "${CMAKE_SOURCE_DIR}/*.c"   "${CMAKE_SOURCE_DIR}/*.h"
    "${CMAKE_SOURCE_DIR}/*.S"
    "${BRIO_ROOT}/boards/*.hpp"
)
foreach(_f IN LISTS _nvheap_id_sources)
    # A build directory kept inside the source directory is not source.
    string(FIND "${_f}" "${CMAKE_BINARY_DIR}/" _in_build)
    if(_in_build EQUAL 0 OR _f MATCHES "/CMakeFiles/")
        continue()
    endif()
    file(TIMESTAMP "${_f}" _ts "%s")
    if(_ts GREATER STM32H5_NVHEAP_BUILD_ID)
        set(STM32H5_NVHEAP_BUILD_ID "${_ts}")
    endif()
endforeach()

# --- One app -> one executable target, one .bin/.hex, one -upload target.
function(stm32h5_add_app name)
    add_executable(${name}
        ${STM32H5_STARTUP}
        ${BRIO_ROOT}/brio/rt/rt.cpp
        ${ARGN}
    )

    target_include_directories(${name} PRIVATE
        ${BRIO_ROOT}/brio
        ${BRIO_ROOT}/third_party/cmsis-device-h5/Include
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
        -L${BRIO_FAMILY_DIR}/ld      # a part's script INCLUDEs a sibling's
        -T${BRIO_FAMILY_DIR}/ld/${STM32H5_MCU}.ld
        -Wl,--gc-sections
        -Wl,--no-warn-rwx-segments   # .data carries code: .fast_text (placed for speed) and .ram_text (the voltage-scale switch) (ld/)
        -Wl,-Map,$<TARGET_FILE_DIR:${name}>/firmware-${name}.map
        -Wl,--defsym,__nvheap_build_id=${STM32H5_NVHEAP_BUILD_ID}
    )
    target_link_libraries(${name} PRIVATE gcc)
    file(GLOB _ld_scripts "${BRIO_FAMILY_DIR}/ld/*.ld")
    set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS ${_ld_scripts})

    set_target_properties(${name} PROPERTIES SUFFIX ".elf")

    # First the vector needs guard (cli/vector_needs.py, util/vector_need.hpp):
    # every input the link map shows linked is judged - a C++ unit must carry
    # the recipe's -g in its debug information - or named in the program's
    # BRIO_UNJUDGED target property, and every line a driver of the image
    # states must be bound. The last build's .bin and .hex go first, so that
    # a refused image - its build failed, its -upload target never run -
    # leaves nothing stale beside it to flash.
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

    # THE UPLOAD, from what this chip does to a debugger (bin/brio's
    # cli/bench/flash.py runs the same sequence and says why at length):
    #  - connect under reset: NRST is driven by the probe, so the port is
    #    opened with the core held in reset and no program running,
    #    whatever low-power state the last image left;
    #  - after `program`, the debug-in-low-power bits are taken back down:
    #    the target script's examine-end hook sets DBGMCU_CR.DBG_STOP |
    #    DBG_STANDBY and the IWDG/WWDG freeze bits of DBGMCU_APB1LFZR
    #    (RM0481 66.12.4: registers reset only by a power-on), through
    #    the access port it calls ap0; they are cleared with the core
    #    halted at its reset vector, then the core runs;
    #  - DHCSR is written with its key and every control bit zero, so a
    #    BKPT (every panic ends in one) faults instead of halting a core
    #    nobody is debugging.
    # On a Black Magic Probe the upload target is gdb's scripted load
    # (cmake/probe.cmake, brio_probe_bmp()), and none of the OpenOCD steps
    # below runs.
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
            COMMAND ${STM32H5_OPENOCD}
                ${STM32H5_INTERFACE}
                -f target/st/stm32h5x.cfg
                -c "[target current] configure -work-area-backup 1"   # keep the RAM: docs/probes/README.md, "What survives a flash"
                -c "reset_config srst_only srst_nogate connect_assert_srst"
                ${_legs_args}
                -c "program $<TARGET_FILE:${name}> verify"
                -c "brio_end_legs"   # a flash ends every leg: cmake/end_legs.tcl
                -c "brio_start_image stm32h5"   # the last reset, DBGMCU_CR and APB1LFZR down: cmake/end_legs.tcl
                -c "mww 0xE000EDF0 0xA05F0000"
                -c "shutdown"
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
    stm32h5_add_app(${name} ${ARGN})
endfunction()

# ============================================================================
#  stm32g4-parts.cmake - the part table of the stm32g4 project: what a full
#  part number (STM32G4_MCU, lower case) decides.
#
#  Five things follow from the part:
#
#   - the DEVICE-SELECT DEFINE the umbrella stm32g4xx.h dispatches on
#     (STM32G474xx for every STM32G474, whatever its package and size);
#   - the CRT, which is per DEVICE HEADER (the vector table's names and
#     length follow the header's IRQn list): src/glue/startup_<stem>.cpp;
#   - the LINKER SCRIPT, which is per PART (the size letter decides the
#     flash): ld/<part>.ld;
#   - the PACKAGE, handed to the compiler as BRIO_STM32G4_PACKAGE_PINS (and
#     BRIO_STM32G4_PACKAGE_UFQFPN for the 48-pin pair) so that a pad the
#     package does not bond is a compile error (stm32g4/device_tables.hpp).
#     The part number's pin-count letter (DS12288 section 7: C = 48 pins,
#     R = 64, M = 80 or 81, V = 100, P = 121, Q = 128) decides it where it
#     names ONE pinout; it names two for C (the UFQFPN48 and the LQFP48 bond
#     different pads, DS12288 table 12) and for M (the LQFP80 and the
#     WLCSP81), and the letter that tells them apart (the package letter
#     after the size letter: T LQFP, U UFQFPN, Y WLCSP) is not in the part
#     a preset names. There the build names the package in the cache
#     variable STM32G4_PACKAGE (ufqfpn48, lqfp48, lqfp80, wlcsp81), and a
#     configure without it is refused;
#   - the FLASH SIZE, from the size letter (DS12288 section 7: B = 128
#     Kbytes, C = 256, E = 512), handed to the compiler as
#     BRIO_STM32G4_FLASH_KB: what the part number promises, for a suite to
#     judge the flash size register against.
#
#  THE BOARD TYPE an app's "// build: boards =" line names is the part
#  number's last six characters (g474ce): one board per part on this desk,
#  so the part IS the board - the F4 and H5 projects' rule.
#
#  A part that is not in this table is refused at configure time with the
#  names it would need; the family's OTHER headers are compile-checked by
#  brio check stm32g4 without any of this (the check calls the compiler
#  with the define directly).
# ============================================================================

# STM32G4_PARTS: <part>=<define>:<startup stem> (a colon, not a semicolon:
# the row is one list element and a semicolon would split it)
set(STM32G4_PARTS
    "stm32g474ce=STM32G474xx:stm32g474"
)

set(STM32G4_PACKAGE "" CACHE STRING
    "the package of a 48-pin or an 80/81-pin part: ufqfpn48, lqfp48, lqfp80 or wlcsp81")

# stm32g4_part_facts(<part> OUT_DEFINE OUT_STARTUP OUT_BOARD OUT_PINS OUT_UFQFPN OUT_FLASH_KB)
function(stm32g4_part_facts part out_define out_startup out_board out_pins out_ufqfpn out_flash_kb)
    foreach(_row IN LISTS STM32G4_PARTS)
        string(REPLACE "=" ";" _kv "${_row}")
        string(REPLACE ":" ";" _kv "${_kv}")
        list(GET _kv 0 _name)
        if(_name STREQUAL part)
            list(GET _kv 1 _define)
            list(GET _kv 2 _stem)
            set(${out_define} "${_define}" PARENT_SCOPE)
            set(${out_startup} "src/glue/startup_${_stem}.cpp" PARENT_SCOPE)
            string(SUBSTRING "${part}" 5 6 _board)
            set(${out_board} "${_board}" PARENT_SCOPE)
            string(SUBSTRING "${part}" 9 1 _letter)
            set(_ufqfpn "")
            if(_letter STREQUAL "c")
                if(STM32G4_PACKAGE STREQUAL "ufqfpn48")
                    set(_ufqfpn 1)
                elseif(STM32G4_PACKAGE STREQUAL "lqfp48")
                    set(_ufqfpn 0)
                else()
                    message(FATAL_ERROR "stm32g4: '${part}' is a 48-pin part, and the UFQFPN48 and the "
                                        "LQFP48 bond different pads (DS12288 table 12): set "
                                        "STM32G4_PACKAGE to ufqfpn48 or lqfp48")
                endif()
                set(_pins 48)
            elseif(_letter STREQUAL "r")
                set(_pins 64)
            elseif(_letter STREQUAL "m")
                if(STM32G4_PACKAGE STREQUAL "lqfp80")
                    set(_pins 80)
                elseif(STM32G4_PACKAGE STREQUAL "wlcsp81")
                    set(_pins 81)
                else()
                    message(FATAL_ERROR "stm32g4: '${part}' is the LQFP80 or the WLCSP81 (DS12288 "
                                        "section 7): set STM32G4_PACKAGE to lqfp80 or wlcsp81")
                endif()
            elseif(_letter STREQUAL "v")
                set(_pins 100)
            elseif(_letter STREQUAL "p")
                set(_pins 121)
            elseif(_letter STREQUAL "q")
                set(_pins 128)
            else()
                message(FATAL_ERROR "stm32g4: no package letter '${_letter}' in '${part}' (c, r, m, v, p, q)")
            endif()
            set(${out_pins} "${_pins}" PARENT_SCOPE)
            set(${out_ufqfpn} "${_ufqfpn}" PARENT_SCOPE)
            string(SUBSTRING "${part}" 10 1 _size)
            if(_size STREQUAL "b")
                set(_kb 128)
            elseif(_size STREQUAL "c")
                set(_kb 256)
            elseif(_size STREQUAL "e")
                set(_kb 512)
            else()
                message(FATAL_ERROR "stm32g4: no flash size letter '${_size}' in '${part}' (b, c, e)")
            endif()
            set(${out_flash_kb} "${_kb}" PARENT_SCOPE)
            return()
        endif()
    endforeach()
    message(FATAL_ERROR "stm32g4: unknown part '${part}' - add it to cmake/stm32g4-parts.cmake "
                        "with its device define, its startup stem and an ld/${part}.ld")
endfunction()

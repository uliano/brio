# ============================================================================
#  stm32h5-parts.cmake - the part table of the stm32h5 project: what a full
#  part number (STM32H5_MCU, lower case) decides.
#
#  Five things follow from the part:
#
#   - the DEVICE-SELECT DEFINE the umbrella stm32h5xx.h dispatches on
#     (STM32H562xx for every STM32H562, STM32H523xx for every STM32H523,
#     whatever its package and size);
#   - the CRT, which is per DEVICE HEADER (the vector table's names and
#     length follow the header's IRQn list): src/glue/startup_<stem>.cpp;
#   - the LINKER SCRIPT, which is per PART (the size letter decides the
#     flash): ld/<part>.ld;
#   - the PACKAGE, from the part number's pin-count letter (ST's ordering
#     code, DS14258 section 8 and DS14540 section 7: C = 48 pins, R = 64,
#     V = 100, Z = 144, A = 169, I = 176), handed to the compiler as
#     BRIO_STM32H5_PACKAGE_PINS so that a pad the package does not bond is
#     a compile error (stm32h5/device_tables.hpp). The letter after the
#     size letter, which this table does not carry, tells an LQFP48 from a
#     UFQFPN48 (DS14540 section 7); the two bond the same 35 pads (DS14540
#     figures 5 and 6), so the pin count alone decides them;
#   - the FLASH SIZE, from the size letter (DS14540 section 7: C = 256
#     Kbytes, E = 512; DS14258 section 8: G = 1 Mbyte, I = 2), handed to the
#     compiler as BRIO_STM32H5_FLASH_KB: what the part number promises, for
#     a suite to judge the flash size register against
#     (stm32h5/device_tables.hpp's part_flash_kbytes).
#
#  THE BOARD TYPE an app's "// build: boards =" line names is the part
#  number's last six characters (h562rg, h562vg, h523ce): one board per part on
#  this desk, so the part IS the board - the F4 project's rule.
#
#  A part that is not in this table is refused at configure time with the
#  names it would need; the family's OTHER headers are compile-checked by
#  brio check stm32h5 without any of this (the check calls the compiler
#  with the define directly).
# ============================================================================

# STM32H5_PARTS: <part>=<define>:<startup stem> (a colon, not a semicolon:
# the row is one list element and a semicolon would split it)
set(STM32H5_PARTS
    "stm32h562rg=STM32H562xx:stm32h562"
    "stm32h562vg=STM32H562xx:stm32h562"
    "stm32h523ce=STM32H523xx:stm32h523"
)

# stm32h5_part_facts(<part> OUT_DEFINE OUT_STARTUP OUT_BOARD OUT_PINS OUT_FLASH_KB)
function(stm32h5_part_facts part out_define out_startup out_board out_pins out_flash_kb)
    foreach(_row IN LISTS STM32H5_PARTS)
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
            if(_letter STREQUAL "c")
                set(_pins 48)
            elseif(_letter STREQUAL "r")
                set(_pins 64)
            elseif(_letter STREQUAL "v")
                set(_pins 100)
            elseif(_letter STREQUAL "z")
                set(_pins 144)
            elseif(_letter STREQUAL "a")
                set(_pins 169)
            elseif(_letter STREQUAL "i")
                set(_pins 176)
            else()
                message(FATAL_ERROR "stm32h5: no package letter '${_letter}' in '${part}' (c, r, v, z, a, i)")
            endif()
            set(${out_pins} "${_pins}" PARENT_SCOPE)
            string(SUBSTRING "${part}" 10 1 _size)
            if(_size STREQUAL "c")
                set(_kb 256)
            elseif(_size STREQUAL "e")
                set(_kb 512)
            elseif(_size STREQUAL "g")
                set(_kb 1024)
            elseif(_size STREQUAL "i")
                set(_kb 2048)
            else()
                message(FATAL_ERROR "stm32h5: no flash size letter '${_size}' in '${part}' (c, e, g, i)")
            endif()
            set(${out_flash_kb} "${_kb}" PARENT_SCOPE)
            return()
        endif()
    endforeach()
    message(FATAL_ERROR "stm32h5: unknown part '${part}' - add it to cmake/stm32h5-parts.cmake "
                        "with its device define, its startup stem and an ld/${part}.ld")
endfunction()

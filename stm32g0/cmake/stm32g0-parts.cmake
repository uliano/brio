# ============================================================================
#  stm32g0-parts.cmake - the part table of the stm32g0 project: what a full
#  part number (STM32G0_MCU, lower case) decides.
#
#  Five things follow from the part:
#
#   - the DEVICE-SELECT DEFINE the umbrella stm32g0xx.h dispatches on
#     (STM32G0B1xx for every STM32G0B1, whatever its package and size);
#   - the CRT, which is per DEVICE HEADER (the vector table's names and
#     length follow the header's IRQn list): src/glue/startup_<stem>.cpp;
#   - the LINKER SCRIPT, which is per PART (the size letter decides the
#     flash): ld/<part>.ld;
#   - the PACKAGE, from the part number's pin-count letter (ST's ordering
#     code, DS13560 section 7 and DS12232/DS12992 section 8: J = 8,
#     Y = 18, F = 20, E = 25, G = 28, K = 32, C = 48, N = 52, R = 64,
#     M = 80, V = 100), handed to the compiler as
#     BRIO_STM32G0_PACKAGE_PINS so that a pad the package does not bond is
#     a compile error (stm32g0/device_tables.hpp);
#   - the FLASH SIZE, from the flash-size letter (4 = 16 KB, 6 = 32,
#     8 = 64, B = 128, C = 256, E = 512), handed to the compiler as
#     BRIO_STM32G0_FLASH_KB: one device header serves the 128, 256 and
#     512 KB G0B1 alike, and the size decides the banks (RM0444 3.3.2: the
#     128 KB part is always single-bank, the 512 KB part always dual), so
#     a driver that needs the second bank is refused on a part that has
#     none (stm32g0/nvm_flash.hpp).
#
#  THE BOARD TYPE an app's "// build: boards =" line names is the part
#  number's last six characters (g0b1re, g0b1cb, g071rb, g031k8): one
#  board per part on this desk, so the part IS the board - the STM32G0B1RE
#  of the Nucleo-64 and the STM32G0B1CB of WeAct's core board are two
#  parts, two board types.
#
#  A part that is not in this table is refused at configure time with the
#  names it would need; the family's OTHER headers are compile-checked by
#  brio check stm32g0 without any of this (the check calls the compiler
#  with the define directly).
# ============================================================================

# STM32G0_PARTS: <part>=<define>:<startup stem> (a colon, not a semicolon:
# the row is one list element and a semicolon would split it)
set(STM32G0_PARTS
    "stm32g0b1re=STM32G0B1xx:stm32g0b1"
    "stm32g0b1cb=STM32G0B1xx:stm32g0b1"
    "stm32g071rb=STM32G071xx:stm32g071"
    "stm32g031k8=STM32G031xx:stm32g031"
)

# stm32g0_part_facts(<part> OUT_DEFINE OUT_STARTUP OUT_BOARD OUT_PINS OUT_FLASH_KB)
function(stm32g0_part_facts part out_define out_startup out_board out_pins out_flash_kb)
    foreach(_row IN LISTS STM32G0_PARTS)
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
            set(_pin_letters j y f e g k c n r m v)
            set(_pin_counts  8 18 20 25 28 32 48 52 64 80 100)
            list(FIND _pin_letters "${_letter}" _i)
            if(_i LESS 0)
                message(FATAL_ERROR "stm32g0: no pin-count letter '${_letter}' in '${part}' "
                                    "(j, y, f, e, g, k, c, n, r, m, v)")
            endif()
            list(GET _pin_counts ${_i} _pins)
            set(${out_pins} "${_pins}" PARENT_SCOPE)

            string(SUBSTRING "${part}" 10 1 _size)
            set(_size_letters 4 6 8 b c e)
            set(_size_kbs     16 32 64 128 256 512)
            list(FIND _size_letters "${_size}" _j)
            if(_j LESS 0)
                message(FATAL_ERROR "stm32g0: no flash-size letter '${_size}' in '${part}' "
                                    "(4, 6, 8, b, c, e)")
            endif()
            list(GET _size_kbs ${_j} _kb)
            set(${out_flash_kb} "${_kb}" PARENT_SCOPE)
            return()
        endif()
    endforeach()
    message(FATAL_ERROR "stm32g0: unknown part '${part}' - add it to cmake/stm32g0-parts.cmake "
                        "with its device define, its startup stem and an ld/${part}.ld")
endfunction()

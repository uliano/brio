# ============================================================================
#  end_legs.cmake - the letter record's and the panic records' addresses,
#  for an -upload target.
#
#  Run by every <app>-upload target that programs through OpenOCD, before
#  OpenOCD, as a script:
#
#      cmake -DNM=<the toolchain's nm> -DELF=<the image> -DOUT=<file> -P end_legs.cmake
#
#  It writes OUT, three Tcl lines: one that sets BRIO_LETTER_CRUMB to the
#  address of the image's letter record (the symbol brio::letter_crumb,
#  brio/util/testbench.hpp), or to nothing for an image that keeps none,
#  one that sets BRIO_PANIC_RECORDS to the addresses of its panic
#  records (every symbol whose mangled name ends in 13panic_record_E, the
#  static member each platform type keeps its record in), or to nothing,
#  and one that sets BRIO_PARK to the address of the crt's Default_Handler,
#  or to nothing; the OpenOCD session sources OUT and then
#  cmake/end_legs.tcl, whose brio_end_legs ends a declared leg, clears
#  those records and parks the core on that handler after `program` (that
#  file says why). cli/bench/flash.py reads the same symbols from the ELF
#  itself.
#
#  Run with -DGDB=<file> instead of -DOUT by an <app>-upload target that
#  programs through a Black Magic Probe (cmake/probe.cmake,
#  brio_probe_bmp()): it writes a gdb command file instead, two lines per
#  panic record - `x/4xb` of its four bytes, so that a pending record's
#  code and context reach the console, then a `set var` that writes zero
#  over its magic - and nothing for an image that keeps none; gdb runs it
#  with -x after `load`.
# ============================================================================

foreach(_var NM ELF)
    if(NOT DEFINED ${_var} OR "${${_var}}" STREQUAL "")
        message(FATAL_ERROR "end_legs.cmake: -D${_var}=... is required")
    endif()
endforeach()
if((NOT DEFINED OUT OR OUT STREQUAL "") AND (NOT DEFINED GDB OR GDB STREQUAL ""))
    message(FATAL_ERROR "end_legs.cmake: -DOUT=... or -DGDB=... is required")
endif()

execute_process(COMMAND "${NM}" "${ELF}"
    OUTPUT_VARIABLE _symbols
    ERROR_VARIABLE _errors
    RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "end_legs.cmake: ${NM} ${ELF} failed: ${_errors}")
endif()

set(_address "")
if(_symbols MATCHES "(^|\n)([0-9a-fA-F]+) [A-Za-z] _ZN4brio12letter_crumbE(\n|$)")
    set(_address "0x${CMAKE_MATCH_2}")
endif()
set(_records "")
string(REPLACE "\n" ";" _lines "${_symbols}")
foreach(_line IN LISTS _lines)
    if(_line MATCHES "^([0-9a-fA-F]+) [A-Za-z] [A-Za-z0-9_]*13panic_record_E$")
        list(APPEND _records "0x${CMAKE_MATCH_1}")
    endif()
endforeach()
list(REMOVE_DUPLICATES _records)
# Where end_legs.tcl's brio_park_core leaves the core before the reset:
# the crt's spin loop (nm prints a Thumb function's address without its
# Thumb bit), nothing for an image without one.
set(_park "")
if(_symbols MATCHES "(^|\n)([0-9a-fA-F]+) [A-Za-z] Default_Handler(\n|$)")
    set(_park "0x${CMAKE_MATCH_2}")
endif()
if(DEFINED GDB AND NOT GDB STREQUAL "")
    set(_gdb "")
    foreach(_record IN LISTS _records)
        string(APPEND _gdb "x/4xb ${_record}\nset var *(unsigned short *) ${_record} = 0\n")
    endforeach()
    file(WRITE "${GDB}" "${_gdb}")
endif()
if(DEFINED OUT AND NOT OUT STREQUAL "")
    list(JOIN _records " " _records)
    file(WRITE "${OUT}" "set BRIO_LETTER_CRUMB \"${_address}\"\nset BRIO_PANIC_RECORDS \"${_records}\"\nset BRIO_PARK \"${_park}\"\n")
endif()

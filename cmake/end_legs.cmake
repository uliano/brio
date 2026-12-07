# ============================================================================
#  end_legs.cmake - the letter record's address, for an -upload target.
#
#  Run by every <app>-upload target that programs through OpenOCD, before
#  OpenOCD, as a script:
#
#      cmake -DNM=<the toolchain's nm> -DELF=<the image> -DOUT=<file> -P end_legs.cmake
#
#  It writes OUT, one Tcl line that sets BRIO_LETTER_CRUMB to the address
#  of the image's letter record (the symbol brio::letter_crumb,
#  brio/util/testbench.hpp), or to nothing for an image that keeps none;
#  the OpenOCD session sources OUT and then cmake/end_legs.tcl, whose
#  brio_end_legs ends a declared leg after `program` (that file says why).
#  cli/bench/flash.py reads the same symbol from the ELF itself.
# ============================================================================

foreach(_var NM ELF OUT)
    if(NOT DEFINED ${_var} OR "${${_var}}" STREQUAL "")
        message(FATAL_ERROR "end_legs.cmake: -D${_var}=... is required")
    endif()
endforeach()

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
file(WRITE "${OUT}" "set BRIO_LETTER_CRUMB \"${_address}\"\n")

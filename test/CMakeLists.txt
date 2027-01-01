# ============================================================================
#  test/CMakeLists.txt - the host test project: brio's kernel is pure logic
#  behind the Platform concept (brio/platform.hpp), so it compiles
#  and runs on the machine itself with the self-built host g++ (/sw/gcc,
#  same GCC version as avr-gcc: identical language features on both sides).
#
#  A SEPARATE CMake project from the repo root's (own CMakeCache, own
#  compiler) because one CMake configure has exactly one compiler - this
#  cannot share a configure with the AVR cross build. See test/CMakePresets.json
#  for the "host" preset; VS Code's CMake Tools addresses both projects from
#  one workspace via the root .vscode/settings.json's cmake.sourceDirectory
#  array (a project picker in the status bar, no multi-root workspace
#  needed).
#
#  One executable + one ctest entry per test/test_*/main.cpp,
#  auto-discovered the same way the AVR side discovers apps; and seven
#  entries for Python host cases: test_bench_judge, the bench judge's,
#  test_bench_partner, the PC's side of the harness's partner's,
#  test_vector_needs, the vector needs guard's matching,
#  test_vector_names, the vector names guard's, test_clock_lint, the
#  clock lint's, test_noinit_guard, the noinit guard's, and
#  test_usb_host, the USB suites' script's.
#  Flags match the removed [env:native] exactly: the UBSan list is an
#  EXPLICIT check set rather than -fsanitize=undefined, because the
#  umbrella's null/nonnull checks make gcc refuse to fold
#  `&function != nullptr` to a constant and test_reply's legitimate
#  static_assert on a constexpr ReplyTo stops compiling (see design/
#  overview.md's integer-width ruling and CLAUDE.md's C++ style section).
# ============================================================================

cmake_minimum_required(VERSION 3.21)
project(brio_host_tests CXX)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "" FORCE)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()
include(CTest)

set(BRIO_UBSAN_CHECKS
    signed-integer-overflow shift integer-divide-by-zero float-divide-by-zero
    float-cast-overflow bounds-strict vla-bound alignment bool enum return
    unreachable builtin object-size pointer-overflow
)
string(REPLACE ";" "," BRIO_UBSAN_CHECKS_CSV "${BRIO_UBSAN_CHECKS}")

file(GLOB SUITE_MAINS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_*/main.cpp")

foreach(_main IN LISTS SUITE_MAINS)
    get_filename_component(_dir "${_main}" DIRECTORY)
    get_filename_component(_suite "${_dir}" NAME)

    add_executable(${_suite} ${_main})
    target_include_directories(${_suite} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../brio
        ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/doctest
        ${CMAKE_CURRENT_SOURCE_DIR}
    )
    # Where a suite's own golden files live, for the ones that keep any:
    # a golden is data checked in beside its test, not a string literal
    # buried in it, so that a human can look at it and a diff can show
    # what moved.
    target_compile_definitions(${_suite} PRIVATE BRIO_SUITE_DIR="${_dir}")
    target_compile_options(${_suite} PRIVATE
        -std=gnu++23 -g -Wall -Wextra -Werror
        -fsanitize=${BRIO_UBSAN_CHECKS_CSV}
        -fno-sanitize-recover=all
    )
    # A version's suite (test/st/) runs its driver against a model that counts
    # every bus access, and the PIO's model steps through every cycle of its
    # clock: hundreds of millions of steps, a tenth of the time with
    # the optimizer's first level.
    if(_suite MATCHES "^test_(st_|wch_|sim_pio|partner)")
        target_compile_options(${_suite} PRIVATE -O1)
    endif()
    # Inlining makes this one's object some 90 MB and its compilation minutes
    # long; without it the program compiles in seconds and runs in a minute.
    if(_suite STREQUAL "test_wch_i2c_v1")
        target_compile_options(${_suite} PRIVATE -fno-inline)
    endif()
    target_link_options(${_suite} PRIVATE
        -fsanitize=${BRIO_UBSAN_CHECKS_CSV}
    )

    add_test(NAME ${_suite} COMMAND ${_suite})
endforeach()

# The bench's judge, in Python (cli/bench/console.py and the flash's end
# of a declared leg, cli/bench/flash.py): one ctest entry over its host
# cases, run by the interpreter the bench itself uses.
find_program(BRIO_PYTHON3 python3)
if(BRIO_PYTHON3)
    add_test(NAME test_bench_judge
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_bench_judge/judge_cases.py)
    # The PC's side of the harness's partner (cli/bench/partner.py): its host
    # cases, over ports made of text.
    add_test(NAME test_bench_partner
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_bench_partner/partner_cases.py)
    # The vector needs guard's matching of a link map's inputs to their own
    # compile units (cli/vector_needs.py): its host cases.
    add_test(NAME test_vector_needs
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_vector_needs/needs_cases.py)
    # The vector names guard's judgement of a handler's name against a part's
    # table (cli/vector_names.py): its host cases.
    add_test(NAME test_vector_names
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_vector_names/names_cases.py)
    # The clock lint's reading of a header (cli/clock_lint.py): its host
    # cases - the shapes it must print, the guards, the waiver forms.
    add_test(NAME test_clock_lint
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_clock_lint/lint_cases.py)
    # The noinit guard's reading of a declaration (cli/noinit_guard.py):
    # its host cases - what it refuses, what passes, what is no declaration.
    add_test(NAME test_noinit_guard
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_noinit_guard/guard_cases.py)
    # The computer's half of the USB suites (st/usb_host.py): its orders,
    # its bytes and its console, with no board and no USB.
    add_test(NAME test_usb_host
        COMMAND ${BRIO_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_usb_host/host_cases.py)
    # brio's descriptions of ST's registers (brio/st/regs/) held against ST's
    # device headers and SVD files: a program that prints the descriptions,
    # and the comparison (st_registers/compare.py). A description is found by
    # its file: spi_v3.hpp holds brio::SpiV3Regs.
    file(GLOB _descriptions CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../brio/st/regs/*.hpp")
    set(_includes "")
    set(_blocks "")
    foreach(_description IN LISTS _descriptions)
        get_filename_component(_version "${_description}" NAME_WE)
        string(REPLACE "_" ";" _words "${_version}")
        set(_type "")
        foreach(_word IN LISTS _words)
            string(SUBSTRING "${_word}" 0 1 _first)
            string(SUBSTRING "${_word}" 1 -1 _rest)
            string(TOUPPER "${_first}" _first)
            string(APPEND _type "${_first}${_rest}")
        endforeach()
        string(APPEND _includes "#include \"st/regs/${_version}.hpp\"\n")
        string(APPEND _blocks " X(brio::${_type}Regs)")
    endforeach()
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/st_registers/st_registers_list.hpp"
        CONTENT "${_includes}#define ST_REGISTER_BLOCKS(X)${_blocks}\n" @ONLY)
    add_executable(st_registers_dump ${CMAKE_CURRENT_SOURCE_DIR}/st_registers/dump.cpp)
    target_include_directories(st_registers_dump PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../brio
        ${CMAKE_CURRENT_BINARY_DIR}/st_registers)
    target_compile_options(st_registers_dump PRIVATE -std=gnu++23 -Wall -Wextra -Werror)
    add_test(NAME st_registers
        COMMAND ${BRIO_PYTHON3} -B ${CMAKE_CURRENT_SOURCE_DIR}/st_registers/compare.py $<TARGET_FILE:st_registers_dump>)
    # The pads, function numbers and DMA requests the STM32 families' tables
    # state (brio/stm32*/), held against ST's published data
    # (third_party/st-pin-data/). The tables are read out of objects the ARM
    # compiler makes, so without that compiler the comparison is skipped.
    add_test(NAME st_tables
        COMMAND ${BRIO_PYTHON3} -B ${CMAKE_CURRENT_SOURCE_DIR}/st_tables/compare.py)
    set_tests_properties(st_tables PROPERTIES SKIP_RETURN_CODE 77)
    # The descriptions a CH32 is driven by, WCH's own (brio/wch/regs/) and
    # ST's, held against WCH's device headers, which are not in the tree: the
    # comparison reads them from $BRIO_WCH_HEADERS and is skipped without it.
    set(_wch_includes "${_includes}")
    set(_wch_blocks "${_blocks}")
    file(GLOB _descriptions CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../brio/wch/regs/*.hpp")
    foreach(_description IN LISTS _descriptions)
        # The type is read from the file: a block both houses number has WCH's
        # name before it (usart_v1.hpp holds brio::WchUsartV1Regs).
        get_filename_component(_version "${_description}" NAME_WE)
        file(STRINGS "${_description}" _type REGEX "^struct [A-Za-z0-9]+Regs {")
        string(REGEX REPLACE "^struct ([A-Za-z0-9]+) {$" "\\1" _type "${_type}")
        string(APPEND _wch_includes "#include \"wch/regs/${_version}.hpp\"\n")
        string(APPEND _wch_blocks " X(brio::${_type})")
    endforeach()
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/wch_registers/st_registers_list.hpp"
        CONTENT "${_wch_includes}#define ST_REGISTER_BLOCKS(X)${_wch_blocks}\n" @ONLY)
    add_executable(wch_registers_dump ${CMAKE_CURRENT_SOURCE_DIR}/st_registers/dump.cpp)
    target_include_directories(wch_registers_dump PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../brio
        ${CMAKE_CURRENT_BINARY_DIR}/wch_registers)
    target_compile_options(wch_registers_dump PRIVATE -std=gnu++23 -Wall -Wextra -Werror)
    add_test(NAME wch_registers
        COMMAND ${BRIO_PYTHON3} -B ${CMAKE_CURRENT_SOURCE_DIR}/wch_registers/compare.py $<TARGET_FILE:wch_registers_dump>)
    set_tests_properties(wch_registers PROPERTIES SKIP_RETURN_CODE 77)
endif()

# A suite's refusals: every test_*/neg/*.cpp is a TU that must FAIL to
# compile, and for the reason its "// refused: <text>" line names - the
# test passes when the compiler's output carries that text (a TU that
# compiles, or that fails for another reason, does not print it).
file(GLOB NEG_TUS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_*/neg/*.cpp")

foreach(_tu IN LISTS NEG_TUS)
    get_filename_component(_neg_dir "${_tu}" DIRECTORY)
    get_filename_component(_suite_dir "${_neg_dir}" DIRECTORY)
    get_filename_component(_suite "${_suite_dir}" NAME)
    get_filename_component(_name "${_tu}" NAME_WE)
    file(STRINGS "${_tu}" _refused REGEX "^// refused: ")
    if(NOT _refused)
        message(FATAL_ERROR "${_tu}: a refusal TU names its reason on a '// refused: ' line")
    endif()
    string(REGEX REPLACE "^// refused: " "" _reason "${_refused}")
    add_test(NAME ${_suite}_neg_${_name}
        COMMAND ${CMAKE_CXX_COMPILER} -std=gnu++23 -fsyntax-only -Wall -Wextra -Werror
            -I${CMAKE_CURRENT_SOURCE_DIR}/../brio "${_tu}")
    set_tests_properties(${_suite}_neg_${_name} PROPERTIES
        PASS_REGULAR_EXPRESSION "${_reason}")
endforeach()

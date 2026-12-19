# ============================================================================
#  test/vector_names/CMakeLists.txt - the vector names guard's negative
#  fixture (cli/vector_names.py): one program, built through cmake/brio.cmake
#  for the part named, in two forms the toolchain accepts and the guard must
#  refuse:
#
#    misnamed   a handler under a name no slot of the part's table references
#    mangled    a handler under a name the table references, defined in C++
#               without extern "C"
#
#      cmake -S test/vector_names -B <dir> -G Ninja -DBRIO_MCU=<part> \
#            [the family's own variables]
#      cmake --build <dir> --target <form>
#
#  cli/check.py configures this project once per release preset of every
#  family, builds both forms, reads their images with the guard and fails the
#  check when one passes. The two names follow the family's naming form: a
#  peripheral instance no part has (on the AVR, whose names are numbers, a
#  number past every table), and a vector every part of the family has.
# ============================================================================

cmake_minimum_required(VERSION 3.25)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/brio.cmake)
project(brio_vector_names)

if(BRIO_FAMILY MATCHES "^stm32")
    set(_misnamed USART99_IRQHandler)
    set(_real SysTick_Handler)
elseif(BRIO_FAMILY STREQUAL "samc21")
    set(_misnamed SERCOM99_Handler)
    set(_real SysTick_Handler)
elseif(BRIO_FAMILY MATCHES "^rp")
    set(_misnamed isr_uart99)
    set(_real isr_systick)
elseif(BRIO_FAMILY MATCHES "^ch32")
    set(_misnamed usart99_handler)
    set(_real systick_handler)
elseif(BRIO_FAMILY STREQUAL "avrxt")
    set(_misnamed __vector_99)
    set(_real __vector_3)
else()
    message(FATAL_ERROR "test/vector_names: no handler name stated for the family ${BRIO_FAMILY}")
endif()

brio_add_app(misnamed "${CMAKE_CURRENT_LIST_DIR}/handler.cpp")
target_compile_definitions(misnamed PRIVATE VECTOR_NAMES_MISNAMED=${_misnamed})
brio_add_app(mangled "${CMAKE_CURRENT_LIST_DIR}/handler.cpp")
target_compile_definitions(mangled PRIVATE VECTOR_NAMES_MANGLED=${_real})

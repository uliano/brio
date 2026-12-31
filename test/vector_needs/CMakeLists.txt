# ============================================================================
#  test/vector_needs/CMakeLists.txt - the vector needs guard's fixture: one
#  program per family whose driver states a vector the program must bind,
#  built through cmake/brio.cmake in seven forms, each a target of its own:
#
#    bound          the line bound                               must build
#    unbound        the line left at the crt's default handler   refused
#    unbound_g1     unbound, its unit at -g1, which drops the    refused
#                   records and keeps a unit in the DWARF
#    library        bound, the driver in a library of the        refused
#                   program's own built with no debug information
#    library_named  the same, the library named in BRIO_UNJUDGED must build
#    engine_default  bound, and one more DMA engine armed through its     refused
#                   plainest call, which arms its interrupts every
#                   time, its line left unbound (not built by
#                   brio check where the stratum's DMA engines state
#                   nothing yet, cli/check.py's NEEDS_NO_ENGINE)
#    library_renamed  the same unnamed library, its member's object      refused
#                   named as the program's own unit is (renamed/), so a
#                   unit matched by base name would vouch for it
#
#      cmake -S test/vector_needs -B <dir> -G Ninja -DBRIO_MCU=<part> \
#            [the family's own variables]
#      cmake --build <dir> --target <form>
#
#  The source is <family>.cpp beside this file; a family the guard judges
#  has one. cli/check.py configures this project once per release preset of
#  the family, builds each form apart and fails the check when a form that
#  must be refused builds, or one that must build is refused - a guard that
#  cannot tell them apart judges nothing.
# ============================================================================

cmake_minimum_required(VERSION 3.25)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/brio.cmake)
project(brio_vector_needs)

set(_source "${CMAKE_CURRENT_LIST_DIR}/${BRIO_FAMILY}.cpp")
if(NOT EXISTS "${_source}")
    message(FATAL_ERROR "test/vector_needs: no fixture for the family ${BRIO_FAMILY}")
endif()

brio_add_app(bound "${_source}")
target_compile_definitions(bound PRIVATE VECTOR_NEEDS_BOUND=1)
brio_add_app(unbound "${_source}")
brio_add_app(unbound_g1 "${_source}")
brio_add_app(engine_default "${_source}")
target_compile_definitions(engine_default PRIVATE VECTOR_NEEDS_BOUND=1 VECTOR_NEEDS_ENGINE_DEFAULT=1)
target_compile_options(unbound_g1 PRIVATE -g1)

# A library of the program's own: the recipe's flags, every one, then -g0 -
# what a rule of the program's that never names -g builds.
add_library(vector_needs_driver STATIC "${_source}")
target_compile_options(vector_needs_driver PRIVATE $<TARGET_PROPERTY:bound,COMPILE_OPTIONS> -g0)
target_compile_definitions(vector_needs_driver PRIVATE VECTOR_NEEDS_BOUND=1 VECTOR_NEEDS_LIBRARY=1)
target_include_directories(vector_needs_driver PRIVATE $<TARGET_PROPERTY:bound,INCLUDE_DIRECTORIES>)
foreach(_form library library_named)
    brio_add_app(${_form} "${CMAKE_CURRENT_LIST_DIR}/library_main.cpp")
    target_link_libraries(${_form} PRIVATE vector_needs_driver gcc)
endforeach()
set_property(TARGET library_named APPEND PROPERTY BRIO_UNJUDGED libvector_needs_driver.a)

add_library(vector_needs_renamed STATIC "${CMAKE_CURRENT_LIST_DIR}/renamed/library_main.cpp")
target_compile_options(vector_needs_renamed PRIVATE $<TARGET_PROPERTY:bound,COMPILE_OPTIONS> -g0)
target_compile_definitions(vector_needs_renamed PRIVATE VECTOR_NEEDS_BOUND=1 VECTOR_NEEDS_LIBRARY=1
                           "VECTOR_NEEDS_SOURCE=\"${_source}\"")
target_include_directories(vector_needs_renamed PRIVATE $<TARGET_PROPERTY:bound,INCLUDE_DIRECTORIES>)
brio_add_app(library_renamed "${CMAKE_CURRENT_LIST_DIR}/library_main.cpp")
target_link_libraries(library_renamed PRIVATE vector_needs_renamed gcc)

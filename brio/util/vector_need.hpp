/*
 * vector_need.hpp
 *
 * A driver's statement, written into the linked image, that the program must
 * bind one interrupt vector - so that a tool can read the image and find the
 * vector left at the startup code's default handler. A driver writes it where
 * it enables an interrupt line, with the line's number:
 *
 *     [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())> vector_need{};
 *
 * On rp2040, rp2350, ch32v00x, ch32vx03 and ch32x035 every driver that
 * enables a line of the interrupt controller writes it there, wherever the use
 * of the line is fixed when the program is compiled
 * (docs/design/overview.md, "ISR binding pattern"; a line enabled on a choice
 * the program makes at run time states nothing, and the family's platform page
 * lists where). On the STM32 strata a driver may enable a line and state
 * nothing: the ones that state theirs are those that declare this type, and
 * nothing is said here of the others. The drivers of avrxt and samc21 state
 * nothing. What it is for: a line enabled and left unbound sends its first
 * interrupt into the startup code's default handler, a spin that stops the
 * program and that no time-out can answer.
 * Each family whose recipe carries the check runs cli/vector_needs.py on
 * every image it links, right after the link, and `brio check` runs it again
 * on every image its link guard builds; an image that leaves a stated line at
 * the default handler is refused there, before anyone can flash it.
 *
 * The statement is the declaration's own debug information, nothing else: an
 * unused constant of an empty type whose name carries the line's number -
 * `NeedsVector<18>` - which the compiler writes into the image's DWARF, which
 * every brio build carries (`-g` in the release and the debug flags of every
 * family's recipe) and which no memory region holds. It is no function, no
 * section and no symbol: no instruction at any optimization level, -O0
 * included, and nothing the compiler orders its output by, so no byte of any
 * image moves. A unit compiled without the recipe's debug information would
 * drop the statement silently, so the tool judges every input the link map
 * shows linked, each matched to its own compile unit by path: a C++ unit
 * must carry the recipe's -g in its own debug
 * information (the compiler's producer string records it), and one that does
 * not - at -g1 or -g0, split off, or built by a rule of the program's that
 * never names -g - refuses the image unless the program names it as unjudged
 * (the BRIO_UNJUDGED target property of the family's recipe), taking that
 * unit's lines on itself.
 *
 * Why this form, measured on the RP strata: a constant in a section of its
 * own renumbers the input sections after it, and the ARM linker then lays out
 * its veneers between the flash and SRAM in another order; an asm statement in
 * the calling function is a barrier the scheduler respects, and moved an
 * instruction of the RP2350's Hazard3 build; an empty function template is a
 * node of the compiler's call graph, and moved the order two functions of an
 * RP2040 image came out in. A static constant of an empty type moved none.
 *
 * A declaration, not a call: any context, nothing emitted, nothing waited
 * for, nothing masked.
 */

#pragma once

#include <stdint.h>

namespace brio {

/// The statement that vector line `irq` must be bound (the file header).
/// `irq` is the number the family's interrupt controller gives the line - the
/// NVIC's on a Cortex-M, the system line's on the RP2350's Hazard3.
template <uint32_t irq>
struct NeedsVector {};

}  // namespace brio

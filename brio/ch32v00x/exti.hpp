/*
 * exti.hpp
 *
 * The external interrupt/event lines of the CH32V00x (RM 6.4, 6.5):
 * ten lines, eight of them pads, two internal - and the wake sources
 * the power modes count on. A program uses it to be interrupted (or
 * woken) by a pad's edge. The smallest use, as docs/ch32v00x/pin.md's
 * "How to use it" spells it:
 *
 *     using Button = brio::Pin<'D', 4>;
 *     using Line = brio::ExtInt<'D', 4>;
 *
 *     Button::input(brio::PinPull::up);
 *     Line::init(false, true);           // the falling edge
 *     Line::interrupt(true);
 *     brio::Pfic::enable(brio::Irq::exti7_0);
 *
 *     BRIO_CH32_VECTOR(exti7_0_handler) {
 *         if (Line::flag()) { Line::clear(); ... }
 *     }
 *
 * The pad is configured by its Pin (the line only listens), the line
 * routed and its edges armed by init(), its interrupt enabled in the
 * EXTI and its vector in the PFIC; the program binds the vector, and
 * its handler asks INTFR which line fired and clears the flag it
 * serves. Who calls what: interrupt(), event(), rising() and falling()
 * are read-modify-writes of the EXTI's enable and edge registers, each
 * masked for its own load and store (a few instructions), so they may be
 * called from any context and lose no other line's bit; init() is made of
 * them and port(), whose read-modify-writes of AFIO_EXTICR and the AFIO
 * gate have no guard - a setup verb, for main or an active object, never
 * beside a handler that routes a line; flag() is one load, clear() and
 * soft() one store each, safe from the handler. Nothing here waits, and
 * nothing masks but those four verbs.
 *
 * The lines. EXTI0..EXTI7 are pins: line n is pin n of one port, the
 * port chosen per line in AFIO_EXTICR (two bits each: A, B, C, D), so
 * PA3 and PB3 cannot both interrupt at once - the line is the pin
 * number. EXTI8 is the PVD's output and EXTI9 the auto-wakeup unit's
 * (RM table 6-2): the two internal events that end a Standby, each
 * with a vector of its own (Irq::pvd, Irq::awu), while the eight pin
 * lines share one (Irq::exti7_0) and a handler asks INTFR which fired.
 *
 * Interrupt or event. A line enabled in INTENR raises its flag, and
 * through the PFIC its vector; a line enabled in EVENR raises a wake
 * event instead - what ends a WFE with no handler run and no flag to
 * clear (6.4.2, measured: eighteen cycles from a latched event to the
 * WFE's return). The flags are write-one-clear. SWIEVR raises a line
 * by software, which is how a program tests its own wiring without a
 * pad - on a line enabled in INTENR: a line enabled nowhere raises no
 * flag from it (measured).
 *
 * `ExtInt<'D', 4>` is the pad-facing type: the port select, the edges,
 * the enables, the flag, for the line its pin number names. The bare
 * `Exti` resource (the block's registers as functions, line by line) is
 * what the internal lines are driven with (sleep.hpp's AWU uses line 9
 * through it).
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/device.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"

namespace brio {

struct ExtiRegs {
    volatile uint32_t INTENR;   ///< 0x00 interrupt enable, one bit per line
    volatile uint32_t EVENR;    ///< 0x04 event enable
    volatile uint32_t RTENR;    ///< 0x08 rising-edge trigger
    volatile uint32_t FTENR;    ///< 0x0c falling-edge trigger
    volatile uint32_t SWIEVR;   ///< 0x10 software trigger, write 1
    volatile uint32_t INTFR;    ///< 0x14 the flags, write 1 to clear
};

inline ExtiRegs* exti() { return reinterpret_cast<ExtiRegs*>(pb2_base + 0x0400); }

/// AFIO_EXTICR: two bits per line 0..7 selecting the port.
inline volatile uint32_t& afio_exticr() {
    return *reinterpret_cast<volatile uint32_t*>(pb2_base + device::afio_exticr_offset);
}

/// The two internal lines.
inline constexpr uint8_t exti_line_pvd = 8;
inline constexpr uint8_t exti_line_awu = 9;
inline constexpr uint8_t exti_line_count = 10;

/// The block, line by line. A monostate: its functions are all static
/// and no object of it is made.
struct Exti {
    Exti() = delete;

    // Each a read-modify-write of a register every line shares, masked
    // for its few instructions: a handler or a preempting active object
    // that configures another line between the load and the store would
    // have its bit written back as this load found it.
    static void interrupt(uint8_t line, bool on) { mask_bit(exti()->INTENR, line, on); }
    static void event(uint8_t line, bool on) { mask_bit(exti()->EVENR, line, on); }
    static void rising(uint8_t line, bool on) { mask_bit(exti()->RTENR, line, on); }
    static void falling(uint8_t line, bool on) { mask_bit(exti()->FTENR, line, on); }
    [[gnu::always_inline]] static void mask_bit(volatile uint32_t& reg, uint8_t line, bool on) {
        InterruptGuard guard;
        reg = on ? (reg | bit(line)) : (reg & ~bit(line));
    }
    /// Raise the line by software: the flag comes up as if the edge had.
    static void soft(uint8_t line) { exti()->SWIEVR = bit(line); }
    /// Whether the line's flag stands in INTFR: one load, any context.
    static bool flag(uint8_t line) { return (exti()->INTFR & bit(line)) != 0u; }
    /// Clear the line's flag: one write-one store, which touches no
    /// other line's flag - the handler's verb.
    static void clear(uint8_t line) { exti()->INTFR = bit(line); }
    static uint32_t flags() { return exti()->INTFR; }

    /// Which port line n (0..7) listens to: 0 = A, 1 = B, 2 = C, 3 = D.
    static void port(uint8_t line, uint8_t code) {
        rcc()->PB2PCENR |= rcc_pb2_afio;
        const uint32_t shift = static_cast<uint32_t>(line) * 2u;
        afio_exticr() = (afio_exticr() & ~(0x3UL << shift)) | (static_cast<uint32_t>(code & 0x3u) << shift);
    }

    static constexpr uint32_t bit(uint8_t line) { return 1UL << line; }
};

/// One pad as an external interrupt: its line is its pin number, its
/// port is written into AFIO_EXTICR, and the edges are the caller's.
template <char L, uint8_t N>
struct ExtInt {
    static_assert(gpio_base_for(L) != 0 && N < 8u, "ExtInt: a pin of ports A..D, 0..7");
    static_assert(N >= 8u || pad_bonded(Pad{L, N}),
                  "ExtInt: this part's package does not bond that pad (parts/<part>.hpp's port_pins)");

    ExtInt() = delete;

    using Input = Pin<L, N>;
    static constexpr uint8_t line = N;
    static constexpr uint8_t port_code = L == 'A' ? 0 : L == 'B' ? 1 : L == 'C' ? 2 : 3;

    /// Route the line to this pad and arm the edges asked for, then
    /// clear a flag left standing; the interrupt or the event is enabled
    /// apart (interrupt(), event()). The pad itself is configured by the
    /// caller (input, with or without a pull) - the line only listens.
    /// A setup verb (the file header): port()'s read-modify-writes of
    /// AFIO have no guard; the edges' are masked each for its own.
    static void init(bool on_rising, bool on_falling) {
        Exti::port(line, port_code);
        Exti::rising(line, on_rising);
        Exti::falling(line, on_falling);
        Exti::clear(line);
    }

    static void interrupt(bool on) { Exti::interrupt(line, on); }
    static void event(bool on) { Exti::event(line, on); }
    static bool flag() { return Exti::flag(line); }
    static void clear() { Exti::clear(line); }
    static void soft() { Exti::soft(line); }
};

} // namespace brio

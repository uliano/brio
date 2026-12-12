/*
 * exti.hpp
 *
 * The STM32H5's extended interrupt and event controller (RM0481 ch. 18):
 * where this family keeps its pin interrupts. GPIO has none
 * (stm32h5/pin.hpp says so and stops there), so every edge sense, every
 * pending bit and every wake-up line lives here. For a program that wants
 * an interrupt from a pin - a button, an edge from a sensor, a wake on a
 * line - `ExtInt<Pin>` is the line of that pin as a type, and its comment
 * below carries the smallest use; `Exti` is the block itself, for a
 * program that drives a line by number.
 *
 *  Exti           the block: the trigger selection, the software
 *                 trigger, the two pending registers, the interrupt and
 *                 event masks, the GPIO port multiplexer, and the ISR
 *                 body a line's vector calls.
 *
 *  ExtInt<Pin>    one GPIO line reached through the pad that carries
 *                 it: the line number is the pin number, and the port
 *                 is what the multiplexer has to be told.
 *
 * Which context calls what. The configuring verbs - sense(), select(),
 * interrupt(), event(), release() and ExtInt's claim(), configure(),
 * arm() - are read-modify-writes of registers with no set/clear twins
 * (RTSR, FTSR, IMR, EMR, EXTICR); those of the EXTI block's own
 * registers (sense(), interrupt(), event()) mask interrupts for their
 * load and store, a few instructions, so none loses another context's
 * bit there, while the multiplexer (EXTICR) has no guard of its own and
 * two calls racing from two contexts can lose a bit: call them from setup in main() or from an
 * active object's handler (an active object is a brio task the kernel
 * serves one event at a time), never from an interrupt handler that may
 * interrupt another configuring call. The pending clears and the
 * software trigger are single write-one stores, and the readbacks single
 * loads, legal from any context. `Exti::isr(lines)` is the body an
 * interrupt handler calls for the lines of its own vector; the program
 * binds the vector and posts whatever event the line means. Nothing here
 * waits, and nothing masks interrupts.
 *
 * Seven facts that shape the file.
 *
 * 1. The line number is the pin number, and the port is a choice. PA3,
 *    PB3 .. PI3 all reach line 3, and EXTI_EXTICR1's fourth field says
 *    which one of them does (18.4.3, figure 100; codes 0x00 port A to
 *    0x08 port I, 18.7.22). There is no pad-to-line table to read - and
 *    the sixteen lines are shared by every port: PA3 and PB3 cannot both
 *    raise interrupts. The last write to EXTICR wins and nothing in the
 *    silicon warns; `exti_lines_distinct<...>()` is the compile-time
 *    check a program can put on its own set of lines, and `selected()`
 *    reads back who owns one now.
 *
 * 2. There is no level sense. The configurable lines are edge triggered
 *    and nothing else (18.7.1's note: "the configurable event inputs are
 *    edge triggered, no glitch must be generated on these inputs"), so
 *    `ExtiSense` has four values and none is a level. The same note adds
 *    that an edge arriving while RTSR or FTSR is being written sets no
 *    pending bit: a line armed while its input moves can miss that one
 *    edge, and a program that must not miss it reads the pad after
 *    arming.
 *
 * 3. Rising and falling are two pending bits in two registers (EXTI_RPR1
 *    and EXTI_FPR1, 18.7.4/18.7.5), both write-one-to-clear, so a
 *    both-edges line says which edge arrived without reading the pad -
 *    which is why the ISR body returns a pair of masks.
 *
 * 4. The pending bit is only set for an unmasked interrupt (18.4.1: "The
 *    pending register is only set for an unmasked interrupt"; table 158).
 *    With EXTI_IMR clear an edge leaves no trace in RPR/FPR: a line cannot
 *    be polled without being armed. Measured (docs/stm32h5/exti.md).
 *
 * 5. One vector per GPIO line. EXTI0_IRQn .. EXTI15_IRQn are sixteen
 *    separate NVIC lines on every part of the family, so a handler serves
 *    exactly one line and dispatches on nothing; `Exti::isr(lines)` keeps
 *    a mask argument, as a family whose lines share a vector needs it,
 *    and `exti_vector_lines()` answers the one bit each vector owns.
 *
 * 6. The block has no clock gate and no reset in RCC: it runs on the AHB
 *    clock (table 155, hclk), and its edge detection is asynchronous,
 *    which is what makes a line a wake-up source from Stop. Nothing here
 *    turns anything on first - the opposite of GPIO, whose port clock
 *    every configuring verb of pin.hpp opens.
 *
 * 7. The event mask exists for the configurable lines only. EXTI_EMR1
 *    implements bits 0..16 and EXTI_EMR2 only the configurable lines of
 *    the second group (18.7.28, 18.7.30: EM46, EM49, EM50, EM53, EM58,
 *    EM59) - while the STM32H562's device header declares
 *    EXTI_EMR2_EM_Msk as 0x03FFFFFF, every line of the group. The register
 *    description is followed: event() refuses a direct line.
 *
 * What this driver owns, and what it does not. It owns the fabric -
 * lines, triggers, pending bits, masks, the port multiplexer, the
 * vectors - and not the vocabulary of what is wired above line 15. Table
 * 157 lists the PVD on 16, the RTC and TAMP on 17..20, the serial blocks'
 * and I2C's wake-ups, the LPTIMs on 38, 39 and 54..57, and that list is
 * per class (its footnotes take lines away from the H523/H533 and give
 * some to the H543/H553 only). So a peripheral driver that owns a
 * wake-up publishes its own line number (stm32h5/lptim.hpp's
 * `Lptim<n>::exti_line`); `exti_line_implemented()` and
 * `exti_line_configurable()` in stm32h5/device_tables.hpp (the reserve,
 * read off the device header) are how such a number is checked.
 *
 * Direct lines (18.4.2): no trigger selection, no software trigger, no
 * pending bit in the EXTI - the flag to clear is the peripheral's own and
 * the interrupt that reaches the CPU is the peripheral's own; the EXTI
 * only wakes the system. IMR is the one register of this file that
 * touches one, which is why every mask verb is a read-modify-write of one
 * bit: EXTI_IMR1 comes out of reset at 0xFFFE0000 (18.7.27) and EXTI_IMR2
 * at 18.7.29's 0x07DBBFFF for the H56x/H573 less the lines the part has
 * not got (the STM32H562 reads 0x03DBBFFF, docs/stm32h5/exti.md), every
 * direct line already unmasked, and a verb that wrote the whole register would turn off a
 * wake-up somebody else relies on. One of those reset-unmasked lines is
 * the subject of ES0565 2.2.32 (LPTIM2_CH1 on line 49 can hold a wake
 * request that blocks low-power entry); stm32h5/lptim.hpp acts on it.
 *
 * What this file declines: the security and privilege registers
 * (SECCFGR, PRIVCFGR, LOCKR - TrustZone is off on these parts and out of
 * this stratum), and the CPU event path's use (WFE): EMR is written by
 * event(), and a WFE is stm32h5/pwr.hpp's (Pwr::enter() takes one).
 *
 * Errata, ES0565 Rev 9, revision X: nothing in the sheet touches the EXTI
 * itself; 2.2.32 is acted on where its subject lives (above).
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/device_tables.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// Which edge of a configurable line triggers it: EXTI_RTSR and EXTI_FTSR,
/// one bit each; `both` is both bits (18.7.1's note). No level: this
/// controller detects edges and nothing else. `none` is the reset state.
enum class ExtiSense : uint8_t { none = 0, rising = 1, falling = 2, both = 3 };

constexpr bool exti_sense_has_rising(ExtiSense s) {
    return (static_cast<uint8_t>(s) & static_cast<uint8_t>(ExtiSense::rising)) != 0u;
}
constexpr bool exti_sense_has_falling(ExtiSense s) {
    return (static_cast<uint8_t>(s) & static_cast<uint8_t>(ExtiSense::falling)) != 0u;
}

/// One vector's worth of pending bits, the rising and falling halves
/// apart because the silicon keeps them apart (18.7.4, 18.7.5). Bit x of
/// either mask is line x.
struct ExtiPending {
    uint32_t rising = 0;
    uint32_t falling = 0;

    /// The lines that fired at all, whichever edge did it.
    constexpr uint32_t lines() const { return rising | falling; }
    constexpr bool any() const { return lines() != 0u; }
};

/// The GPIO lines a vector answers for: one bit, the vector's own line
/// (fact 5); zero for a vector that is not a GPIO line's.
constexpr uint32_t exti_vector_lines(IRQn_Type v) {
    for (uint8_t line = 0; line < exti_gpio_lines; ++line) {
        if (exti_gpio_irq(line) == v) {
            return static_cast<uint32_t>(1u) << line;
        }
    }
    return 0u;
}

// =============================================================================
// The block
// =============================================================================

class Exti {
public:
    Exti() = delete;

    /// Sixteen on every part of the family, always lines 0..15.
    static constexpr uint8_t gpio_lines = exti_gpio_lines;

    static EXTI_TypeDef& regs() { return *EXTI; }

    /// Does this device have line `line` at all (any kind)?
    static constexpr bool implemented(uint8_t line) { return exti_line_implemented(line); }
    /// Is it a CONFIGURABLE line - trigger selection, software trigger,
    /// pending bits, event mask - rather than a direct one?
    static constexpr bool configurable(uint8_t line) { return exti_line_configurable(line); }
    /// Is it one of the GPIO lines, the only ones with a multiplexer?
    static constexpr bool gpio(uint8_t line) { return line < gpio_lines; }

    /// The NVIC line of a GPIO line, and the lines a vector answers for.
    static constexpr IRQn_Type irq(uint8_t line) { return exti_gpio_irq(line); }
    static constexpr uint32_t vector_lines(IRQn_Type v) { return exti_vector_lines(v); }

    // ---- the trigger selection (18.7.1, 18.7.2) ----------------------------

    /// Enable this line's rising and/or falling edge, the pair written as
    /// one configuration (the pair IS the sense). False, nothing written,
    /// for a line the device does not implement or a DIRECT one.
    static bool sense(uint8_t line, ExtiSense s) {
        volatile uint32_t* const rt = reg(line, Reg::rtsr);
        volatile uint32_t* const ft = reg(line, Reg::ftsr);
        if (!configurable(line) || rt == nullptr || ft == nullptr) {
            return false;
        }
        const uint32_t b = bit(line);
        InterruptGuard guard;   // the pair, every line's: mask_bit()'s reason
        *rt = exti_sense_has_rising(s) ? (*rt | b) : (*rt & ~b);
        *ft = exti_sense_has_falling(s) ? (*ft | b) : (*ft & ~b);
        return true;
    }

    /// The pair read back out of the silicon.
    static ExtiSense sense(uint8_t line) {
        const volatile uint32_t* const rt = reg(line, Reg::rtsr);
        const volatile uint32_t* const ft = reg(line, Reg::ftsr);
        if (!configurable(line) || rt == nullptr || ft == nullptr) {
            return ExtiSense::none;
        }
        const uint32_t b = bit(line);
        const uint8_t v = static_cast<uint8_t>(((*rt & b) != 0u ? 1u : 0u) | ((*ft & b) != 0u ? 2u : 0u));
        return static_cast<ExtiSense>(v);
    }

    // ---- the software trigger (18.7.3) -------------------------------------

    /// EXTI_SWIER: a rising-edge event on a configurable line by hand,
    /// "independent from the setting in EXTI_RTSR and EXTI_FTSR"; the bit
    /// clears itself and reads 0, so this is one store. Its pending bit
    /// lands in RPR - and, fact 4, only with the line's interrupt
    /// unmasked. There is no software falling edge.
    static bool trigger(uint8_t line) {
        volatile uint32_t* const sw = reg(line, Reg::swier);
        if (!configurable(line) || sw == nullptr) {
            return false;
        }
        *sw = bit(line);
        return true;
    }

    // ---- pending (18.7.4, 18.7.5) ------------------------------------------
    //
    // Both registers are write-one-to-clear: a plain store of the bits to
    // clear, no read-modify-write.

    static uint32_t rising_pending() { return regs().RPR1; }
    static uint32_t falling_pending() { return regs().FPR1; }
    static void clear_rising(uint32_t mask) { regs().RPR1 = mask; }
    static void clear_falling(uint32_t mask) { regs().FPR1 = mask; }

    static bool rising_pending(uint8_t line) {
        const volatile uint32_t* const r = reg(line, Reg::rpr);
        return r != nullptr && configurable(line) && (*r & bit(line)) != 0u;
    }
    static bool falling_pending(uint8_t line) {
        const volatile uint32_t* const f = reg(line, Reg::fpr);
        return f != nullptr && configurable(line) && (*f & bit(line)) != 0u;
    }
    static bool pending(uint8_t line) { return rising_pending(line) || falling_pending(line); }

    /// Clear both edges' pending bits of one line, whatever group it is in.
    static bool clear(uint8_t line) {
        volatile uint32_t* const r = reg(line, Reg::rpr);
        volatile uint32_t* const f = reg(line, Reg::fpr);
        if (!configurable(line) || r == nullptr || f == nullptr) {
            return false;
        }
        const uint32_t b = bit(line);
        *r = b;
        *f = b;
        return true;
    }

    // ---- the two masks (18.7.27 .. 18.7.32) --------------------------------
    //
    // One bit at a time, always: the direct lines come out of reset
    // unmasked (the file header), and nothing here writes a whole register.

    /// EXTI_IMR: this line raises a CPU interrupt and wakes the CPU. It is
    /// also what makes the line's PENDING bit appear at all (fact 4).
    static bool interrupt(uint8_t line, bool on) { return mask_bit(reg(line, Reg::imr), line, on); }
    static bool interrupt(uint8_t line) { return mask_read(reg(line, Reg::imr), line); }

    /// EXTI_EMR: this line raises a CPU EVENT - it returns the core from
    /// WFE with no handler and no pending bit (18.4.1). Configurable lines
    /// only (fact 7). Interrupt and event are independent.
    static bool event(uint8_t line, bool on) {
        return configurable(line) && mask_bit(reg(line, Reg::emr), line, on);
    }
    static bool event(uint8_t line) { return configurable(line) && mask_read(reg(line, Reg::emr), line); }

    // ---- the GPIO multiplexer (18.4.3, 18.7.22 .. 18.7.25) ------------------

    /// Point line `line` at port `port`. False for a line that is not a
    /// GPIO line or a port the device header does not declare. A
    /// read-modify-write of EXTICR, setup's or a handler's; the last
    /// writer owns the line and selected() reads back who that is.
    static bool select(uint8_t line, char port) {
        const uint8_t code = exti_port_code(port);
        if (!gpio(line) || code == 0xFFu) {
            return false;
        }
        const uint8_t r = static_cast<uint8_t>(line / 4u);
        const uint32_t shift = static_cast<uint32_t>(line % 4u) * 8u;
        regs().EXTICR[r] = (regs().EXTICR[r] & ~(0xFFu << shift)) | (static_cast<uint32_t>(code) << shift);
        return true;
    }

    /// Which port feeds this line now, as a letter; 0 for a line that is
    /// not a GPIO line or a field holding a code with no port behind it.
    static char selected(uint8_t line) {
        if (!gpio(line)) {
            return 0;
        }
        const uint8_t r = static_cast<uint8_t>(line / 4u);
        const uint32_t shift = static_cast<uint32_t>(line % 4u) * 8u;
        const uint8_t code = static_cast<uint8_t>((regs().EXTICR[r] >> shift) & 0xFFu);
        const char letter = static_cast<char>('A' + code);
        return code < 9u && exti_port_code(letter) == code ? letter : static_cast<char>(0);
    }

    // ---- the ISR body --------------------------------------------------------

    /**
     * The body of a GPIO line's vector, called from the handler the
     * program binds, with the lines that vector answers for -
     * `exti_vector_lines(EXTI3_IRQn)` - so a handler can neither consume
     * nor be confused by another line's pending bits. Read and clear, both
     * registers, the halves returned apart. Two loads and at most two
     * stores; the stores are skipped when nothing of that edge stands.
     */
    [[gnu::always_inline]] static ExtiPending isr(uint32_t lines) {
        ExtiPending p{regs().RPR1 & lines, regs().FPR1 & lines};
        if (p.rising != 0u) {
            regs().RPR1 = p.rising;
        }
        if (p.falling != 0u) {
            regs().FPR1 = p.falling;
        }
        return p;
    }

    // ---- teardown --------------------------------------------------------------

    /// One line back to its reset state: no trigger, no interrupt, no
    /// event, nothing pending - for a configurable line; a direct line's
    /// interrupt mask is CLEARED here, which is not its reset value (the
    /// direct lines come out of reset unmasked), so a direct line is given
    /// back with interrupt(line, true) by whoever wants it open. The
    /// multiplexer is left alone: "give line 3 back to PA3" is a claim.
    static bool release(uint8_t line) {
        const bool cfg = configurable(line);
        (void)interrupt(line, false);
        if (cfg) {
            (void)event(line, false);
            (void)sense(line, ExtiSense::none);
            (void)clear(line);
        }
        return implemented(line);
    }

private:
    enum class Reg : uint8_t { rtsr, ftsr, swier, rpr, fpr, imr, emr };

    static constexpr uint32_t bit(uint8_t line) { return static_cast<uint32_t>(1u) << (line & 31u); }

    /// The register of `line`'s group, null where the group does not
    /// exist on this part (the third is a struct-member question, answered
    /// by the reserve).
    static volatile uint32_t* reg(uint8_t line, Reg r) {
        EXTI_TypeDef& e = regs();
        if (line < 32u) {
            switch (r) {
                case Reg::rtsr: return &e.RTSR1;
                case Reg::ftsr: return &e.FTSR1;
                case Reg::swier: return &e.SWIER1;
                case Reg::rpr: return &e.RPR1;
                case Reg::fpr: return &e.FPR1;
                case Reg::imr: return &e.IMR1;
                case Reg::emr: return &e.EMR1;
            }
        } else if (line < 64u) {
            switch (r) {
                case Reg::rtsr: return &e.RTSR2;
                case Reg::ftsr: return &e.FTSR2;
                case Reg::swier: return &e.SWIER2;
                case Reg::rpr: return &e.RPR2;
                case Reg::fpr: return &e.FPR2;
                case Reg::imr: return &e.IMR2;
                case Reg::emr: return &e.EMR2;
            }
        } else if (line < 96u) {
            // RTSR3 at 0x40 .. FPR3 at 0x50, IMR3 at 0xA0, EMR3 at 0xA4.
            switch (r) {
                case Reg::rtsr: return exti_group3(16u);
                case Reg::ftsr: return exti_group3(17u);
                case Reg::swier: return exti_group3(18u);
                case Reg::rpr: return exti_group3(19u);
                case Reg::fpr: return exti_group3(20u);
                case Reg::imr: return exti_group3(40u);
                case Reg::emr: return exti_group3(41u);
            }
        }
        return nullptr;
    }

    static bool mask_bit(volatile uint32_t* r, uint8_t line, bool on) {
        if (r == nullptr || !implemented(line)) {
            return false;
        }
        const uint32_t b = bit(line);
        // Masked for the read-modify-write alone: the register is every
        // line's, and a handler or a preempting active object that
        // configures another line between the load and the store would
        // have its bit written back as this load found it.
        InterruptGuard guard;
        *r = on ? (*r | b) : (*r & ~b);
        return true;
    }
    static bool mask_read(const volatile uint32_t* r, uint8_t line) {
        return r != nullptr && implemented(line) && (*r & bit(line)) != 0u;
    }
};

// =============================================================================
// One GPIO line, reached through its pad
// =============================================================================

/**
 * The line a pad can raise, with the pin number for a line number and the
 * port letter for the multiplexer's code.
 *
 *   using Key = brio::Pin<'C', 13>;
 *   using KeyInt = brio::ExtInt<Key>;            // line 13, port C
 *   KeyInt::claim(brio::PinPull::down);          // input + pull + EXTICR
 *   KeyInt::configure(brio::ExtiSense::rising);
 *   KeyInt::arm(true);
 *   brio::Nvic::enable(KeyInt::irq());           // EXTI13_IRQn
 *
 *   extern "C" void EXTI13_IRQHandler() {
 *       if (brio::Exti::isr(KeyInt::mask).rising != 0u) { ... post an event ... }
 *   }
 *
 * The pad keeps its GPIO mode. The EXTI watches the port's input, which
 * GPIO leaves live in input, output and alternate modes alike (RM0481
 * 13.3.8 .. 13.3.10: the Schmitt trigger is on in all three), so a line
 * can watch a pad a program is driving or a peripheral owns - measured, and the reason claim() and
 * select() are separate verbs. Only analog mode, the input buffer off,
 * hides a pad from its line. The verbs are Exti's for this one line, with
 * the same contexts (the file header).
 */
template <class P>
struct ExtInt {
    ExtInt() = delete;

    static_assert(exti_port_code(P::port_letter) != 0xFFu,
                  "brio ExtInt: this device has no GPIO port of that letter, so no EXTICR "
                  "code selects it (ports A..D and H on every STM32H5, E..G from the H523 "
                  "class, I on the H56x/H57x and H5Ex/H5Fx)");
    static_assert(P::pin_number < exti_gpio_lines,
                  "brio ExtInt: the EXTI has one line per PIN NUMBER and there are sixteen");

    using pin = P;

    /// The line IS the pin number (18.4.3): no table, no per-package gate -
    /// every bonded pad of every port reaches the line of its own number.
    static constexpr uint8_t line = P::pin_number;
    static constexpr uint32_t mask = static_cast<uint32_t>(1u) << line;
    static constexpr char port = P::port_letter;

    static constexpr IRQn_Type irq() { return Exti::irq(line); }

    /// Point the line at THIS pad's port, leaving the pad's mode alone.
    static bool select() { return Exti::select(line, port); }
    /// Is this pad's port the one the line listens to now?
    static bool selected() { return Exti::selected(line) == port; }

    /// The common case: the pad in input mode with `pull`, then the line
    /// pointed at its port.
    static bool claim(PinPull pull = PinPull::none) {
        P::input(pull);
        return select();
    }

    static bool configure(ExtiSense s) { return Exti::sense(line, s); }
    static ExtiSense sense() { return Exti::sense(line); }

    static bool arm(bool on) { return Exti::interrupt(line, on); }
    static bool armed() { return Exti::interrupt(line); }
    static bool event(bool on) { return Exti::event(line, on); }
    static bool event() { return Exti::event(line); }

    static bool trigger() { return Exti::trigger(line); }
    static bool rising_pending() { return Exti::rising_pending(line); }
    static bool falling_pending() { return Exti::falling_pending(line); }
    static bool pending() { return Exti::pending(line); }
    static bool clear() { return Exti::clear(line); }

    /// The line back to reset (the multiplexer left alone) and the pad
    /// back to analog.
    static void release() {
        (void)Exti::release(line);
        P::release();
    }
};

/**
 * The one-pad-per-line rule as a compile-time check. Sixteen lines are
 * shared by every port, so a program that arms PA3 and PB3 has a bug the
 * silicon will not report. The program can state its set:
 *
 *   static_assert(brio::exti_lines_distinct<KeyInt, SensorInt>(), "two pads on one line");
 *
 * Nothing enforces that the assertion is written.
 */
template <class... Ints>
constexpr bool exti_lines_distinct() {
    uint32_t seen = 0;
    bool ok = true;
    ((ok = ok && (seen & Ints::mask) == 0u, seen |= Ints::mask), ...);
    (void)seen;
    return ok;
}

} // namespace brio

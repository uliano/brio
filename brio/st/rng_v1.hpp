/*
 * rng_v1.hpp
 *
 * ST's true random number generator, version 1, for a program that needs
 * random words from the hardware rather than a sequence it could reproduce:
 * `Rng`, a monostate resource (a class of static members standing for the one
 * generator). The smallest use:
 *
 *     if (!brio::Rng::init(clock)) { ... }          // the generator has no clock
 *     if (const auto v = brio::Rng::read()) { use(*v); }
 *     else if (brio::Rng::last_error() == brio::RngError::seed_error) {
 *         recovered = brio::Rng::recover();   // false: again, before the next read()
 *     }
 *
 * One driver for every chip that carries the three registers of this
 * version: the STM32F4 (RM0090 ch. 24), the STM32G4 (RM0440 ch. 26) and the
 * STM32G0 parts with cryptography (RM0444 ch. 19), and WCH's CH32V303RC and
 * CH32V303VC (CH32FV2x_V3xRM ch. 29), of the older design. The generator whose
 * conditioning software configures is brio/st/rng_v3.hpp. What the chip
 * decides around the block - its address, its clocks, its interrupt line -
 * comes from the chip's table, the parameter `C` (RngV1Chip); a program
 * includes its family's rng.hpp, which gives the driver the name Rng.
 *
 * Who calls what. init(), recover() and release() are setup verbs, for main
 * or an active object's handler, after the clock task: init() and recover()
 * wait for the first word, at most `default_spins` status reads (recover() in
 * the later design as many again, for the twelve words of fact 4), and answer
 * false when it never came. read() does not wait: it answers a word or
 * nothing, the reason kept for last_error(); read_blocking() is the bounded
 * wait over it. isr() is the interrupt body the program's handler for irq()
 * calls; it clears the latched error flags and leaves the word for the
 * handler to take. read() keeps the previous word as the comparison value
 * (one word of state, no guard), so the words are taken from one context.
 * Nothing here masks interrupts.
 *
 * Seven facts shape the file.
 *
 * 1. TWO DESIGNS STAND BEHIND ONE SET OF REGISTERS, and the chip's table
 *    says which (`conditions`). In the older one, the STM32F4's, ring
 *    oscillators seed a shift register that is handed over a word at a time,
 *    forty RNG clocks apart (24.2, 24.3). In the later one a conditioning
 *    stage makes 128 bits at once: DRDY stands until the fourth word of a
 *    set is read, and a second set may already wait behind it (26.3.5). A
 *    status read before each data read, which is what read() does, is right
 *    in both.
 *
 * 2. It has a clock of its own, and the monitor compares it with HCLK: CECS
 *    rises when f(RNG) is below f(HCLK)/16 in the older design (24.4.2) and
 *    below f(HCLK)/32 in the later (26.3.6). Which clock that is, and
 *    whether the program's Clock type gives it, is the table's:
 *    start_clock<Clock>() refuses at compile time a clock that cannot serve.
 *
 * 3. The first word is not used, and no word may repeat the one before.
 *    FIPS PUB 140-2 asks that the first number after RNGEN "should not be
 *    used, but saved for comparison with the next" (24.3.1). init() performs
 *    the discard and read() the comparison: a repeated word is reported and
 *    not handed out. The later design runs health tests of its own in
 *    hardware; the comparison costs one word of state and stays.
 *
 * 4. The two errors are not the same kind. A clock error means that the
 *    generator has stopped, and "has no impact on the previously generated
 *    random numbers" (24.3.2, 26.3.7): it ends by itself when the clock is
 *    right again, so read() refuses for as long as CECS stands and no
 *    longer. After a seed error the noise itself was faulty: a word standing
 *    in the data register "must not be used as it may not have enough
 *    entropy", even when the noise is good again and SECS has fallen. So
 *    read() refuses from the latched flag SEIS as well, until recover() has
 *    run the chapter's sequence: SEIS cleared, then in the older design RNGEN
 *    cleared and set (24.3.2), in the later twelve words read and thrown
 *    away and SEIS looked at again (26.3.7).
 *
 * 5. A zero word is not a random number: "the zero value means that a seed
 *    error occurred between RNG_SR polling and RNG_DR output reading"
 *    (26.7.3, and RM0386 19.3.5 for the STM32F469's generator, of the older
 *    design). RM0090 is silent about it; read() answers seed_error for it
 *    everywhere, since a true zero comes once in 2^32 words and costs then no
 *    more than a recover() that was not needed.
 *
 * 6. The two latched flags are cleared by writing 0, and writing 1 changes
 *    nothing: a clearing store therefore writes 1 to the flag it leaves
 *    alone, so that an error raised since the status was read is not lost.
 *    One interrupt enable serves DRDY, SEIS and CEIS alike, so isr() reports
 *    all three.
 *
 * 7. A generator may have no reset line in the RCC (the CH32V303's has none),
 *    and then a word made before a stop, and a latched error, outlive it. Where
 *    the table has no reset(), init() puts them away by hand, RNGEN clear, and
 *    there is no reset_block(). How many words after an enable are not to be
 *    used is the table's as well (`first_words`): one, but for a chip whose
 *    first word is no random number at all.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/chip.hpp"
#include "st/regs/rng_v1.hpp"
#include "util/register.hpp"

namespace brio {

/// Fact 2's rule as arithmetic: does an RNG clock clear f(HCLK) / `divisor`?
/// Written as a multiplication so that a division never rounds the answer in
/// the caller's favour.
constexpr bool rng_clock_ratio_ok(uint32_t rng_clk_hz, uint32_t hclk_hz, uint32_t divisor) {
    return rng_clk_hz != 0u &&
           static_cast<uint64_t>(rng_clk_hz) * divisor >= static_cast<uint64_t>(hclk_hz);
}

/// Why a read gave no word.
enum class RngError : uint8_t {
    not_ready,     ///< DRDY is clear: the next word is still being made
    seed_error,    ///< the noise failed its test: recover()
    clock_error,   ///< CECS stands: the RNG clock is too slow, or absent
    repeated,      ///< the word equalled the one before it (the FIPS continuous test)
};

/// What the driver asks of a chip beside StChip. The generator is one a
/// chip, so nothing here is a template over an instance.
template <typename C>
concept RngV1Chip = StChip<C> && requires(bool on) {
    { C::regs() } -> std::same_as<RngV1Regs::Block<typename C::Word>&>;
    /// Whether a conditioning stage makes the words (fact 1).
    { C::conditions } -> std::convertible_to<bool>;
    /// The interrupt line, which another block may share.
    { C::line } -> std::convertible_to<typename C::Irq>;
    /// Its bus clock gate, written and read.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    /// Three a table may state. reset(), a pulse of its reset line, where the
    /// chip has one, and `first_words`, how many words after an enable are
    /// thrown away, where one is not enough (fact 7). And `random_words =
    /// false` where the words were measured not to pass for random bits, which
    /// changes nothing here and is for a program, and for the suite, to read.
    /// One more, a template over the program's clock and checked where a
    /// clock is in hand:
    ///     C::template start_clock<Clock>()
    /// refuses at compile time a Clock that gives the generator nothing to
    /// run on or trips fact 2's monitor, starts and selects the RNG clock,
    /// and answers whether it runs.
};

/// The generator: a family's Rng.
template <RngV1Chip C>
struct RngV1 {
    RngV1() = delete;

    using Chip = C;
    using Regs = RngV1Regs;
    using Cr = Regs::Cr;
    using Sr = Regs::Sr;

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }
    static constexpr typename C::Irq irq() { return C::line; }

    // ---- the clock gate --------------------------------------------------------

    static void clock(bool on) { C::bus_clock(on); }
    static bool clock() { return C::bus_clock(); }
    /// The peripheral's reset line, where the chip has one: every register
    /// at its reset value, the analog part restarted.
    static constexpr bool has_reset_line = requires { C::reset(); };
    static void reset_block()
        requires has_reset_line
    {
        C::reset();
    }

    // ---- the control register (26.7.1) ------------------------------------------

    /// RNG_CR.RNGEN: the analog part, the logic behind it and the monitors.
    static void enable(bool on) { control(Cr::rngen, on); }
    static bool enabled() { return (regs().CR & Cr::rngen) != 0u; }

    /// RNG_CR.IE: one interrupt for all three events (DRDY, SEIS, CEIS).
    static void interrupt(bool on) { control(Cr::ie, on); }
    static bool interrupt() { return (regs().CR & Cr::ie) != 0u; }

    // ---- the status register (26.7.2) -------------------------------------------

    /// DRDY: a valid word is waiting in RNG_DR.
    static bool ready() { return (regs().SR & Sr::drdy) != 0u; }

    /// SECS and CECS: what is wrong at this moment, as opposed to what went
    /// wrong at some point (SEIS and CEIS below).
    static bool seed_error() { return (regs().SR & Sr::secs) != 0u; }
    static bool clock_error() { return (regs().SR & Sr::cecs) != 0u; }

    /// SEIS and CEIS: set with their current status and cleared only by
    /// software.
    static bool seed_error_flag() { return (regs().SR & Sr::seis) != 0u; }
    static bool clock_error_flag() { return (regs().SR & Sr::ceis) != 0u; }

    /// Clear one latched flag and leave the other (fact 6).
    static void clear_seed_error() { regs().SR = Sr::ceis; }
    static void clear_clock_error() { regs().SR = Sr::seis; }

    // ---- the data register (26.7.3) ---------------------------------------------

    /// RNG_DR, raw: the caller has checked DRDY and the errors itself.
    static uint32_t value() { return regs().DR; }

    /**
     * One random word, or the reason there is none (last_error()): a seed
     * error refuses, current or latched (fact 4); a clock error refuses while
     * it stands, though a word made before it is still good, and value() is
     * how a caller takes it deliberately; DRDY decides readiness; and the word
     * is compared with the previous one before it is handed out. Does not
     * wait: two register reads and the tests.
     */
    static std::optional<uint32_t> read() {
        const uint32_t sr = regs().SR;
        if ((sr & (Sr::secs | Sr::seis)) != 0u) {
            last_error_ = RngError::seed_error;
            return std::nullopt;
        }
        if ((sr & Sr::cecs) != 0u) {
            last_error_ = RngError::clock_error;
            return std::nullopt;
        }
        if ((sr & Sr::drdy) == 0u) {
            last_error_ = RngError::not_ready;
            return std::nullopt;
        }
        const uint32_t v = regs().DR;
        if (v == 0u) {
            last_error_ = RngError::seed_error;
            return std::nullopt;
        }
        if (v == previous_) {
            last_error_ = RngError::repeated;
            return std::nullopt;
        }
        previous_ = v;
        return v;
    }

    /// Why the last `read()` gave nothing. Meaningless after one that gave
    /// a word.
    static RngError last_error() { return last_error_; }

    /// What the bounded waits of this file allow when the caller names no
    /// count: turns of a loop that reads the status register. A word takes
    /// about a microsecond and the start-up a few, so an exhausted count is a
    /// fault and not a slow start.
    static constexpr uint32_t default_spins = 100'000u;

    /// A bounded wait for one word: `spins` calls of read() at most. An
    /// error ends it at once; a repeated word does not.
    static std::optional<uint32_t> read_blocking(uint32_t spins = default_spins) {
        for (uint32_t i = 0; i < spins; ++i) {
            const auto v = read();
            if (v) {
                return v;
            }
            if (last_error_ != RngError::not_ready && last_error_ != RngError::repeated) {
                return std::nullopt;
            }
        }
        return std::nullopt;
    }

    // ---- bring-up and recovery ---------------------------------------------------

    /**
     * The RNG clock, the gate, a reset of the block (or, with no reset line,
     * what stands in for it), so that nothing an earlier use left - a latched
     * error, a word of faulty noise - outlives it, the enable and the discard
     * of the first word. Call it after the clock
     * task's init(); the Clock type is checked at compile time by the chip's
     * table. Waits for that word, discard_first()'s bounded wait. False when
     * the RNG clock did not start, when the word never arrived, or when an
     * error stood while waiting for it.
     */
    template <typename Clock>
    static bool init(Clock) {
        if (!C::template start_clock<Clock>()) {
            return false;
        }
        clock(true);
        if constexpr (has_reset_line) {
            reset_block();
        } else {
            regs().CR = 0u;
            regs().SR = 0u;   // SEIS and CEIS both written 0
            take_standing();
        }
        enable(true);
        return discard_first();
    }

    /**
     * After a seed error, the chapter's sequence (fact 4), and then the first
     * new word discarded like the first word after any enable. It waits: the
     * later design has to make most of the twelve words it throws away, a
     * bounded wait. False when the noise is still faulty, the RNG clock too
     * slow or no word came: the recovery is not complete, words of the faulty
     * noise may still come, and the call is to be repeated before the next
     * read().
     */
    static bool recover() {
        if constexpr (C::conditions) {
            // SEIS is set together with SECS, and nothing says that it comes
            // back while SECS stands: it is cleared once the noise is good, so
            // that a recovery that failed leaves read() its reason to refuse.
            if (seed_error()) {
                make_room();
                if (seed_error()) {
                    return false;
                }
            }
            if (clock_error()) {
                return false;   // no word would come: SEIS stays, and read() refuses
            }
            clear_seed_error();
            if (!clean_pipeline()) {
                return false;
            }
        } else {
            clear_seed_error();
            enable(false);
            if constexpr (!has_reset_line) {
                take_standing();
            }
            enable(true);
        }
        return discard_first();
    }

    /// How many words discard_first() throws away (fact 7).
    static constexpr uint8_t first_words = [] {
        if constexpr (requires { C::first_words; }) {
            return C::first_words;
        } else {
            return uint8_t{1};
        }
    }();

    /// Throw away the first word, or the chip's first words, and remember the
    /// last as the comparison value (fact 3). False when an error stands, or
    /// when they had not all arrived within `spins` status reads.
    static bool discard_first(uint32_t spins = default_spins) {
        uint8_t left = first_words;
        for (uint32_t i = 0; i < spins; ++i) {
            const uint32_t sr = regs().SR;
            if ((sr & (Sr::secs | Sr::seis | Sr::cecs)) != 0u) {
                return false;
            }
            if ((sr & Sr::drdy) != 0u) {
                previous_ = regs().DR;
                if (--left == 0u) {
                    return true;
                }
            }
        }
        return false;
    }

    // ---- the ISR body --------------------------------------------------------------

    /// What one interrupt found: any of the three sources may have raised it.
    struct RngEvent {
        bool ready = false;
        bool seed_error = false;
        bool clock_error = false;
    };

    /**
     * Reports the three sources and clears the latched flags it reports; the
     * word, if any, is left in RNG_DR for the handler to take with read().
     * An event with `seed_error` set is recover()'s to answer: the flag that
     * made read() refuse has just been cleared, and a word made of the faulty
     * noise may be standing.
     */
    [[gnu::always_inline]] static RngEvent isr() {
        const uint32_t sr = regs().SR;
        RngEvent e{};
        e.ready = (sr & Sr::drdy) != 0u;
        e.seed_error = (sr & Sr::seis) != 0u;
        e.clock_error = (sr & Sr::ceis) != 0u;
        const uint32_t seen = sr & (Sr::seis | Sr::ceis);
        if (seen != 0u) {
            regs().SR = seen ^ (Sr::seis | Sr::ceis);   // 0 to what is reported, 1 to the rest
        }
        return e;
    }

    /// Everything off: the interrupt masked, the generator disabled, the flags
    /// cleared and the gate shut. The RNG clock's source is left as it is.
    static void release() {
        interrupt(false);
        enable(false);
        regs().SR = 0u;   // SEIS and CEIS both written 0
        clock(false);
    }

private:
    /// The word a stop left standing, taken: with no reset line it would be
    /// the first after the enable (fact 7).
    static void take_standing() {
        if (ready()) {
            (void)value();
        }
    }

    /// Take the words that stand, two sets at most (26.3.8): with both buffers
    /// full nothing samples the noise, and SECS could not fall.
    static void make_room() {
        for (uint8_t i = 0; i < 8u; ++i) {
            (void)value();
        }
    }

    /// "Read out 12 words from the RNG_DR register, and discard each of them
    /// in order to clean the pipeline" (26.3.7). A read with DRDY clear returns
    /// zero and takes no word (26.3.5), so what is counted is the words DRDY
    /// announced. False when an error ends it, or when `default_spins` status
    /// reads have not seen twelve.
    static bool clean_pipeline() {
        uint8_t words = 0;
        for (uint32_t i = 0; i < default_spins; ++i) {
            const uint32_t sr = regs().SR;
            if ((sr & (Sr::secs | Sr::seis | Sr::cecs)) != 0u) {
                return false;
            }
            if ((sr & Sr::drdy) != 0u) {
                (void)value();
                if (++words == 12u) {
                    return true;
                }
            }
        }
        return false;
    }

    static void control(uint32_t bit, bool on) {
        auto& r = regs();
        const uint32_t cr = r.CR;
        r.CR = on ? (cr | bit) : (cr & ~bit);
    }

    static inline uint32_t previous_ = 0;
    static inline RngError last_error_ = RngError::not_ready;
};

} // namespace brio

/*
 * rng_v3.hpp
 *
 * ST's true random number generator, version 3, for a program that needs
 * random words from the hardware rather than a sequence it could reproduce -
 * keys, nonces, seeds: `Rng`, a monostate resource (a class of static members
 * standing for the one generator).
 *
 *     if (!brio::Rng::init(clock)) { ... }         // the generator did not come up
 *     uint32_t key[4];
 *     if (brio::Rng::fill_blocking(key) != 4u &&   // a short count: see last_error()
 *         brio::Rng::last_error() == brio::RngError::seed_error) {
 *         (void)brio::Rng::recover();              // then fill again; false: no words
 *     }
 *
 * One driver for every chip that carries the five registers of this version,
 * whose conditioning software configures under a reset of its own (RM0481
 * ch. 36). The generator without that is brio/st/rng_v1.hpp. What the chip
 * decides around the block - its address, its bus clock, the sources of its
 * sampling clock, its interrupt line, the values of its certified
 * configuration - comes from the chip's table, the parameter `C`
 * (RngV3Chip); a program includes its family's rng.hpp, which gives the
 * driver the name Rng.
 *
 * Who calls what. init(), configure(), recover(), release() and
 * fill_blocking() are called from setup in main() or from an active
 * object's handler (an active object is a brio task the kernel serves one
 * event at a time), after the clock task: init() and recover() wait for
 * the first words, fill_blocking() for each set, at most `spins` status
 * reads, and answer false (or a short count) when they never came. read()
 * and fill() do not wait: they take what the output buffer holds and say how
 * much. isr() is the interrupt body the program's handler for irq() calls.
 * The words are taken from one context. Nothing here masks interrupts.
 *
 * Seven facts shape this file.
 *
 * 1. The words come in fours. The conditioning stage hands over 128 bits
 *    at a time into a four-word output buffer, DRDY stands until the
 *    fourth word is read, and a second set may already wait in the
 *    conditioning register (36.3.3, 36.3.5: "read the content of the
 *    RNG_DR register up to four consecutive times"). So the unit is the
 *    run: fill(span) takes up to four words per DRDY with one status
 *    read per set, and read() is its degenerate case.
 *
 * 2. It is configured once, under CONDRST. The configuration bits
 *    (CONFIG1..3, NISTC, CLKDIV, ARDIS, CED) and the NSCR and HTCR
 *    registers are taken only while CONDRST is set, for CR in the same
 *    write, and the conditioning restarts when CONDRST is written back to 0,
 *    the bit falling by itself after "about 2 AHB clock cycles + 2 RNG clock
 *    cycles" (36.7.1, 36.7.4, 36.7.5), and so never while the RNG clock does
 *    not run. configure() is that pair of writes
 *    and the wait. CONFIGLOCK freezes the lot until the next RNG reset and
 *    is offered as a separate, one-way verb.
 *
 * 3. The configurations are the vendor's, not ours. Table 360 names
 *    three: A, the NIST SP800-90B certified one, whose values the table
 *    sends the reader to AN4230 for and which the chip's table supplies; B,
 *    faster and not NIST-compliant; C, the AIS-31 one. RngConfig offers
 *    exactly these, plus the reset configuration, and no free-form fields:
 *    the fields are "reserved to the RNG configuration", to be loaded with
 *    the recommended values (36.7.1). B departs from the table in one value,
 *    for a reason rng_registers() states beside it.
 *
 * 4. It has its own clock, and the ratio is what it checks. The noise is
 *    sampled on rng_clk, and with clock error detection on (CED = 0) the
 *    generator flags CECS when that clock is not above HCLK / 32 (36.3.6).
 *    The rate ST validated it at is 48 MHz (36.6.2), and "the noise source
 *    sampling must be 48 MHz or less" (table 360 note 3). Which sources the
 *    chip has, and which of them the program's Clock type runs, is the
 *    table's to know: init<source>() refuses at compile time one that cannot
 *    serve. kernel_clock() writes any of the chip's selections, and cannot
 *    check it: the caller starts the source. After a low-power mode that
 *    stops the source init() is called again - what it does is every step the
 *    generator needs.
 *
 * 5. The rate is the chapter's arithmetic (36.5). Under configuration A or
 *    C, four words every 203 x N AHB cycles when HCLK is below 1.6 x
 *    f(rng_clk), every 128 x N RNG cycles above it, N = 2 (NISTC = 0
 *    ignores CONFIG3 and runs two conditioning loops, 36.7.1): with the AHB
 *    at 250 MHz and the generator at 48 MHz, 256 cycles of 48 MHz, 5.33 us
 *    per four words. Configuration B: 203 AHB cycles per four below 6.5 x
 *    f(rng_clk). docs/st/rng_v3.md has the measurements.
 *
 * 6. Errors are of two kinds and recover differently. A clock error
 *    (CEIS/CECS): CECS falls by itself when the clock is right again, and the
 *    program clears CEIS, or calls recover(). CEIS may rise once more by
 *    itself while the first words are read, CECS staying down (STM32H562RG,
 *    docs/st/rng_v3.md): fill() then says clock_error again, and a second
 *    clear ends it. After recover() it was not seen. A seed error (SEIS/SECS) stops the generator; with
 *    the auto-reset on (ARDIS = 0, every configuration here) the program
 *    clears SEIS and the generator restarts by itself, and recover()
 *    runs 36.3.7's full sequence (CONDRST pulse, wait, clear SEIS, SECS
 *    gone) whatever ARDIS says. A word read while SEIS stands, or a zero
 *    word, is not used (36.3.5's note: zero means a seed error between
 *    the status read and the data read). The two latched flags are cleared
 *    by writing 0, and writing 1 changes nothing: a clearing store writes 1
 *    to the flag it leaves alone.
 *
 * 7. A hardware fault is a tamper (36.3.7, "RNG tamper errors"): the
 *    generator stops and only an RCC reset brings it back - release()
 *    then init().
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>
#include <optional>
#include <span>

#include "st/chip.hpp"
#include "st/regs/rng_v3.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// Table 360's configurations, and the reset one (fact 3).
enum class RngConfig : uint8_t {
    nist,      ///< configuration A, the chip table's values (NIST SP800-90B)
    fast,      ///< configuration B: faster, not NIST-compliant
    ais31,     ///< configuration C: AIS-31 tested, the baseline speed
    reset,     ///< the register values out of an RCC reset (36.7.1, 36.7.4, 36.7.5)
};

/// The three register images of one configuration, CLKDIV 0 and CED 0
/// (clock error detection on) in CR, CONDRST and RNGEN clear.
struct RngRegisters {
    uint32_t cr = 0;
    uint32_t nscr = RngV3Regs::Nscr::reg.reset;
    uint32_t htcr = 0;
};

/// `nist` is the chip table's configuration A.
constexpr RngRegisters rng_registers(RngConfig c, const RngRegisters& nist) {
    using Cr = RngV3Regs::Cr;
    switch (c) {
        case RngConfig::nist:
            return nist;
        case RngConfig::fast:
            // Table 360, B: NISTC = 1, CONFIG1 = 0x18, CONFIG2 = 0, CONFIG3 = 0.
            // The table prints HTCR 0x0000 for it, and with that value the
            // STM32H562 raises a seed error at once (measured,
            // docs/st/rng_v3.md): B takes the 0xAAC7 of C, which the table's
            // note 4 says "can be fixed in the RNG driver (it does not depend
            // upon the STM32 product)".
            return {Cr::config1.of(0x18) | Cr::nistc, RngV3Regs::Nscr::reg.reset, 0x0000'AAC7u};
        case RngConfig::ais31:
            // Table 360, C: NISTC = 0, CONFIG1 = 0x0F, CONFIG2 = 0, CONFIG3 = 0xD.
            return {Cr::config1.of(0x0F) | Cr::config3.of(0xD), RngV3Regs::Nscr::reg.reset, 0x0000'AAC7u};
        case RngConfig::reset:
            return {RngV3Regs::Cr::reg.reset, RngV3Regs::Nscr::reg.reset, RngV3Regs::Htcr::reg.reset};
    }
    return {};
}

/// The clock check's ratio (fact 4): the RNG clock above HCLK / 32.
constexpr bool rng_clock_ratio_ok(uint32_t rng_clk_hz, uint32_t hclk_hz) {
    return static_cast<uint64_t>(rng_clk_hz) * 32u > static_cast<uint64_t>(hclk_hz);
}

/// AHB cycles per set of four words at a given configuration and rates
/// (36.5), the figure a measurement is compared with. Meant for constant
/// arguments: at run time its 64-bit divide is a library call.
constexpr uint32_t rng_cycles_per_four(RngConfig c, uint32_t hclk_hz, uint32_t rng_hz) {
    if (c == RngConfig::fast) {
        if (static_cast<uint64_t>(hclk_hz) * 10u < static_cast<uint64_t>(rng_hz) * 65u) {
            return 203u;
        }
        return static_cast<uint32_t>(static_cast<uint64_t>(32u) * hclk_hz / rng_hz);
    }
    constexpr uint32_t n = 2u;   // NISTC = 0 in A, C and reset: two loops
    if (static_cast<uint64_t>(hclk_hz) * 10u < static_cast<uint64_t>(rng_hz) * 16u) {
        return 203u * n;
    }
    return static_cast<uint32_t>(static_cast<uint64_t>(128u * n) * hclk_hz / rng_hz);
}

/// Why the last read() or fill() came back short.
enum class RngError : uint8_t {
    none,
    not_ready,     ///< DRDY clear: the next set is still being conditioned
    seed_error,    ///< SEIS or SECS standing, or a zero word (fact 6)
    clock_error,   ///< CEIS or CECS standing (fact 4)
};

/// What one interrupt reported.
struct RngEvent {
    bool data_ready = false;
    bool seed_error = false;
    bool clock_error = false;
};

/// What the driver asks of a chip beside StChip. The generator is one a
/// chip, so nothing here is a template over an instance.
template <typename C>
concept RngV3Chip = StChip<C> && requires(bool on, typename C::Source source) {
    { C::regs() } -> std::same_as<RngV3Regs::Block<typename C::Word>&>;
    /// The interrupt line.
    { C::line } -> std::convertible_to<typename C::Irq>;
    /// Its bus clock gate, written and read, and its reset pulse, which lasts
    /// two RNG clock cycles at least (36.3.8, release()).
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    C::reset();
    /// C::Source names the sampling clocks the chip can select, and
    /// kernel_clock() selects one, answering whether the selection was taken,
    /// and reads it back. init() runs on default_source unless told otherwise.
    { C::kernel_clock(source) } -> std::same_as<bool>;
    { C::kernel_clock() } -> std::same_as<typename C::Source>;
    { C::default_source } -> std::convertible_to<typename C::Source>;
    /// Table 360's configuration A for this chip.
    { C::nist() } -> std::same_as<RngRegisters>;
    /// One more, a template over the program's clock and checked where a
    /// clock is in hand:
    ///     C::template start_source<source, Clock>()
    /// refuses at compile time a source that Clock does not run or that trips
    /// fact 4's rules, starts and selects it, and answers whether it runs.
};

// =============================================================================
// The resource
// =============================================================================

/// The generator: a family's Rng.
template <RngV3Chip C>
struct RngV3 {
    RngV3() = delete;

    using Chip = C;
    using Source = typename C::Source;
    using Regs = RngV3Regs;
    using Cr = Regs::Cr;
    using Sr = Regs::Sr;

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }
    static constexpr typename C::Irq irq() { return C::line; }

    // ---- clocks and reset ------------------------------------------------------

    static void bus_clock(bool on) { C::bus_clock(on); }
    static bool bus_clock() { return C::bus_clock(); }
    static void reset_block() { C::reset(); }

    /// The sampling clock's selection, any of the chip's (fact 4). The caller
    /// starts the source.
    static bool kernel_clock(Source s) { return C::kernel_clock(s); }
    static Source kernel_clock() { return C::kernel_clock(); }

    // ---- configuration (fact 2) ------------------------------------------------

    /// The bounded wait for CONDRST to clear and for DRDY.
    static constexpr uint32_t default_spins = 200'000u;

    /**
     * Load a configuration with the generator stopped and restart the
     * conditioning: CR with CONDRST set and the configuration (RNGEN
     * clear, so CLKDIV and CED are writable, 36.7.1), NSCR and HTCR
     * (taken only while CONDRST stands, 36.7.4/5), CONDRST cleared and
     * its fall awaited, then RNGEN and IE as asked. False when CONDRST
     * never falls, or when CONFIGLOCK is set (every write but the enable
     * is ignored then - lock() says why). The RNG clock must run: without it
     * CONDRST does not fall (STM32H562RG, docs/st/rng_v3.md). init() has
     * started its source; a program that calls this alone starts it first.
     * `clock_check` false sets CED.
     * The first words follow ready() - init() waits for them.
     */
    static bool configure(RngConfig c, bool interrupt = false, bool clock_check = true,
                          uint8_t clkdiv = 0, uint32_t spins = default_spins) {
        auto& r = regs();
        if ((r.CR & Cr::configlock) != 0u) {
            return false;
        }
        const RngRegisters v = rng_registers(c, C::nist());
        const uint32_t cfg = v.cr | Cr::clkdiv.of(clkdiv) | (clock_check ? 0u : Cr::ced.mask);
        r.CR = r.CR & ~(Cr::rngen | Cr::ie);   // CLKDIV and CED change only while off
        r.CR = cfg | Cr::condrst;
        r.NSCR = v.nscr;
        r.HTCR = v.htcr;
        r.CR = cfg;
        for (uint32_t i = 0; (r.CR & Cr::condrst) != 0u; ++i) {
            if (i >= spins) {
                return false;
            }
        }
        r.CR = cfg | Cr::rngen | (interrupt ? Cr::ie.mask : 0u);
        config_ = c;
        set_left_ = 0;
        return true;
    }

    /// CONFIGLOCK: the configuration frozen until the next RNG reset
    /// (36.7.1, "set once"). Keeps CR's other bits.
    static void lock() { regs().CR = regs().CR | Cr::configlock; }
    static bool locked() { return (regs().CR & Cr::configlock) != 0u; }

    static RngConfig configuration() { return config_; }

    /**
     * Bring the generator up: the sampling clock's source started and
     * selected (the chip table's default unless `source` names another), the
     * bus clock on, a block reset, `cfg` loaded (the NIST configuration
     * unless told otherwise), and the first words awaited. The chip's table
     * checks the source against the Clock type at compile time. False when
     * the source does not start, CONDRST does not fall, or no word comes.
     */
    template <Source source = C::default_source, typename Clock>
    static bool init(Clock, RngConfig cfg = RngConfig::nist, uint32_t spins = default_spins) {
        if (!C::template start_source<source, Clock>()) {
            return false;
        }
        bus_clock(true);
        reset_block();
        if (!configure(cfg, false, true, 0, spins)) {
            return false;
        }
        return wait_ready(spins);
    }

    /// RNGEN alone (36.3.8: the output buffer stays readable while off).
    static void enable(bool on) {
        regs().CR = on ? (regs().CR | Cr::rngen) : (regs().CR & ~Cr::rngen);
    }
    static bool enabled() { return (regs().CR & Cr::rngen) != 0u; }

    /// IE: one enable for DRDY, SEIS and CEIS (table 358).
    static void interrupt(bool on) {
        regs().CR = on ? (regs().CR | Cr::ie) : (regs().CR & ~Cr::ie);
    }

    // ---- status (36.7.2) -------------------------------------------------------

    static uint32_t status() { return regs().SR; }
    static bool ready() { return (regs().SR & Sr::drdy) != 0u; }
    static bool seed_error() { return (regs().SR & Sr::secs) != 0u; }
    static bool clock_error() { return (regs().SR & Sr::cecs) != 0u; }
    static bool seed_error_flag() { return (regs().SR & Sr::seis) != 0u; }
    static bool clock_error_flag() { return (regs().SR & Sr::ceis) != 0u; }
    /// SEIS and CEIS are rc_w0: written 0 to clear, 1 to leave. CEIS may have
    /// to be cleared once more (fact 6).
    static void clear_seed_error() { regs().SR = Sr::ceis; }
    static void clear_clock_error() { regs().SR = Sr::seis; }

    static bool wait_ready(uint32_t spins = default_spins) {
        for (uint32_t i = 0; i < spins; ++i) {
            if (ready()) {
                return true;
            }
        }
        return false;
    }

    // ---- the words (fact 1) ----------------------------------------------------

    /**
     * Up to `out.size()` words from what the output buffer holds now.
     * 36.3.5's polling procedure, per set of four: RNG_SR read once - no
     * error flag, DRDY set - then RNG_DR read "up to four consecutive
     * times", each word checked non-zero (a zero is a seed error between
     * the status read and the data read, 36.3.5's note). The sets stay
     * aligned on four because DRDY stands until the fourth word of a set
     * is read and the next set is pushed whole (36.3.3); the count left
     * in the current set is kept here and cleared wherever the FIFOs are
     * (configure(), recover()). Returns how many words were written; a
     * short count leaves the reason in last_error(). Never waits. Cost: a
     * status load per four words, a data load and a store per word.
     */
    static size_t fill(std::span<uint32_t> out) {
        auto& r = regs();
        size_t n = 0;
        while (n < out.size()) {
            if (set_left_ == 0u) {
                const uint32_t sr = r.SR;
                if ((sr & (Sr::seis | Sr::secs)) != 0u) {
                    last_error_ = RngError::seed_error;
                    return n;
                }
                if ((sr & (Sr::ceis | Sr::cecs)) != 0u) {
                    last_error_ = RngError::clock_error;
                    return n;
                }
                if ((sr & Sr::drdy) == 0u) {
                    last_error_ = RngError::not_ready;
                    return n;
                }
                set_left_ = 4;
            }
            const uint32_t v = r.DR;
            --set_left_;
            if (v == 0u) {
                set_left_ = 0;
                last_error_ = RngError::seed_error;
                return n;
            }
            out[n++] = v;
        }
        last_error_ = RngError::none;
        return n;
    }

    /// One word, or nothing (the reason in last_error()).
    static std::optional<uint32_t> read() {
        uint32_t v = 0;
        if (fill(std::span<uint32_t>(&v, 1)) == 1u) {
            return v;
        }
        return std::nullopt;
    }

    /// fill() until `out` is full, waiting at most `spins` status reads
    /// for each set of four; stops at an error. Returns the count.
    static size_t fill_blocking(std::span<uint32_t> out, uint32_t spins = default_spins) {
        size_t n = 0;
        while (n < out.size()) {
            n += fill(out.subspan(n));
            if (n == out.size() || last_error_ != RngError::not_ready) {
                break;
            }
            if (!wait_ready(spins)) {
                break;
            }
        }
        return n;
    }

    static RngError last_error() { return last_error_; }

    // ---- recovery (36.3.7) -----------------------------------------------------

    /**
     * 36.3.7's seed-error sequence, valid whatever ARDIS says: CONDRST
     * written 1 then 0 with the configuration kept, its fall awaited,
     * SEIS cleared, SECS checked gone (a new seed error repeats the
     * pulse, up to three times), then the first words awaited. A clock
     * error flag is cleared as well; the clock itself is the caller's to
     * put right first. False when the generator does not come back.
     */
    static bool recover(uint32_t spins = default_spins) {
        auto& r = regs();
        const uint32_t cr = r.CR & ~(Cr::condrst | Cr::configlock);
        for (uint8_t attempt = 0; attempt < 3u; ++attempt) {
            r.CR = cr | Cr::condrst;
            r.CR = cr;
            uint32_t i = 0;
            while ((r.CR & Cr::condrst) != 0u) {
                if (++i >= spins) {
                    return false;
                }
            }
            r.SR = 0u;   // SEIS and CEIS both written 0
            set_left_ = 0;
            if ((r.SR & Sr::secs) == 0u) {
                return wait_ready(spins);
            }
        }
        return false;
    }

    // ---- the interrupt ---------------------------------------------------------

    /// The ISR body. Reports the cause and clears the error flags it reports
    /// (fact 6; DRDY clears itself when the words are read, table 358); the
    /// words are the handler's to take with fill().
    [[gnu::always_inline]] static RngEvent isr() {
        const uint32_t sr = regs().SR;
        RngEvent e{};
        e.data_ready = (sr & Sr::drdy) != 0u;
        e.seed_error = (sr & Sr::seis) != 0u;
        e.clock_error = (sr & Sr::ceis) != 0u;
        const uint32_t seen = sr & (Sr::seis | Sr::ceis);
        if (seen != 0u) {
            regs().SR = seen ^ (Sr::seis | Sr::ceis);   // 0 to what is reported, 1 to the rest
        }
        return e;
    }

    /// RNGEN off, then the block reset and its clock closed. 36.3.8 asks
    /// for two RNG clock cycles between RNGEN off and the kernel clock
    /// off; the chip's reset pulse is longer than that.
    static void release() {
        enable(false);
        reset_block();
        bus_clock(false);
    }

private:
    static inline RngError last_error_ = RngError::not_ready;
    static inline RngConfig config_ = RngConfig::reset;
    /// Words left in the set being read (fill()).
    static inline uint8_t set_left_ = 0;
};

} // namespace brio

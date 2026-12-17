/*
 * rng.hpp
 *
 * The STM32H5's true random number generator (RM0481 ch. 36), for a
 * program that needs random words from the hardware rather than a
 * sequence it could reproduce - keys, nonces, seeds. `Rng` is a monostate
 * resource (a class of static members standing for the one generator).
 *
 *     if (!brio::Rng::init(clock)) { ... }         // the generator did not come up
 *     uint32_t key[4];
 *     if (brio::Rng::fill_blocking(key) != 4u &&   // a short count: see last_error()
 *         brio::Rng::last_error() == brio::RngError::seed_error) {
 *         (void)brio::Rng::recover();              // then fill again; false: no words
 *     }
 *
 * Chapter 36 is the generator of the H523/533, H562/563 and H573 (its
 * first line says so). The H543/553 carry chapter 37's, another register
 * description (health-test status registers, a noise-source mask, four
 * health-test words, a BUSY flag), which this stratum has not written,
 * and the H503 and the H5Ex/H5Fx manuals were not read: on those parts
 * `Rng` refuses to compile, by name (the reserve's rng_chapter,
 * stm32h5/device_tables.hpp).
 *
 * Who calls what. init(), configure(), recover(), release() and
 * fill_blocking() are called from setup in main() or from an active
 * object's handler (an active object is a brio task the kernel serves one
 * event at a time), after the clock task: init() and recover() wait for
 * the first words, fill_blocking() for each set, at most `spins` status
 * reads, and answer false (or a short count) when they never came. read() and fill() do not
 * wait: they take what the output buffer holds and say how much. isr() is
 * the interrupt body the program's handler for RNG_IRQn calls. The words
 * are taken from one context. Nothing here masks interrupts.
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
 *    registers are taken only in a write that also sets CONDRST, and the
 *    conditioning restarts when CONDRST is written back to 0, the bit
 *    clearing itself "in about 2 AHB clock cycles + 2 RNG clock cycles"
 *    (36.7.1, 36.3.5). configure() is that pair of writes and the wait.
 *    CONFIGLOCK freezes the lot until the next RNG reset and is offered
 *    as a separate, one-way verb.
 *
 * 3. The configurations are the vendor's, not ours. Table 360 names
 *    three: A, the NIST SP800-90B certified one, whose values the table
 *    sends the reader to AN4230 for and which the device header carries
 *    as RNG_CR_NIST_VALUE / RNG_HTCR_NIST_VALUE / RNG_NSCR_NIST_VALUE (the
 *    reserve's rng_nist_*; on the H523/533 they equal configuration C); B,
 *    faster and not NIST-compliant; C, the AIS-31 one. HTCR's "behavior
 *    ... is not guaranteed if a different value from the recommended value
 *    is written" (36.7.5), so RngConfig offers exactly these, plus the
 *    reset configuration, and no free-form fields - with one correction
 *    measured on the bench: table 360's HTCR of 0x0000 for B is a seed
 *    error on the H562, and B takes the table's own product-independent
 *    0xAAC7 instead (rng_registers() says so beside the value).
 *
 * 4. It has its own clock, and the ratio is what it checks. The noise is
 *    sampled on rng_clk - RCC_CCIPR5.RNGSEL: the HSI48 (the reset value),
 *    PLL1's Q output, the LSE or the LSI (11.8.44) - and with clock error
 *    detection on (CED = 0) the generator flags CECS when that clock is
 *    slower than HCLK / 32 (36.3.6). The validated rate is 48 MHz
 *    (36.6.2) and "the noise source sampling must be 48 MHz or less"
 *    (table 360 note 3). init() selects the HSI48 by default and checks
 *    the ratio at compile time for a static clock; init<RngClock::pll1_q>()
 *    selects PLL1's Q output instead, which the program's Clock type must
 *    run (PllOutputs, stm32h5/clock.hpp) at 48 MHz or less and above
 *    HCLK / 32 - both checked at compile time; the LSE and the LSI are
 *    offered for the error path (they trip the clock check by construction
 *    at any HCLK above 1 MHz). The kernel_clock() verb writes any of the
 *    four codes: it cannot know the clock type (the caller starts the
 *    source). 48 MHz is the one rate ST validated the generator at: a
 *    PLL1 Q output below it passes the checks and leaves that validation.
 *    A faster one needs a sampling divider (CLKDIV) that init() does not
 *    compute, so it is refused.
 *    A Stop turns the HSI48 off and nothing puts it back (RM0481 11.4.9):
 *    after one, init() is called again - what it does is every step the
 *    generator needs.
 *
 * 5. The rate is the chapter's arithmetic. With the HSI48 under
 *    configuration A or C, four words every 203 x N AHB cycles when HCLK
 *    is below 1.6 x f(rng_clk), every 128 x N RNG cycles above it, N = 2
 *    (36.5; NISTC = 0 ignores CONFIG3 and runs two conditioning loops,
 *    36.7.1): at 250 MHz, 256 cycles of 48 MHz, 5.33 us per four words.
 *    Configuration B: 203 AHB cycles per four below 6.5 x f(rng_clk). The
 *    bench measures both (docs/stm32h5/rng.md).
 *
 * 6. Errors are of two kinds and recover differently. A clock error
 *    (CEIS/CECS) clears itself when the clock is right again; the program
 *    clears CEIS. A seed error (SEIS/SECS) stops the generator; with the
 *    auto-reset on (ARDIS = 0, every configuration here) the program
 *    clears SEIS and the generator restarts by itself, and recover()
 *    runs 36.3.7's full sequence (CONDRST pulse, wait, clear SEIS, SECS
 *    gone) whatever ARDIS says. A word read while SEIS stands, or a zero
 *    word, is not used (36.3.5's note: zero means a seed error between
 *    the status read and the data read).
 *
 * 7. A hardware fault is a tamper (36.3.7, "RNG tamper errors"): the
 *    generator stops and only an RCC reset brings it back - release()
 *    then init().
 *
 * Errata: ES0565 Rev 9 has no item that touches the RNG.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <span>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// RCC_CCIPR5.RNGSEL (11.8.44): the noise source's sampling clock.
enum class RngClock : uint8_t {
    hsi48 = 0,
    pll1_q = 1,
    lse = 2,
    lsi = 3,
};

/// Table 360's configurations, and the reset one (fact 3).
enum class RngConfig : uint8_t {
    nist,      ///< configuration A, from the device header (NIST SP800-90B)
    fast,      ///< configuration B: faster, not NIST-compliant
    ais31,     ///< configuration C: AIS-31 tested, the baseline speed
    reset,     ///< the register values out of an RCC reset (36.7.1, 36.7.4, 36.7.5)
};

/// The three register images of one configuration, CLKDIV 0 and CED 0
/// (clock error detection on) in CR, CONDRST and RNGEN clear.
struct RngRegisters {
    uint32_t cr = 0;
    uint32_t nscr = 0x0003FFFFu;
    uint32_t htcr = 0;
};

constexpr RngRegisters rng_registers(RngConfig c) {
    switch (c) {
        case RngConfig::nist:
            return {rng_nist_cr, rng_nist_nscr, rng_nist_htcr};
        case RngConfig::fast:
            // NISTC = 1, CONFIG1 = 0x18, CONFIG2 = 0, CONFIG3 = 0 (table 360, B).
            // Table 360 prints HTCR 0x0000 for B; with HTCR = 0 the H562
            // raises a seed error at once under configuration B (measured,
            // the suite's letter h, docs/stm32h5/rng.md), so B takes
            // 0xAAC7, the value note 4 says "can be fixed in the RNG driver
            // (it does not depend upon the STM32 product)".
            return {(0x18UL << 20) | (1UL << 12), 0x0003FFFFu, 0x0000AAC7u};
        case RngConfig::ais31:
            // NISTC = 0, CONFIG1 = 0x0F, CONFIG2 = 0, CONFIG3 = 0xD, HTCR 0xAAC7 (table 360, C).
            return {(0x0FUL << 20) | (0xDUL << 8), 0x0003FFFFu, 0x0000AAC7u};
        case RngConfig::reset:
            return {0x00800D00u, 0x0003FFFFu, 0x000072ACu};
    }
    return {};
}

/// The clock check's ratio (fact 4): the RNG clock above HCLK / 32.
constexpr bool rng_clock_ratio_ok(uint32_t rng_clk_hz, uint32_t hclk_hz) {
    return static_cast<uint64_t>(rng_clk_hz) * 32u > static_cast<uint64_t>(hclk_hz);
}

inline constexpr uint32_t rng_hsi48_hz = 48'000'000u;
/// Table 360 note 3: the noise source's sampling at 48 MHz or less after
/// CLKDIV; the vendor's configurations are loaded with CLKDIV 0, so here the
/// kernel clock itself (DS14258 table 21's frng_clk ceiling, 50 MHz, is the
/// looser of the two).
inline constexpr uint32_t rng_clock_max_hz = 48'000'000u;

/// AHB cycles per set of four words at a given configuration and rates
/// (36.5), the figure the bench compares with. Meant for constant
/// arguments: at run time its 64-bit divide is a library call.
constexpr uint32_t rng_cycles_per_four(RngConfig c, uint32_t hclk_hz, uint32_t rng_hz) {
    if (c == RngConfig::fast) {
        if (static_cast<uint64_t>(hclk_hz) * 10u < static_cast<uint64_t>(rng_hz) * 65u) {
            return 203u;
        }
        return static_cast<uint32_t>(static_cast<uint64_t>(32u) * hclk_hz / rng_hz);
    }
    constexpr uint32_t n = 2u;   // NISTC = 0 in A (on these headers), C and reset: two loops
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

// =============================================================================
// The resource
// =============================================================================

/**
 * The generator. A class template over the reserve's chapter number so
 * that the refusal fires where `Rng` is USED on a part whose generator is
 * not chapter 36's, not where this header is merely included; `Rng` below
 * is the name programs write.
 */
template <uint8_t chapter = rng_chapter>
struct RngOn {
    RngOn() = delete;

    static_assert(chapter == 36u,
                  "brio Rng: the STM32H5 RNG of RM0481 chapter 36 is written (the H523/533, "
                  "H562/563 and H573); the H543/553 carry chapter 37's register description, "
                  "and the H503's and the H5Ex/H5Fx's manuals were not read "
                  "(stm32h5/device_tables.hpp, rng_chapter)");

    static RNG_TypeDef& regs() { return *reinterpret_cast<RNG_TypeDef*>(RNG_BASE); }
    static constexpr IRQn_Type irq() { return RNG_IRQn; }

    // ---- clocks and reset ------------------------------------------------------

    static void bus_clock(bool on) { Rcc::ahb2_clock(RCC_AHB2ENR_RNGEN, on); }
    static bool bus_clock() { return Rcc::ahb2_clock(RCC_AHB2ENR_RNGEN); }
    static void reset_block() { Rcc::ahb2_reset(RCC_AHB2RSTR_RNGRST); }

    /// RNGSEL, any of its four codes (fact 4). The caller starts the source.
    static bool kernel_clock(RngClock c) {
        return Rcc::kernel_clock(5, RCC_CCIPR5_RNGSEL_Pos, 2, static_cast<uint32_t>(c));
    }
    static RngClock kernel_clock() {
        return static_cast<RngClock>(Rcc::kernel_clock(5, RCC_CCIPR5_RNGSEL_Pos, 2));
    }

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
     * is ignored then - lock() says why). `clock_check` false sets CED.
     * The first words follow ready() - init() waits for them.
     */
    static bool configure(RngConfig c, bool interrupt = false, bool clock_check = true,
                          uint8_t clkdiv = 0, uint32_t spins = default_spins) {
        RNG_TypeDef& r = regs();
        if ((r.CR & RNG_CR_CONFIGLOCK) != 0u) {
            return false;
        }
        const RngRegisters v = rng_registers(c);
        const uint32_t cfg = v.cr | (static_cast<uint32_t>(clkdiv & 0xFu) << RNG_CR_CLKDIV_Pos) |
                             (clock_check ? 0u : RNG_CR_CED);
        r.CR = r.CR & ~(RNG_CR_RNGEN | RNG_CR_IE);   // CLKDIV and CED change only while off
        r.CR = cfg | RNG_CR_CONDRST;
        r.NSCR = v.nscr;
        // RNG_HTCR at offset 0x10 (36.7.6), written through its address:
        // chapter 37's headers declare an array there, and this body must
        // still parse on them before the refusal above fires.
        *reinterpret_cast<volatile uint32_t*>(RNG_BASE + 0x10u) = v.htcr;
        r.CR = cfg;
        for (uint32_t i = 0; (r.CR & RNG_CR_CONDRST) != 0u; ++i) {
            if (i >= spins) {
                return false;
            }
        }
        r.CR = cfg | RNG_CR_RNGEN | (interrupt ? RNG_CR_IE : 0u);
        config_ = c;
        set_left_ = 0;
        return true;
    }

    /// CONFIGLOCK: the configuration frozen until the next RNG reset
    /// (36.7.1, "set once"). Keeps CR's other bits.
    static void lock() { regs().CR = regs().CR | RNG_CR_CONFIGLOCK; }
    static bool locked() { return (regs().CR & RNG_CR_CONFIGLOCK) != 0u; }

    static RngConfig configuration() { return config_; }

    /**
     * Bring the generator up: the HSI48 started and selected (or, with
     * `source` RngClock::pll1_q, PLL1's Q output, which the clock task
     * already runs), the bus clock on, a block reset, `cfg` loaded (the
     * NIST configuration unless told otherwise), and the first words
     * awaited. Every rate the clock runs at - a static Clock's, each of a
     * DynamicClock's pack - is checked at compile time against the ratio
     * of fact 4, and PLL1's Q output against the Clock type: it runs, at
     * 48 MHz or less (never under a DynamicClock, whose switch stops PLL1).
     * False when the HSI48 does not start, CONDRST does not fall, or no
     * word comes.
     */
    // clock-lint: reads the rates at compile time only, every rate of a
    // DynamicClock's pack (clock_every_rate); the HSI48 does not move with it
    template <RngClock source = RngClock::hsi48, typename Clock>
    static bool init(Clock, RngConfig cfg = RngConfig::nist, uint32_t spins = default_spins) {
        static_assert(source == RngClock::hsi48 || source == RngClock::pll1_q,
                      "brio Rng: init() runs the generator on the HSI48 or on PLL1's Q output; the LSE and the "
                      "LSI trip the clock check at any HCLK above 1 MHz (fact 4) - select them with kernel_clock()");
        if constexpr (source == RngClock::pll1_q) {
            static_assert(Clock::pll1_q_hz != 0u,
                          "brio Rng: the Clock type does not run PLL1's Q output - name its rate in the Clock's "
                          "PllOutputs (stm32h5/clock.hpp)");
            static_assert(Clock::pll1_q_hz == 0u || Clock::pll1_q_hz <= rng_clock_max_hz,
                          "brio Rng: PLL1's Q output is above 48 MHz, and the noise source is sampled at 48 MHz or "
                          "less (RM0481 table 360 note 3): init() loads the vendor's configurations with CLKDIV 0 "
                          "and computes no divider - ask 48 MHz of PLL1's Q, the rate 36.6.2 validates");
            static_assert(clock_every_rate<Clock>([]<typename R>() {
                              return R::pll1_q_hz == 0u || rng_clock_ratio_ok(R::pll1_q_hz, R::hz);
                          }),
                          "brio Rng: PLL1's Q output must run above HCLK / 32 for the clock check (RM0481 36.3.6)");
            (void)kernel_clock(RngClock::pll1_q);
        } else {
            static_assert(clock_every_rate<Clock>([]<typename R>() { return rng_clock_ratio_ok(rng_hsi48_hz, R::hz); }),
                          "brio Rng: the HSI48 must run above HCLK / 32 for the clock check "
                          "(RM0481 36.3.6) - true at every rate this family reaches");
            Rcc::hsi48_enable(true);
            if (!Rcc::hsi48_wait_ready()) {
                return false;
            }
            (void)kernel_clock(RngClock::hsi48);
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
        regs().CR = on ? (regs().CR | RNG_CR_RNGEN) : (regs().CR & ~RNG_CR_RNGEN);
    }
    static bool enabled() { return (regs().CR & RNG_CR_RNGEN) != 0u; }

    /// IE: one enable for DRDY, SEIS and CEIS (table 358).
    static void interrupt(bool on) {
        regs().CR = on ? (regs().CR | RNG_CR_IE) : (regs().CR & ~RNG_CR_IE);
    }

    // ---- status (36.7.2) -------------------------------------------------------

    static uint32_t status() { return regs().SR; }
    static bool ready() { return (regs().SR & RNG_SR_DRDY) != 0u; }
    static bool seed_error() { return (regs().SR & RNG_SR_SECS) != 0u; }
    static bool clock_error() { return (regs().SR & RNG_SR_CECS) != 0u; }
    static bool seed_error_flag() { return (regs().SR & RNG_SR_SEIS) != 0u; }
    static bool clock_error_flag() { return (regs().SR & RNG_SR_CEIS) != 0u; }
    /// SEIS and CEIS are rc_w0: written 0 to clear, 1 to leave.
    static void clear_seed_error() { regs().SR = RNG_SR_CEIS; }
    static void clear_clock_error() { regs().SR = RNG_SR_SEIS; }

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
        RNG_TypeDef& r = regs();
        size_t n = 0;
        while (n < out.size()) {
            if (set_left_ == 0u) {
                const uint32_t sr = r.SR;
                if ((sr & (RNG_SR_SEIS | RNG_SR_SECS)) != 0u) {
                    last_error_ = RngError::seed_error;
                    return n;
                }
                if ((sr & (RNG_SR_CEIS | RNG_SR_CECS)) != 0u) {
                    last_error_ = RngError::clock_error;
                    return n;
                }
                if ((sr & RNG_SR_DRDY) == 0u) {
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
        RNG_TypeDef& r = regs();
        const uint32_t cr = r.CR & ~(RNG_CR_CONDRST | RNG_CR_CONFIGLOCK);
        for (uint8_t attempt = 0; attempt < 3u; ++attempt) {
            r.CR = cr | RNG_CR_CONDRST;
            r.CR = cr;
            uint32_t i = 0;
            while ((r.CR & RNG_CR_CONDRST) != 0u) {
                if (++i >= spins) {
                    return false;
                }
            }
            r.SR = 0u;   // SEIS and CEIS both written 0
            set_left_ = 0;
            if ((r.SR & RNG_SR_SECS) == 0u) {
                return wait_ready(spins);
            }
        }
        return false;
    }

    // ---- the interrupt ---------------------------------------------------------

    /// The ISR body. Reports the cause and clears the two error flags
    /// (DRDY clears itself when the words are read, table 358); the words
    /// are the handler's to take with fill().
    [[gnu::always_inline]] static RngEvent isr() {
        const uint32_t sr = regs().SR;
        RngEvent e{};
        e.data_ready = (sr & RNG_SR_DRDY) != 0u;
        e.seed_error = (sr & RNG_SR_SEIS) != 0u;
        e.clock_error = (sr & RNG_SR_CEIS) != 0u;
        if (e.seed_error || e.clock_error) {
            regs().SR = 0u;
        }
        return e;
    }

    /// RNGEN off, then the block reset and its clock closed. 36.3.8 asks
    /// for two RNG clock cycles between RNGEN off and the kernel clock
    /// off; the RCC reset pulse here is longer than that at 48 MHz.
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

/// The generator of this part.
using Rng = RngOn<>;

} // namespace brio

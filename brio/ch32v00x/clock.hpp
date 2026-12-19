/*
 * clock.hpp
 *
 * The main clock of the CH32V00x: where HCLK comes from and what its
 * rate is, as one compile-time truth every driver of this stratum
 * derives from (docs/design/clock.md; no F_CPU here either). The
 * smallest use (docs/ch32v00x/clock.md, "How to use it"):
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
 *     constexpr SysClock clock;
 *     SysClock::init();                // first thing in main(): HSI x2 -> 48 MHz
 *     Serial::init(clock, 115200);     // drivers ask the tag
 *
 * `clock` is an empty tag object a driver's init() takes to learn the
 * rate at compile time; Clock is the clock task (a task, in brio, is a
 * driver layer with state of its own that a program calls). init() must
 * run before any driver that derives a rate from it: a divisor or a
 * compare is computed from the rate the type claims, not read from the
 * hardware, so a driver initialized while the chip still runs at its 8
 * MHz reset rate under a 48 MHz type runs six times too slowly until
 * init() has run (the divisor is written once, from the claimed rate),
 * and nothing refuses it.
 *
 * Who calls what. Clock::init() once in main(), with interrupts still
 * masked; it waits, bounded (clock_timeout_turns per root and per
 * switch), and masks nothing. restore() is a sleep site's, on its way
 * out of a Standby (ch32v00x/sleep.hpp). DynamicClock::set() is called
 * from main or an active object's handler (an active object is a
 * component of a brio program with its own event queue, served one
 * event at a time by the kernel) when nothing that depends on the rate
 * is mid-transfer; it asks every listed user (one with work in flight
 * answers busy and nothing moves), moves the divider, tells each user,
 * and waits for nothing. The Rcc verbs carry no guard of their
 * own: each is a read-modify-write of a shared RCC register, so two
 * contexts that configure gates or roots at once race.
 *
 * The tree, in one paragraph (RM ch. 3). The root is the 24 MHz
 * internal RC (HSI, on out of reset), the HSE (below), or the PLL, which
 * on this family has no ratio to choose: it doubles its source, so HSI
 * gives exactly 48 MHz. SYSCLK is one of those, and HCLK is SYSCLK
 * divided by HPRE - whose reset value is /3, which is why the chip wakes
 * up at 8 MHz. There is no APB prescaler on this family: the peripheral
 * buses run at HCLK, so `pclk_hz` is `hz` and a driver that asks either
 * gets the same number.
 *
 * What init() orders. The flash wait states first, from the part's own
 * table (device::flash_latency_for: on the CH32V006 0 waits to 15 MHz,
 * 1 to 24, 2 to 48, RM 18.3.1; on the CH32V003 0 to 24 and 1 to 48),
 * then the divider, then - for an HSE or a PLL rate - the oscillator,
 * the PLL and the switch, each wait bounded so a dead oscillator returns
 * false instead of hanging the boot. Raising the latency before raising
 * the rate is the safe order, and this runs at boot from the reset clock
 * where the latency can only go up. Because the divider is written
 * before the switch, a false leaves SYSCLK on the HSI with HCLK at the
 * HSI over the new divider (24 MHz for Clock<pll, 48'000'000>), not at
 * the 8 MHz reset rate, and the wait states at the target rate's.
 *
 * The resource under the tasks. `Rcc` is the block itself: the roots
 * (HSI and its trim, the LSI that the watchdogs and the AWU count on,
 * the PLL), the switch and the divider as they stand, the MCO output
 * on PC4, the system clock monitor (SCM: SYSCM_EN and its failure
 * flag, the one clock supervisor the CH32V006 offers a program without
 * a crystal, and absent on the CH32V003 - the CSS proper watches the
 * HSE), and the per-peripheral
 * clock enables and resets on the three buses. Every configuring
 * driver of the stratum opens its own enable through it.
 *
 * The runtime regime. `DynamicClock<Boot, Users...>`: one root (Boot's,
 * the HSI, the HSE or the PLL), one divider (HPRE), and set<hz>() /
 * set(hz) that name the new rate, ask the users, move the divider - with
 * the flash wait states raised before a rise and lowered after a fall -
 * and then tell the users, in list order. The discrete-rate
 * surface (rate_count, rate_hz, rate_index) is what a delay table
 * indexes by.
 *
 * The HSE (RM 3.3.2): a crystal on PA1/PA2, 4..25 MHz, or an external
 * clock into PA1 with HSEBYP - as SYSCLK itself (ClockSource::crystal
 * / external) or as the PLL's source (ClockSource::pll with the
 * crystal's rate named): `Clock<ClockSource::pll, 48'000'000,
 * 24'000'000>` is the PLL doubling a 24 MHz crystal. HSEON, then
 * HSERDY within a bounded wait (a missing crystal returns false and
 * leaves SYSCLK on the HSI, under the divider already written), PLLSRC chosen before the PLL is
 * turned on, and the crystal pads handed to the oscillator through
 * AFIO (`Afio::pa1_pa2_gpio(false)`, a bit whose sense differs per
 * part). The CSS (RM 3.3.6): `Rcc::css(true)` arms the clock security
 * system once the HSE is ready; a failing HSE then switches SYSCLK to
 * the HSI, turns the HSE and the PLL off, raises CSSF and the NMI, and
 * brakes TIM1.
 *
 * Not here: the LSI as a SYSCLK root is named in ClockSource
 * so that asking for it is a compile error with an explanation rather
 * than a wrong clock. A root switch at run time (PLL on and off) is
 * not a DynamicClock rate: two clocks of different roots are two
 * programs, and the divider is what a running program changes.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "ch32v00x/afio.hpp"
#include "ch32v00x/device.hpp"
#include "ch32v00x/watchdog_wait.hpp"
#include "util/clock.hpp"

namespace brio {

/// Where SYSCLK comes from.
enum class ClockSource : uint8_t {
    internal,   ///< HSI, the 24 MHz internal RC
    pll,        ///< the PLL, which doubles its source (HSI: 48 MHz)
    crystal,    ///< HSE with a crystal on PA1/PA2, its rate the third parameter
    external,   ///< HSE in bypass: a clock into PA1, its rate the third parameter
    lsi,        ///< the 128 kHz internal RC as SYSCLK - not implemented
};

inline constexpr uint32_t hsi_hz = 24'000'000UL;
inline constexpr uint32_t sysclk_max_hz = 48'000'000UL;

/// RM 3.4.2, HPRE[3:0]: codes 0..7 divide by 1..8, codes 8..15 divide
/// by 2, 4, 8, 16, 32, 64, 128, 256. The two halves overlap on 2, 4 and
/// 8; hpre_for() below picks the low code there, so a divider has one
/// spelling.
constexpr uint32_t hpre_divider(uint8_t code) {
    return code < 8u ? static_cast<uint32_t>(code) + 1u
                     : 2UL << (code - 8u);
}

/// The HPRE code that divides `src_hz` to exactly `hz`, or 0xFF when no
/// divider does.
constexpr uint8_t hpre_for(uint32_t src_hz, uint32_t hz) {
    for (uint8_t code = 0; code < 16u; ++code) {
        const uint32_t div = hpre_divider(code);
        if (hz != 0u && src_hz / div == hz && src_hz % div == 0u) {
            return code;
        }
    }
    return 0xFF;
}

/// How long a root or a switch may take before init() gives up. Bounded
/// spins, not while(1): a boot that cannot reach its rate must return
/// and let the program say so, and on a 48 MHz core this many turns is
/// far more than the tens of microseconds the PLL needs.
inline constexpr uint32_t clock_timeout_turns = 100'000UL;

/// Which bus a peripheral's enable and reset bits sit on (RM 3.4.5..3.4.8).
enum class Bus : uint8_t { hb, pb2, pb1 };

/**
 * The RCC block, monostate: the roots, the switch, the divider, the
 * output, the monitor, and the peripheral gates. Verbs read and write
 * the registers as they stand; the policy (which rate, which root) is
 * the tasks' below.
 */
struct Rcc {
    Rcc() = delete;

    // ---- HSI: the 24 MHz internal RC, on out of reset ----------------------
    static bool hsi_on() { return (rcc()->CTLR & rcc_hsion) != 0u; }
    static bool hsi_ready() { return (rcc()->CTLR & rcc_hsirdy) != 0u; }
    static void hsi(bool on) {
        if (on) { rcc()->CTLR |= rcc_hsion; } else { rcc()->CTLR &= ~rcc_hsion; }
    }
    /// The factory calibration the hardware loaded (read-only).
    static uint8_t hsi_calibration() { return static_cast<uint8_t>((rcc()->CTLR & rcc_hsical_mask) >> 8); }
    /// The user trim, 0..31, 16 the centre; each step nudges the rate.
    static uint8_t hsi_trim() { return static_cast<uint8_t>((rcc()->CTLR & rcc_hsitrim_mask) >> 3); }
    static void hsi_trim(uint8_t value) {
        rcc()->CTLR = (rcc()->CTLR & ~rcc_hsitrim_mask) | (static_cast<uint32_t>(value & 0x1Fu) << 3);
    }

    // ---- LSI: the 128 kHz internal RC (the IWDG's and the AWU's) ----------
    static bool lsi_on() { return (rcc()->RSTSCKR & rcc_lsion) != 0u; }
    static bool lsi_ready() { return (rcc()->RSTSCKR & rcc_lsirdy) != 0u; }
    /// The register shares the reset flags and RMVF; this touches LSION
    /// alone. Ready takes a few LSI cycles; three more after a stop
    /// before the ready bit means anything again (RM 3.4.9).
    static void lsi(bool on) {
        if (on) { rcc()->RSTSCKR |= rcc_lsion; } else { rcc()->RSTSCKR &= ~rcc_lsion; }
    }

    // ---- HSE: the crystal, or a clock into PA1 (RM 3.3.2) -----------------
    static bool hse_on() { return (rcc()->CTLR & rcc_hseon) != 0u; }
    static bool hse_ready() { return (rcc()->CTLR & rcc_hserdy) != 0u; }
    static void hse(bool on) {
        if (on) { rcc()->CTLR |= rcc_hseon; } else { rcc()->CTLR &= ~rcc_hseon; }
    }
    /// HSEBYP: written with HSEON clear (3.3.2's order).
    static void hse_bypass(bool on) {
        if (on) { rcc()->CTLR |= rcc_hsebyp; } else { rcc()->CTLR &= ~rcc_hsebyp; }
    }
    static bool hse_bypass() { return (rcc()->CTLR & rcc_hsebyp) != 0u; }
    // ---- CSS: the clock security system on the HSE (RM 3.3.6) -------------
    /// Armed once the HSE is ready; the hardware disarms it with the HSE.
    static void css(bool on) {
        if (on) { rcc()->CTLR |= rcc_csson; } else { rcc()->CTLR &= ~rcc_csson; }
    }
    static bool css() { return (rcc()->CTLR & rcc_csson) != 0u; }
    static bool css_failed() { return (rcc()->INTR & rcc_cssf) != 0u; }
    static void clear_css_failed() { rcc()->INTR |= rcc_cssc; }
    // ---- PLL: the doubler --------------------------------------------------
    static bool pll_on() { return (rcc()->CTLR & rcc_pllon) != 0u; }
    static bool pll_ready() { return (rcc()->CTLR & rcc_pllrdy) != 0u; }
    static bool pll_from_hse() { return (rcc()->CFGR0 & rcc_pllsrc) != 0u; }
    /// PLLON alone. A PLL that is SYSCLK cannot be stopped (the write is
    /// ignored, RM 3.4.1): sysclk_to_hsi() first.
    static void pll_stop() { rcc()->CTLR &= ~rcc_pllon; }

    // ---- the switch and the divider as they stand ------------------------
    static uint32_t sysclk_source() { return rcc()->CFGR0 & rcc_sws_mask; }
    /// Point SYSCLK at the HSI, HPRE and the wait states as they stand, and
    /// wait, bounded, until SWS confirms it: what the silicon does by itself
    /// when a crystal fails (3.3.6). No clock's record follows it.
    static bool sysclk_to_hsi() {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_sw_mask) | rcc_sw_hsi;
        for (uint32_t turn = 0; turn < clock_timeout_turns; ++turn) {
            if (sysclk_source() == rcc_sws_hsi) {
                return true;
            }
        }
        return false;
    }
    static uint8_t hpre_code() { return static_cast<uint8_t>((rcc()->CFGR0 & rcc_hpre_mask) >> 4); }
    static void hpre(uint8_t code) {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_hpre_mask) | (static_cast<uint32_t>(code & 0xFu) << 4);
    }

    // ---- MCO: a clock on PC4, for a counter at the desk --------------------
    /// `source` is one of rcc_mco_sysclk / _hsi / _hse / _pll, or 0 for
    /// off. The pad is the caller's to hand over (Pin<'C', 4>::function()).
    static void mco(uint32_t source) {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_mco_mask) | (source & rcc_mco_mask);
    }
    static uint32_t mco() { return rcc()->CFGR0 & rcc_mco_mask; }

    // ---- SCM: the system clock monitor (RM 3.3.7), the CH32V006's ---------
    /// With SYSCM_EN set, a system clock failure raises SYSCLK_FAILIF,
    /// brakes TIM1, and interrupts through the RCC line if enabled. The
    /// CH32V003 has no such monitor (device::has_clock_monitor): the
    /// verbs write nothing and read false there.
    static constexpr bool has_monitor = device::has_clock_monitor;
    static void monitor(bool on) {
        if constexpr (has_monitor) {
            if (on) { rcc()->CTLR |= rcc_syscm_en; } else { rcc()->CTLR &= ~rcc_syscm_en; }
        } else {
            (void)on;
        }
    }
    static bool monitor() { return has_monitor && (rcc()->CTLR & rcc_syscm_en) != 0u; }
    static bool clock_failed() { return has_monitor && (rcc()->RSTSCKR & rcc_sysclk_failif) != 0u; }
    /// Write 0 to clear (RW0).
    static void clear_clock_failed() {
        if constexpr (has_monitor) { rcc()->RSTSCKR &= ~rcc_sysclk_failif; }
    }
    static void failure_interrupt(bool on) {
        if constexpr (has_monitor) {
            if (on) { rcc()->INTR |= rcc_sysclk_failie; } else { rcc()->INTR &= ~rcc_sysclk_failie; }
        } else {
            (void)on;
        }
    }

    // ---- the peripheral gates --------------------------------------------
    static void clock(Bus bus, uint32_t mask, bool on) {
        volatile uint32_t& reg = bus == Bus::hb ? rcc()->HBPCENR
                               : bus == Bus::pb2 ? rcc()->PB2PCENR : rcc()->PB1PCENR;
        if (on) { reg |= mask; } else { reg &= ~mask; }
    }
    static bool clock(Bus bus, uint32_t mask) {
        const uint32_t reg = bus == Bus::hb ? rcc()->HBPCENR
                           : bus == Bus::pb2 ? rcc()->PB2PCENR : rcc()->PB1PCENR;
        return (reg & mask) == mask;
    }
    /// Pulse a peripheral's reset line: on, then off. The HB bus has no
    /// reset register on this family.
    static void reset(Bus bus, uint32_t mask) {
        volatile uint32_t& reg = bus == Bus::pb2 ? rcc()->PB2PRSTR : rcc()->PB1PRSTR;
        reg |= mask;
        reg &= ~mask;
    }
};

/**
 * The static main clock: `hz` is the one compile-time truth about HCLK.
 *
 *   using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
 *   constexpr SysClock clock;
 *   SysClock::init();                // first thing in main()
 *   Serial::init(clock, 115200);     // drivers ask the tag
 */
template <ClockSource src, uint32_t target_hz, uint32_t xtal_hz = 0>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = target_hz;        ///< HCLK
    static constexpr uint32_t pclk_hz = target_hz;   ///< PB1/PB2 = HCLK here
    static constexpr bool is_static = true;

    /// The HSE's part in this clock: SYSCLK itself, or the PLL's source
    /// when a crystal rate is named beside ClockSource::pll.
    static constexpr bool uses_hse = src == ClockSource::crystal || src == ClockSource::external ||
                                     (src == ClockSource::pll && xtal_hz != 0u);
    static constexpr uint32_t crystal_hz = xtal_hz;
    /// The root before the PLL: the HSI, or the HSE at the rate named.
    static constexpr uint32_t root_hz = uses_hse ? xtal_hz : hsi_hz;
    /// SYSCLK before HPRE: the root's own rate, doubled by the PLL.
    static constexpr uint32_t sysclk_hz = (src == ClockSource::pll) ? 2u * root_hz : root_hz;
    static constexpr uint8_t hpre_code = hpre_for(sysclk_hz, target_hz);

    static_assert(src != ClockSource::lsi,
                  "brio Clock: the LSI as SYSCLK is not implemented on the CH32V00x");
    static_assert(src != ClockSource::internal || xtal_hz == 0u,
                  "brio Clock: the HSI has no crystal rate to name");
    static_assert((src != ClockSource::crystal && src != ClockSource::external) || xtal_hz != 0u,
                  "brio Clock: a crystal or an external clock is named with its rate, the third parameter");
    static_assert(!uses_hse || (xtal_hz >= device::hse_min_hz && xtal_hz <= device::hse_max_hz),
                  "brio Clock: the HSE takes 4 to 25 MHz (RM 3.3.2)");
    static_assert(hpre_code != 0xFF,
                  "brio Clock: this rate is not the root divided by an HPRE divider "
                  "(1..8, then 16, 32, 64, 128, 256) - HSI is 24 MHz, the PLL doubles its source");
    static_assert(sysclk_hz <= sysclk_max_hz, "SYSCLK must not exceed 48 MHz: a PLL from a crystal above 24 MHz cannot be");
    static_assert(target_hz <= sysclk_max_hz, "HCLK must not exceed 48 MHz");

    /// After a Standby the hardware has switched SYSCLK to the HSI and
    /// turned the PLL off (RM 2.3.3): the tree is put back by running
    /// init() again, which is what a sleep site calls on its way out.
    static bool restore() { return init(); }

    /// The clock security system's interrupt body under this fixed clock,
    /// for a program that armed the system (Rcc::css(true)) over an HSE
    /// rate: its non-maskable interrupt handler calls it. False when the
    /// security system was not the reason (CSSF down: the caller's to
    /// handle). Otherwise the flag is cleared and OnFault::fault() runs:
    /// the silicon has moved SYSCLK to the HSI and stopped the HSE and the
    /// PLL (RM 3.3.6), nothing in a program with a fixed clock can follow
    /// the new rate, so the default (util/clock.hpp's CrystalFaultPanic)
    /// stops the program on platform P; a program that would rather carry
    /// on names a type of its own with a static fault(). True if fault()
    /// returns.
    template <Platform P, class OnFault = CrystalFaultPanic<P>>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(uses_hse, "brio Clock: the failure body watches the HSE, and this rate does not use it");
        if (!Rcc::css_failed()) {
            return false;
        }
        Rcc::clear_css_failed();
        OnFault::fault();
        return true;
    }

    /**
     * Take the clock to `hz`: the wait states, the divider, then the
     * root and the switch, each wait bounded. Returns true when the
     * switch has taken; false if the HSI, the HSE or the PLL never
     * comes ready or the switch never takes - the caller decides what
     * to say about a boot that stayed on the HSI (under the new
     * divider: the file header). Called once in main(), before any
     * driver that derives a rate from this type; masks nothing.
     */
    static bool init() {
        // Wait states first: at boot the core runs at the reset rate (8
        // MHz, zero waits), so this can only raise them, which is the
        // safe direction.
        flash_ctl()->ACTLR = flash_latency_for(target_hz);

        uint32_t cfgr = rcc()->CFGR0;
        cfgr &= ~rcc_hpre_mask;
        cfgr |= static_cast<uint32_t>(hpre_code) << 4;
        rcc()->CFGR0 = cfgr;

        if constexpr (uses_hse) {
            // The crystal pads to the oscillator, HSEBYP with HSEON clear
            // (3.3.2's order), then HSEON and a bounded wait for HSERDY:
            // a crystal that never starts leaves the boot on the reset
            // clock with a false to say so.
            Afio::pa1_pa2_gpio(false);
            rcc()->CTLR &= ~rcc_hseon;
            if constexpr (src == ClockSource::external) {
                rcc()->CTLR |= rcc_hsebyp;
            } else {
                rcc()->CTLR &= ~rcc_hsebyp;
            }
            rcc()->CTLR |= rcc_hseon;
            // A running watchdog is served through it where a kick is
            // always safe, and the wait cut where it is not
            // (ch32v00x/watchdog_wait.hpp).
            WatchdogDuringWait w;
            if (!wait_for([&w] { return (rcc()->CTLR & rcc_hserdy) != 0u || !w.serve(); }) ||
                (rcc()->CTLR & rcc_hserdy) == 0u) {
                return false;
            }
        }
        if constexpr (src == ClockSource::internal) {
            // HSI is on out of reset; a program that stopped it is
            // asking for it back here.
            rcc()->CTLR |= rcc_hsion;
            if (!wait_for([] { return (rcc()->CTLR & rcc_hsirdy) != 0u; })) {
                return false;
            }
            cfgr = rcc()->CFGR0;
            cfgr = (cfgr & ~rcc_sw_mask) | rcc_sw_hsi;
            rcc()->CFGR0 = cfgr;
            return wait_for([] { return (rcc()->CFGR0 & rcc_sws_mask) == rcc_sws_hsi; });
        } else if constexpr (src == ClockSource::crystal || src == ClockSource::external) {
            cfgr = rcc()->CFGR0;
            cfgr = (cfgr & ~rcc_sw_mask) | rcc_sw_hse;
            rcc()->CFGR0 = cfgr;
            return wait_for([] { return (rcc()->CFGR0 & rcc_sws_mask) == rcc_sws_hse; });
        } else {
            // PLLSRC: 0 is the HSI, 1 the HSE undivided; RM 3.3.4 wants
            // the source chosen before the PLL is turned on, and it
            // cannot be changed while the PLL runs.
            rcc()->CTLR &= ~rcc_pllon;
            if constexpr (uses_hse) {
                rcc()->CFGR0 |= rcc_pllsrc;
            } else {
                rcc()->CFGR0 &= ~rcc_pllsrc;
            }
            rcc()->CTLR |= rcc_pllon;
            if (!wait_for([] { return (rcc()->CTLR & rcc_pllrdy) != 0u; })) {
                return false;
            }
            cfgr = rcc()->CFGR0;
            cfgr = (cfgr & ~rcc_sw_mask) | rcc_sw_pll;
            rcc()->CFGR0 = cfgr;
            return wait_for([] { return (rcc()->CFGR0 & rcc_sws_mask) == rcc_sws_pll; });
        }
    }

private:
    template <typename Pred>
    static bool wait_for(Pred done) {
        for (uint32_t turn = 0; turn < clock_timeout_turns; ++turn) {
            if (done()) {
                return true;
            }
        }
        return false;
    }
};

/**
 * The runtime regime. Boot is a static Clock<...> naming the root and
 * its undivided rate; the dynamic set is that rate over the sixteen HPRE
 * codes (the app speaks Hz - the code that produces it is this silicon's
 * detail, resolved by hpre_for). Users are the drivers whose divisors
 * follow HCLK, each a ClockUser (util/clock.hpp: serves, prepare,
 * commit), checked by the concept where the list is written. Their
 * serves() is checked for the rate a set<hz>() names, at compile time,
 * and for any other at prepare(): the set is implied by the divider
 * rather than chosen, so a user that cannot serve its slowest rungs (the
 * tick at a period under a count) refuses those rungs, not the type.
 *
 * A switch asks, then tells (docs/design/clock.md): prepare(hz) asks
 * every user whether it may move now and answers ready, busy or cannot,
 * waiting for nothing; commit() moves the divider - the flash wait states
 * raised before a rise and lowered after a fall, so the array is never
 * read with fewer waits than its rate needs - and then tells every user
 * the rate reached, in list order; abandon() drops a prepared switch.
 * set(hz) is the three in one call and answers RateChange: done, busy (a
 * user had work in flight - a byte in a transmitter, a transfer - and
 * nothing moved: ask again later), refused (no divider reaches the rate
 * from the HSI, or the PLL doubling it, a user cannot follow it, or the switch is not the
 * caller's: below), or failed (never, on this family: the divider always
 * takes). Main context only: main(), or an active object's handler; a
 * driver that takes this clock's tag and is not among the Users is
 * refused where it is initialized (its init()'s static_assert).
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset value, where
 * the clock starts at init() or init(hz) and no program code switches it
 * (the unkeyed switch is private: the library's own, refused from
 * `running` on); `running`, from run_begins() on - the call the kernel
 * makes as run() begins where the program declares this clock in its
 * platform type - where the keyed set(RateKey, hz), the power manager's
 * clock round (util/power.hpp), is the one switch; `failed`, after the HSE's clock security system moved
 * SYSCLK to the HSI (failure_isr(), below), until follow_failure() has
 * told every user.
 *
 *   using Boot = brio::Clock<brio::ClockSource::pll, 48'000'000>;
 *   using SysClock = brio::DynamicClock<Boot, brio::Ticker, Serial>;
 *   constexpr SysClock clock;
 *   SysClock::init();                 // Boot's init: 48 MHz
 *   // or SysClock::init<6'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 */
template <typename Boot, ClockUser... Users>
struct DynamicClock {
    /// A rate is its hertz figure here: the ladder's rungs that share one
    /// are one divider (util/power.hpp's RateRequested names the rate).
    static constexpr bool hz_names_rate = true;
    static constexpr ClockSource source = Boot::source;
    static constexpr uint32_t source_hz = Boot::sysclk_hz;
    static constexpr bool is_static = false;
    static_assert(Boot::hpre_code == 0,
                  "DynamicClock: give Boot the root's undivided rate (HPRE 1); the "
                  "divider is what set() changes");

    static uint32_t hz() { return hz_; }

    /// The discrete-rate surface: this clock only ever runs at source_hz
    /// divided by one of the sixteen HPRE codes, so per-rate arithmetic
    /// can be expanded per index at compile time, and the one runtime
    /// fact is WHICH code is current. (Three rates have two codes; the
    /// low one is the spelling hpre_for() picks.)
    static constexpr uint8_t rate_count = 16;
    static constexpr uint32_t rate_hz(uint8_t i) { return source_hz / hpre_divider(i); }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32: by every switch and by the
    /// crystal's failure body. A busy-wait in progress (qingke/delay.hpp)
    /// compares it at each poll, because the failure body runs as the
    /// non-maskable interrupt, under any wait; when it moved, the wait
    /// starts again at the rate then in force. Any context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs, or a faster
    /// one a fall left it at. False from the first store to the return of
    /// init(), restore() and a switch - the divider moves before the record
    /// on the way up, and init() and restore() pass through HPRE 1, up to
    /// 256 times the rate of the record - and, while a Standby the sleep
    /// site armed (stop_armed()) stands, whenever SWS does not report
    /// Boot's root: a wake leaves SYSCLK on the HSI (RM 2.3.3) over the
    /// divider as it was, half the rate of a root that is the PLL on the
    /// HSI and up to six times a 4 MHz crystal's. A busy-wait
    /// (qingke/delay.hpp) refuses to begin while it is false. Any context;
    /// two loads, and RCC's CFGR0 while a Standby's mark stands over a
    /// root that is not the HSI.
    [[gnu::always_inline]] static bool rate_settled() {
        if constexpr (root_is_hsi) {
            return !switching_;   // a wake's HSI is the root itself
        } else {
            return !switching_ && (!stopped_ || on_record_root());
        }
    }
    /// The sleep site's call as it arms a Standby (ch32v00x/sleep.hpp):
    /// from here to the site's disarm() the rate reads unsettled whenever
    /// SYSCLK is off the record's root. Main context.
    static void stop_armed() {
        if constexpr (!root_is_hsi) {
            stopped_ = true;
        }
    }
    /// A switch is in progress: init(), restore() or commit(), from its
    /// first store to its return.
    static bool switching() { return switching_; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows).
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Boot's init(): the root at its undivided rate, HPRE 1, rate index
    /// 0. Its answer is Boot::init()'s, and false as well when the HSE it
    /// brought back fails again before init() tests for that failure, a
    /// few instructions before it returns (SYSCLK is then left on the HSI,
    /// at the rate on record, and follow_failure() tells the users); a failure landing
    /// after that test leaves init() true and state() failed, as any later
    /// failure does. Called once in main() as Clock::init() is. After a
    /// failure, fallen() says whom it tells.
    static bool init() {
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        // Followed or not: the users' part is owed either way, the failure
        // body having moved the tick to the HSI's rate.
        const bool was_fallen = fell_ || failed_;
        // Cleared BEFORE the root comes back, never after: from Boot::init()'s
        // switch on, the security system watches the HSE again, and a
        // failure the body records then must stand (the state's comment
        // below).
        failed_ = false;
        const bool ok = Boot::init();
        // After a fall: the crystal back, or still dead. Boot::init() put
        // HPRE at 1 before it tried the root, so HCLK moved under the
        // users either way. A root still dead keeps fallen(), so no set()
        // can follow: every user is told here the rate the silicon holds,
        // by the forced commit's verbs.
        if (was_fallen && !ok && !failed_) {
            fell_ = true;
            record_fall();
            (void)users_fail_over<false, Users...>(hz_);   // init()'s false already says the root is dead
            return ok;
        }
        hz_ = Boot::hz;
        idx_ = 0;
        changes_ = changes_ + 1u;
        if (was_fallen) {
            users_commit_tick<Users...>(hz_);   // ahead of the question: a failure can land while it is told
        }
        if (failed_) {
            // The HSE failed while Boot's init ran, or while the tick was
            // told: the body's record and its tick win over the stores above
            // whichever came first. A failure while the PLL locks stops the
            // HSE and not the PLL (3.3.6: the PLL only where it is the system
            // clock), and Boot's init may have switched to it since, so the
            // silicon is put where the record says; hz() answers the HSI's
            // rate, follow_failure() tells the users, and the answer is the
            // root's death.
            end_on_hsi();
            return false;
        }
        fell_ = false;   // the root came back, and a set() tells the users but the tick
        return ok;
    }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` is not a rate of the set, or as init()'s false, and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a crystal's failure, followed or not: the root's
    /// return is init()'s, which tells the tick (fallen()), and this serves
    /// again behind it. The
    /// template form refuses a rate the set has not got at compile time.
    /// After this, a rate changes only through the power manager's clock
    /// round (util/power.hpp's RateRequested): this clock has no other
    /// public switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot || fell_) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t code = hpre_for(source_hz, hz);
        if (code == 0xFF) {
            return false;
        }
        const SwitchWindow window;
        const bool ok = init();
        apply(code);
        if (failed_) {
            // apply() wrote the root's rate over the fall's record, as in
            // commit(), and the silicon is on the HSI: end_on_hsi() put it
            // there, or the failure landed since.
            record_fall();
            users_commit_tick<Users...>(hz_);
            return false;
        }
        return ok;
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz), "DynamicClock: this rate is not the root divided by an HPRE divider");
        return init(hz);
    }

    /// After a Standby: the root back up (Boot's init, which also puts
    /// HPRE at 1 and the wait states at the root's), then the current
    /// rate's divider and wait states again. The users are told nothing:
    /// their rate never changed, only the silicon forgot it. True with
    /// nothing done under a switch in progress.
    ///
    /// A CRYSTAL'S FAILURE ENDS IT ON THE HSI, AND TRUE: the program goes
    /// on at the rate on record, and the root's return is init()'s alone.
    ///  - A failure before the call (state() failed, or fallen()): nothing
    ///    to do. The record is the HSI over HPRE, and a Standby's wake
    ///    leaves exactly that: the HSI as the system clock (RM 2.3.3), the
    ///    register contents, HPRE among them, held.
    ///  - One that lands inside, in Boot's init or around the divider's
    ///    store: the failure body's record can be older than that store.
    ///    So, as the last act, SW is pointed at the HSI (RM 3.4.2: the
    ///    hardware forced it there at the failure, and Boot's init may have
    ///    asked for the dead root since), the HSE and the PLL are stopped
    ///    as 3.3.6 leaves them, and the record is read again from HPRE.
    /// False is left to a root that did not come back with no failure
    /// raised (a crystal that never reports ready): the security system
    /// watches from HSERDY on (3.3.6).
    static bool restore() {
        if (switching_) {
            return true;
        }
        if (failed_ || fell_) {
            drop_stop_mark();
            return true;
        }
        const SwitchWindow window;
        const bool ok = Boot::init();
        flash_ctl()->ACTLR = flash_latency_for(Boot::hz);
        Rcc::hpre(idx_);
        // Lowered from the record only while no fall is recorded, the record
        // loaded BEFORE the question: a fall that landed early in Boot's init
        // left the HSI's rate in it, and the root may have come back since,
        // faster than those wait states serve. The root's, kept then, serve
        // both; follow_failure() lowers them.
        const uint32_t hz = hz_;
        if (!failed_) {
            flash_ctl()->ACTLR = flash_latency_for(hz);
        }
        changes_ = changes_ + 1u;   // HPRE 1 for a moment: a wait this cut counted at a faster rate
        if constexpr (!root_is_hsi) {
            if (failed_) {
                end_on_hsi();
                drop_stop_mark();
                return true;
            }
        }
        if (ok) {
            drop_stop_mark();
        }
        return ok;
    }

    static constexpr bool can_run_at(uint32_t hz) { return hpre_for(source_hz, hz) != 0xFF; }

    // ---- the three situations ----------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() {
        if (failed_) {
            return ClockState::failed;
        }
        return running_ ? ClockState::running : ClockState::boot;
    }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context,
    /// called once as run() begins.
    static void run_begins() { running_ = true; }
    /// After a failure the clock runs on the HSI over HPRE, and the rates
    /// of its set - Boot's root over the divider - are not the silicon's
    /// any more: follow_failure() leaves this true, every switch refused,
    /// until an init() whose root truly comes back (a set() then tells the
    /// users; a false init() keeps it and tells every user the rate the
    /// silicon then holds).
    static bool fallen() { return fell_; }

    // ---- the switch: ask, then tell -----------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to `hz` now, waiting for
    /// nothing: `ready` (the switch is prepared: commit() makes it),
    /// `busy` (a user has work in flight: nothing prepared, ask again),
    /// `cannot` (no divider reaches `hz`, a user cannot follow it, or the
    /// clock is `running` - see run_begins() - so the switch is not this
    /// caller's). Main context.
    static ClockReady prepare(uint32_t hz) {
        if (running_ || failed_ || fell_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(hz);
    }
    /// The keyed form, the power manager's (util/clock.hpp's RateKey): the
    /// same question in `boot` or `running`; `cannot` only after a failure
    /// that follow_failure() has not followed yet.
    static ClockReady prepare(RateKey, uint32_t hz) {
        if (failed_ || fell_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(hz);
    }

    /// Make the prepared switch: the divider and the wait states, then
    /// every user told the rate reached, in list order. `done`; `refused`
    /// when nothing is prepared (no ready prepare() since the last commit
    /// or abandon); `failed` when a crystal's failure landed inside the
    /// call, the users' telling included: SYSCLK is then the HSI, the
    /// record and the tick at the rate it gives over the divider,
    /// state() `failed` and follow_failure(), which tells every user,
    /// owed (one that lands after the last test, a few instructions before
    /// the return, leaves the answer `done` and state() `failed`, as any
    /// later one does). Call it right after the prepare() that answered ready,
    /// in the same handler: the users' readiness is a fact of that moment.
    /// Main context; never waits.
    static RateChange commit() {
        if (pending_ == no_rate) {
            return RateChange::refused;
        }
        const uint8_t code = pending_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        apply(code);
        if constexpr (root_is_hsi) {
            users_commit<false, Users...>(hz_);   // no root to lose: nothing to ask
        } else {
            if (!failed_) {
                users_commit<false, Users...>(hz_);
            }
            // Asked again behind the telling. The security system's body can
            // land while the divider moves or while the users are told, and
            // the rate they are told is loaded ahead of the first of them:
            // the tick the body had told the HSI's rate would then be told
            // the root's.
            if (failed_) {
                end_on_hsi();
                return RateChange::failed;
            }
        }
        return RateChange::done;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// Switch to a rate checked at compile time: prepare, then commit, the
    /// answers of set(hz).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz),
                      "DynamicClock: this rate is not the root divided by an HPRE "
                      "divider (1..8, then 16, 32, 64, 128, 256)");
        static_assert(users_serve<Users...>(hz),
                      "brio DynamicClock: a listed user cannot serve this rate (its "
                      "serves() says no)");
        return set(hz);
    }
    /// Switch to a rate chosen at run time: prepare, then commit, in one
    /// call. `done`; `busy` (a user had work in flight, nothing moved);
    /// `refused` (no divider reaches the rate, a user cannot follow it, or
    /// the clock is `running`). Main context; never waits.
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i` of the ladder (each rung
    /// at a hertz figure of its own) - the power manager's.
    static RateChange set_index(RateKey key, uint8_t i) {
        return i < rate_count ? set(key, rate_hz(i)) : RateChange::refused;
    }

    // ---- the failure of the crystal -----------------------------------------

    /**
     * The clock security system's interrupt body, for a program whose
     * Boot runs on the HSE (a crystal or a clock, or the PLL doubling it)
     * and that armed the system (Rcc::css(true)) once the HSE was ready:
     * its non-maskable interrupt handler calls it. True when the security
     * system was the reason - its flag stood and is cleared - and false
     * otherwise, the caller's to handle.
     *
     * By then the silicon has moved SYSCLK to the HSI and stopped the HSE
     * and the PLL (RM 3.3.6), HPRE as it was, so HCLK is the HSI's 24 MHz
     * over the divider in force, READ BACK (Rcc::hpre_code()), so a body
     * that lands inside a switch records what the silicon holds. The body
     * records that - the state `failed` and that HCLK - and reloads the kernel tick (the users
     * marked `clock_tick`, a few stores to the STK). The rate index stays
     * the failed rate's: Boot's root is never slower than the HSI
     * (checked), so delay_us(), which dispatches on the index, stays "at
     * least" - longer, by the ratio of the two roots, until the program
     * brings its root back with init() and a switch. The record moves
     * rate_changes(), so a delay_us() the handler interrupted starts its
     * wait again (qingke/delay.hpp).
     *
     * `Css` is where the security system's flag is read and cleared: Rcc,
     * the silicon's CSSF and CSSC, in every program. A suite that stages a
     * fall by hand - SYSCLK moved to the HSI and the PLL stopped, as 3.3.6
     * does, with no failure to raise the flag - names a type whose
     * css_failed() answers true and whose clear_css_failed() clears
     * nothing, and so runs this body whole; that is also how a board with
     * no crystal runs it, over a root that is the PLL on the HSI.
     */
    template <typename Css = Rcc>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(Boot::uses_hse || !std::same_as<Css, Rcc>,
                      "brio DynamicClock: the failure body watches the HSE, and Boot does not use it");
        static_assert(source_hz >= hsi_hz,
                      "brio DynamicClock: a root slower than the HSI would leave every delay_us() "
                      "short after a failure");
        if (!Css::css_failed()) {
            return false;
        }
        Css::clear_css_failed();
        failed_ = true;
        record_fall();
        users_commit_tick<Users...>(hz_);
        return true;
    }

    /// The forced commit after a failure, in main context: the wait states
    /// for the rate in force, then every user moved to it with no prepare()
    /// (util/clock.hpp's users_fail_over(): a user's fail_over() where it
    /// has one, ending what it had in flight - a host's transfer owed
    /// clock_lost_status - its commit() otherwise; the tick users told
    /// again, so the tick runs at the rate in force whatever happened since
    /// the body), the state back to what it was and
    /// fallen() set. `done` when every user follows the fallback; `failed`
    /// when one cannot (a port whose baud the fallback cannot make, left as
    /// it was); `refused`, nothing done, when there was no failure.
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        pending_ = no_rate;
        flash_ctl()->ACTLR = flash_latency_for(hz_);
        const bool all = users_fail_over<false, Users...>(hz_);
        failed_ = false;
        fell_ = true;
        return all ? RateChange::done : RateChange::failed;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;

    /// The fall's record: the HSI over the divider the silicon holds; the
    /// rate index that divider's code (the delay's dispatch, a rate of
    /// Boot's root never below the HSI's, checked where the body is bound).
    [[gnu::always_inline]] static void record_fall() {
        const uint8_t code = Rcc::hpre_code();
        idx_ = code;
        hz_ = hsi_hz / hpre_divider(code);
        changes_ = changes_ + 1u;
    }

    /// The last act of init(), of commit() and of restore() when the failure
    /// body ran inside them: the tree made what 3.3.6 leaves, whatever Boot's
    /// init has done since the failure - SW on the HSI (3.4.2), the PLL and
    /// the HSE stopped - then the record read again from HPRE, and the tick
    /// told. A switch moves the divider alone, so it finds SYSCLK on the HSI
    /// already and the SWS poll ends at the first read; but a failure that
    /// cuts Rcc::hpre() between its load of CFGR0 and its store has SW put
    /// back on the dead root, and the store of SW here undoes that. The wait
    /// states stay
    /// the root's over the divider in force, enough for the HSI, until
    /// follow_failure(). Main context, with failed_ set.
    static void end_on_hsi() {
        (void)Rcc::sysclk_to_hsi();
        Rcc::pll_stop();
        Rcc::hse(false);
        record_fall();
        users_commit_tick<Users...>(hz_);
    }

    static ClockReady prepare_rate(uint32_t hz) {
        pending_ = no_rate;
        const uint8_t code = hpre_for(source_hz, hz);
        if (code == 0xFF || !users_serve<Users...>(hz)) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(hz);
        if (r == ClockReady::ready) {
            pending_ = code;
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    static void apply(uint8_t code) {
        const uint32_t next = rate_hz(code);
        const bool rising = next > hz_;
        if (rising) {
            flash_ctl()->ACTLR = flash_latency_for(next);
        }
        Rcc::hpre(code);
        if (!rising) {
            flash_ctl()->ACTLR = flash_latency_for(next);
        }
        hz_ = next;
        idx_ = code;
        changes_ = changes_ + 1u;
    }

    /// The rate record, hz() and rate_index(): written by every switch and
    /// by the crystal's failure body, which runs as the non-maskable
    /// interrupt and so lands between any two instructions of main context
    /// or of a handler. Volatile, so that every read is a load of the word
    /// as it stands; a reader that needs the two of one moment reads them
    /// between two reads of rate_changes(), as qingke/delay.hpp's wait does.
    static inline volatile uint32_t hz_ = Boot::hz;
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved after every write of hz_ and idx_. The failure
    /// body's increment can cut a switch's in main context and be lost in
    /// it, which no reader minds: a wait compares the count with the value
    /// it read itself, and the failure body has finished its increment
    /// before the wait it interrupted polls again.
    static inline volatile uint32_t changes_ = 0;
    /// Plain, both: main context's alone, pending_ inside one
    /// prepare-and-commit call, running_ stored once as the kernel starts.
    static inline uint8_t pending_ = no_rate;
    static inline bool running_ = false;
    /// Set by the failure body, which runs as the NMI (no critical section
    /// keeps it out), and cleared by main context only where a store the
    /// body makes meanwhile is no news: in follow_failure(), after the
    /// fall has been followed (the HSE stopped by the silicon, so no
    /// second failure can come), and in init() BEFORE Boot::init() brings
    /// the HSE back, never after. The record the body writes (hz_, idx_,
    /// record_fall()) is re-read from the silicon by main context wherever
    /// it finds failed_ set after a store of its own (commit(), init(),
    /// restore()).
    static inline volatile bool failed_ = false;
    /// Main context's store, and any handler's load through rate_settled().
    static inline volatile bool fell_ = false;
    /// A switch's window, SwitchWindow's below: read by any handler through
    /// rate_settled().
    static inline volatile bool switching_ = false;
    /// A Standby armed and not yet disarmed: set by stop_armed(), dropped by
    /// a restore() made with no Standby armed (drop_stop_mark()). Not there
    /// in a program whose root is the HSI, which a wake does not move.
    static inline volatile bool stopped_ = false;

    static constexpr bool root_is_hsi = Boot::source == ClockSource::internal;
    /// SYSCLK on the root the record was computed from - the HSI after a
    /// failure, whose record is the HSI's, and Boot's otherwise.
    [[gnu::always_inline]] static bool on_record_root() {
        constexpr uint32_t root = Boot::source == ClockSource::pll ? rcc_sws_pll
                                  : root_is_hsi                    ? rcc_sws_hsi
                                                                   : rcc_sws_hse;
        return failed_ || fell_ || Rcc::sysclk_source() == root;
    }
    /// The rate is back; the Standby's mark goes with the Standby alone.
    /// While SLEEPDEEP still stands - a handler's restore() under an armed
    /// Standby - the kernel may idle into it again, and its wake leaves
    /// SYSCLK off the record once more. The site's disarm() drops SLEEPDEEP
    /// before it restores, so its restore() ends the mark.
    static void drop_stop_mark() {
        if constexpr (!root_is_hsi) {
            if ((pfic_sctlr() & sctlr_sleepdeep) == 0u) {
                stopped_ = false;
            }
        }
    }
    /// The window in which the record may not name the rate the silicon
    /// runs: switching_ from its first store to whichever return the scope
    /// takes, an outer window's value put back.
    struct SwitchWindow {
        const bool outer = switching_;
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = outer; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

} // namespace brio

/*
 * clock.hpp
 *
 * The clock tree of the CH32V203 and the CH32V303 (RM ch. 3, with the
 * pieces of ch. 33 that belong to it), and the clock task every driver
 * that takes a clock depends on. A program names its rate as a type,
 * `Clock<source, hz, xtal_hz>`, takes the chip to it first thing in
 * main(), and hands the type's empty tag object to every driver it
 * initializes; the driver computes its divisor from the rates the type
 * states (HCLK, PCLK1, PCLK2, what a timer on each bus counts, the ADC's
 * and the USB blocks' rates) and reads nothing from the hardware - the
 * one rate truth every driver reads (`clock_hz(clock)`), so there is no
 * F_CPU here (docs/design/clock.md is the model, docs/ch32vx03/clock.md
 * the chapter). The smallest use, as that chapter's "How to use it"
 * writes it:
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll, 144'000'000>;
 *     constexpr SysClock clock;
 *
 *     SysClock::init();                  // the HSI whole, x18
 *     Serial::init(clock, 115200);       // the divisor folds at compile time
 *     brio::Ticker::init(clock);
 *
 * A program that changes rate while it runs names a pack of such types
 * instead, `DynamicClock<Rates<R0, R1, ...>, Users...>`, and switches
 * between them with set(); every driver that follows the tree is listed
 * among the Users, asked before the tree moves and told after (written
 * out at DynamicClock below). `Rcc` is the block under both - the roots, the
 * PLL, the switch, the four prescalers, the security system, the ready
 * interrupts and the peripheral gates every configuring driver opens its
 * own clock with - and `Mco` the task over the clock output pad.
 *
 * Which context calls what. Clock::init() and DynamicClock::init() are
 * setup verbs: first in main(), before any driver's init(clock, ...)
 * and before interrupts are enabled. A static Clock's init() runs again
 * on a sleep site's wake path, when a Stop left SYSCLK on the HSI
 * (resume_clock() in ch32vx03/sleep.hpp, directly or through a
 * DynamicClock's restore()): from the power manager's handler when it
 * disarms the site, and from the RTC alarm's interrupt body under the
 * timed site. A driver initialized while the chip still runs the reset
 * clock (the 8 MHz HSI undivided, what Clock<ClockSource::internal,
 * 8'000'000> names) computes its divisor for the rate the type claims:
 * under a 144 MHz type, for as long as the chip stays on the reset
 * clock, it runs eighteen times too slowly on HCLK or PB2, and a port
 * or a bus host on PB1, whose rate the type states as 72 MHz, nine
 * times (a timer there counts twice its divided bus, so eighteen
 * again), derived from the divisor arithmetic and not measured; nothing
 * checks the order. init() waits in bounded polls (clock_timeout_turns
 * each) for the HSI, the HSE, the PLL's lock and each switch, and
 * answers false when one runs out; it stops at that step, and past the
 * park on the HSI the prescalers of the rate asked are already written,
 * so a false can leave the chip at neither the reset clock nor the rate
 * the type claims - the caller reads the answer. DynamicClock's
 * prepare(), commit(), abandon(), set<hz>(), set(hz), set_index(),
 * run_begins() and follow_failure() are main-context verbs (main() or an
 * active object's handler - an active object is a component of a brio
 * program with its own event queue, served one event at a time by the
 * kernel), never an interrupt handler's, one caller at a time: they ask
 * every listed user, waiting for none (a user with work in flight
 * answers busy and nothing moves), run the rate's init() with its
 * bounded waits, then tell every user in list order. restore() is the
 * sleep site's (ch32vx03/sleep.hpp), called on its wake path, the RTC
 * alarm's interrupt body among them: it answers true at once while a
 * commit() is in progress or when SWS already reports the rate's root,
 * and otherwise re-runs the current rate's init() telling nobody.
 * Rcc::css_isr(), the two clock types' failure_isr() over it, and
 * Rcc::ready_isr() are the bodies the program's nmi_handler and
 * rcc_handler bindings call, and nothing else calls them; neither touches an f-register, so
 * a binding that calls only them is a plain BRIO_CH32_VECTOR on the
 * CH32V303's images too (ch32vx03/pfic.hpp). The other Rcc verbs are
 * plain register accesses with no guard of their own: enable(),
 * disable() and reset() are read-modify-writes of the gate registers
 * every driver's init() shares, so they belong to setup and to an
 * active object's handler, and a program that touches a gate from an
 * interrupt handler masks the other side. Two of brio's own interrupt
 * paths store a gate: pvd_isr() and the timed sleep site's alarm body
 * (through Pwr::arm()) open the power block's (ch32vx03/pwr.hpp), a
 * read-modify-write that writes back the value it read with PWREN, a
 * bit already set by then, so the main-context store it interrupts
 * loses nothing. Nothing in this file masks interrupts, and no storage
 * changes hands: a clock is a type with static state, and the tag
 * object is empty.
 *
 * What makes this tree its own. Four things, none of them the STM32F1's
 * whose register names it borrows:
 *
 *  - The PLL's input divider for the HSI is in another block. RCC_CFGR0
 *    says only which root feeds the PLL; whether the HSI arrives whole
 *    or halved is EXTEN_CTR.HSIPRE (RM 33.2.1), a register the RCC
 *    chapter never mentions. Out of reset it is 0 - the PLL sees 4 MHz,
 *    not 8 - so a program that only ever wrote RCC registers would find
 *    every rate half of what it asked for. This file owns that bit.
 *  - PB1 runs at half of HCLK above 72 MHz, and that is a measurement,
 *    not a habit. The datasheet's block diagram rates both peripheral
 *    buses at the core's own ceiling of 144 MHz; with PB1 undivided, the
 *    USB device controller, which lives on PB1, answered every packet of
 *    an enumeration with a packet-memory overflow and stored none of
 *    them (sixteen PMAOVR in one attempt, the data never reaching the
 *    buffer). WCH's own clock code sets PPRE1 = /2 at every rate it
 *    offers - 48, 56, 72, 96, 120 and 144 MHz, from the HSI or a crystal
 *    - and only the bare-HSE path leaves it undivided; the datasheet's
 *    own consumption tables are measured with PCLK1 = HCLK/2. So PB1 is
 *    capped at `pb1_max_hz` here and `pclk1_hz` says so; where the real
 *    ceiling of that bus lies, between that cap and the datasheet's 144,
 *    is in the document's gap list with what would answer it. PB2 keeps
 *    the whole rate, as it does in the vendor's ladder.
 *  - There are no flash wait states to program. The flash chapter's
 *    register table (RM 32.4) has no latency field at all: the array is
 *    divided into a zero-wait region and a non-zero-wait one by the
 *    part, and FLASH_CTLR.SCKMOD chooses whether the flash is accessed
 *    at the system clock or at half of it, defaulting to half. So
 *    nothing here touches the flash controller. What the chapter does
 *    ask for is at the other end: above `flash_safe_sysclk_hz` an erase
 *    or a program wants HCLK halved around it (32.1), which is the NVM
 *    driver's business - ch32vx03/nvm.hpp refuses such a rate rather
 *    than halving HCLK behind the program's back - and is named here
 *    only because it is a statement about a rate.
 *  - The device class decides part of the arithmetic. One manual covers
 *    four families, and two of its clock fields mean different things
 *    per class (the device classes are the manual's groups of parts,
 *    CH32V20x_D6, CH32V20x_D8 and CH32V30x_D8, each part's given by its
 *    table under ch32vx03/parts/) - PLLXTPRE divides the HSE by 1 or 2
 *    on the CH32V20x_D6 and by 4 or 8 on the CH32V20x_D8 (the
 *    CH32V203RB), and USBPRE's fourth code (the PLL over five) exists
 *    only on that D8 - so both are read from the part's own table
 *    (device::pll_hse_div, device::has_usb_pre_div5) and never spelled
 *    here. The PLL's input and output ranges are part facts for the same
 *    reason.
 *
 * The order of init() is the silicon's, not a habit: it parks SYSCLK on
 * the HSI before it touches anything else. The PLL's own fields are
 * writable only while it is off, and it will not go off while it is the
 * system clock, so a tree that is already running the PLL swallows every
 * write without a flag - see init().
 *
 * The USB clock is part of the tree. USBPRE divides the PLL by 1, 2 or 3
 * and the device controller needs exactly 48 MHz, so `usb_hz` here is
 * a compile-time answer - 48 MHz when the PLL runs at 48, 96 or 144, and
 * zero otherwise - and init() programs the divider before any USB gate
 * is opened, which is the order 3.4.2 asks for. A USB driver
 * static_asserts on it rather than discovering at run time that its
 * frames are the wrong length.
 *
 * The ADC's prescaler is part of the tree too, and it is the one place
 * where a legal SYSCLK leaves a peripheral out of specification: ADCPRE
 * divides PCLK2 by 2, 4, 6 or 8 and the converter is rated for
 * `adc_max_hz`, so any PCLK2 above eight times that has no code which
 * keeps the ADC in range. init() programs the slowest useful divider and
 * `adc_in_spec` says whether it was enough; the refusal is the ADC
 * driver's to make, because a program that never converts is not wrong
 * to run at the family's ceiling.
 *
 * What a dynamic clock hands its users is HCLK, once, before the switch
 * - never a bus rate. A driver on PB1 derives its own with
 * pclk1_hz_at(hclk), the same arithmetic the static task folds at
 * compile time, because the RCC still holds the old prescalers at that
 * moment and reading them would be reading the past.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "ch32vx03/device.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/watchdog_wait.hpp"
#include "util/clock.hpp"

namespace brio {

/// Where SYSCLK comes from, as a program names it.
enum class ClockSource : uint8_t {
    internal,   ///< HSI, the 8 MHz internal RC
    pll,        ///< the PLL, fed by the HSI or by a crystal named beside it
    crystal,    ///< HSE with a crystal on OSC_IN/OSC_OUT, its rate the third parameter
    external,   ///< HSE in bypass: a clock into OSC_IN, its rate the third parameter
};

/// Where SYSCLK comes from, as RCC_CFGR0's SW and SWS say it (3.4.2).
enum class SysclkSource : uint8_t { hsi = 0, hse = 1, pll = 2 };

/// What the clock output pad may carry (3.3.5.5). The codes above
/// pll_div2 name PLL2, PLL3 and the Ethernet oscillator, which belong
/// to the D8C classes of other families and are not spelled here; 00xx
/// is no clock at all.
enum class McoSource : uint8_t { none = 0, sysclk = 4, hsi = 5, hse = 6, pll_div2 = 7 };

/// What the USB device controller must be fed, whatever the core runs at.
inline constexpr uint32_t usb_required_hz = 48'000'000UL;
/// What PB1 is allowed to run at here, and why (the file header).
inline constexpr uint32_t pb1_max_hz = 72'000'000UL;
/// The converter's own ceiling (RM 3.4.2's note on ADCPRE, and the
/// datasheet's fADC).
inline constexpr uint32_t adc_max_hz = 14'000'000UL;
/// The rate above which a flash ERASE or PROGRAM asks for HCLK halved
/// around it (RM 32.1). Nothing in this file acts on it - the NVM
/// driver does - but it is a statement about a rate and belongs beside
/// the others.
inline constexpr uint32_t flash_safe_sysclk_hz = 120'000'000UL;

/// RM 3.4.2, HPRE[3:0]: codes 0..7 leave SYSCLK undivided, codes 8..15
/// divide by 2, 4, 8, 16, 64, 128, 256, 512 - the ladder SKIPS 32, which
/// is the one trap in this field.
constexpr uint32_t hpre_divider(uint8_t code) {
    switch (code) {
        case 8:  return 2;
        case 9:  return 4;
        case 10: return 8;
        case 11: return 16;
        case 12: return 64;
        case 13: return 128;
        case 14: return 256;
        case 15: return 512;
        default: return 1;
    }
}

/// The HPRE code that divides `src_hz` to exactly `hz`, or 0xFF when no
/// divider does. Code 0 is the undivided one.
constexpr uint8_t hpre_for(uint32_t src_hz, uint32_t hz) {
    if (hz == 0u) {
        return 0xFF;
    }
    if (src_hz == hz) {
        return 0;
    }
    for (uint8_t code = 8; code < 16u; ++code) {
        const uint32_t div = hpre_divider(code);
        if (src_hz / div == hz && src_hz % div == 0u) {
            return code;
        }
    }
    return 0xFF;
}

/// RM 3.4.2, PPRE1[2:0] and PPRE2[2:0], one encoding for both buses:
/// 0xx leaves HCLK undivided, 100..111 divide by 2, 4, 8, 16.
constexpr uint32_t ppre_divider(uint8_t code) {
    return (code & 0x4u) == 0u ? 1u : (2u << (code & 0x3u));
}

/// The smallest PPRE divider that keeps `hclk` at or under `max_hz`, as
/// a code; the /16 code when even that is not enough, which no rate of
/// this family reaches.
constexpr uint8_t ppre_for(uint32_t hclk, uint32_t max_hz) {
    if (hclk <= max_hz) {
        return 0;
    }
    for (uint8_t code = 4; code < 8u; ++code) {
        if (hclk / ppre_divider(code) <= max_hz) {
            return code;
        }
    }
    return 7;
}

/// RM 3.4.2, ADCPRE[1:0]: PCLK2 divided by 2, 4, 6 or 8.
constexpr uint32_t adcpre_divider(uint8_t code) {
    return 2u + 2u * static_cast<uint32_t>(code & 0x3u);
}

/// The smallest ADC divider that keeps the converter at or under
/// `max_hz`, as a code - and the slowest code when none does, which is
/// what a PCLK2 above eight times the ceiling leaves (the file header).
constexpr uint8_t adcpre_for(uint32_t pclk2, uint32_t max_hz) {
    for (uint8_t code = 0; code < 4u; ++code) {
        if (pclk2 / adcpre_divider(code) <= max_hz) {
            return code;
        }
    }
    return 3;
}

/// RM 3.4.2, USBPRE[1:0]: the PLL divided by 1, 2 or 3 - and by 5 on
/// the classes whose PLL reaches 240 MHz (device::has_usb_pre_div5).
constexpr uint8_t usbpre_code_for(uint8_t div) {
    return div == 1u ? 0u : div == 2u ? 1u : div == 3u ? 2u : div == 5u ? 3u : 0xFF;
}
constexpr uint32_t usbpre_divider(uint8_t code) {
    return code == 0u ? 1u : code == 1u ? 2u : code == 2u ? 3u : 5u;
}
/// Whether a divider is one THIS PART's USB prescaler can make.
constexpr bool usbpre_exists(uint8_t div) {
    return div == 1u || div == 2u || div == 3u || (div == 5u && device::has_usb_pre_div5);
}

/// What the PLL can multiply by, in code order: x2..x16 and then x18.
constexpr bool pll_mul_exists(uint32_t mul) {
    return (mul >= 2u && mul <= 16u) || mul == 18u;
}

/// The two bus rates that follow from an HCLK under this stratum's rule
/// (the file header). A driver a dynamic clock asks and tells derives
/// its own bus rate with these, because it is handed HCLK and the RCC
/// holds the prescalers of the rate being left at prepare().
constexpr uint32_t pclk1_hz_at(uint32_t hclk) {
    return hclk / ppre_divider(ppre_for(hclk, pb1_max_hz));
}
constexpr uint32_t pclk2_hz_at(uint32_t hclk) { return hclk; }

/// What a TIMER on that bus counts: the peripheral clock when its
/// prescaler is 1, twice it otherwise (RM 3.3.1, figure 3-3). The
/// timers are not this file's chapter; the rule is, because it is a
/// property of the tree.
constexpr uint32_t timclk_hz_at(uint32_t pclk, uint8_t ppre_code) {
    return ppre_divider(ppre_code) == 1u ? pclk : pclk * 2u;
}

/// How long a root or a switch may take before a verb gives up. Bounded
/// spins, not while(1): a boot that cannot reach its rate must return
/// and let the program say so.
inline constexpr uint32_t clock_timeout_turns = 100'000UL;

/// Rcc::lsi_start()'s bound, which clock_timeout_turns is not: that one
/// lasts 3.5 ms at 144 MHz and five cycles a turn, and the LSI's start is
/// rated in milliseconds - 230 us with the LSE running and 5 ms with it
/// stopped, typical, no maximum (the CH32V203 datasheet's table 4-14, the
/// CH32V303's 4-15), measured at 3.1 ms on a CH32V203C8T6 and 4.4 ms on a
/// CH32V303VCT6 with the LSE stopped (docs/ch32vx03/clock.md). The bound
/// is four times the typical start with the LSE stopped, 20 ms, at the
/// part's fastest HCLK and the fewest cycles a turn can take - its load,
/// its mask, its branch, the count's add and the loop's branch, five
/// instructions of a cycle at least: 20 ms x sysclk_max_hz / 5, 576 000
/// turns at 144 MHz. At a slower HCLK, or more cycles a turn, it lasts
/// longer, never shorter.
inline constexpr uint32_t lsi_start_turns =
    static_cast<uint32_t>(20ULL * device::sysclk_max_hz / 1000ULL / 5ULL);

/// Which bus a peripheral's enable and reset bits sit on (RM 3.4.5..3.4.8).
enum class Bus : uint8_t { hb, pb2, pb1 };

/**
 * The RCC block, monostate: the roots, the switch, the prescalers, the
 * output, the security system, the ready interrupts and the peripheral
 * gates. Verbs read and write the registers as they stand; the policy -
 * which rate, which root - is the task's below.
 *
 * What is NOT here: RCC_BDCTLR, the backup domain's own register (the
 * LSE, the RTC's clock select and RTCEN), because it is write-protected
 * by PWR_CTLR.DBP and belongs with the RTC; and RCC_RSTSCKR's reset
 * flags, which are reset.hpp's - this file owns only the two LSI bits
 * that share that register.
 */
struct Rcc {
    Rcc() = delete;

    // ---- the peripheral gates --------------------------------------------
    static void enable(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  rcc()->HBPCENR |= mask; break;
            case Bus::pb2: rcc()->PB2PCENR |= mask; break;
            case Bus::pb1: rcc()->PB1PCENR |= mask; break;
        }
    }

    static void disable(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  rcc()->HBPCENR &= ~mask; break;
            case Bus::pb2: rcc()->PB2PCENR &= ~mask; break;
            case Bus::pb1: rcc()->PB1PCENR &= ~mask; break;
        }
    }

    static bool enabled(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  return (rcc()->HBPCENR & mask) == mask;
            case Bus::pb2: return (rcc()->PB2PCENR & mask) == mask;
            case Bus::pb1: return (rcc()->PB1PCENR & mask) == mask;
        }
        return false;
    }

    /// Pulse a peripheral's reset line: held, then released, which is
    /// how a driver puts its block back to its reset state without
    /// touching anyone else's.
    static void reset(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  rcc()->HBRSTR |= mask;  rcc()->HBRSTR &= ~mask;  break;
            case Bus::pb2: rcc()->PB2PRSTR |= mask; rcc()->PB2PRSTR &= ~mask; break;
            case Bus::pb1: rcc()->PB1PRSTR |= mask; rcc()->PB1PRSTR &= ~mask; break;
        }
    }

    // ---- the high-speed roots ---------------------------------------------
    static bool hsi_ready() { return (rcc()->CTLR & rcc_hsirdy) != 0u; }

    /// Start or stop the HSI and RETURN AT ONCE. The pair enable() +
    /// ready() is what a program times a ramp with; hsi_start() below is
    /// the bounded wait most callers want.
    static void hsi_enable(bool on) {
        if (on) {
            rcc()->CTLR |= rcc_hsion;
        } else {
            rcc()->CTLR &= ~rcc_hsion;
        }
    }

    /// Start the 8 MHz HSI and wait a bounded time for it. It is on out
    /// of reset, so this is usually a readback - but a program that
    /// stopped it, or a warm start, must be able to get it back: it is
    /// the root everything else is configured from (see Clock::init).
    static bool hsi_start() {
        hsi_enable(true);
        for (uint32_t i = 0; i < clock_timeout_turns; ++i) {
            if ((rcc()->CTLR & rcc_hsirdy) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// Stop the HSI. The chapter recommends against it (3.3.2) and the
    /// hardware starts it again by itself on a wake from Stop or
    /// Standby and on a clock-security failure, so this is a verb for a
    /// program that runs off the HSE and wants the RC quiet - never a
    /// step in reaching a rate.
    static void hsi_stop() { hsi_enable(false); }

    /// The HSI's user trim, five bits around a centre of 16, ADDED to
    /// the factory calibration (3.4.1): about 20 kHz a step.
    static void hsi_trim(uint8_t trim) {
        rcc()->CTLR = (rcc()->CTLR & ~rcc_hsitrim_mask) |
                      ((static_cast<uint32_t>(trim) & 0x1Fu) << 3);
    }
    static uint8_t hsi_trim() {
        return static_cast<uint8_t>((rcc()->CTLR & rcc_hsitrim_mask) >> 3);
    }
    static uint8_t hsi_calibration() {
        return static_cast<uint8_t>((rcc()->CTLR & rcc_hsical_mask) >> 8);
    }

    static bool hse_ready() { return (rcc()->CTLR & rcc_hserdy) != 0u; }

    /// Start the HSE, as a crystal or as an external clock, and RETURN
    /// AT ONCE - the verb a program times the oscillator's ramp with.
    /// HSEBYP may only be written with HSEON clear, which is why the
    /// order here is not negotiable.
    static void hse_enable(bool bypass) {
        rcc()->CTLR &= ~rcc_hseon;
        if (bypass) {
            rcc()->CTLR |= rcc_hsebyp;
        } else {
            rcc()->CTLR &= ~rcc_hsebyp;
        }
        rcc()->CTLR |= rcc_hseon;
    }

    /// The same, waiting a bounded time for HSERDY, a running watchdog
    /// served meanwhile where a kick is always safe and the wait cut where
    /// it is not (ch32vx03/watchdog_wait.hpp): a crystal or a clock that
    /// never comes makes this the clock init's long wait.
    static bool hse_start(bool bypass) {
        hse_enable(bypass);
        WatchdogDuringWait w;
        for (uint32_t i = 0; i < clock_timeout_turns; ++i) {
            if ((rcc()->CTLR & rcc_hserdy) != 0u) {
                return true;
            }
            if (!w.serve()) {
                return false;
            }
        }
        return false;
    }

    static void hse_stop() { rcc()->CTLR &= ~(rcc_hseon | rcc_hsebyp); }

    /// Whether the HSE keeps oscillating in a low-power mode
    /// (EXTEN_CTR.HSEPLP, RM 33.2.1). The bit belongs to the
    /// CH32V20x_D8 class - the note names no other of this stratum's; on
    /// every other part of this family the verb writes nothing and the
    /// getter answers false, because a register with other live bits in
    /// it must not be stirred for a bit that is not there.
    static void hse_in_low_power(bool keep) {
        if constexpr (device::device_class == DeviceClass::v20x_d8) {
            exten_update(keep ? exten_hseplp : 0u, exten_hseplp);
        } else {
            (void)keep;
        }
    }
    static bool hse_in_low_power() {
        if constexpr (device::device_class == DeviceClass::v20x_d8) {
            return (exten()->CTR & exten_hseplp) != 0u;
        } else {
            return false;
        }
    }

    // ---- the clock security system ----------------------------------------
    /// With the HSE as a root, its failure switches SYSCLK back to the
    /// HSI, stops the HSE and the PLL, brakes the advanced-control
    /// timer and raises the NON-MASKABLE interrupt (3.3.6). The
    /// detector is armed by hardware when HSERDY rises and disarmed
    /// when the HSE stops, so this bit is only meaningful with the
    /// oscillator running.
    static void clock_monitor(bool on) {
        if (on) {
            rcc()->CTLR |= rcc_csson;
        } else {
            rcc()->CTLR &= ~rcc_csson;
        }
    }
    static bool clock_monitor() { return (rcc()->CTLR & rcc_csson) != 0u; }
    /// Whether the detector has fired since the flag was last cleared.
    static bool clock_failed() { return (rcc()->INTR & rcc_cssf) != 0u; }

    /**
     * The non-maskable interrupt's body: the vector an app binds for
     * the clock security system (index 2 of this table). True when the
     * CSS was the reason - the flag stood and has been cleared - and
     * false when something else took the vector, which is the caller's
     * to handle.
     *
     * By the time this runs the silicon has ALREADY changed the tree:
     * SYSCLK is the HSI, the HSE and the PLL are off, and every divisor
     * in the program was computed for a rate that is gone. The body
     * clears the flag and says so; what to do about the rate - run
     * degraded, restore(), reset - is the program's decision and not a
     * driver's.
     */
    [[gnu::always_inline]] static bool css_isr() {
        if ((rcc()->INTR & rcc_cssf) == 0u) {
            return false;
        }
        clear_interrupt_flags(rcc_cssf);
        return true;
    }

    // ---- the ready interrupts (RCC_INTR, 3.4.3) ---------------------------
    /// The flags that stand (rcc_lsirdyf ... rcc_pllrdyf, rcc_cssf).
    static uint32_t interrupt_flags() { return rcc()->INTR & rcc_intr_flags; }

    /// Clear the flags in `mask`. The flags are read-only and their
    /// clear bits write-only sixteen places above them, so this rewrites
    /// the enables as they stand and disarms nothing.
    static void clear_interrupt_flags(uint32_t mask) {
        rcc()->INTR = (rcc()->INTR & rcc_intr_enables) | ((mask & rcc_intr_flags) << 16);
    }

    /// Arm exactly the ready interrupts in `mask` (rcc_lsirdyie ...
    /// rcc_pllrdyie) and disarm the rest. The clock security system is
    /// NOT one of them: it has no enable bit and no line of this
    /// controller - it is the non-maskable interrupt. And HSIRDYIE is
    /// not to be relied on: MEASURED on the CH32V203C8, the CH32V303VC
    /// and the CH32V303CB, the HSI's restart mostly raises no HSIRDYF,
    /// armed or not, against 3.4.3, and on the CH32V303CB it has raised
    /// it in some runs and not in others - a program waiting for the HSI
    /// polls HSIRDY, as hsi_start() does (clock.md).
    static void ready_interrupts(uint32_t mask) {
        rcc()->INTR = mask & rcc_intr_enables;
    }
    static uint32_t ready_interrupts() { return rcc()->INTR & rcc_intr_enables; }

    /// The RCC vector's body: the ready flags that stood, cleared and
    /// handed back for the program to read. The security system's flag
    /// is left alone here - it arrives on the non-maskable vector.
    [[gnu::always_inline]] static uint32_t ready_isr() {
        const uint32_t f = rcc()->INTR & (rcc_intr_flags & ~rcc_cssf);
        clear_interrupt_flags(f);
        return f;
    }

    // ---- the low-speed root -----------------------------------------------
    /// The LSI: the independent watchdog's root, one of the RTC's, and
    /// the auto-wake unit's. Its two bits live with the reset flags in
    /// RCC_RSTSCKR (3.4.10) - a read-modify-write is safe there because
    /// every reset flag is read-only and RMVF reads back zero. Its RATE
    /// is nominal: device::lsi_min_hz .. device::lsi_max_hz.
    static void lsi_enable(bool on) {
        if (on) {
            rcc()->RSTSCKR |= rcc_lsion;
        } else {
            rcc()->RSTSCKR &= ~rcc_lsion;
        }
    }
    /// LSION, then a bounded wait for LSIRDY: true once it stands, false
    /// when `turns` polls (lsi_start_turns: 20 ms or more, four times the
    /// datasheets' typical start with the LSE stopped) saw none. Main
    /// context; masks nothing.
    static bool lsi_start(uint32_t turns = lsi_start_turns) {
        lsi_enable(true);
        for (uint32_t i = 0; i < turns; ++i) {
            if ((rcc()->RSTSCKR & rcc_lsirdy) != 0u) {
                return true;
            }
        }
        return false;
    }
    static void lsi_stop() { lsi_enable(false); }
    static bool lsi_ready() { return (rcc()->RSTSCKR & rcc_lsirdy) != 0u; }
    /// LSION as it stands - what the PROGRAM asked for, as against what
    /// the LSI is doing: the independent watchdog forces the oscillator
    /// on without this bit (3.3.5.4), so the pair of readers is how a
    /// caller tells one from the other.
    static bool lsi_enabled() { return (rcc()->RSTSCKR & rcc_lsion) != 0u; }

    // ---- the PLL ----------------------------------------------------------
    /// Configure and start the PLL: `from_hse` picks the root, `divided`
    /// asks for the root's rate divided on the way in (EXTEN's HSIPRE
    /// for the HSI, RCC's PLLXTPRE for the HSE - two registers, one
    /// meaning, which is why this verb takes one flag; WHAT the divider
    /// is on the HSE path is the part's, device::pll_hse_div), `mul` is
    /// the multiplier. The PLL must be OFF for any of it to stick, and
    /// it will not go off while it is the system clock.
    static bool pll_start(bool from_hse, bool divided, uint32_t mul) {
        rcc()->CTLR &= ~rcc_pllon;

        if (from_hse) {
            uint32_t cfgr = rcc()->CFGR0 | rcc_pllsrc;
            if (divided) {
                cfgr |= rcc_pllxtpre;
            } else {
                cfgr &= ~rcc_pllxtpre;
            }
            rcc()->CFGR0 = cfgr;
        } else {
            rcc()->CFGR0 &= ~rcc_pllsrc;
            // The HSI's own divider lives in EXTEN, not in RCC (see the
            // file header), and its sense is the opposite of PLLXTPRE's:
            // the bit SET is the whole clock.
            exten_update(divided ? 0u : exten_hsipre, exten_hsipre);
        }

        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_pllmul_mask) |
                       (rcc_pllmul_code(mul) << rcc_pllmul_shift);

        rcc()->CTLR |= rcc_pllon;
        for (uint32_t i = 0; i < clock_timeout_turns; ++i) {
            if ((rcc()->CTLR & rcc_pllrdy) != 0u) {
                return true;
            }
        }
        return false;
    }

    static void pll_stop() { rcc()->CTLR &= ~rcc_pllon; }
    static bool pll_ready() { return (rcc()->CTLR & rcc_pllrdy) != 0u; }
    /// What the PLL is configured from and by, as the registers stand.
    static bool pll_from_hse() { return (rcc()->CFGR0 & rcc_pllsrc) != 0u; }
    static bool pll_input_divided() {
        return pll_from_hse() ? (rcc()->CFGR0 & rcc_pllxtpre) != 0u
                              : (exten()->CTR & exten_hsipre) == 0u;
    }
    static uint32_t pll_multiplier() {
        return rcc_pllmul_of((rcc()->CFGR0 & rcc_pllmul_mask) >> rcc_pllmul_shift);
    }

    // ---- the switch and the prescalers ------------------------------------
    /// Point SYSCLK at a root and wait until the hardware confirms it in
    /// SWS. The two fields are the whole switch: there is no order to
    /// respect beyond the root being ready.
    static bool sysclk_select(SysclkSource src) {
        const uint32_t sw = static_cast<uint32_t>(src);
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_sw_mask) | sw;
        for (uint32_t i = 0; i < clock_timeout_turns; ++i) {
            if (((rcc()->CFGR0 & rcc_sws_mask) >> 2) == sw) {
                return true;
            }
        }
        return false;
    }

    /// Which root SYSCLK actually runs on (SWS, set by hardware).
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((rcc()->CFGR0 & rcc_sws_mask) >> 2);
    }

    static void prescalers(uint8_t hpre_code, uint8_t ppre1_code, uint8_t ppre2_code) {
        uint32_t cfgr = rcc()->CFGR0;
        cfgr &= ~(rcc_hpre_mask | rcc_ppre1_mask | rcc_ppre2_mask);
        cfgr |= static_cast<uint32_t>(hpre_code) << 4;
        cfgr |= static_cast<uint32_t>(ppre1_code) << rcc_ppre1_shift;
        cfgr |= static_cast<uint32_t>(ppre2_code) << rcc_ppre2_shift;
        rcc()->CFGR0 = cfgr;
    }

    static uint8_t hpre_code() {
        return static_cast<uint8_t>((rcc()->CFGR0 & rcc_hpre_mask) >> 4);
    }
    static uint8_t ppre1_code() {
        return static_cast<uint8_t>((rcc()->CFGR0 & rcc_ppre1_mask) >> rcc_ppre1_shift);
    }
    static uint8_t ppre2_code() {
        return static_cast<uint8_t>((rcc()->CFGR0 & rcc_ppre2_mask) >> rcc_ppre2_shift);
    }

    /// The ADC's own divider off PCLK2 (2, 4, 6 or 8 by code), and the
    /// duty-cycle bit beside it: with ADCDUTY set the converter's clock
    /// spends longer low, which is a knob for a slow sample and not a
    /// rate. The second duty bit of that register is below.
    static void adc_prescaler(uint8_t code) {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_adcpre_mask) |
                       ((static_cast<uint32_t>(code) & 0x3u) << rcc_adcpre_shift);
    }
    static uint8_t adc_prescaler() {
        return static_cast<uint8_t>((rcc()->CFGR0 & rcc_adcpre_mask) >> rcc_adcpre_shift);
    }
    static void adc_duty_extended(bool on) {
        if (on) {
            rcc()->CFGR0 |= rcc_adcduty;
        } else {
            rcc()->CFGR0 &= ~rcc_adcduty;
        }
    }
    static bool adc_duty_extended() { return (rcc()->CFGR0 & rcc_adcduty) != 0u; }

    /// ADC_DUTY_SEL (3.4.2, bit 30): the ADC clock's duty at 75 % instead
    /// of 50 %. THE TREE'S VERB AND NOT THE CONVERTER'S: it sits in
    /// RCC_CFGR0 beside ADCPRE and ADCDUTY, and ADCCLK is one clock for
    /// both converters, so no Adc<n> owns it. The CH32V30x_D8's alone -
    /// and there only on lots whose penultimate sixth digit is not zero,
    /// which a program cannot read - so elsewhere this writes nothing and
    /// answers false, and on the class the bit is READ BACK: a die whose
    /// lot has not got it keeps nothing written there, which is what the
    /// CH32V303VCT6 of the reference suite does, and the verb then answers
    /// false. How it combines with ADCDUTY the chapter does not say.
    static bool adc_duty_75(bool on) {
        if constexpr (device::device_class == DeviceClass::v30x_d8) {
            if (on) {
                rcc()->CFGR0 |= rcc_adc_duty_sel;
            } else {
                rcc()->CFGR0 &= ~rcc_adc_duty_sel;
            }
            return adc_duty_75() == on;
        } else {
            (void)on;
            return false;
        }
    }
    static bool adc_duty_75() {
        if constexpr (device::device_class == DeviceClass::v30x_d8) {
            return (rcc()->CFGR0 & rcc_adc_duty_sel) != 0u;
        } else {
            return false;
        }
    }

    /// The Ethernet transceiver's own divider off HCLK, on the one part
    /// of this family that has a MAC (device::has_ethernet). The block
    /// itself is not this stratum's; the divider is, because it sits in
    /// this register.
    static void eth_prescaler(bool halved) {
        if constexpr (device::has_ethernet) {
            if (halved) {
                rcc()->CFGR0 |= rcc_ethpre;
            } else {
                rcc()->CFGR0 &= ~rcc_ethpre;
            }
        } else {
            (void)halved;
        }
    }

    /// The PLL's divider on the way to the USB blocks. 3.4.2 requires it
    /// to be written before the USB clock gates are opened. False, and
    /// nothing written, for a divider this part's field cannot make.
    static bool usb_prescaler(uint8_t div) {
        if (!usbpre_exists(div)) {
            return false;
        }
        const uint32_t code = usbpre_code_for(div);
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_usbpre_mask) | (code << rcc_usbpre_shift);
        return true;
    }
    static uint8_t usb_prescaler() {
        return static_cast<uint8_t>((rcc()->CFGR0 & rcc_usbpre_mask) >> rcc_usbpre_shift);
    }

    /// The clock output's SOURCE. The pad is the caller's (Mco below
    /// claims it): this verb only says what the multiplexer carries.
    static void mco(McoSource src) {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_mco_mask) |
                       (static_cast<uint32_t>(src) << 24);
    }
    static McoSource mco() {
        const uint32_t code = (rcc()->CFGR0 & rcc_mco_mask) >> 24;
        // 00xx is no clock: four codes for one meaning.
        return code < 4u ? McoSource::none : static_cast<McoSource>(code);
    }

private:
    /// A read-modify-write of EXTEN_CTR that cannot clear a lock-up flag
    /// the program has not read: LKUPRST is write-one-to-clear, so it is
    /// masked out of every store this file makes.
    static void exten_update(uint32_t set, uint32_t mask) {
        const uint32_t ctr = exten()->CTR & ~(exten_lkuprst | mask);
        exten()->CTR = ctr | (set & mask);
    }
};

/**
 * The clock output on PA8 as a task: the pad claimed and the
 * multiplexer set in one verb, so a program cannot half-do it.
 *
 *   brio::Mco::init(brio::McoSource::hsi);      // the RC on the pad
 *   brio::Mco::off();                           // the pad released
 *
 * THE PAD IS THE LIMIT, not the multiplexer: PA8 is an ordinary GPIO in
 * alternate push-pull, so what comes out of it at the family's ceiling
 * is a measurement of the pad and not of the tree (3.3.5.5 also warns
 * that the output may truncate cycles at a source switch). The verb
 * takes the pad's speed class for that reason and defaults to the
 * fastest.
 *
 * TWO PACKAGES OF THIS SERIES DO NOT BRING PA8 OUT (the CH32V203F6 and
 * the CH32V203G6), so `has_pad` is a part fact and init() ANSWERS FALSE
 * there rather than refusing to compile: the multiplexer still exists
 * on those parts and `Rcc::mco()` still writes it - what is missing is
 * the way out of the package.
 */
struct Mco {
    Mco() = delete;

    /// Whether this package brings the output pad out at all.
    static constexpr bool has_pad = (device::port_pins('A') & (1u << 8)) != 0u;

    /// Claim the pad and put `src` on it. False, and nothing done, on a
    /// package with no such pad.
    ///
    /// The pad is named through its PORT and not as Pin<'A', 8>, for
    /// usb.hpp's reason: a Pin naming a pad is formed where it is
    /// WRITTEN, and a header of this stratum must compile on every part
    /// - including the two whose package has not got this one.
    static bool init(McoSource src, PinSpeed speed = PinSpeed::fast) {
        if (!has_pad) {
            return false;
        }
        Port<'A'>::configure(8, pin_nibble(PinMode::alternate, PinDrive::push_pull, speed));
        Rcc::mco(src);
        return true;
    }

    /// Stop driving: the multiplexer to no clock, the pad back to a
    /// floating input.
    static void off() {
        Rcc::mco(McoSource::none);
        if (has_pad) {
            Port<'A'>::configure(8, pin_nibble(PinMode::input, PinDrive::push_pull, PinSpeed::fast));
        }
    }

    static McoSource source() { return Rcc::mco(); }
};

/**
 * The clock as a task: a rate stated at compile time, reached once at
 * boot and true for the life of the program.
 *
 * `Clock<ClockSource::pll, 144'000'000>` is the HSI whole into the PLL
 * times eighteen; `Clock<ClockSource::internal, 8'000'000>` is the reset
 * clock named out loud; `Clock<ClockSource::crystal, 24'000'000,
 * 24'000'000>` is a crystal straight through. The ratio search is
 * constexpr and a rate this tree cannot make exactly is a compile error,
 * never a rounded one - the one rate truth every driver reads
 * (`clock_hz(clock)`), so there is no F_CPU here either.
 */
template <ClockSource src, uint32_t target_hz, uint32_t xtal_hz = 0>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = target_hz;        ///< HCLK
    static constexpr bool is_static = true;

    /// The HSE's part in this clock: SYSCLK itself, or the PLL's source
    /// when a crystal rate is named beside ClockSource::pll.
    static constexpr bool uses_hse = src == ClockSource::crystal || src == ClockSource::external ||
                                     (src == ClockSource::pll && xtal_hz != 0u);
    static constexpr bool hse_bypass = src == ClockSource::external;
    static constexpr uint32_t crystal_hz = xtal_hz;
    /// The root before the PLL: the HSI, or the HSE at the rate named.
    static constexpr uint32_t root_hz = uses_hse ? xtal_hz : hsi_hz;

    /// THE PLL SEARCH. The root reaches the PLL through a divider the
    /// PART decides - 1 or 2 from the HSI, device::pll_hse_div from the
    /// HSE, where the CH32V20x_D8's 32 MHz oscillator arrives divided by
    /// four or by eight and never whole - and the multiplier is x2..x16
    /// or x18. The FIRST divider is preferred where both reach the
    /// target, which keeps the multiplier small and is what the 8 MHz
    /// HSI needs to reach this family's ceiling (8 x 18).
    static constexpr uint32_t pll_div_undivided = uses_hse ? device::pll_hse_div[0] : 1u;
    static constexpr uint32_t pll_div_divided   = uses_hse ? device::pll_hse_div[1] : 2u;

    static constexpr bool pll_input_divided = [] -> bool {
        if (root_hz % pll_div_undivided != 0u) {
            return true;
        }
        for (uint32_t mul = 2; mul <= 18u; ++mul) {
            if (pll_mul_exists(mul) && (root_hz / pll_div_undivided) * mul == target_hz) {
                return false;
            }
        }
        return true;
    }();
    static constexpr uint32_t pll_in_div = pll_input_divided ? pll_div_divided : pll_div_undivided;
    static constexpr uint32_t pll_in_hz = root_hz / pll_in_div;
    static constexpr uint32_t pll_mul = [] -> uint32_t {
        for (uint32_t mul = 2; mul <= 18u; ++mul) {
            if (pll_mul_exists(mul) && pll_in_hz * mul == target_hz) {
                return mul;
            }
        }
        return 0u;
    }();

    /// SYSCLK before HPRE.
    static constexpr uint32_t sysclk_hz = (src == ClockSource::pll) ? pll_in_hz * pll_mul : root_hz;
    static constexpr uint8_t hpre_code = hpre_for(sysclk_hz, target_hz);
    static constexpr SysclkSource sysclk_source = src == ClockSource::pll ? SysclkSource::pll
                                                  : uses_hse             ? SysclkSource::hse
                                                                         : SysclkSource::hsi;

    /// PB1 is capped and PB2 is not (the file header). The two are
    /// separate names because a driver must ask for ITS bus: a USART on
    /// PB1 and one on PB2 do not divide the same number.
    static constexpr uint8_t ppre1_code = ppre_for(target_hz, pb1_max_hz);
    static constexpr uint8_t ppre2_code = 0x0;   ///< /1
    static constexpr uint32_t pclk1_hz = target_hz / ppre_divider(ppre1_code);
    static constexpr uint32_t pclk2_hz = target_hz;
    /// What a timer on each bus counts - twice the bus rate wherever the
    /// bus is divided.
    static constexpr uint32_t timclk1_hz = timclk_hz_at(pclk1_hz, ppre1_code);
    static constexpr uint32_t timclk2_hz = timclk_hz_at(pclk2_hz, ppre2_code);

    /// The USB blocks want 48 MHz and take the PLL divided by 1, 2 or 3:
    /// this is what they would get, and zero when this tree cannot feed
    /// them at all.
    static constexpr uint8_t usb_divider = [] -> uint8_t {
        if (src != ClockSource::pll) {
            return 0;
        }
        for (uint8_t div = 1; div <= 5u; ++div) {
            if (usbpre_exists(div) && sysclk_hz % div == 0u &&
                sysclk_hz / div == usb_required_hz) {
                return div;
            }
        }
        return 0;
    }();
    static constexpr uint32_t usb_hz = usb_divider != 0u ? usb_required_hz : 0u;

    /// What the ADC would be fed, and whether that is within its rating.
    /// A PCLK2 above eight times adc_max_hz leaves no code that is: the
    /// tree still runs, and the converter's driver is what refuses (the
    /// file header).
    static constexpr uint8_t adc_code = adcpre_for(pclk2_hz, adc_max_hz);
    static constexpr uint32_t adc_hz = pclk2_hz / adcpre_divider(adc_code);
    static constexpr bool adc_in_spec = adc_hz <= adc_max_hz;

    /// Whether a flash erase or program at this rate must halve HCLK
    /// around itself (RM 32.1). Nothing here acts on it.
    static constexpr bool flash_needs_halving = target_hz > flash_safe_sysclk_hz;

    static_assert(src != ClockSource::internal || xtal_hz == 0u,
                  "brio Clock: the HSI has no crystal rate to name");
    static_assert((src != ClockSource::crystal && src != ClockSource::external) || xtal_hz != 0u,
                  "brio Clock: a crystal or an external clock is named with its rate, the third parameter");
    static_assert(!uses_hse || device::has_hse_pins,
                  "brio Clock: this part's package brings out no OSC_IN/OSC_OUT pad, so it has no "
                  "HSE in either form - the HSI and the PLL on it are its whole tree "
                  "(parts/<part>.hpp)");
    static_assert(!uses_hse || (xtal_hz >= device::hse_min_hz && xtal_hz <= device::hse_max_hz),
                  "brio Clock: this part's HSE oscillator takes device::hse_min_hz to hse_max_hz");
    static_assert(src != ClockSource::pll || pll_mul != 0u,
                  "brio Clock: no PLL multiplier (x2..x16, x18) reaches this rate from the root "
                  "through either input divider this part offers - the HSI is 8 MHz");
    static_assert(src != ClockSource::pll ||
                      (pll_in_hz >= device::pll_in_min_hz && pll_in_hz <= device::pll_in_max_hz),
                  "brio Clock: the PLL's input is outside the range this part states "
                  "(device::pll_in_min_hz .. pll_in_max_hz)");
    static_assert(src != ClockSource::pll ||
                      (sysclk_hz >= device::pll_out_min_hz && sysclk_hz <= device::pll_out_max_hz),
                  "brio Clock: the PLL's output is outside the range this part states "
                  "(device::pll_out_min_hz .. pll_out_max_hz)");
    static_assert(hpre_code != 0xFF,
                  "brio Clock: this HCLK is not SYSCLK divided by an HPRE divider "
                  "(1, then 2, 4, 8, 16, 64, 128, 256, 512 - the ladder skips 32)");
    static_assert(target_hz <= device::sysclk_max_hz, "brio Clock: HCLK must not exceed this part's ceiling");

    /// The clock security system's interrupt body under this fixed clock,
    /// for a program that armed the system (Rcc::clock_monitor(true)) over
    /// an HSE rate: its non-maskable interrupt handler calls it. False when
    /// the security system was not the reason (its flag down: the caller's
    /// to handle). Otherwise the flag is cleared (Rcc::css_isr()) and
    /// OnFault::fault() runs: the silicon has moved SYSCLK to the HSI and
    /// stopped the HSE and the PLL (3.3.6), nothing in a program with a
    /// fixed clock can follow the new rate, so the default
    /// (util/clock.hpp's CrystalFaultPanic) stops the program on platform
    /// P; a program that would rather carry on names a type of its own
    /// with a static fault(). True if fault() returns. Touches no
    /// f-register itself, so the binding's shape is decided by fault().
    template <Platform P, class OnFault = CrystalFaultPanic<P>>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(uses_hse, "brio Clock: the failure body watches the HSE, and this rate does not use it");
        if (!Rcc::css_isr()) {
            return false;
        }
        OnFault::fault();
        return true;
    }

    /**
     * Take the clock to `hz`. A setup verb: first in main(), before any
     * driver's init(clock, ...) and before interrupts are enabled (the
     * file header says what a driver initialized earlier does), and run
     * again by a sleep site's wake path - from the power manager's
     * handler, or from the RTC alarm's interrupt body under the timed site
     * (ch32vx03/sleep.hpp's resume_clock()). Returns false if a root never
     * starts, the PLL never locks or a switch never takes, each a bounded
     * poll of clock_timeout_turns, and stops at that step: past the park
     * on the HSI the prescalers of the rate asked are already written, so
     * a false need not leave the reset clock's prescalers either (the HSI
     * with PB1 halved, under a 144 MHz type whose PLL never locked) - the
     * caller decides what to say about it.
     *
     * The order is the tree's: the HSI started and SYSCLK parked on it,
     * the PLL stopped, then the prescalers (written while HCLK is the
     * HSI's 8 MHz, so no bus is ever briefly over its ceiling), then the
     * HSE and the PLL the rate needs with the USB divider, then the
     * switch.
     */
    static bool init() {
        // PARK ON THE HSI FIRST, AND THIS IS NOT A FORMALITY. PLLMUL,
        // PLLSRC and PLLXTPRE are writable only while the PLL is OFF,
        // and the PLL refuses to stop while it is the system clock - so
        // a tree that arrives here with the PLL already running takes
        // every one of those writes in SILENCE and keeps the rate it
        // had. That is not a rare state: a debugger's reset that spares
        // the peripherals leaves it (measured on this bench - the core
        // stayed on the previous image's PLL rate while the divisor of
        // every driver was computed for this one), and so does a second
        // call to init(). The HSI is on out of reset and needs no
        // waiting on a cold boot, which is what makes the park cheap.
        if (!Rcc::hsi_start()) {
            return false;
        }
        if (!Rcc::sysclk_select(SysclkSource::hsi)) {
            return false;
        }
        Rcc::pll_stop();

        // The prescalers next, while HCLK is the HSI's 8 MHz: no bus is
        // ever briefly over its ceiling this way.
        Rcc::prescalers(hpre_code, ppre1_code, ppre2_code);
        Rcc::adc_prescaler(adc_code);

        if constexpr (uses_hse) {
            if (!Rcc::hse_start(hse_bypass)) {
                return false;
            }
        }

        if constexpr (src == ClockSource::pll) {
            if (!Rcc::pll_start(uses_hse, pll_input_divided, pll_mul)) {
                return false;
            }
            if constexpr (usb_divider != 0u) {
                Rcc::usb_prescaler(usb_divider);
            }
        }

        return Rcc::sysclk_select(sysclk_source);
    }

    /// After a deep sleep the hardware comes back on the HSI with the
    /// PLL off: the tree is put back by running init() again, which is
    /// what a sleep site will call on its way out.
    static bool restore() { return init(); }
};

// ---- the dynamic clock -----------------------------------------------------

/// The pack of rates a DynamicClock may run at: static Clock tasks, the
/// FIRST the boot rate. A type list and nothing else - the discrete set
/// on this family is the program's own choice of tuples (below).
template <typename... Rs>
struct Rates {
    static constexpr uint8_t count = sizeof...(Rs);
};

/**
 * The runtime regime: `Rates<R0, R1, ...>` names the rates - each a
 * static `Clock<source, hz, xtal_hz>`, R0 the boot rate - and Users the
 * drivers whose divisors follow the rate, each a ClockUser
 * (util/clock.hpp: serves, prepare, commit), checked by the concept where
 * the list is written and their serves() checked here for every rate of
 * the pack.
 *
 * A switch asks, then tells (docs/design/clock.md): prepare(hz) asks every
 * user whether it may move now and answers ready, busy or cannot, waiting
 * for nothing; commit() runs the rate's init() (below) and then tells
 * every user the rate reached, in list order, each deriving its own bus
 * rate arithmetically from HCLK (pclk1_hz_at()); abandon() drops a
 * prepared switch. set(hz) is the three in one call and answers
 * RateChange: done; busy (a user had work in flight - a byte in a
 * transmitter, a transfer - and nothing moved: ask again later); refused
 * (not a rate of the pack, a user cannot follow it, or the switch is not
 * the caller's: below); failed (a bounded wait of the rate's init() ran
 * out - the HSE or the PLL did not start - and the clock went back to the
 * rate it left, the users untouched).
 *
 *   using Top  = brio::Clock<brio::ClockSource::pll, 144'000'000>;
 *   using Mid  = brio::Clock<brio::ClockSource::pll,  48'000'000>;
 *   using Boot = brio::Clock<brio::ClockSource::internal, 8'000'000>;
 *   using SysClock = brio::DynamicClock<brio::Rates<Top, Mid, Boot>,
 *                                       brio::Ticker, Serial>;
 *   constexpr SysClock clock;
 *   SysClock::init();                  // Top's init: 144 MHz
 *   // or SysClock::init<8'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 *
 * A RATE IS A TUPLE: the SYSCLK root with the PLL ratio the search
 * folded, HPRE, both peripheral prescalers, the ADC's divider and the
 * USB one. Every member is a constant of the `Clock` task, so naming
 * the rate names the tuple and nothing has to be repeated.
 *
 * EVERY SWITCH PARKS ON THE HSI, and that is not a detour but this
 * family's arithmetic: PLLMUL, PLLSRC and PLLXTPRE take a write only
 * with the PLL off, and the PLL will not stop while it is SYSCLK (the
 * file header). The static task's init() already parks for exactly that
 * reason, so a switch here IS that init() - one order serving both
 * directions, whichever way the rate moves.
 *
 * The discrete-rate surface (docs/design/clock.md) is the pack's:
 * rate_count, rate_hz(i), rate_index() - what ch32vx03/delay.hpp
 * dispatches on so that no division runs at wait time. Two rates may
 * share an hz (48 MHz from the HSI's PLL and from a crystal's are
 * different tuples): the crystal is the default, so init(hz), set(hz) and
 * a round asked by hertz take the crystal's rate of such a pair, and
 * set_index<i>() / set_index(i) name either exactly - the HSI's for what
 * it is good at, a fast wake or energy at a low rate; two crystal rates or
 * two HSI rates at one figure are named by index alone (index_of(hz)).
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset value, where
 * the clock starts at init() or init(hz) and no program code switches it
 * (the unkeyed switch is private: the library's own, refused from
 * `running` on); `running`, from run_begins() on - the call the kernel
 * makes as run() begins where the program declares this clock in its
 * platform type - where the keyed set(RateKey, hz), the power manager's
 * clock round (util/power.hpp), is the one switch; `failed`, after the HSE's clock security system moved
 * SYSCLK to the HSI (failure_isr(), below), until follow_failure() has told
 * every user. Main context only: main() or an active object's handler,
 * never an interrupt handler, one caller at a time.
 *
 * WHAT A STOP DOES TO THIS: the part comes out of Stop and Standby on
 * the HSI with the PLL off (RM 3.3.1's note), while the prescalers and
 * every peripheral register survive. restore() re-runs the CURRENT
 * rate's entry and tells nobody - the users were configured for that
 * rate and it is that rate that comes back - and is what a sleep site
 * calls first thing after a wake; a rate already in force (SWS says so,
 * which is every HSI rate) costs one register read.
 */
template <typename RateList, ClockUser... Users>
struct DynamicClock;

template <typename... Rs, ClockUser... Users>
struct DynamicClock<Rates<Rs...>, Users...> {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Rs);
    static_assert(rate_count >= 1, "brio DynamicClock: at least the boot rate");
    static_assert(rate_count <= 16, "brio DynamicClock: sixteen rates is more than any program needs");
    static_assert((Rs::is_static && ...), "brio DynamicClock: every rate is a static Clock task");
    static_assert((users_serve<Users...>(Rs::hz) && ...),
                  "brio DynamicClock: a listed user cannot serve one of the pack's rates (its "
                  "serves() says no)");
#if defined(F_CPU)
    static_assert(false, "brio DynamicClock: F_CPU must not be defined with a runtime clock");
#endif

    /// HCLK now, and the two bus rates beside it - the ones a
    /// peripheral's divisor really divides.
    static uint32_t hz() { return hz_; }
    static uint32_t pclk1_hz() { return rate_pclk1_hz_[idx_]; }
    static uint32_t pclk2_hz() { return rate_pclk2_hz_[idx_]; }
    /// What the USB blocks are fed at the rate in force; 0 on a rate
    /// that cannot feed them.
    static uint32_t usb_hz() { return rate_usb_hz_[idx_]; }
    /// What the ADC is fed, and whether the rate keeps it in range.
    static uint32_t adc_hz() { return rate_adc_hz_[idx_]; }
    static bool adc_in_spec() { return rate_adc_ok_[idx_]; }

    /// The discrete-rate surface: the pack, by position.
    static constexpr uint32_t rate_hz(uint8_t i) { return rate_hz_[i]; }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32: by every entry into a rate
    /// and by the crystal's failure body. A busy-wait in progress
    /// (qingke/delay.hpp) compares it at each poll, because the failure
    /// body runs as the non-maskable interrupt, under any wait, and a
    /// clock round of a higher-priority dispatch runs under a lower one's
    /// where the platform is the preemptive kernel's; when it moved, the
    /// wait starts again at the rate then in force. Any context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs. False from
    /// a switch's first store to its return - the record names the rate
    /// asked while HCLK is still the old rate's, then the HSI's the switch
    /// parks on (commit(), and the entries of restore() and
    /// follow_failure()) - and, while a Stop the sleep site armed
    /// (stop_armed()) stands, whenever SWS does not report the record's
    /// root: every wake leaves SYSCLK on the HSI (3.3.1's note) over the
    /// prescalers as they were, so a rate on the PLL runs slower than its
    /// record there, and one on a crystal below 8 MHz faster. A busy-wait
    /// (qingke/delay.hpp) refuses to begin while it is false. Any context;
    /// two loads, and RCC's CFGR0 while a Stop's mark stands.
    [[gnu::always_inline]] static bool rate_settled() {
        return !switching_ && (!stopped_ || Rcc::sysclk_status() == rate_source_[idx_]);
    }
    /// The sleep site's call as it arms a Stop (ch32vx03/sleep.hpp): from
    /// here to the site's disarm() the rate reads unsettled whenever SYSCLK
    /// is off the record's root. Main context.
    static void stop_armed() { stopped_ = true; }
    static constexpr uint32_t rate_pclk1_hz(uint8_t i) { return rate_pclk1_hz_[i]; }
    static constexpr uint32_t rate_pclk2_hz(uint8_t i) { return rate_pclk2_hz_[i]; }
    static constexpr uint32_t rate_usb_hz(uint8_t i) { return rate_usb_hz_[i]; }
    static constexpr SysclkSource rate_source(uint8_t i) { return rate_source_[i]; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows): a clocked driver forgotten in the list
    /// would keep running at the old rate in silence - a compile error
    /// instead.
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Whether rate i is fed by the HSE - the board's crystal or external clock, bare or through the
    /// PLL - rather than by the HSI.
    static constexpr bool rate_from_crystal(uint8_t i) { return rate_crystal_[i]; }
    /// The position of the rate `hz` names, or rate_count when it names
    /// none (util/clock.hpp's rate_named_by_hz, docs/design/clock.md "A
    /// rate named by its frequency"): the one rate at `hz`; of a crystal's
    /// rate and its HSI twin, the crystal's; none where two crystal
    /// rates or two HSI rates share the figure - those are named by
    /// index.
    static constexpr uint8_t index_of(uint32_t hz) {
        if constexpr (!rate_figures_twin(rate_hz_)) {
            for (uint8_t i = 0; i < rate_count; ++i) {
                if (rate_hz_[i] == hz) {
                    return i;
                }
            }
            return rate_count;
        } else {
            return rate_named_by_hz(rate_hz_, rate_crystal_, hz);
        }
    }
    static constexpr bool can_run_at(uint32_t hz) { return index_of(hz) < rate_count; }
    /// Whether every figure of the pack names a rate by that rule: where
    /// one does not, the power manager takes a clock round by index alone.
    static constexpr bool rates_named_by_hz() { return rate_figures_name_rates(rate_hz_, rate_crystal_); }

    /// The boot rate (the pack's first), telling nobody: nothing is
    /// initialized yet. A setup verb, first in main() exactly as
    /// Clock::init(), whose answer this is.
    ///
    /// A CRYSTAL'S FAILURE ENDS IT ON THE HSI, AND FALSE, whatever the root
    /// did: hz() the rate the core runs at, the tick told, state() failed,
    /// follow_failure() owed. One that lands inside ends it so (one that
    /// lands after its last test, a few instructions before the return,
    /// leaves it true and state() failed, as any later one does), and so
    /// does one that nobody has followed when it is called: no root is then
    /// entered, the crystal's return being a clock round's.
    ///
    /// AFTER ONE THAT WAS FOLLOWED the users hold the HSI's rate. The root
    /// back, the tick is told its rate here and a set() tells the rest; the
    /// root still dead, the answer is false and the clock goes to the pack's
    /// bare HSI rate, the tick told it: the rate the others hold where no
    /// round has run since the failure was followed.
    static bool init() { return boot(0); }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` names no rate of the set (index_of(hz)), or as init()'s false, and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a crystal's failure, followed or not, until an init()
    /// has brought the root back. The
    /// template form refuses a rate the set has not got at compile time.
    /// After this, a rate changes only through the power manager's clock
    /// round (util/power.hpp's RateRequested): this clock has no other
    /// public switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot || fell_) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t i = index_of(hz);
        return i < rate_count && boot(i);
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source "
                                      "(two on the crystal, or two on the HSI), which only an index "
                                      "tells apart; start at the pack's first rate with init()");
        return init(hz);
    }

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

    // ---- the switch: ask, then tell -----------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to the rate `hz` names
    /// (index_of(hz)) now, waiting for nothing: `ready` (the switch is prepared:
    /// commit() makes it), `busy` (a user has work in flight: nothing
    /// prepared, ask again), `cannot` (the pack has no such rate, a user
    /// cannot follow it, or the clock is not in `boot` - see run_begins()
    /// and follow_failure() - so the switch is not this caller's). Main
    /// context.
    static ClockReady prepare(uint32_t hz) { return prepare_index(index_of(hz)); }
    /// The same by position, for a program whose rates share an hz.
    static ClockReady prepare_index(uint8_t i) {
        if (running_ || failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }
    /// The keyed forms, the power manager's (util/clock.hpp's RateKey):
    /// the same question in `boot` or `running`; `cannot` only after a
    /// failure that follow_failure() has not followed yet.
    static ClockReady prepare(RateKey key, uint32_t hz) {
        return prepare_index(key, index_of(hz));
    }
    static ClockReady prepare_index(RateKey, uint8_t i) {
        if (failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }

    /// Make the prepared switch: the clock-tick users' count held, the
    /// rate's init(), then every user told the rate reached, in list order.
    /// `done`; `failed` (a bounded wait of the init() ran out: the clock
    /// went back to the rate it left and told nobody but the tick,
    /// restarted there - or, if even that did not take, it landed on the
    /// pack's HSI rate (land_index()) and told every user that; or the
    /// clock security system's body ran inside the call, the users' telling
    /// included, up to the call's last question: SYSCLK is then the HSI, the
    /// record and the tick at the rate the core runs, state() `failed`, and
    /// the users follow_failure()'s to tell. One that lands behind that
    /// question, a few instructions before the return, leaves `done`, and
    /// state() names it as it names any later one); `refused` when nothing is
    /// prepared (no ready prepare() since the last commit or abandon).
    /// Call it right after the prepare() that answered ready, in the same
    /// handler: the users' readiness is a fact of that moment. Main
    /// context; the init()'s own waits are bounded and nothing else
    /// waits.
    static RateChange commit() {
        static_assert(!switch_can_fail || land_index() < rate_count,
                      "brio DynamicClock: a switch whose rate and whose way back both fail lands on "
                      "the HSI, and the Rates pack must name a rate on it (Clock<ClockSource::"
                      "internal, 8'000'000>, or the HSI divided) so that the record, delay_us() and "
                      "restore() name the rate the silicon runs and every user's serves() is "
                      "checked for it");
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        const uint8_t from = idx_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        const bool ok = enter(i);
        if (failed_) {
            // The failure landed inside the switch, before or after the
            // root it was bringing up: the HSI, the record read from it, and
            // the tick the switch held running again at it.
            end_on_hsi();
            return RateChange::failed;
        }
        if (ok) {
            users_commit<false, Users...>(hz_);
            return fell_while_told() ? RateChange::failed : RateChange::done;
        }
        const bool back = enter(from);
        if (failed_) {
            end_on_hsi();
            return RateChange::failed;
        }
        if (back) {
            users_commit_tick<Users...>(hz_);   // the held count restarted at the rate left
            (void)fell_while_told();
            return RateChange::failed;
        }
        if constexpr (land_index() < rate_count) {
            land();   // else a pack on the HSI alone, whose entries wait for nothing that can fail
        }
        users_commit<false, Users...>(hz_);
        // An HSI rate leaves a ready crystal running: one that fails ahead of
        // the landing's HPRE has left the record at the divider before it.
        (void)fell_while_told();
        return RateChange::failed;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// Switch to a rate known at compile time (checked: a rate the pack
    /// does not name does not compile): prepare, then commit, the answers
    /// of set(hz).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source "
                                      "(two on the crystal, or two on the HSI): set_index<i>()");
        return finish(prepare_index(index_of(hz)));
    }
    /// Switch to a rate chosen at run time: prepare, then commit, in one
    /// call. `done`; `busy` (a user had work in flight, nothing moved);
    /// `refused` (the pack has no such rate, a user cannot follow it, or
    /// the clock is not in `boot`); `failed` (commit()'s). Main context.
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
    /// The same by position, for a program whose rates share an hz.
    template <uint8_t i>
    static RateChange set_index() {
        static_assert(i < rate_count, "brio DynamicClock: no such rate");
        return finish(prepare_index(i));
    }
    static RateChange set_index(uint8_t i) { return finish(prepare_index(i)); }
public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i` of the pack, named exactly
    /// (two rates may share a hertz figure: 48 MHz from the HSI's PLL and
    /// from a crystal's) - the power manager's (util/power.hpp's
    /// RateIndexRequested).
    static RateChange set_index(RateKey key, uint8_t i) { return finish(prepare_index(key, i)); }
    /// The index of rate R in the pack, from its type; a rate the pack has
    /// not got does not compile.
    template <class R>
    static constexpr uint8_t index_of() {
        constexpr uint8_t i = [] {
            uint8_t k = 0;
            uint8_t found = rate_count;
            ((found == rate_count && std::same_as<R, Rs> ? void(found = k) : void(), ++k), ...);
            return found;
        }();
        static_assert(i < rate_count, "brio DynamicClock: this rate is not in the Rates pack");
        return i;
    }

    /// Put the CURRENT rate back after a sleep dropped SYSCLK to the HSI
    /// - telling nobody (the users hold the divisors for exactly this
    /// rate). True at once when SWS already reports the rate's root, and
    /// true with nothing done under a switch in progress (the RTC alarm's
    /// handler may call this inside one, and a switch parks SYSCLK on the
    /// HSI on its way).
    ///
    /// A CRYSTAL'S FAILURE ENDS IT WHERE THE SILICON IS, AND TRUE: the
    /// program goes on at the rate on record until follow_failure().
    ///  - A failure not followed yet (state() failed): no root is entered.
    ///    The record is read against the silicon once more (SWS, HPRE:
    ///    3.4.2) and written again where they differ: a SYSCLK the failure
    ///    had left running, on the PLL over the HSI, is on the HSI after a
    ///    Stop's wake (3.3.1's note).
    ///  - One that lands inside: SW is pointed at the HSI (3.4.2: the
    ///    hardware forced it there at the failure, and the entry may have
    ///    asked for the dead root since), the PLL and the HSE are stopped
    ///    as 3.3.6 leaves them, and the record is read from the silicon.
    /// False is left to a root that did not come back with no failure
    /// raised (a crystal that never reports ready): the security system
    /// watches from HSERDY on (3.3.6).
    static bool restore() {
        if (switching_) {
            return true;
        }
        if (failed_) {
            if (tree_hclk() != hz_) {
                record_fall();
                users_commit_tick<Users...>(hz_);
            }
            drop_stop_mark();
            return true;
        }
        if (Rcc::sysclk_status() == rate_source_[idx_]) {
            drop_stop_mark();
            return true;
        }
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        const bool ok = enter(idx_);
        if (failed_) {
            end_on_hsi();
            drop_stop_mark();
            return true;
        }
        if (ok) {
            drop_stop_mark();
        }
        return ok;
    }
    /// A switch is in progress: commit() from its first store to its
    /// return, or an entry's sequence (restore(), follow_failure()).
    static bool switching() { return switching_; }

    // ---- the failure of the crystal -----------------------------------------

    /// The position of the pack's rate on the bare HSI (8 MHz, HPRE 1) -
    /// where the clock security system leaves SYSCLK - or rate_count when
    /// the pack does not name it.
    static constexpr uint8_t fallback_index() {
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_source_[i] == SysclkSource::hsi && rate_hz_[i] == hsi_hz) {
                return i;
            }
        }
        return rate_count;
    }

    /**
     * The clock security system's interrupt body: the program's
     * non-maskable interrupt handler (index 2 of this family's table)
     * calls it, for a program that armed the system
     * (Rcc::clock_monitor(true)) over an HSE rate. True when the security
     * system was the reason - its flag stood and is cleared - and false
     * otherwise, the caller's to handle.
     *
     * By the time it runs the silicon has already moved a SYSCLK fed by
     * the HSE to the HSI and stopped the HSE and the PLL on it (3.3.6),
     * the prescalers as they were; a SYSCLK on a PLL fed by the HSI keeps
     * running. The body reads which (record_fall()) and records it - the
     * state `failed` and HCLK as the silicon holds it - and reloads
     * the kernel tick (the users marked `clock_tick`, a few stores to the
     * STK) so that kernel time neither races nor crawls until the rest is
     * done. The rate index is the pack's smallest rate at or above the
     * one recorded (record_fall()), so delay_us() stays "at least" until
     * the forced commit, which enters the pack's bare-HSI rate (named,
     * checked). The record moves rate_changes(), so a delay_us() the
     * handler interrupted starts its wait again at the rate fallen to
     * (qingke/delay.hpp). Everything else is follow_failure()'s, in main context: a
     * non-maskable handler can cut a register sequence inside a masked
     * section, so it touches nothing a driver's sequence could own.
     *
     * `Css` is where the security system's flag is read and cleared: Rcc,
     * the silicon's CSSF and CSSC, in every program. A suite that stages a
     * fall by hand - SYSCLK moved to the HSI and the PLL and the crystal
     * stopped, as 3.3.6 does, with no failure to raise the flag - names a
     * type whose css_isr() answers true, and so runs this body whole.
     */
    template <typename Css = Rcc>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(fallback_index() < rate_count,
                      "brio DynamicClock: the clock security system falls to the HSI, and the "
                      "Rates pack must name the bare HSI rate (Clock<ClockSource::internal, "
                      "8'000'000>) for the clock to know where it is after a failure");
        if (!Css::css_isr()) {
            return false;
        }
        failed_ = true;
        record_fall();
        users_commit_tick<Users...>(hz_);
        return true;
    }

    /// The forced commit after a failure, in main context: the pack's
    /// bare-HSI rate entered (its prescalers made the tree's, the park
    /// finding SYSCLK on the HSI already), then every user told the rate
    /// in force with no prepare() (util/clock.hpp's users_fail_over(): a
    /// user's fail_over() where it has one, ending what it had in flight -
    /// a host's transfer owed clock_lost_status - its commit() otherwise),
    /// and the state back to what it was before the fall. `done` when
    /// every user follows the HSI's rate; `failed` when one cannot (a port
    /// whose baud it cannot make, left as it was); `refused`, nothing done,
    /// when there was no failure to follow. A program calls it from the active object its failure
    /// body posted to; a declaring program's power manager calls it
    /// from its next dispatch (util/power.hpp). The HSE stays off: starting it again is a switch.
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        pending_ = no_rate;
        (void)enter(fallback_index());
        const bool all = users_fail_over<false, Users...>(hz_);
        failed_ = false;
        fell_ = true;
        return all ? RateChange::done : RateChange::failed;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;
    static constexpr uint32_t rate_hz_[rate_count] = {Rs::hz...};
    static constexpr bool rate_crystal_[rate_count] = {Rs::uses_hse...};
    /// The crystal or external clock the pack's rates name, 0 when none
    /// does: one board, one HSE, asserted.
    static constexpr uint32_t hse_hz_ = [] {
        uint32_t h = 0u;
        ((h = Rs::uses_hse ? Rs::root_hz : h), ...);
        return h;
    }();
    static_assert(((!Rs::uses_hse || Rs::root_hz == hse_hz_) && ...),
                  "brio DynamicClock: every rate on the HSE names the same HSE rate");
    static constexpr uint32_t rate_pclk1_hz_[rate_count] = {Rs::pclk1_hz...};
    static constexpr uint32_t rate_pclk2_hz_[rate_count] = {Rs::pclk2_hz...};
    static constexpr uint32_t rate_usb_hz_[rate_count] = {Rs::usb_hz...};
    static constexpr uint32_t rate_adc_hz_[rate_count] = {Rs::adc_hz...};
    static constexpr bool rate_adc_ok_[rate_count] = {Rs::adc_in_spec...};
    static constexpr SysclkSource rate_source_[rate_count] = {Rs::sysclk_source...};
    /// Whether a crystal's failure can move this clock at all.
    static constexpr bool crystal_in_pack = (Rs::uses_hse || ...);


    /// Whether a switch of this pack can fail at all: an entry waits for
    /// the HSE or for the PLL's lock where a rate is fed by one. A pack of
    /// rates on the bare HSI over HPRE waits for nothing but an oscillator
    /// that is already running, and needs no landing.
    static constexpr bool switch_can_fail = ((Rs::sysclk_source != SysclkSource::hsi) || ...);
    /// The position of the pack's fastest rate on the HSI over HPRE - the
    /// bare 8 MHz where the pack names it - or rate_count when none is.
    /// ONE RATE THAT CAN FAIL IS ENOUGH TO NEED IT: a round may ask for the
    /// rate in force (util/power.hpp refuses only an index past the pack),
    /// the rate asked and the rate left are then one, and its entry failing
    /// twice leaves the switch here.
    static constexpr uint8_t land_index() {
        uint8_t best = rate_count;
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_source_[i] == SysclkSource::hsi && (best == rate_count || rate_hz_[i] > rate_hz_[best])) {
                best = i;
            }
        }
        return best;
    }
    /// Where a switch lands when neither the rate asked nor the rate left
    /// would take: an HSI rate, which waits for nothing that can fail. A
    /// rate of the pack (commit() checks it), so the record, rate_index()
    /// and restore() name what the silicon runs.
    static void land() { (void)enter(land_index()); }

    /// The position whose rate is the smallest at or above `hz`, or the
    /// fastest when none is: what delay_us() dispatches on after a fall, so
    /// a delay waits as long as asked or longer, never shorter.
    static constexpr uint8_t index_at_or_above(uint32_t hz) {
        uint8_t best = rate_count;
        uint8_t fastest = 0;
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_hz_[i] >= hz && (best == rate_count || rate_hz_[i] < rate_hz_[best])) {
                best = i;
            }
            if (rate_hz_[i] > rate_hz_[fastest]) {
                fastest = i;
            }
        }
        return best < rate_count ? best : fastest;
    }

    /// HCLK as the tree holds it, read from the silicon: SWS, decoded whole - the
    /// HSI, the HSE at the pack's rate, the PLL from either source over
    /// its input divider (the part's on the HSE path, device::pll_hse_div)
    /// times its multiplier (3.4.2), the reserved code read as the HSI -
    /// then HPRE: whether the security system's switch, a switch
    /// interrupted by it, or an enter() that found the HSE recovered left it
    /// there. Reads alone.
    static uint32_t tree_hclk() {
        uint32_t sysclk = hsi_hz;
        const SysclkSource sws = Rcc::sysclk_status();
        if (sws == SysclkSource::hse && hse_hz_ != 0u) {
            sysclk = hse_hz_;
        } else if (sws == SysclkSource::pll) {
            const bool divided = Rcc::pll_input_divided();
            if (!Rcc::pll_from_hse()) {
                sysclk = (hsi_hz / (divided ? 2u : 1u)) * Rcc::pll_multiplier();
            } else if (hse_hz_ != 0u) {
                sysclk = (hse_hz_ / device::pll_hse_div[divided ? 1u : 0u]) * Rcc::pll_multiplier();
            }
        }
        return sysclk / hpre_divider(Rcc::hpre_code());
    }
    /// The fall's record: that HCLK, and index_at_or_above()'s index for it.
    /// Legal in the NMI: reads and three stores of the clock's own.
    static void record_fall() {
        const uint32_t hclk = tree_hclk();
        hz_ = hclk;
        idx_ = index_at_or_above(hclk);
        changes_ = changes_ + 1u;
    }

    /// The last act of init(), of commit() and of restore() when the failure
    /// body ran inside them: the tree made what 3.3.6 leaves, whatever the
    /// entry has done since the failure - SW on the HSI, the PLL and the HSE
    /// stopped - then the record read again from the silicon, and the tick
    /// told. Needed because an entry goes on after the failure: one that lands
    /// ahead of its HSEON is answered by a crystal started again and the root
    /// entered behind it; and 3.3.6 stops the PLL with the HSE only where the
    /// PLL is the system clock, so one that lands while it locks leaves PLLON
    /// set. Main context (or the handler that called restore()), with failed_
    /// set.
    static void end_on_hsi() {
        (void)Rcc::sysclk_select(SysclkSource::hsi);
        Rcc::pll_stop();
        Rcc::hse_stop();
        record_fall();
        users_commit_tick<Users...>(hz_);
    }

    /// commit()'s question behind each telling of its users, true when the
    /// failure body has run by then, the clock ended on the HSI. The rate the
    /// users are told is loaded ahead of the first of them, so a failure that
    /// lands among them has the body tell the tick the HSI's rate and the
    /// clock tell it the root's after. A pack with no crystal has nothing to
    /// lose and pays nothing.
    static bool fell_while_told() {
        if constexpr (crystal_in_pack) {
            if (failed_) {
                end_on_hsi();
                return true;
            }
        }
        return false;
    }

    /// The boot's entry, init()'s and init(hz)'s: no root entered over a
    /// failure nobody has followed, and the failure asked after the entry,
    /// whose record the body may have written before or after the entry's.
    /// Behind a failure that was followed, the tick holds the HSI's rate: it
    /// is told the rate entered, ahead of the question, and a root that did
    /// not come back leaves the pack's bare HSI rate, prescalers included.
    static bool boot(uint8_t i) {
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        const bool ok = !failed_ && enter(i);
        if constexpr (crystal_in_pack && fallback_index() < rate_count) {
            if (fell_ && !failed_) {
                if (ok) {
                    fell_ = false;
                } else {
                    (void)enter(fallback_index());
                }
                users_commit_tick<Users...>(hz_);
            }
        }
        if (failed_) {
            end_on_hsi();
            return false;
        }
        return ok;
    }

    static ClockReady prepare_rate(uint8_t i) {
        pending_ = no_rate;
        if (i >= rate_count || !users_serve<Users...>(rate_hz_[i])) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(rate_hz_[i]);
        if (r == ClockReady::ready) {
            pending_ = i;
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    /**
     * The switch, for one rate of the pack. The mirror is written BEFORE
     * the rate's init() so that a delay_us dispatching on the index agrees
     * from the first instruction after the switch; a failed init() returns
     * false and the mirror then names what was ASKED, which is
     * Clock::init's own contract. The users are told after it, by
     * commit(), each deriving its bus rate from HCLK (pclk1_hz_at()) and
     * never by reading the RCC back.
     */
    template <typename R>
    static bool enter_rate(uint8_t i) {
        const SwitchWindow window;   // commit()'s own, kept, where it is inside one
        hz_ = R::hz;
        idx_ = i;
        changes_ = changes_ + 1u;
        // R::init() parks on the HSI itself, which is the whole of this
        // family's switching discipline (the file header).
        return R::init();
    }

    /// Dispatch by position: a fold over the pack that stops at the i-th
    /// member (no table, no RAM).
    static bool enter(uint8_t i) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (ok = enter_rate<Rs>(k), true) : (++k, false)) || ...);
        return ok;
    }

    /// The rate record, hz() and rate_index(): written by every entry
    /// into a rate and by the crystal's failure body, which runs as the
    /// non-maskable interrupt and so lands between any two instructions of
    /// main context or of a handler. Volatile, so that every read is a load
    /// of the word as it stands; each is one aligned access, so a load sees
    /// one side of a store, and a reader that needs the two of one moment
    /// reads them between two reads of rate_changes(), as
    /// qingke/delay.hpp's wait does.
    static inline volatile uint32_t hz_ = rate_hz_[0];
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved after every write of hz_ and idx_. The failure
    /// body's increment can cut a switch's in main context and be lost in
    /// it, which no reader minds: a wait compares the count with the value
    /// it read itself, and every context that moves the rate under a wait
    /// finishes its increment before the wait polls again.
    static inline volatile uint32_t changes_ = 0;
    /// Plain: written and read inside one prepare-and-commit call of the
    /// one context that switches, never by the failure body.
    static inline uint8_t pending_ = no_rate;
    /// The state, one byte per fact: the failure body runs as the NMI
    /// (3.3.6), which no critical section keeps out, so neither side
    /// read-modify-writes a byte the other writes, and main context stores
    /// over the body's byte only where the body cannot be writing it.
    /// running_ is main context's alone. failed_ is set by the body and
    /// cleared by follow_failure(), with the HSE stopped by the security
    /// system itself (3.3.6), whose detector then has nothing to fail.
    static inline volatile bool running_ = false;
    static inline volatile bool failed_ = false;
    /// A failure was followed and no init() has brought the root back since:
    /// init()'s and init(hz)'s question. A clock round leaves it, at no
    /// cost: a program that makes one is past init(hz), and an init() after
    /// it tells the tick a rate it may hold already. Main context's alone.
    static inline bool fell_ = false;
    /// A switch's window, SwitchWindow's below: read by any handler through
    /// rate_settled() and restore().
    static inline volatile bool switching_ = false;
    /// A Stop armed and not yet disarmed: set by stop_armed(), dropped by a
    /// restore() made with no Stop armed (drop_stop_mark()) - plain stores
    /// on both sides.
    static inline volatile bool stopped_ = false;
    /// The rate is back; the Stop's mark goes with the Stop alone. While
    /// SLEEPDEEP still stands - the RTC alarm's handler restoring the clock
    /// before it disarms the site - the kernel may idle into that Stop
    /// again, and its wake leaves SYSCLK off the record once more. The
    /// site's disarm() drops SLEEPDEEP before it restores, so its restore()
    /// ends the mark.
    static void drop_stop_mark() {
        if ((pfic_sctlr() & sctlr_sleepdeep) == 0u) {
            stopped_ = false;
        }
    }
    /// The window in which the record does not name the rate the silicon
    /// runs: switching_ from its first store to whichever return the scope
    /// takes, an outer window's value put back. So the record never reads
    /// as settled between a failed entry and the way back, or before the
    /// landing.
    struct SwitchWindow {
        const bool outer = switching_;
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = outer; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

} // namespace brio

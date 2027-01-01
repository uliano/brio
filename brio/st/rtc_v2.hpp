/*
 * rtc_v2.hpp
 *
 * ST's real-time clock: a calendar with its sub-seconds, two alarms, a
 * wake-up timer, a trim of the clock and a timestamp, in a power domain
 * that a system reset does not reach and that VBAT keeps alive. One driver
 * for the line of versions that goes
 *
 *   version 2          the STM32F4's (brio/st/regs/rtc_v2.hpp): the flags
 *                      among the control bits, the tamper inputs and the
 *                      backup registers inside the block;
 *   version 3          the STM32G0's and the STM32G4's
 *                      (brio/st/regs/rtc_v3.hpp): a status, a masked status
 *                      and a clear register, the tampers and the backup
 *                      registers in a block of their own
 *                      (brio/st/tamp_g0.hpp);
 *   version 3 of the   (brio/st/regs/rtc_v3_h5.hpp) the same, with a binary
 *   STM32H5            mode of 32 bits and flags the hardware can clear.
 *
 * The three are one design: the calendar, the alarms, the wake-up timer and
 * the calibration take the same words in the same order, at other offsets.
 * RtcV2<Table> is a template over the chip's TABLE (RtcV2Chip below), which
 * names the description its chip follows; what a version has and another
 * has not is asked of the description, and a verb that a version cannot
 * serve does not exist there. A program includes its family's header
 * (brio/stm32h5/rtc.hpp and its peers), which binds the table and calls the
 * type Rtc, beside the family's RtcDomain: the domain's gate, RTCCLK's
 * source and the oscillator are the family's, not the block's.
 *
 * The smallest use, the domain opened on the crystal and the calendar set
 * and read:
 *
 *     RtcDomain::open(RtcClockSource::lse);      // the family's
 *     Rtc::init(rtc_prescalers_for(32'768), {.hour = 12, .day = 1, .month = 6, .year = 27, .weekday = 2});
 *     RtcReading now;
 *     if (Rtc::read(now)) { ... now.time.minute ... now.subsecond ... }
 *
 * Which context may call what. A verb that configures is a
 * read-modify-write of a shared register, and enter_init(), exit_init(),
 * init(), wait_sync(), set_alarm(), set_wakeup() and calibrate() also wait
 * for a flag of the block, up to a bound (sync_spins), and answer false when
 * it never came: a stopped RTCCLK is a false, never a hang. They are for
 * setup or an active object's handler. An interrupt handler may call the
 * handler bodies, flag(), clear_flags(), read(), subsecond() and
 * timestamp(): a few accesses each, no wait. Nothing keeps a buffer, and
 * interrupts are masked in one place alone, over read()'s three loads of the
 * copies.
 *
 * Six facts of the block shape what follows; the sections are RM0444's
 * (STM32G0), the same text in RM0383 chapter 17, RM0440 chapter 37 and
 * RM0481 chapter 51.
 *
 * 1. Two locks. The power control's DBP bit gates the whole domain and is
 *    the family's; the keys 0xCA and 0x53 in WPR open the block's own
 *    (30.3.8), and any other value shuts it. Every verb opens the second
 *    around its own stores and shuts it again. On the STM32H5 the keys
 *    guard the initialization and the calibration alone (RM0481 51.3.11),
 *    and the other verbs do not touch them there.
 *
 * 2. Two clocks. A store crosses into the RTCCLK domain in about two of its
 *    cycles, 61 us on a 32768 Hz crystal. What must not be written before
 *    the crossing is over has a flag that says so - INITF, WUTWF, the
 *    alarms' ALRxWF, RECALPF, SHPF - and the verbs wait for theirs.
 *
 * 3. The calendar is read through a copy, or live. With BYPSHAD clear SSR,
 *    TR and DR are copies taken together, RSF says that one was taken, and
 *    the read of SSR or TR holds the higher ones until DR is read (30.3.9):
 *    a reading always ends in DR. With BYPSHAD set the counters are read as
 *    they run, so a reading is made twice and compared. read() does what the
 *    mode in force asks. The copy stands still in Stop and Standby: after
 *    one of them wait_sync() comes before a read, or BYPSHAD stays set. On
 *    the chips whose errata sheet doubts the copies (the table's
 *    rtc_shadow_sound), init() sets BYPSHAD, nothing clears it, and read()
 *    answers false until init() has.
 *
 * 4. Initialization is a stopped calendar, and entering it twice within two
 *    RTCCLK cycles corrupts it: the errata sheets of the STM32F4
 *    (ES0287 2.8.4, ES0298 2.10.4) and of the STM32G0 (ES0548 2.9.1) give
 *    one workaround, to clear BYPSHAD and wait for RSF after leaving.
 *    exit_init() does it always, for one or two RTCCLK cycles.
 *
 * 5. An armed thing is not written. An alarm, the wake-up timer and the
 *    timestamp's edge are switched off, waited for, written, read back and
 *    switched on again; a verb that finds its store did not land - the
 *    domain's gate shut - answers false.
 *
 * 6. The flags live in the block and the interrupt leaves through the EXTI.
 *    Where the EXTI line has a pending bit of its own (the STM32F4 and the
 *    STM32G4) the handler body clears that one first and then looks at the
 *    flags until none stands; where the line is direct there is nothing to
 *    clear but the flag.
 *
 * What the block has and the driver does not offer is docs/st/rtc_v2.md's
 * list.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/chip.hpp"
#include "st/regs/rtc_v2.hpp"
#include "st/regs/rtc_v3.hpp"
#include "st/regs/rtc_v3_h5.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The clocks inside the block
// =============================================================================

/// What the sub-second counter is. `bcd` is every version's: SSR is the
/// synchronous prescaler going down from PREDIV_S once a second. The other
/// two are the STM32H5's (RM0481 51.3.6): a free counter of 32 bits, with
/// no calendar (`binary`) or with a calendar that steps on its low bits
/// (`mixed`).
enum class RtcMode : uint8_t { bcd = 0, binary = 1, mixed = 2 };

/// The two prescalers as their register fields, each one less than the
/// ratio it makes.
struct RtcPrescalers {
    uint8_t async = 127;    ///< PREDIV_A, 7 bits: ck_apre = RTCCLK / (async + 1)
    uint16_t sync = 255;    ///< PREDIV_S, 15 bits: ck_spre = ck_apre / (sync + 1)
};

constexpr bool rtc_prescalers_valid(const RtcPrescalers& p) { return p.async <= 0x7Fu && p.sync <= 0x7FFFu; }

/// What init() makes of the clocks: the mode, the prescalers and, for the
/// mixed mode, BCDU - a calendar second every 2^(8 + bcdu) ck_apre.
struct RtcSetup {
    RtcMode mode = RtcMode::bcd;
    RtcPrescalers prescalers{};
    uint8_t bcdu = 0;       ///< 0..7
};

constexpr bool rtc_setup_valid(const RtcSetup& s) {
    return static_cast<uint8_t>(s.mode) <= 2u && rtc_prescalers_valid(s.prescalers) && s.bcdu <= 7u;
}

/// ck_apre in hertz: what the sub-second counter counts. RTCCLK's rate is
/// the caller's to state, here and below: a crystal is 32768 Hz, an LSI is
/// near its nominal, and the block cannot tell which one it has.
constexpr uint32_t rtc_ck_apre_hz(const RtcPrescalers& p, uint32_t rtcclk_hz) {
    return rtcclk_hz / (static_cast<uint32_t>(p.async) + 1u);
}

/// How many ck_apre make a calendar second.
constexpr uint32_t rtc_ticks_per_second(const RtcSetup& s) {
    return s.mode == RtcMode::bcd ? static_cast<uint32_t>(s.prescalers.sync) + 1u : (1u << (8u + s.bcdu));
}
/// How many RTCCLK make a calendar second in the BCD mode.
constexpr uint32_t rtc_cycles_per_second(const RtcPrescalers& p) {
    return (static_cast<uint32_t>(p.async) + 1u) * (static_cast<uint32_t>(p.sync) + 1u);
}

/// ck_spre in hertz: the calendar's step, and the wake-up timer's slowest
/// clock.
constexpr uint32_t rtc_ck_spre_hz(const RtcSetup& s, uint32_t rtcclk_hz) {
    return rtc_ck_apre_hz(s.prescalers, rtcclk_hz) / rtc_ticks_per_second(s);
}
constexpr uint32_t rtc_ck_spre_hz(const RtcPrescalers& p, uint32_t rtcclk_hz) {
    return rtcclk_hz / rtc_cycles_per_second(p);
}

/// Whether a setup makes the calendar's second exactly one second.
constexpr bool rtc_setup_exact(const RtcSetup& s, uint32_t rtcclk_hz) {
    const uint32_t div = (static_cast<uint32_t>(s.prescalers.async) + 1u) * rtc_ticks_per_second(s);
    return rtc_setup_valid(s) && rtcclk_hz % div == 0u && rtcclk_hz / div == 1u;
}

/// The exact pair for a second of one second, with the asynchronous factor
/// as high as it goes, which 30.3.4 recommends for the current it saves:
/// 127 and 255 at 32768 Hz. `async` comes back as 0xFF, which the field
/// cannot hold, when no exact pair exists.
constexpr RtcPrescalers rtc_prescalers_for(uint32_t rtcclk_hz) {
    for (uint32_t a = 128; a >= 1u; --a) {
        if (rtcclk_hz % a != 0u) {
            continue;
        }
        const uint32_t s = rtcclk_hz / a;
        if (s >= 1u && s <= 32768u) {
            return RtcPrescalers{static_cast<uint8_t>(a - 1u), static_cast<uint16_t>(s - 1u)};
        }
    }
    return RtcPrescalers{0xFFu, 0u};
}

/// The exact pair with the asynchronous factor as low as it goes, so that
/// the sub-seconds resolve as finely as they can (PREDIV_S is their
/// resolution, 30.3.8): 0 and 32767 at 32768 Hz. Costs the current that the
/// other choice saves; for a program that times a sleep with the calendar.
constexpr RtcPrescalers rtc_prescalers_for_resolution(uint32_t rtcclk_hz) {
    for (uint32_t a = 1; a <= 128u; ++a) {
        if (rtcclk_hz % a != 0u) {
            continue;
        }
        const uint32_t s = rtcclk_hz / a;
        if (s >= 1u && s <= 32768u) {
            return RtcPrescalers{static_cast<uint8_t>(a - 1u), static_cast<uint16_t>(s - 1u)};
        }
    }
    return RtcPrescalers{0xFFu, 0u};
}

/// A setup of the binary or the mixed mode whose calendar second is one
/// second, with the asynchronous factor high (`resolution` false) or low.
/// `async` 0xFF when there is none.
constexpr RtcSetup rtc_binary_setup_for(uint32_t rtcclk_hz, RtcMode mode = RtcMode::mixed, bool resolution = false) {
    for (uint32_t i = 0; i < 128u; ++i) {
        const uint32_t a = resolution ? i + 1u : 128u - i;
        if (rtcclk_hz % a != 0u) {
            continue;
        }
        const uint32_t ck = rtcclk_hz / a;
        for (uint8_t b = 0; b <= 7u; ++b) {
            if (ck == (1u << (8u + b))) {
                return RtcSetup{mode, RtcPrescalers{static_cast<uint8_t>(a - 1u), 0x00FFu}, b};
            }
        }
    }
    return RtcSetup{mode, RtcPrescalers{0xFFu, 0u}, 0};
}

/// Whether the copies of the calendar may be read at this bus clock: seven
/// times RTCCLK at least (30.3.9). Under it a program sets BYPSHAD.
constexpr bool rtc_shadow_read_allowed(uint32_t pclk_hz, uint32_t rtcclk_hz) {
    return rtcclk_hz != 0u && static_cast<uint64_t>(pclk_hz) >= 7ull * rtcclk_hz;
}

/// Milliseconds into the second, from a reading of the sub-seconds and the
/// PREDIV_S in force. 0 when the counter stands above PREDIV_S, which only a
/// shift does (30.6.3): the second has not begun.
constexpr uint16_t rtc_subsecond_ms(uint32_t ss, uint16_t prediv_s) {
    if (ss > prediv_s) {
        return 0;
    }
    return static_cast<uint16_t>(((prediv_s - ss) * 1000u) / (static_cast<uint32_t>(prediv_s) + 1u));
}

// =============================================================================
// The calendar
// =============================================================================

/// A date and a time in plain numbers, in the 24-hour format.
struct RtcDateTime {
    uint8_t hour = 0;      ///< 0..23
    uint8_t minute = 0;    ///< 0..59
    uint8_t second = 0;    ///< 0..59
    uint8_t day = 1;       ///< 1..31
    uint8_t month = 1;     ///< 1..12
    uint8_t year = 0;      ///< 0..99; the century is the program's
    uint8_t weekday = 1;   ///< 1 = Monday .. 7 = Sunday; the block counts it, and never computes it
};

constexpr uint8_t rtc_to_bcd(uint8_t v) { return static_cast<uint8_t>(((v / 10u) << 4) | (v % 10u)); }
constexpr uint8_t rtc_from_bcd(uint8_t v) { return static_cast<uint8_t>(((v >> 4) & 0x0Fu) * 10u + (v & 0x0Fu)); }

/// The days of a month, 0 for a month that is none. The block takes every
/// fourth year for a leap year, which holds from 1901 to 2099.
constexpr uint8_t rtc_days_in_month(uint8_t month, uint8_t year) {
    switch (month) {
        case 1: case 3: case 5: case 7: case 8: case 10: case 12: return 31;
        case 4: case 6: case 9: case 11: return 30;
        case 2: return (year % 4u == 0u) ? 29 : 28;
        default: return 0;
    }
}

/// Whether a date exists. The hardware takes any BCD (30.3.8's note), so
/// the check is made here.
constexpr bool rtc_datetime_valid(const RtcDateTime& d) {
    if (d.hour > 23u || d.minute > 59u || d.second > 59u) {
        return false;
    }
    if (d.month < 1u || d.month > 12u || d.year > 99u) {
        return false;
    }
    if (d.weekday < 1u || d.weekday > 7u) {
        return false;
    }
    return d.day >= 1u && d.day <= rtc_days_in_month(d.month, d.year);
}

/// TR and DR from a date and back. A two-digit field and its tens sit side
/// by side in every version, so a BCD byte is placed at the units.
constexpr uint32_t rtc_time_register(const RtcDateTime& d) {
    using Tr = RtcV2Regs::Tr;
    return (static_cast<uint32_t>(rtc_to_bcd(d.hour)) << Tr::hu.pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.minute)) << Tr::mnu.pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.second)) << Tr::su.pos);
}
constexpr uint32_t rtc_date_register(const RtcDateTime& d) {
    using Dr = RtcV2Regs::Dr;
    return (static_cast<uint32_t>(rtc_to_bcd(d.year)) << Dr::yu.pos) | Dr::wdu.of(d.weekday) |
           (static_cast<uint32_t>(rtc_to_bcd(d.month)) << Dr::mu.pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.day)) << Dr::du.pos);
}
constexpr RtcDateTime rtc_decode(uint32_t tr, uint32_t dr) {
    using Tr = RtcV2Regs::Tr;
    using Dr = RtcV2Regs::Dr;
    RtcDateTime d{};
    d.hour = static_cast<uint8_t>(Tr::ht.in(tr) * 10u + Tr::hu.in(tr));
    d.minute = static_cast<uint8_t>(Tr::mnt.in(tr) * 10u + Tr::mnu.in(tr));
    d.second = static_cast<uint8_t>(Tr::st.in(tr) * 10u + Tr::su.in(tr));
    d.year = static_cast<uint8_t>(Dr::yt.in(dr) * 10u + Dr::yu.in(dr));
    d.weekday = static_cast<uint8_t>(Dr::wdu.in(dr));
    d.month = static_cast<uint8_t>(Dr::mt.in(dr) * 10u + Dr::mu.in(dr));
    d.day = static_cast<uint8_t>(Dr::dt.in(dr) * 10u + Dr::du.in(dr));
    return d;
}

/// One look at the calendar.
struct RtcReading {
    RtcDateTime time{};
    uint32_t subsecond = 0;   ///< SSR as it stood: down from PREDIV_S, or the 32-bit counter
};

// =============================================================================
// The alarms and the wake-up timer
// =============================================================================

enum class RtcAlarmId : uint8_t { a = 0, b = 1 };

/**
 * One alarm: the fields that are not masked must match the calendar. As
 * made here every field is masked, which is an alarm every second, and a
 * program unmasks what it wants compared.
 *
 * `subsecond_mask` is MASKSS (30.6.15): 0 compares no sub-second and the
 * alarm comes with the step of the seconds; k compares the low k bits of
 * `subsecond` with SSR. Versions 2 and 3 have 15 of them, the STM32H5 32.
 */
struct RtcAlarm {
    uint8_t hour = 0;
    uint8_t minute = 0;
    uint8_t second = 0;
    uint8_t day = 1;                 ///< a date 1..31, or a weekday 1..7
    bool weekday_select = false;     ///< `day` is a weekday
    bool mask_date = true;
    bool mask_hours = true;
    bool mask_minutes = true;
    bool mask_seconds = true;
    uint8_t subsecond_mask = 0;      ///< MASKSS: how many low bits of `subsecond` count
    uint32_t subsecond = 0;
    /// STM32H5, binary mode: the counter starts again from 0xFFFFFFFF at
    /// the match (SSCLR).
    bool reload_counter = false;
    /// STM32H5: the hardware clears the flag after one ck_apre (ALRxFCLR),
    /// for an alarm that triggers a peripheral and interrupts nobody.
    bool auto_clear = false;
};

/// Whether the fields that count hold a time, a date and a mask that exist
/// in some version. What a version refuses besides is RtcV2's
/// alarm_valid().
constexpr bool rtc_alarm_valid(const RtcAlarm& a) {
    if (a.subsecond_mask > 63u) {
        return false;
    }
    if (!a.mask_hours && a.hour > 23u) {
        return false;
    }
    if (!a.mask_minutes && a.minute > 59u) {
        return false;
    }
    if (!a.mask_seconds && a.second > 59u) {
        return false;
    }
    if (!a.mask_date) {
        return a.day >= 1u && a.day <= (a.weekday_select ? 7u : 31u);
    }
    return true;
}
/// The same for the mode the counter runs in: 15 bits of sub-seconds
/// beside a BCD calendar, no calendar field in the binary mode, and the
/// counter's reload there alone (RM0481 51.6.17).
constexpr bool rtc_alarm_valid(const RtcAlarm& a, RtcMode m) {
    if (!rtc_alarm_valid(a)) {
        return false;
    }
    if (m == RtcMode::bcd) {
        return a.subsecond <= 0x7FFFu && !a.reload_counter;
    }
    if (m == RtcMode::mixed) {
        return !a.reload_counter;
    }
    return a.mask_date && a.mask_hours && a.mask_minutes && a.mask_seconds;
}

/// ALRMxR, one layout in every version.
constexpr uint32_t rtc_alarm_register(const RtcAlarm& a) {
    using R = RtcV2Regs::Alrmar;
    uint32_t v = (static_cast<uint32_t>(rtc_to_bcd(a.hour)) << R::hu.pos) |
                 (static_cast<uint32_t>(rtc_to_bcd(a.minute)) << R::mnu.pos) |
                 (static_cast<uint32_t>(rtc_to_bcd(a.second)) << R::su.pos);
    v |= a.weekday_select ? (R::wdsel | R::du.of(a.day)) : (static_cast<uint32_t>(rtc_to_bcd(a.day)) << R::du.pos);
    v |= a.mask_date ? uint32_t{R::msk4} : 0u;
    v |= a.mask_hours ? uint32_t{R::msk3} : 0u;
    v |= a.mask_minutes ? uint32_t{R::msk2} : 0u;
    v |= a.mask_seconds ? uint32_t{R::msk1} : 0u;
    return v;
}
/// ALRMxSSR. Versions 2 and 3 have the low 28 bits of the STM32H5's layout.
constexpr uint32_t rtc_alarm_subsecond_register(const RtcAlarm& a) {
    using R = RtcV3H5Regs::Alrmassr;
    return (a.reload_counter ? uint32_t{R::ssclr} : 0u) | R::maskss.of(a.subsecond_mask) | R::ss.of(a.subsecond);
}

/// The wake-up timer's clock: RTCCLK divided, or the calendar's own step,
/// alone or with 2^16 added to the reload.
enum class RtcWakeupClock : uint8_t {
    div16 = 0,
    div8 = 1,
    div4 = 2,
    div2 = 3,
    ck_spre = 4,
    ck_spre_high = 6,
};

/// The divider of RTCCLK a code means, 0 for the calendar's step.
constexpr uint8_t rtc_wakeup_divider(RtcWakeupClock c) {
    switch (c) {
        case RtcWakeupClock::div16: return 16;
        case RtcWakeupClock::div8: return 8;
        case RtcWakeupClock::div4: return 4;
        case RtcWakeupClock::div2: return 2;
        default: return 0;
    }
}

/// Whether the timer can be set so: 16 bits of reload, not 0 on RTCCLK / 2
/// ("forbidden", 30.6.6), and an automatic clear inside the reload
/// (RM0481 51.6.6).
constexpr bool rtc_wakeup_valid(RtcWakeupClock c, uint32_t reload, uint32_t auto_clear = 0) {
    if (reload > 0xFFFFu || auto_clear > reload) {
        return false;
    }
    if (c == RtcWakeupClock::div2 && reload == 0u) {
        return false;
    }
    switch (c) {
        case RtcWakeupClock::div16:
        case RtcWakeupClock::div8:
        case RtcWakeupClock::div4:
        case RtcWakeupClock::div2:
        case RtcWakeupClock::ck_spre:
        case RtcWakeupClock::ck_spre_high:
            return true;
    }
    return false;
}

/// The timer's clock in hertz.
constexpr uint32_t rtc_wakeup_clock_hz(RtcWakeupClock c, uint32_t rtcclk_hz, const RtcSetup& s) {
    const uint8_t div = rtc_wakeup_divider(c);
    return div != 0u ? rtcclk_hz / div : rtc_ck_spre_hz(s, rtcclk_hz);
}
constexpr uint32_t rtc_wakeup_clock_hz(RtcWakeupClock c, uint32_t rtcclk_hz, const RtcPrescalers& p) {
    return rtc_wakeup_clock_hz(c, rtcclk_hz, RtcSetup{RtcMode::bcd, p, 0});
}

/// The timer's period in ticks of its clock.
constexpr uint32_t rtc_wakeup_period(RtcWakeupClock c, uint32_t reload) {
    return reload + 1u + (c == RtcWakeupClock::ck_spre_high ? 0x10000u : 0u);
}

// =============================================================================
// The calibrations
// =============================================================================

/// How long the smooth calibration spreads its pulses over, at 32768 Hz. A
/// shorter window is a coarser step: 0.95 ppm, 1.9 ppm, 3.8 ppm.
enum class RtcCalibrationWindow : uint8_t { seconds32 = 0, seconds16 = 1, seconds8 = 2 };

/// The smooth calibration (30.3.13): `minus` RTCCLK pulses left out of
/// 2^20, and `plus` for one put in every 2^11.
struct RtcCalibration {
    bool plus = false;
    uint16_t minus = 0;       ///< 0..511
    RtcCalibrationWindow window = RtcCalibrationWindow::seconds32;
    bool low_power = false;   ///< STM32H5: the window counts ck_apre (LPCAL)
};

/// CALM's low bits are stuck at 0 in the short windows (30.6.9): a value
/// the hardware would round is refused.
constexpr bool rtc_calibration_valid(const RtcCalibration& c) {
    if (c.minus > 0x1FFu || static_cast<uint8_t>(c.window) > 2u) {
        return false;
    }
    if (c.window == RtcCalibrationWindow::seconds8 && (c.minus & 0x3u) != 0u) {
        return false;
    }
    return c.window != RtcCalibrationWindow::seconds16 || (c.minus & 0x1u) == 0u;
}

/// What a calibration does to the calendar's rate, in parts per billion,
/// positive for faster: with N = 512 plus - minus pulses, the rate is
/// 2^20 / (2^20 - N) times RTCCLK's (30.3.13's formula).
constexpr int32_t rtc_calibration_ppb(const RtcCalibration& c) {
    const int64_t pulses = (c.plus ? 512 : 0) - static_cast<int64_t>(c.minus);
    return static_cast<int32_t>((pulses * 1'000'000'000LL) / ((1LL << 20) - pulses));
}

/// Version 2's other calibration, the coarse one (RM0383 17.3.11): it works
/// on ck_apre and excludes the smooth one.
struct RtcCoarseCalibration {
    bool negative = false;
    uint8_t steps = 0;        ///< 0..31, about 4 ppm each when positive, 2 when negative
};
constexpr bool rtc_coarse_calibration_valid(const RtcCoarseCalibration& c) { return c.steps <= 31u; }
/// In parts per billion, for PREDIV_A = 127: two ck_apre cycles of 64
/// minutes' 2^20 more or one less a step.
constexpr int32_t rtc_coarse_calibration_ppb(const RtcCoarseCalibration& c) {
    const int32_t steps = static_cast<int32_t>(c.steps);
    return c.negative ? -(steps * 2035) : (steps * 4069);
}

// =============================================================================
// The outputs, and version 2's tamper inputs
// =============================================================================

/// Which flag the alarm output follows (OSEL).
enum class RtcOutput : uint8_t { off = 0, alarm_a = 1, alarm_b = 2, wakeup = 3 };
using RtcAlarmOutput = RtcOutput;

/// Which division of RTCCLK the calibration output carries (COSEL), at
/// their nominal rates.
enum class RtcCalibOutput : uint8_t { hz512 = 0, hz1 = 1 };

constexpr uint32_t rtc_calibration_output_hz(bool one_hz, const RtcPrescalers& p, uint32_t rtcclk_hz) {
    return one_hz ? rtcclk_hz / (256u * (static_cast<uint32_t>(p.async) + 1u)) : rtcclk_hz / 64u;
}

/**
 * The tamper inputs' filter (31.6.3). `edge` is a detector of its own: no
 * filter, no clock, no pull-up. The others sample the pad at a rate, after
 * a precharge by the internal pull-up, and fire on so many samples in a row
 * at the active level. One filter serves every input.
 */
enum class TamperFilter : uint8_t { edge = 0, samples2 = 1, samples4 = 2, samples8 = 3 };

/// How often a filtered input is sampled: RTCCLK over a power of two.
enum class TamperSampling : uint8_t {
    div32768 = 0,
    div16384 = 1,
    div8192 = 2,
    div4096 = 3,
    div2048 = 4,
    div1024 = 5,
    div512 = 6,
    div256 = 7,
};
constexpr uint32_t tamper_sampling_divider(TamperSampling s) { return 32768u >> static_cast<uint32_t>(s); }
constexpr uint32_t tamper_sampling_hz(TamperSampling s, uint32_t rtcclk_hz) {
    return rtcclk_hz / tamper_sampling_divider(s);
}

/// How long the pull-up holds the pad before each sample, in RTCCLK cycles.
enum class TamperPrecharge : uint8_t { cycles1 = 0, cycles2 = 1, cycles4 = 2, cycles8 = 3 };

/// TAMPxTRG, whose two values mean opposite senses with the filter and
/// without it (31.6.2): a program that adds a filter and keeps its trigger
/// has inverted its polarity.
enum class TamperTrigger : uint8_t {
    low_level_or_rising_edge = 0,
    high_level_or_falling_edge = 1,
};

/// The detection every input shares.
struct TamperConfig {
    TamperFilter filter = TamperFilter::edge;
    TamperSampling sampling = TamperSampling::div32768;
    TamperPrecharge precharge = TamperPrecharge::cycles1;
    bool pullup = true;          ///< the precharge itself
};

/// One tamper input, numbered from 1 as the manuals do. The last three are
/// the TAMP block's (brio/st/tamp_g0.hpp): version 2 erases always, has one
/// interrupt enable for every input, and refuses an input that asks for
/// them.
struct TamperInput {
    uint8_t index = 1;
    TamperTrigger trigger = TamperTrigger::low_level_or_rising_edge;
    bool erase_backups = true;   ///< false: the backup registers survive the event
    bool masked = false;         ///< a trigger for the low-power timers: no flag, no erase
    bool interrupt = false;
};

// =============================================================================
// The table's part
// =============================================================================

/**
 * What RtcV2 asks of a chip's table beside StChip: which version it has and
 * where, its interrupt lines and what opens them, and the errata and pads
 * that the driver must know.
 */
template <typename C>
concept RtcV2Chip = StChip<C> && requires(uint8_t line, bool on) {
    /// The description the chip's block follows, and the block.
    typename C::RtcRegs;
    { C::rtc_regs() } -> std::same_as<typename C::RtcRegs::template Block<typename C::Word>&>;
    /// The vectors and the EXTI lines of the alarms, of the wake-up timer
    /// and of the timestamp: three, or one three times.
    { C::rtc_alarm_irq } -> std::convertible_to<typename C::Irq>;
    { C::rtc_wakeup_irq } -> std::convertible_to<typename C::Irq>;
    { C::rtc_stamp_irq } -> std::convertible_to<typename C::Irq>;
    { C::rtc_alarm_line } -> std::convertible_to<uint8_t>;
    { C::rtc_wakeup_line } -> std::convertible_to<uint8_t>;
    { C::rtc_stamp_line } -> std::convertible_to<uint8_t>;
    /// Whether the EXTI latches a line, and its verbs: open a line for an
    /// interrupt, say whether it is open, clear what it latched.
    { C::rtc_line_latched } -> std::convertible_to<bool>;
    C::rtc_line_open(line);
    { C::rtc_line_is_open(line) } -> std::same_as<bool>;
    C::rtc_line_clear(line);
    /// Two errata: whether the copies of the calendar can be trusted - not
    /// on the STM32F4, whose lock may miss (ES0287 2.8.2), nor on the
    /// STM32H523, where they may be wrong for a cycle (ES0621 2.12.2) - and
    /// whether a timestamp input switched off on its falling edge may raise
    /// a flag (ES0621 2.12.3).
    { C::rtc_shadow_sound } -> std::convertible_to<bool>;
    { C::rtc_stamp_off_raises } -> std::convertible_to<bool>;
    /// Whether the calendar stands while a debugger holds the core.
    C::rtc_debug_freeze(on);
    { C::rtc_debug_freeze() } -> std::same_as<bool>;
} && (!requires { typename C::RtcRegs::Tafcr; } || requires {
    /// Version 2: how many tamper inputs, whether the second pad of the
    /// first and of the timestamp exists, how many backup registers.
    { C::rtc_tamper_inputs } -> std::convertible_to<uint8_t>;
    { C::rtc_has_second_pad } -> std::convertible_to<bool>;
    { C::rtc_backup_count } -> std::convertible_to<uint8_t>;
}) && (!requires { typename C::RtcRegs::Or; } || requires {
    /// The STM32H5: whether RTC_OUT2 reaches PB2 (the option register's one
    /// field), and whether its other pad is on the package.
    { C::rtc_out2_on_pb2 } -> std::convertible_to<bool>;
    { C::rtc_out2_first_pad } -> std::convertible_to<bool>;
});

/// The flags, one bit each, where the version keeps them: RtcV2::Flag.
template <typename C, typename Regs = typename C::RtcRegs>
struct RtcV2Flags {
    using Sr = typename Regs::Sr;
    static constexpr uint32_t alarm_a = Sr::alraf;
    static constexpr uint32_t alarm_b = Sr::alrbf;
    static constexpr uint32_t wakeup = Sr::wutf;
    static constexpr uint32_t timestamp = Sr::tsf;
    static constexpr uint32_t timestamp_overflow = Sr::tsovf;
    static constexpr uint32_t internal_timestamp = Sr::itsf;
    /// The STM32H5's: the 32-bit counter went from 0 to the top.
    static constexpr uint32_t ssr_underflow = Sr::reg.defined() & (1u << 6);
    static constexpr uint32_t all = Sr::reg.defined();
};
template <typename C>
struct RtcV2Flags<C, RtcV2Regs> {
    using Isr = RtcV2Regs::Isr;
    static constexpr uint32_t alarm_a = Isr::alraf;
    static constexpr uint32_t alarm_b = Isr::alrbf;
    static constexpr uint32_t wakeup = Isr::wutf;
    static constexpr uint32_t timestamp = Isr::tsf;
    static constexpr uint32_t timestamp_overflow = Isr::tsovf;
    static constexpr uint32_t tamper1 = Isr::tamp1f;
    static constexpr uint32_t tamper2 = C::rtc_tamper_inputs >= 2u ? uint32_t{Isr::tamp2f} : 0u;
    static constexpr uint32_t tamper = tamper1 | tamper2;
    static constexpr uint32_t all = alarm_a | alarm_b | wakeup | timestamp | timestamp_overflow | tamper;
};

// =============================================================================
// The peripheral
// =============================================================================

/**
 * The real-time clock of the chip `C` describes. A monostate: one block, no
 * object. The family's RtcDomain opens the domain and starts RTCCLK first;
 * the NVIC line is the program's to enable, and the vector the program's to
 * bind to the handler body its chip has.
 */
template <RtcV2Chip C>
struct RtcV2 {
    RtcV2() = delete;

    using Regs = typename C::RtcRegs;
    using Flag = RtcV2Flags<C>;
    using Cr = typename Regs::Cr;
    using Prer = typename Regs::Prer;
    using Calr = typename Regs::Calr;

    /// The two questions the versions answer differently: whether the flags
    /// have registers of their own, and whether there is a binary mode.
    static constexpr bool split_flags = requires { typename Regs::Scr; };
    static constexpr bool has_binary_mode = requires { typename Regs::Alrabinr; };
    /// Whether one vector serves everything the block raises.
    static constexpr bool one_vector =
        C::rtc_alarm_irq == C::rtc_wakeup_irq && C::rtc_alarm_irq == C::rtc_stamp_irq;

    /// The bound of every wait for the block. Most are of four RTCCLK cycles
    /// at most, 122 us at 32768 Hz. The longest are of some ck_apre, 4 ms
    /// each with PREDIV_A 127: calibrate()'s three, and on the STM32H5 the
    /// wake-up timer's one and the initialization's two under a low-power
    /// calibration (RM0481 51.3.11). A poll is a load over the APB and a
    /// loop, so the bound is some tens of milliseconds at 250 MHz.
    static constexpr uint32_t sync_spins = 1'000'000u;

    static constexpr uint32_t key_unlock1 = 0xCAu;
    static constexpr uint32_t key_unlock2 = 0x53u;
    static constexpr uint32_t key_lock = 0xFFu;   ///< any value but the keys

    [[gnu::always_inline]] static auto& regs() { return C::rtc_regs(); }

    // ---- the interrupt lines -----------------------------------------------

    static constexpr typename C::Irq irq() requires one_vector { return C::rtc_alarm_irq; }
    static constexpr typename C::Irq alarm_irq() { return C::rtc_alarm_irq; }
    static constexpr typename C::Irq wakeup_irq() { return C::rtc_wakeup_irq; }
    static constexpr typename C::Irq tamper_stamp_irq() { return C::rtc_stamp_irq; }

    static constexpr uint8_t exti_line = C::rtc_alarm_line;   ///< the one line where there is one
    static constexpr uint8_t alarm_exti_line = C::rtc_alarm_line;
    static constexpr uint8_t wakeup_exti_line = C::rtc_wakeup_line;
    static constexpr uint8_t tamper_stamp_exti_line = C::rtc_stamp_line;

    /// Open an EXTI line for this block's interrupt; the verbs that enable
    /// one do it themselves. Changes that line's bits alone.
    static void wake_line_open(uint8_t line = exti_line) { C::rtc_line_open(line); }
    static bool wake_line_is_open(uint8_t line = exti_line) { return C::rtc_line_is_open(line); }

    // ---- the write protection ----------------------------------------------

    /// Open the block's lock and shut it. Every verb does both around its
    /// own stores; a program needs them only to look at the lock.
    static void unlock() {
        regs().WPR = key_unlock1;
        regs().WPR = key_unlock2;
    }
    static void lock() { regs().WPR = key_lock; }

    /// A store to CALR with the lock as it stands: what shows a test that
    /// the lock holds. A program calls calibrate().
    static void calr_unprotected(uint32_t v) { regs().CALR = v; }

    // ---- the registers as they are -----------------------------------------

    static uint32_t cr() { return regs().CR; }
    static uint32_t icsr() requires split_flags { return regs().ICSR; }
    static uint32_t isr() requires(!split_flags) { return regs().ISR; }
    static uint32_t prer() { return regs().PRER; }
    static uint32_t wutr() { return regs().WUTR; }
    static uint32_t calr() { return regs().CALR; }
    static uint32_t calibr() requires(!split_flags) { return regs().CALIBR; }
    static uint32_t tafcr() requires(!split_flags) { return regs().TAFCR; }
    static uint32_t alarm_register(RtcAlarmId id) { return id == RtcAlarmId::a ? regs().ALRMAR : regs().ALRMBR; }
    static uint32_t alarm_subsecond_register(RtcAlarmId id) {
        return id == RtcAlarmId::a ? regs().ALRMASSR : regs().ALRMBSSR;
    }
    static uint32_t alarm_binary_register(RtcAlarmId id) requires has_binary_mode {
        return id == RtcAlarmId::a ? regs().ALRABINR : regs().ALRBBINR;
    }

    /// The calendar was set since the domain's reset: its year is not 0.
    static bool calendar_set() { return (state() & State::inits) != 0u; }
    static bool in_init() { return (state() & State::initf) != 0u; }
    static bool synchronized() { return (state() & State::rsf) != 0u; }
    static bool shift_pending() { return (state() & State::shpf) != 0u; }
    static bool recalibration_pending() { return (state() & State::recalpf) != 0u; }
    static bool bypass_shadow() { return (regs().CR & Cr::bypshad) != 0u; }

    static RtcMode mode() {
        if constexpr (has_binary_mode) {
            const uint32_t bin = State::bin.in(state());
            return bin == 0u ? RtcMode::bcd : (bin == 1u ? RtcMode::binary : RtcMode::mixed);
        } else {
            return RtcMode::bcd;
        }
    }
    static uint8_t bcdu() requires has_binary_mode { return static_cast<uint8_t>(State::bcdu.in(state())); }

    // ---- the initialization mode -------------------------------------------

    /**
     * Stop the calendar and make TR, DR, PRER and the format writable.
     * Waits for INITF, about two RTCCLK cycles; false when it never rose.
     * On the STM32H5 also false, with nothing written, while a tamper takes
     * a timestamp: that bit "must be cleared before entering RTC
     * initialization mode" (RM0481 51.6.7).
     */
    static bool enter_init() {
        if constexpr (has_binary_mode) {
            if (timestamp_on_tamper()) {
                return false;
            }
        }
        {
            const Key key;
            state_write(state() | State::init);
        }
        return wait_state(State::initf);
    }

    /**
     * Leave it: the calendar runs from what was written. Waits for the
     * first copy of it with BYPSHAD clear, whatever it was, which is the
     * errata sheets' condition for entering again (the opening comment's
     * fourth fact), and puts BYPSHAD back. False when the copy never came:
     * RTCCLK stands still, and so does the calendar.
     *
     * RSF is cleared by the store that clears INIT, though the hardware
     * clears it in the mode (30.6.4): without that an STM32H562 was measured
     * to give, once in twenty runs, the calendar from before the mode
     * (docs/stm32h5/rtc.md, "Bench findings").
     */
    static bool exit_init() {
        const bool bypass = bypass_shadow();
        if (bypass) {
            const ConfigKey key;
            cr_change(Cr::bypshad, 0);
        }
        {
            const Key key;
            state_write(state() & ~(State::init | State::rsf));
        }
        const bool copied = wait_state(State::rsf);
        if (bypass) {
            const ConfigKey key;
            cr_change(0, Cr::bypshad);
        }
        return copied;
    }

    /// Leave it as the manual alone says, with no wait: for a caller that
    /// will not enter again before two RTCCLK cycles and a copy of its own.
    static void exit_init_raw() {
        const Key key;
        state_write(state() & ~State::init);
    }

    /// Drop the last copy of the calendar and wait for the next, one or two
    /// RTCCLK cycles: owed after a system reset, a shift, Stop and Standby
    /// (30.3.9). True at once with BYPSHAD set, which has no copies.
    static bool wait_sync() {
        if (bypass_shadow()) {
            return true;
        }
        {
            const Key key;
            state_write(state() & ~State::rsf);
        }
        return wait_state(State::rsf);
    }

    /// Both prescalers, in two stores as the register asks (30.6.5). False,
    /// nothing written, outside the initialization mode.
    static bool set_prescalers(const RtcPrescalers& p) {
        if (!rtc_prescalers_valid(p) || !in_init()) {
            return false;
        }
        const Key key;
        regs().PRER = Prer::prediv_s.of(p.sync);
        regs().PRER = Prer::prediv_s.of(p.sync) | Prer::prediv_a.of(p.async);
        return true;
    }
    template <RtcPrescalers p>
    static bool set_prescalers() {
        static_assert(rtc_prescalers_valid(p), "brio Rtc: PREDIV_A is 7 bits and PREDIV_S 15");
        return set_prescalers(p);
    }
    static RtcPrescalers prescalers() {
        const uint32_t v = regs().PRER;
        return {static_cast<uint8_t>(Prer::prediv_a.in(v)), static_cast<uint16_t>(Prer::prediv_s.in(v))};
    }

    /// The counter's mode, and the mixed one's step. False, nothing
    /// written, outside the initialization mode, or for a counter of 32 bits
    /// beside the reference clock, which wants the BCD one (RM0481 51.6.7).
    static bool set_mode(RtcMode m, uint8_t bcdu_code = 0) requires has_binary_mode {
        if (static_cast<uint8_t>(m) > 2u || bcdu_code > 7u || !in_init()) {
            return false;
        }
        if (m != RtcMode::bcd && reference_clock()) {
            return false;
        }
        const Key key;
        state_write((state() & ~(State::bin | State::bcdu)) | State::bin.of(static_cast<uint32_t>(m)) |
                    State::bcdu.of(bcdu_code));
        return true;
    }

    /// The clocks as they are set.
    static RtcSetup setup() {
        if constexpr (has_binary_mode) {
            return {mode(), prescalers(), bcdu()};
        } else {
            return {RtcMode::bcd, prescalers(), 0};
        }
    }

    /// The calendar, in the 24-hour format always. False, nothing written,
    /// outside the initialization mode, for a date that does not exist, or
    /// in the binary mode, which has no calendar.
    static bool set_calendar(const RtcDateTime& d) {
        if (!rtc_datetime_valid(d) || !in_init() || mode() == RtcMode::binary) {
            return false;
        }
        const Key key;
        regs().TR = rtc_time_register(d);
        regs().DR = rtc_date_register(d);
        cr_change(Cr::fmt, 0);
        return true;
    }

    /**
     * The whole start: enter the initialization mode, set the clocks and
     * the calendar, leave. The calendar stands still meanwhile, some RTCCLK
     * cycles; a program that keeps a calendar across a reset asks
     * calendar_set() and does not call this. False for a value out of range,
     * nothing written, or when a flag never came.
     */
    static bool init(const RtcSetup& s, const RtcDateTime& time = {}) {
        if (!rtc_setup_valid(s) || (s.mode != RtcMode::binary && !rtc_datetime_valid(time))) {
            return false;
        }
        if constexpr (!has_binary_mode) {
            if (s.mode != RtcMode::bcd) {
                return false;
            }
        }
        if constexpr (!C::rtc_shadow_sound) {
            const ConfigKey key;
            cr_change(0, Cr::bypshad);
        }
        if (!enter_init()) {
            return false;
        }
        bool ok = set_prescalers(s.prescalers);
        if constexpr (has_binary_mode) {
            ok = ok && set_mode(s.mode, s.bcdu);
        }
        if (s.mode != RtcMode::binary) {
            ok = ok && set_calendar(time);
        }
        return exit_init() && ok;
    }
    static bool init(const RtcPrescalers& p, const RtcDateTime& time) { return init(RtcSetup{RtcMode::bcd, p, 0}, time); }
    template <RtcSetup s>
    static bool init(const RtcDateTime& time = {}) {
        static_assert(rtc_setup_valid(s) && (has_binary_mode || s.mode == RtcMode::bcd),
                      "brio Rtc: PREDIV_A is 7 bits, PREDIV_S 15, BCDU 0..7, and the binary and mixed modes are the "
                      "STM32H5's");
        return init(s, time);
    }
    template <RtcSetup s, RtcDateTime t>
    static bool init() {
        static_assert(s.mode == RtcMode::binary || rtc_datetime_valid(t),
                      "brio Rtc: not a date - a 24-hour time, a weekday 1..7, and a day the month has");
        return init<s>(t);
    }

    // ---- reading the calendar ----------------------------------------------

    /**
     * The sub-seconds, the time and the date of one instant. No wait: false,
     * `out` untouched, when no copy has been taken since the last thing that
     * dropped it (wait_sync()), or when the counters moved under four
     * readings in a row, which takes an RTCCLK the bus clock is not fast
     * enough for. Through the copies, two readings closer than one RTCCLK
     * cycle (31 us at 32768 Hz) can disagree: the copy that fell while the
     * first held the time and the date is taken for the sub-seconds alone,
     * which are then up to a second out. A handler's reading and the
     * program's are two such. A program that reads so often calls
     * wait_sync() in between, as 30.3.9 asks, or sets BYPSHAD. The time and
     * the date are always of one instant: the three loads are made under the
     * interrupt mask, because a handler's own reading among them would end
     * the hold, and a date of after midnight follow a time of before.
     */
    static bool read(RtcReading& out) {
        uint32_t ss = 0;
        uint32_t tr = 0;
        uint32_t dr = 0;
        if (!bypass_shadow()) {
            if (!C::rtc_shadow_sound || !synchronized()) {
                return false;
            }
            {
                const typename C::Guard guard;
                ss = regs().SSR;
                tr = regs().TR;
                dr = regs().DR;
            }
            return deliver(out, ss, tr, dr);
        }
        ss = regs().SSR;
        tr = regs().TR;
        dr = regs().DR;
        for (uint8_t i = 0; i < 4u; ++i) {
            const uint32_t ss1 = regs().SSR;
            const uint32_t tr1 = regs().TR;
            const uint32_t dr1 = regs().DR;
            if (ss == ss1 && tr == tr1 && dr == dr1) {
                return deliver(out, ss, tr, dr);
            }
            ss = ss1;
            tr = tr1;
            dr = dr1;
        }
        return false;
    }

    /// The sub-seconds alone, SSR: the phase of the second, two accesses
    /// through the copy (the second gives back the hold of the first) or
    /// read until two agree. The copy may be old: wait_sync() is the
    /// caller's.
    static uint32_t subsecond() {
        if (C::rtc_shadow_sound && !bypass_shadow()) {
            const uint32_t ss = regs().SSR;
            touch(regs().DR);
            return ss;
        }
        uint32_t ss = regs().SSR;
        for (uint8_t i = 0; i < 4u; ++i) {
            const uint32_t again = regs().SSR;
            if (again == ss) {
                break;
            }
            ss = again;
        }
        return ss;
    }

    /// Milliseconds since the top of the hour, for timing a sleep: a span is
    /// the difference of two, by elapsed_ms(), and one hour is its limit.
    /// 0xFFFFFFFF when read() could not. In the BCD mode.
    static uint32_t time_of_hour_ms() {
        RtcReading r{};
        if (!read(r)) {
            return 0xFFFF'FFFFu;
        }
        return r.time.minute * 60'000u + r.time.second * 1000u + rtc_subsecond_ms(r.subsecond, prescalers().sync);
    }
    static constexpr uint32_t elapsed_ms(uint32_t from, uint32_t to) {
        constexpr uint32_t hour = 3'600'000u;
        return (to >= from) ? (to - from) : (hour - from + to);
    }

    /// BYPSHAD: read the counters themselves. On a chip whose copies are
    /// doubted a request to clear it does nothing.
    static void bypass_shadow(bool on) {
        if (!C::rtc_shadow_sound && !on) {
            return;
        }
        const ConfigKey key;
        cr_change(Cr::bypshad, on ? uint32_t{Cr::bypshad} : 0u);
    }

    // ---- correcting the calendar -------------------------------------------

    /**
     * Follow a 50 or 60 Hz reference on RTC_REFIN (30.3.12): at each second
     * the prescaler is reloaded on the reference's edge when one comes
     * within the window, and the crystal carries on when none does. False,
     * nothing written, outside the initialization mode, or switched on with
     * prescalers other than 127 and 255, a counter that is not the BCD one,
     * or version 2's coarse calibration, which the manuals rule out.
     */
    static bool reference_clock(bool on) {
        if (!in_init()) {
            return false;
        }
        if (on) {
            const RtcPrescalers p = prescalers();
            if (p.async != 0x7Fu || p.sync != 0xFFu || mode() != RtcMode::bcd) {
                return false;
            }
            if constexpr (!split_flags) {
                if (regs().CALIBR != 0u) {
                    return false;
                }
            }
        }
        const Key key;
        cr_change(Cr::refckon, on ? uint32_t{Cr::refckon} : 0u);
        return true;
    }
    static bool reference_clock() { return (regs().CR & Cr::refckon) != 0u; }

    /// One hour more or less, the calendar running: the change shows at the
    /// next second. An hour less does nothing at hour 0 (30.6.7).
    static void shift_hour(bool add) {
        const Key key;
        cr_change(0, add ? uint32_t{Cr::add1h} : uint32_t{Cr::sub1h});
    }

    /// The one bit CR keeps for the program: whether the summer hour is in.
    static void daylight_flag(bool on) {
        const ConfigKey key;
        cr_change(Cr::bkp, on ? uint32_t{Cr::bkp} : 0u);
    }
    static bool daylight_flag() { return (regs().CR & Cr::bkp) != 0u; }

    /**
     * Move the calendar by a part of a second (30.3.11): `subfs` ck_apre
     * later, or, with `add1s`, a second less those earlier. It starts here
     * and shift_pending() says when it is done: twelve ck_apre on an
     * STM32G0, 47 ms at PREDIV_A = 127 (docs/stm32g0/rtc.md), which can be
     * longer than wait_sync() waits. The last copy of the calendar is dropped
     * meanwhile, so the next read comes after shift_pending() has fallen and
     * a wait_sync(). False, nothing written, for more than the field holds,
     * while a shift is pending, beside the reference clock, and while the
     * counter's top bit stands, where the sum could overflow. In the mixed
     * mode the counter's top bit is the one over the second's, and `subfs`
     * stays under it; the binary mode has no second to add.
     */
    static bool shift(bool add1s, uint16_t subfs) {
        if (subfs > 0x7FFFu || shift_pending() || reference_clock()) {
            return false;
        }
        const RtcMode m = mode();
        const uint32_t ss = subsecond();
        if (m == RtcMode::bcd && (ss & 0x8000u) != 0u) {
            return false;
        }
        if constexpr (has_binary_mode) {
            const uint32_t top = 8u + bcdu();
            if (m == RtcMode::mixed && (((ss >> top) & 1u) != 0u || (static_cast<uint32_t>(subfs) >> top) != 0u)) {
                return false;
            }
            if (m == RtcMode::binary && add1s) {
                return false;
            }
        }
        const Key key;
        regs().SHIFTR = (add1s ? uint32_t{Regs::Shiftr::add1s} : 0u) | Regs::Shiftr::subfs.of(subfs);
        return true;
    }

    /// What this version takes of a calibration.
    static constexpr bool calibration_valid(const RtcCalibration& c) {
        return rtc_calibration_valid(c) && (has_binary_mode || !c.low_power);
    }

    /**
     * The smooth calibration. Waits while the block is still taking the last
     * one (RECALPF: three ck_apre at most, 12 ms with PREDIV_A 127), so a
     * program does not call it in a loop. False when that never ended, when the store did
     * not land, for `plus` with PREDIV_A under 3, where the bit cannot be
     * set (30.3.13), and beside version 2's coarse calibration.
     */
    static bool calibrate(const RtcCalibration& c) {
        if (!calibration_valid(c) || (c.plus && prescalers().async < 3u)) {
            return false;
        }
        if constexpr (!split_flags) {
            if (coarse_calibration_enabled()) {
                return false;
            }
        }
        for (uint32_t i = 0; i < sync_spins && recalibration_pending(); ++i) {
        }
        if (recalibration_pending()) {
            return false;
        }
        uint32_t v = Calr::calm.of(c.minus) | (c.plus ? uint32_t{Calr::calp} : 0u);
        if (c.window == RtcCalibrationWindow::seconds8) {
            v |= Calr::calw8;
        } else if (c.window == RtcCalibrationWindow::seconds16) {
            v |= Calr::calw16;
        }
        if constexpr (has_binary_mode) {
            v |= c.low_power ? uint32_t{Calr::lpcal} : 0u;
        }
        {
            const Key key;
            regs().CALR = v;
        }
        return regs().CALR == v;
    }
    template <RtcCalibration c>
    static bool calibrate() {
        static_assert(calibration_valid(c),
                      "brio Rtc: CALM is 9 bits, its low bits are stuck at zero in the 16- and 8-second windows, and "
                      "the low-power one is the STM32H5's");
        return calibrate(c);
    }
    static RtcCalibration calibration() {
        const uint32_t v = regs().CALR;
        RtcCalibration c{};
        c.plus = (v & Calr::calp) != 0u;
        c.minus = static_cast<uint16_t>(Calr::calm.in(v));
        c.window = (v & Calr::calw8) != 0u    ? RtcCalibrationWindow::seconds8
                   : (v & Calr::calw16) != 0u ? RtcCalibrationWindow::seconds16
                                              : RtcCalibrationWindow::seconds32;
        if constexpr (has_binary_mode) {
            c.low_power = (v & Calr::lpcal) != 0u;
        }
        return c;
    }

    /// Version 2's coarse calibration (RM0383 17.3.11), on or off. False,
    /// nothing written, outside the initialization mode, with PREDIV_A under
    /// 6, or beside a smooth one.
    static bool coarse_calibrate(bool on, const RtcCoarseCalibration& c = {}) requires(!split_flags) {
        if (!in_init()) {
            return false;
        }
        if (on && (!rtc_coarse_calibration_valid(c) || prescalers().async < 6u || regs().CALR != 0u)) {
            return false;
        }
        using Calibr = typename Regs::Calibr;
        const Key key;
        if (on) {
            regs().CALIBR = (c.negative ? uint32_t{Calibr::dcs} : 0u) | Calibr::dc.of(c.steps);
            cr_change(0, Cr::dce);
        } else {
            cr_change(Cr::dce, 0);
            regs().CALIBR = 0u;
        }
        return true;
    }
    static bool coarse_calibration_enabled() requires(!split_flags) { return (regs().CR & Cr::dce) != 0u; }
    static RtcCoarseCalibration coarse_calibration() requires(!split_flags) {
        const uint32_t v = regs().CALIBR;
        return {(v & Regs::Calibr::dcs) != 0u, static_cast<uint8_t>(Regs::Calibr::dc.in(v))};
    }

    // ---- the alarms --------------------------------------------------------

    static constexpr uint32_t alarm_enable_bit(RtcAlarmId id) {
        return id == RtcAlarmId::a ? uint32_t{Cr::alrae} : uint32_t{Cr::alrbe};
    }
    static constexpr uint32_t alarm_interrupt_bit(RtcAlarmId id) {
        return id == RtcAlarmId::a ? uint32_t{Cr::alraie} : uint32_t{Cr::alrbie};
    }
    static constexpr uint32_t alarm_auto_clear_bit(RtcAlarmId id) {
        if constexpr (has_binary_mode) {
            return id == RtcAlarmId::a ? uint32_t{Cr::alrafclr} : uint32_t{Cr::alrbfclr};
        } else {
            return 0u;
        }
    }
    static constexpr uint32_t alarm_flag(RtcAlarmId id) { return id == RtcAlarmId::a ? Flag::alarm_a : Flag::alarm_b; }

    static bool alarm_enabled(RtcAlarmId id) { return (regs().CR & alarm_enable_bit(id)) != 0u; }

    /// What this version takes of an alarm: the mask's width, and the two
    /// things the STM32H5 alone has.
    static constexpr bool alarm_valid(const RtcAlarm& a, RtcMode m = RtcMode::bcd) {
        if (!rtc_alarm_valid(a, m)) {
            return false;
        }
        return has_binary_mode || (a.subsecond_mask <= 15u && !a.auto_clear);
    }

    /**
     * Set an alarm and switch it on, with its interrupt or without. The
     * alarm is off while its registers are written, its old flag is
     * cleared, and the EXTI line is opened with the interrupt. Waits for the
     * write flag where the version has one, about two RTCCLK cycles. False,
     * the alarm off, for a field that is no time, for seconds compared with
     * PREDIV_S under 2 (30.3.6's caution), or when the registers did not
     * take the values.
     */
    static bool set_alarm(RtcAlarmId id, const RtcAlarm& a, bool interrupt = true) {
        const RtcMode m = mode();
        if (!alarm_valid(a, m) || (m == RtcMode::bcd && !a.mask_seconds && prescalers().sync < 2u)) {
            return false;
        }
        {
            const ConfigKey key;
            cr_change(alarm_enable_bit(id) | alarm_interrupt_bit(id) | alarm_auto_clear_bit(id), 0);
        }
        if constexpr (requires { State::alrawf; }) {
            if (!wait_state((id == RtcAlarmId::a ? uint32_t{State::alrawf} : uint32_t{State::alrbwf}) | State::initf)) {
                return false;
            }
        }
        const uint32_t ar = rtc_alarm_register(a);
        const uint32_t ssr = rtc_alarm_subsecond_register(a);
        bool landed = true;
        {
            const ConfigKey key;
            typename C::Word& reg = id == RtcAlarmId::a ? regs().ALRMAR : regs().ALRMBR;
            typename C::Word& sub = id == RtcAlarmId::a ? regs().ALRMASSR : regs().ALRMBSSR;
            reg = ar;
            sub = ssr;
            landed = reg == ar && sub == ssr;
            if constexpr (has_binary_mode) {
                if (m != RtcMode::bcd) {
                    typename C::Word& whole = id == RtcAlarmId::a ? regs().ALRABINR : regs().ALRBBINR;
                    whole = a.subsecond;
                    landed = landed && whole == a.subsecond;
                }
            }
        }
        if (!landed) {
            return false;
        }
        clear_flags(alarm_flag(id));
        {
            const ConfigKey key;
            cr_change(0, alarm_enable_bit(id) | (interrupt ? alarm_interrupt_bit(id) : 0u) |
                             (a.auto_clear ? alarm_auto_clear_bit(id) : 0u));
        }
        if (interrupt) {
            wake_line_open(alarm_exti_line);
        }
        return true;
    }
    template <RtcAlarm a>
    static bool set_alarm(RtcAlarmId id, bool interrupt = true) {
        static_assert(has_binary_mode ? rtc_alarm_valid(a) : alarm_valid(a),
                      "brio Rtc: an unmasked field must hold a time or a date, MASKSS is 0..15 (0..63 on the STM32H5), "
                      "and the counter's reload and the automatic clear are the STM32H5's");
        return set_alarm(id, a, interrupt);
    }

    /// Switch an alarm and its interrupt off and clear its flag.
    static void clear_alarm(RtcAlarmId id) {
        {
            const ConfigKey key;
            cr_change(alarm_enable_bit(id) | alarm_interrupt_bit(id) | alarm_auto_clear_bit(id), 0);
            if constexpr (has_binary_mode) {
                // The reload stays in force while the bit stands, alarm or no alarm.
                typename C::Word& sub = id == RtcAlarmId::a ? regs().ALRMASSR : regs().ALRMBSSR;
                sub = sub & ~Regs::Alrmassr::ssclr;
            }
        }
        clear_flags(alarm_flag(id));
    }

    /// Interrupt when the 32-bit counter goes from 0 to the top.
    static void ssr_underflow_interrupt(bool on) requires has_binary_mode {
        cr_change(Cr::ssruie, on ? uint32_t{Cr::ssruie} : 0u);
    }

    // ---- the wake-up timer -------------------------------------------------

    static bool wakeup_enabled() { return (regs().CR & Cr::wute) != 0u; }
    static bool wakeup_write_allowed() { return (state() & State::wutwf) != 0u; }

    /**
     * Start the wake-up timer: a flag, and an interrupt if asked, every
     * reload + 1 ticks of its clock (rtc_wakeup_period()). The first comes
     * up to a tick early or two late, because the timer starts on its own
     * clock. Waits for WUTWF, about two RTCCLK cycles, more on the STM32H5
     * with a slow clock. The handler clears each flag at least a cycle and a
     * half of RTCCLK before the next (30.6.18). `auto_clear`, the STM32H5's,
     * is the count at which the hardware clears the flag itself. False, the
     * timer off, for a setting that cannot be, or when the store did not
     * land.
     */
    static bool set_wakeup(RtcWakeupClock c, uint32_t reload, bool interrupt = true, uint32_t auto_clear = 0) {
        if (!rtc_wakeup_valid(c, reload, auto_clear) || (!has_binary_mode && auto_clear != 0u)) {
            return false;
        }
        {
            const ConfigKey key;
            cr_change(Cr::wute | Cr::wutie, 0);
        }
        if (!wait_state(State::wutwf | State::initf)) {
            return false;
        }
        uint32_t v = Regs::Wutr::wut.of(reload);
        if constexpr (has_binary_mode) {
            v |= Regs::Wutr::wutoclr.of(auto_clear);
        }
        {
            const ConfigKey key;
            regs().WUTR = v;
            if (regs().WUTR != v) {
                return false;
            }
            cr_change(Cr::wucksel, Cr::wucksel.of(static_cast<uint32_t>(c)));
        }
        clear_flags(Flag::wakeup);
        {
            const ConfigKey key;
            cr_change(0, Cr::wute | (interrupt ? uint32_t{Cr::wutie} : 0u));
        }
        if (interrupt) {
            wake_line_open(wakeup_exti_line);
        }
        return true;
    }
    template <RtcWakeupClock c, uint32_t reload, uint32_t auto_clear = 0>
    static bool set_wakeup(bool interrupt = true) {
        static_assert(rtc_wakeup_valid(c, reload, auto_clear) && (has_binary_mode || auto_clear == 0u),
                      "brio Rtc: WUT is 16 bits and not 0 on RTCCLK / 2, and the automatic clear, at most WUT, is the "
                      "STM32H5's");
        return set_wakeup(c, reload, interrupt, auto_clear);
    }

    /// Stop it and clear its flag. The next set_wakeup() waits for the stop
    /// to have crossed.
    static void clear_wakeup() {
        {
            const ConfigKey key;
            cr_change(Cr::wute | Cr::wutie, 0);
        }
        clear_flags(Flag::wakeup);
    }

    // ---- the timestamp -----------------------------------------------------

    /**
     * Take the calendar at an edge of RTC_TS. The input is off while the
     * edge is chosen, as TSEDGE asks (30.6.7), and a call that changes
     * nothing writes nothing. True when the flag that follows may be a false
     * one: on a chip of that erratum (ES0621 2.12.3) an input
     * switched off while it watched the falling edge can raise TSF about two
     * ck_apre later, and the program clears it then.
     */
    static bool timestamp_enable(bool on, bool falling_edge = false) {
        const uint32_t before = regs().CR;
        const bool was_on = (before & Cr::tse) != 0u;
        const bool was_falling = (before & Cr::tsedge) != 0u;
        if (was_on == on && (!on || was_falling == falling_edge)) {
            return false;
        }
        const bool stray = C::rtc_stamp_off_raises && was_on && was_falling && !flag(Flag::timestamp);
        const ConfigKey key;
        cr_change(Cr::tse, 0);
        cr_change(Cr::tsedge, falling_edge ? uint32_t{Cr::tsedge} : 0u);
        if (on) {
            cr_change(0, Cr::tse);
        }
        return stray;
    }
    static bool timestamp_enabled() { return (regs().CR & Cr::tse) != 0u; }

    static void timestamp_interrupt(bool on) {
        {
            const ConfigKey key;
            cr_change(Cr::tsie, on ? uint32_t{Cr::tsie} : 0u);
        }
        if (on) {
            wake_line_open(tamper_stamp_exti_line);
        }
    }

    /// A tamper takes a timestamp too, whether the input is on or not. The
    /// tamper's own flag then comes up to three ck_apre late (31.3.4). On
    /// the STM32H5 a tamper flag read or cleared in the three that follow
    /// loses the timestamp (RM0481 51.6.20).
    static void timestamp_on_tamper(bool on) {
        if constexpr (split_flags) {
            const ConfigKey key;
            cr_change(Cr::tampts, on ? uint32_t{Cr::tampts} : 0u);
        } else {
            tafcr_change(Tafcr::tampts, on ? uint32_t{Tafcr::tampts} : 0u);
        }
    }
    static bool timestamp_on_tamper() {
        if constexpr (split_flags) {
            return (regs().CR & Cr::tampts) != 0u;
        } else {
            return (regs().TAFCR & Tafcr::tampts) != 0u;
        }
    }

    /// The switch to VBAT takes one (ITSE); its flag tells it from the pad's.
    static void timestamp_internal(bool on) requires split_flags {
        const ConfigKey key;
        cr_change(Cr::itse, on ? uint32_t{Cr::itse} : 0u);
    }
    static bool timestamp_internal() requires split_flags { return (regs().CR & Cr::itse) != 0u; }

    /// The calendar at the first event since the flag was last cleared; it
    /// holds while the flag stands and has no year. A later event raises
    /// the overflow flag and changes nothing here.
    static RtcReading timestamp() {
        RtcReading r{};
        r.subsecond = regs().TSSSR;
        r.time = rtc_decode(regs().TSTR, regs().TSDR);
        return r;
    }

    // ---- the outputs -------------------------------------------------------

    /// Put a flag on the alarm output. Versions 3: `tamper` adds the tamper
    /// flags to it; the pad's driver and its pull-up are chosen here.
    static void alarm_output(RtcOutput sel, bool tamper = false, bool active_low = false, bool open_drain = false,
                             bool pull_up = false) requires split_flags {
        const ConfigKey key;
        cr_change(Cr::osel | Cr::tampoe | Cr::pol | Cr::tampalrm_type | Cr::tampalrm_pu,
                  Cr::osel.of(static_cast<uint32_t>(sel)) | (tamper ? uint32_t{Cr::tampoe} : 0u) |
                      (active_low ? uint32_t{Cr::pol} : 0u) | (open_drain ? uint32_t{Cr::tampalrm_type} : 0u) |
                      (pull_up ? uint32_t{Cr::tampalrm_pu} : 0u));
    }
    /// Version 2: open drain unless `push_pull`.
    static void alarm_output(RtcOutput sel, bool active_low = false, bool push_pull = false) requires(!split_flags) {
        {
            const ConfigKey key;
            cr_change(Cr::osel | Cr::pol, Cr::osel.of(static_cast<uint32_t>(sel)) | (active_low ? uint32_t{Cr::pol} : 0u));
        }
        tafcr_change(Tafcr::alarmouttype, push_pull ? uint32_t{Tafcr::alarmouttype} : 0u);
    }
    static RtcOutput alarm_output() { return static_cast<RtcOutput>(Cr::osel.in(regs().CR)); }

    /**
     * Put a division of RTCCLK on the calibration output: RTCCLK / 64, or
     * RTCCLK / (256 (PREDIV_A + 1)). False, nothing written, where the
     * prescalers do not make it: the first wants PREDIV_A = 127 (30.3.15),
     * on the STM32H5 32 at least or the low-power calibration
     * (RM0481 51.3.18); the second PREDIV_S + 1 a multiple of 256.
     */
    static bool calibration_output(bool on, RtcCalibOutput which = RtcCalibOutput::hz512) {
        const bool one_hz = which == RtcCalibOutput::hz1;
        if (on) {
            const RtcPrescalers p = prescalers();
            if (one_hz ? (p.sync & 0xFFu) != 0xFFu : !divides_by_64(p)) {
                return false;
            }
        }
        const ConfigKey key;
        cr_change(Cr::coe | Cr::cosel, on ? (Cr::coe | (one_hz ? uint32_t{Cr::cosel} : 0u)) : 0u);
        return true;
    }
    static bool calibration_output(bool on, bool one_hz) {
        return calibration_output(on, one_hz ? RtcCalibOutput::hz1 : RtcCalibOutput::hz512);
    }
    static bool calibration_output() { return (regs().CR & Cr::coe) != 0u; }

    /// Move the outputs to RTC_OUT2 (30.3.3's table). On the STM32H5 the
    /// second output is PI8 or PB2: false, nothing written, for a pad the
    /// chip or its package has not.
    static bool output2(bool on, bool on_pb2 = false) requires split_flags {
        if constexpr (requires { typename Regs::Or; }) {
            if (on_pb2 ? !C::rtc_out2_on_pb2 : (on && !C::rtc_out2_first_pad)) {
                return false;
            }
            if constexpr (C::rtc_out2_on_pb2) {
                regs().OR = on_pb2 ? uint32_t{Regs::Or::out2_rmp} : 0u;
            }
        } else if (on_pb2) {
            return false;
        }
        const ConfigKey key;
        cr_change(Cr::out2en, on ? uint32_t{Cr::out2en} : 0u);
        return true;
    }

    /// Version 2: the timestamp on the second pad, where the chip has one.
    static bool timestamp_pad(bool second_pad) requires(!split_flags) {
        return pad_select(Tafcr::tsinsel, second_pad);
    }

    // ---- version 2's tamper inputs and backup registers --------------------

    /// How many of each the chip has; on version 3 they are the TAMP
    /// block's (brio/st/tamp_g0.hpp).
    static constexpr uint8_t tamper_inputs = [] {
        if constexpr (!split_flags) {
            return static_cast<uint8_t>(C::rtc_tamper_inputs);
        } else {
            return uint8_t{0};
        }
    }();
    static constexpr uint8_t backup_count = [] {
        if constexpr (!split_flags) {
            return static_cast<uint8_t>(C::rtc_backup_count);
        } else {
            return uint8_t{0};
        }
    }();
    static constexpr bool has_second_pad = [] {
        if constexpr (!split_flags) {
            return static_cast<bool>(C::rtc_has_second_pad);
        } else {
            return false;
        }
    }();

    static constexpr bool tamper_input_valid(const TamperInput& t) requires(!split_flags) {
        return t.index >= 1u && t.index <= tamper_inputs && t.erase_backups && !t.masked && !t.interrupt;
    }
    static constexpr uint32_t tamper_flag(uint8_t index) requires(!split_flags) {
        return index >= 1u && index <= tamper_inputs ? Flag::tamper1 << (index - 1u) : 0u;
    }
    static bool tamper_armed(uint8_t index) requires(!split_flags) {
        return (regs().TAFCR & tamper_enable_bit(index)) != 0u;
    }
    static bool any_tamper_armed() requires(!split_flags) {
        return (regs().TAFCR & (Tafcr::tamp1e | Tafcr::tamp2e)) != 0u;
    }

    /// The first tamper input on the second pad, where the chip has one.
    static bool tamper_pad(bool second_pad) requires(!split_flags) { return pad_select(Tafcr::tamp1insel, second_pad); }

    /// The filter. False, nothing written, while an input is armed.
    static bool tamper_config(const TamperConfig& c) requires(!split_flags) {
        if (any_tamper_armed()) {
            return false;
        }
        tafcr_change(Tafcr::tampfreq | Tafcr::tampflt | Tafcr::tampprch | Tafcr::tamppudis,
                     Tafcr::tampfreq.of(static_cast<uint32_t>(c.sampling)) |
                         Tafcr::tampflt.of(static_cast<uint32_t>(c.filter)) |
                         Tafcr::tampprch.of(static_cast<uint32_t>(c.precharge)) |
                         (c.pullup ? 0u : uint32_t{Tafcr::tamppudis}));
        return true;
    }
    static TamperFilter tamper_filter() requires(!split_flags) {
        return static_cast<TamperFilter>(Tafcr::tampflt.in(regs().TAFCR));
    }

    /// Arm one input: a detection erases the twenty backup registers, and
    /// on an edge a pad already at the active level is one (17.3.13). False,
    /// nothing written, for an input the chip has not, one already armed, or
    /// what TamperInput asks of the TAMP block.
    static bool tamper_arm(const TamperInput& t) requires(!split_flags) {
        if (!tamper_input_valid(t) || tamper_armed(t.index)) {
            return false;
        }
        const uint32_t trigger = tamper_enable_bit(t.index) << 1;   // TAMPxTRG is beside TAMPxE
        tafcr_change(trigger, t.trigger == TamperTrigger::high_level_or_falling_edge ? trigger : 0u);
        tafcr_change(0, tamper_enable_bit(t.index));
        return true;
    }
    /// Disarm it and clear its flag. A falling-edge input whose pad is high
    /// raises the flag as it is disarmed (ES0287 2.8.1).
    static bool tamper_disarm(uint8_t index) requires(!split_flags) {
        if (tamper_enable_bit(index) == 0u) {
            return false;
        }
        tafcr_change(tamper_enable_bit(index), 0);
        clear_flags(tamper_flag(index));
        return true;
    }
    /// One enable for every input.
    static void tamper_interrupt(bool on) requires(!split_flags) {
        tafcr_change(Tafcr::tampie, on ? uint32_t{Tafcr::tampie} : 0u);
        if (on) {
            wake_line_open(tamper_stamp_exti_line);
        }
    }
    static bool tamper_interrupt() requires(!split_flags) { return (regs().TAFCR & Tafcr::tampie) != 0u; }

    /// A backup register: a word that a system reset and Standby leave
    /// alone. One access, from any context once the domain is open. An index
    /// past the end reads 0 and refuses a write.
    static uint32_t backup(uint8_t n) requires(!split_flags) { return n < backup_count ? uint32_t{regs().BKPR[n]} : 0u; }
    static bool backup(uint8_t n, uint32_t value) requires(!split_flags) {
        if (n >= backup_count) {
            return false;
        }
        regs().BKPR[n] = value;
        return true;
    }
    template <uint8_t n>
    static uint32_t backup() requires(!split_flags) {
        static_assert(n < backup_count, "brio Rtc: this chip has no backup register n");
        return regs().BKPR[n];
    }
    template <uint8_t n>
    static void backup(uint32_t value) requires(!split_flags) {
        static_assert(n < backup_count, "brio Rtc: this chip has no backup register n");
        regs().BKPR[n] = value;
    }

    // ---- the flags and the handler bodies ----------------------------------

    /// The flags as Flag's bits, and those whose interrupt is enabled. The
    /// flags are outside the write protection.
    static uint32_t status() {
        if constexpr (split_flags) {
            return regs().SR;
        } else {
            return regs().ISR & Flag::all;
        }
    }
    static uint32_t masked_status() {
        if constexpr (split_flags) {
            return regs().MISR;
        } else {
            return regs().ISR & enabled_mask();
        }
    }
    static bool flag(uint32_t mask) { return (status() & mask) != 0u; }

    /// Clear flags. They read as standing for a few bus cycles more
    /// (30.6.18), which the handler bodies wait out and this does not. The
    /// internal timestamp's goes with the timestamp's, as its register asks.
    /// The domain is open first: with its write protection on (DBP clear) the
    /// store is lost, and on an STM32H543 or H553 it hangs the chip until a
    /// system reset (ES0683 2.10.3).
    static void clear_flags(uint32_t mask) {
        if constexpr (split_flags) {
            if ((mask & Flag::timestamp) != 0u) {
                mask |= Flag::internal_timestamp;
            }
            regs().SCR = mask & Flag::all;
        } else {
            // A 1 leaves a flag alone; INIT keeps what it has should the lock be open.
            regs().ISR = (kept_by_one & ~(mask & Flag::all)) | (regs().ISR & State::init);
        }
    }

    /// The flags whose interrupt enable stands, for the version that has no
    /// masked status.
    static uint32_t enabled_mask() requires(!split_flags) {
        const uint32_t cr = regs().CR;
        // ALRAIE, ALRBIE, WUTIE and TSIE are ALRAF, ALRBF, WUTF and TSF four bits up.
        static_assert(Cr::alraie.pos == Regs::Isr::alraf.pos + 4u && Cr::tsie.pos == Regs::Isr::tsf.pos + 4u);
        uint32_t m = (cr & (Cr::alraie | Cr::alrbie | Cr::wutie | Cr::tsie)) >> 4;
        if ((cr & Cr::tsie) != 0u) {
            m |= Flag::timestamp_overflow;
        }
        if ((regs().TAFCR & Tafcr::tampie) != 0u) {
            m |= Flag::tamper;
        }
        return m;
    }

    /// The flags of the timestamp's vector: the timestamp's own, and
    /// version 2's tampers.
    static constexpr uint32_t stamp_flags = Flag::all & ~(Flag::alarm_a | Flag::alarm_b | Flag::wakeup);

    /**
     * The handler bodies: one where the chip gives the block one vector, one
     * for each of its three where it has three. Each returns the flags it
     * found with their interrupt enabled, and has cleared them. A program
     * calls the body from the vector it binds, nothing masked and no key
     * needed. On a chip of version 3 with three vectors (the STM32G4) the
     * timestamp's is the tampers' too, and its body is
     * TampG0::tamper_stamp_isr().
     */
    [[gnu::always_inline]] static uint32_t isr() requires(split_flags && one_vector) {
        return serve(exti_line, Flag::all);
    }
    [[gnu::always_inline]] static uint32_t alarm_isr() requires(!one_vector) {
        return serve(alarm_exti_line, Flag::alarm_a | Flag::alarm_b);
    }
    [[gnu::always_inline]] static uint32_t wakeup_isr() requires(!one_vector) {
        return serve(wakeup_exti_line, Flag::wakeup);
    }
    [[gnu::always_inline]] static uint32_t tamper_stamp_isr() requires(!one_vector && !split_flags) {
        return serve(tamper_stamp_exti_line, stamp_flags);
    }

    /// Whether the calendar stands while a debugger holds the core.
    static bool debug_freeze() { return C::rtc_debug_freeze(); }
    static void debug_freeze(bool on) { C::rtc_debug_freeze(on); }

private:
    /// The initialization and status word, ICSR or version 2's ISR.
    template <typename R>
    static consteval auto state_of() {
        if constexpr (split_flags) {
            return typename R::Icsr{};
        } else {
            return typename R::Isr{};
        }
    }
    using State = decltype(state_of<Regs>());
    /// Version 2 alone has it: the tampers, and the pads.
    struct NoTafcr {};
    template <typename R>
    static consteval auto tafcr_of() {
        if constexpr (split_flags) {
            return NoTafcr{};
        } else {
            return typename R::Tafcr{};
        }
    }
    using Tafcr = decltype(tafcr_of<Regs>());

    /// The write protection open for a scope, and the same where the
    /// version's reach is every register.
    struct Key {
        [[gnu::always_inline]] Key() { unlock(); }
        [[gnu::always_inline]] ~Key() { lock(); }
        Key(const Key&) = delete;
        Key& operator=(const Key&) = delete;
    };
    struct ConfigKey {
        [[gnu::always_inline]] ConfigKey() {
            if constexpr (Regs::key_covers_all) {
                unlock();
            }
        }
        [[gnu::always_inline]] ~ConfigKey() {
            if constexpr (Regs::key_covers_all) {
                lock();
            }
        }
        ConfigKey(const ConfigKey&) = delete;
        ConfigKey& operator=(const ConfigKey&) = delete;
    };

    [[gnu::always_inline]] static uint32_t state() {
        if constexpr (split_flags) {
            return regs().ICSR;
        } else {
            return regs().ISR;
        }
    }
    /// The word's bits that a 1 leaves alone: RSF, and version 2's flags as
    /// this chip has them.
    static constexpr uint32_t kept_by_one = split_flags ? State::reg.bits(Access::rc_w0) : (State::rsf | Flag::all);
    /// A store to the word that clears no flag but RSF where `v` has it
    /// clear and the caller read it set.
    static void state_write(uint32_t v) {
        v |= kept_by_one & ~State::rsf;
        if constexpr (split_flags) {
            regs().ICSR = v;
        } else {
            regs().ISR = v;
        }
    }
    /// Wait for one of the bits of the word, up to the bound.
    static bool wait_state(uint32_t bits) {
        for (uint32_t i = 0; i < sync_spins; ++i) {
            if ((state() & bits) != 0u) {
                return true;
            }
        }
        return false;
    }
    static void cr_change(uint32_t clear, uint32_t set) { regs().CR = (regs().CR & ~clear) | set; }
    static void tafcr_change(uint32_t clear, uint32_t set) requires(!split_flags) {
        regs().TAFCR = (regs().TAFCR & ~clear) | set;
    }
    static bool pad_select(uint32_t bit, bool second_pad) requires(!split_flags) {
        if (second_pad && !has_second_pad) {
            return false;
        }
        tafcr_change(bit, second_pad ? bit : 0u);
        return true;
    }
    static constexpr uint32_t tamper_enable_bit(uint8_t index) requires(!split_flags) {
        return index >= 1u && index <= tamper_inputs
                   ? (index == 1u ? uint32_t{Tafcr::tamp1e} : uint32_t{Tafcr::tamp2e})
                   : 0u;
    }
    static bool divides_by_64(const RtcPrescalers& p) {
        if constexpr (has_binary_mode) {
            return p.async >= 0x20u || (regs().CALR & Calr::lpcal) != 0u;
        } else {
            return p.async == 0x7Fu;
        }
    }
    static bool deliver(RtcReading& out, uint32_t ss, uint32_t tr, uint32_t dr) {
        out.subsecond = ss;
        out.time = rtc_decode(tr, dr);
        return true;
    }

    /**
     * What every handler body is. On a line the EXTI latches, two sources
     * share one pending bit, and an event between the look at its flag and
     * the clearing of the bit is lost (ES0287 2.8.3): the bit is cleared
     * first and the flags are looked at until none stands, three times at
     * most, which is the sheet's workaround. A direct line has no such bit
     * and is asserted again by a flag that stands. The clearing of a flag
     * takes a few bus cycles, and the body waits for it: a handler that
     * returned before would be entered again.
     */
    [[gnu::always_inline]] static uint32_t serve(uint8_t line, uint32_t candidates) {
        if constexpr (C::rtc_line_latched) {
            C::rtc_line_clear(line);
        }
        uint32_t served = 0;
        for (uint8_t pass = 0; pass < (C::rtc_line_latched ? 3u : 1u); ++pass) {
            const uint32_t standing = masked_status() & candidates;
            if (standing == 0u) {
                break;
            }
            if constexpr (split_flags) {
                regs().SCR = standing;
            } else {
                clear_flags(standing);
            }
            served |= standing;
            for (uint32_t i = 0; i < 64u && flag(standing); ++i) {
            }
        }
        return served;
    }
};

} // namespace brio

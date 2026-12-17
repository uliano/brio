/*
 * crs.hpp
 *
 * The STM32H5's clock recovery system (RM0481 ch. 12): the digital loop
 * that trims the internal 48 MHz RC oscillator, the HSI48, against a
 * reference it is given - the start-of-frame packets a USB host sends
 * every millisecond, the LSE crystal, or a pulse on a pad. It is what lets
 * the USB device run from the HSI48 with no crystal: the oscillator is
 * calibrated in the factory to +-1 % at 30 C (DS14258 table 44, DS14540
 * table 42: 47.5 to 48.5 MHz) and wanders a further -4.5 to +4 % over temperature, where a
 * full-speed device must hold +-0.25 % (USB 2.0 table 7-9); locked to the
 * host's frames by this loop, an error of 90 ticks of 48000 or more (1875
 * ppm, the tolerance limit) is corrected by one or two steps a SYNC, a step
 * being 82 to 90 ticks on the bench chips (docs/stm32h5/crs.md). Before the host's first frame the loop has no
 * reference and the HSI48 runs at its factory trim.
 * `Crs` is a monostate (a class of static members standing for the one
 * block).
 *
 *     brio::Rcc::hsi48_enable(true);                  // the oscillator it trims
 *     if (!brio::Rcc::hsi48_wait_ready()) { ... }
 *     if (!brio::Crs::start({})) { ... }              // trim it to the USB's frames
 *     ...
 *     const brio::CrsStatus s = brio::Crs::status();  // what the last frame measured
 *
 * The USB device driver (stm32h5/usb.hpp) does exactly this in its init()
 * on the HSI48, and stops the loop in its release(); a program that runs
 * the USB there never calls Crs itself, and reads it only to see the loop
 * work. With the USB on a PLL output the driver leaves the CRS alone, and a
 * program may run it for another user of the HSI48 (the RNG, against the
 * LSE).
 *
 * Who calls what. start() and stop() are setup verbs, main context: start()
 * opens the block's bus clock with an unguarded read-modify-write of
 * RCC_APB1LENR, which other drivers' gates share, and waits for nothing.
 * The readbacks (trim(), status(), error_ppm()) are single loads, legal
 * from any context; clear() is a single store; software_sync(),
 * autotrim() and set_trim() are read-modify-writes of CRS_CR, setup verbs
 * of one context (main), never mixed with each other from a handler.
 * Nothing here masks interrupts, and the block's interrupt is not used:
 * the loop runs in hardware with no CPU action at all (12.2,
 * "automatic oscillator trimming capability with no need of CPU action").
 *
 * What the block does (12.4). A 16-bit counter clocked by the HSI48 is
 * reloaded with RELOAD at every SYNC edge and counts down to zero, then up;
 * the value it holds at the next SYNC edge, and the direction, are the
 * frequency error of the last period in oscillator ticks (FECAP, FEDIR).
 * Against the tolerance limit FELIM the hardware then moves TRIM: by
 * nothing below FELIM, by one step below 3 x FELIM, by two below
 * 128 x FELIM, and not at all beyond (a missed or corrupt SYNC: SYNCERR,
 * SYNCMISS). The limits are configured once: CFGR is write-protected while
 * the counter runs (12.7.2).
 *
 * The two numbers (12.4.6), the first derived, the second derived with one
 * measured term:
 *  - RELOAD = f_target / f_sync - 1: 47999 for 48 MHz against the USB's
 *    1 kHz frames (CFGR's reset value), crs_reload_for() for another sync;
 *  - FELIM: 12.4.6's formula, ceil(f_target / f_sync x step / 2), is half a
 *    trimming step in ticks, and at 42 (DS14258's typical 0.175 %) the loop
 *    steps on noise: over a hundred SYNCs with the trim still the measured
 *    error swings by up to 55 ticks peak to peak, around a mean that is
 *    up to half a step off (docs/stm32h5/crs.md), so 42 is inside it,
 *    and about one needless step of the automatic loop in sixty-five has
 *    cost a bus error on one bench board; why is not established. The chapter's own remedy is to raise FELIM
 *    ("the hysteresis can be increased by slightly increasing the FELIM
 *    value"). crs_usb_felim is half the MAXIMUM step, 0.250 % (60 ticks: the
 *    loop cannot ping-pong between two trims on any part of the data
 *    sheet), plus 30 for that swing: 90, under the 120 that are full
 *    speed's 2500 ppm. CFGR's reset value, 34, is a 0.14 % step, another
 *    product's (12.4.6: "the reset value ... corresponds to
 *    ... a typical trimming step size of 0.14%"). The step is a data-sheet
 *    figure, so the CRS is known only where that data sheet was read - the
 *    STM32H562 and H563 (DS14258) and the STM32H523 (DS14540, the same
 *    0.175 % and 0.250 %; stm32h5/device_tables.hpp's crs_known) - and
 *    refused by name elsewhere.
 * The caution of 12.4.6 - RELOAD must exceed 128 x FELIM - is checked by
 * crs_config_ok() and start() refuses a configuration that breaks it.
 *
 * Facts that shape the code:
 *  - the HSI48 is RCC's (RCC_CR.HSI48ON, 11.4.4) and must run before the
 *    loop has anything to trim; start() checks it and answers false
 *    otherwise, never starting the oscillator behind the caller's back;
 *  - in Stop the CRS's registers freeze and the loop stops (table 128);
 *    a Stop also clears HSI48ON (11.4.9), so after one the caller starts
 *    the HSI48 again, and the loop resumes at the TRIM it froze with;
 *  - the SYNC input is filtered (two-of-three at 48 MHz) and its source
 *    selected by SYNCSRC: 00 a pad (CRS_SYNC), 01 the LSE, 10 the USB SOF
 *    (table 127; the reset value). The pad's alternate function is the
 *    caller's: CrsSync::pad selects the input and nothing configures a
 *    pin here.
 *
 * ES0565 Rev 9 lists no CRS erratum for the STM32H562/H563, nor ES0621
 * Rev 3 for the STM32H523.
 *
 * Not built, each with its reason (docs/stm32h5/crs.md): the interrupts
 * (ESYNC, SYNCOK, SYNCWARN, ERR) - the loop needs no CPU and every flag is
 * readable; a manual trimming loop in software - the hardware's is the
 * one this block is for.
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"

namespace brio {

/// The SYNC source (CRS_CFGR.SYNCSRC, table 127): the enumerator is the
/// field's code.
enum class CrsSync : uint8_t {
    pad = 0,       ///< CRS_SYNC on a pad (its alternate function is the caller's)
    lse = 1,       ///< the LSE, 32.768 kHz
    usb_sof = 2,   ///< the USB start of frame, 1 kHz (the reset value)
};

inline constexpr uint32_t crs_target_hz = 48'000'000u;

/// RELOAD for a SYNC of `sync_hz` after the divider (12.4.6): the ratio
/// rounded to the nearest, less one - the counter's period is RELOAD + 1
/// ticks. 47999 for the USB's 1 kHz (exact); 1464 for the LSE's 32768 Hz:
/// 48 MHz is 1464.84 LSE periods, so the period is 1465 ticks and the loop
/// aims at 1465 x 32768 Hz = 48.005 MHz, 0.011 % high, where truncating to
/// 1464 ticks would aim 0.058 % low.
constexpr uint16_t crs_reload_for(uint32_t sync_hz) {
    return static_cast<uint16_t>((crs_target_hz + sync_hz / 2u) / sync_hz - 1u);
}

/// FELIM for a ratio and a trimming step in ppm (12.4.6): half a step in
/// oscillator ticks, rounded up. 42 for the USB's 48000 and DS14258's
/// 1750 ppm.
constexpr uint8_t crs_felim_for(uint32_t ratio, uint32_t step_ppm) {
    return static_cast<uint8_t>((static_cast<uint64_t>(ratio) * step_ppm + 1'999'999u) / 2'000'000u);
}

/// The swing of a SYNC's measured error, in ticks either side of the middle
/// of its range, over a hundred SYNCs: 55 ticks peak to peak at the most, two
/// boards behind the bench's hubs (docs/stm32h5/crs.md), so 28 either side,
/// rounded up. Over ten seconds it is up to 97, the extremes of 10 000
/// SYNCs, where the oscillator's drift and the noise were not separated. The
/// program's own host may be quieter or not.
inline constexpr uint32_t crs_usb_noise_ticks = 30u;
/// The tolerance limit against the USB's frames: half the maximum trimming
/// step and the noise, 60 + 30 = 90 ticks.
inline constexpr uint8_t crs_usb_felim =
    static_cast<uint8_t>(crs_felim_for(48'000u, hsi48_trim_step_max_ppm) + crs_usb_noise_ticks);
/// Full speed's 0.25 % (USB 2.0 7.1.11) in ticks of 48000, and the 500 ns a
/// host's 1 ms frame may be off (7.1.12): the loop follows the host, so its
/// limit and the host's own error stay under the first together, checked on
/// every part that has the step. The specification was not on the desk.
inline constexpr uint32_t crs_usb_limit_ticks = 120u;
inline constexpr uint32_t crs_usb_frame_ticks = 24u;
static_assert(!crs_known || crs_usb_felim + crs_usb_frame_ticks < crs_usb_limit_ticks);

/// What start() writes into CFGR: the source, the divider (a power of two,
/// 2^divider_log2, 0..7), the edge, and the two limits, by default the
/// USB's.
struct CrsConfig {
    CrsSync sync = CrsSync::usb_sof;
    uint8_t divider_log2 = 0;
    bool falling_edge = false;
    uint16_t reload = crs_reload_for(1000u);
    uint8_t felim = crs_usb_felim;
    bool autotrim = true;   ///< AUTOTRIMEN: the hardware moves TRIM (false: TRIM stays the caller's)
};

/// 12.4.6's caution and the fields' widths: RELOAD above 128 x FELIM (the
/// OUTRANGE limit), a non-zero FELIM, a divider of 0..7, a known source.
constexpr bool crs_config_ok(const CrsConfig& c) {
    return c.felim != 0u && static_cast<uint32_t>(c.reload) > 128u * c.felim && c.divider_log2 <= 7u &&
           static_cast<uint8_t>(c.sync) <= 2u;
}
static_assert(crs_felim_for(48'000u, 1750u) == 42u);
static_assert(crs_reload_for(1000u) == 47999u && crs_reload_for(32768u) == 1464u);

/// CRS_ISR as a value (12.7.3).
struct CrsStatus {
    uint16_t fecap = 0;        ///< the counter at the last SYNC: the error in HSI48 ticks
    bool below = false;        ///< FEDIR: the oscillator ran below the target
    bool sync_ok = false;      ///< SYNCOKF: error under 3 x FELIM
    bool sync_warn = false;    ///< SYNCWARNF: error 3 x FELIM or more, under 128 x FELIM
    bool expected = false;     ///< ESYNCF: the counter reached zero
    bool error = false;        ///< ERRF: the OR of the three below
    bool sync_miss = false;    ///< SYNCMISS: no SYNC by 128 x FELIM past zero
    bool sync_err = false;     ///< SYNCERR: a SYNC 128 x FELIM or more before zero
    bool trim_overflow = false;   ///< TRIMOVF: the trim hit an end of its range
};

/**
 * The block. A class template only so that its verbs - RM0481's and the
 * data sheet's facts - are refused on use where those documents were not
 * read (device_tables.hpp's crs_known); programs name it `Crs`.
 */
template <bool known = crs_known>
struct CrsOn {
    CrsOn() = delete;

    /// The bus clock and a clean block, CFGR written while the counter is
    /// stopped, then the counter and the automatic trimming on. False, with
    /// nothing written, when the HSI48 is not running or the configuration
    /// breaks crs_config_ok(); the clock is left as it was then. Setup verb,
    /// main context; waits for nothing.
    static bool start(const CrsConfig& c) {
        static_assert(known, "brio Crs: the CRS is RM0481 ch. 12's and its tolerance limit the HSI48 trimming "
                             "step of the part's data sheet (DS14258, DS14540); on this part one of the two "
                             "was not read");
        if (!crs_config_ok(c) || !Rcc::hsi48_ready()) {
            return false;
        }
        Rcc::apb1l_clock(RCC_APB1LENR_CRSEN, true);
        Rcc::apb1l_reset(RCC_APB1LRSTR_CRSRST);   // TRIM back to 32, CFGR to its reset value
        CRS->CFGR = (c.falling_edge ? CRS_CFGR_SYNCPOL : 0u) |
                    (static_cast<uint32_t>(c.sync) << CRS_CFGR_SYNCSRC_Pos) |
                    (static_cast<uint32_t>(c.divider_log2) << CRS_CFGR_SYNCDIV_Pos) |
                    (static_cast<uint32_t>(c.felim) << CRS_CFGR_FELIM_Pos) |
                    (static_cast<uint32_t>(c.reload) << CRS_CFGR_RELOAD_Pos);
        CRS->ICR = CRS_ICR_ESYNCC | CRS_ICR_ERRC | CRS_ICR_SYNCWARNC | CRS_ICR_SYNCOKC;
        CRS->CR = (CRS->CR & CRS_CR_TRIM_Msk) | (c.autotrim ? CRS_CR_AUTOTRIMEN : 0u) | CRS_CR_CEN;
        return true;
    }

    /// The counter and the trimming off, the bus clock closed. TRIM keeps
    /// its last value in the oscillator until the next reset of the block.
    static void stop() {
        static_assert(known, "brio Crs: the CRS is refused on this part (start())");
        CRS->CR = CRS->CR & ~(CRS_CR_CEN | CRS_CR_AUTOTRIMEN);
        Rcc::apb1l_clock(RCC_APB1LENR_CRSEN, false);
    }

    static bool running() { return Rcc::apb1l_clock(RCC_APB1LENR_CRSEN) && (CRS->CR & CRS_CR_CEN) != 0u; }

    /// TRIM, 0..63, 32 out of reset; a higher value is a faster oscillator.
    static uint8_t trim() { return static_cast<uint8_t>((CRS->CR & CRS_CR_TRIM_Msk) >> CRS_CR_TRIM_Pos); }

    /// The trim written by hand: only with autotrim off (AUTOTRIMEN makes
    /// TRIM read-only, 12.7.1); false then, or for a value past 63.
    static bool set_trim(uint8_t t) {
        if (t > 63u || (CRS->CR & CRS_CR_AUTOTRIMEN) != 0u) {
            return false;
        }
        CRS->CR = (CRS->CR & ~CRS_CR_TRIM_Msk) | (static_cast<uint32_t>(t) << CRS_CR_TRIM_Pos);
        return true;
    }

    /// AUTOTRIMEN alone, the counter left running: the hardware takes the
    /// trim over from where the caller left it (on), or leaves it where it
    /// stands for set_trim() (off).
    static void autotrim(bool on) {
        const uint32_t c = CRS->CR;
        CRS->CR = on ? (c | CRS_CR_AUTOTRIMEN) : (c & ~CRS_CR_AUTOTRIMEN);
    }
    static bool autotrim() { return (CRS->CR & CRS_CR_AUTOTRIMEN) != 0u; }

    /// CRS_ISR, one load.
    static CrsStatus status() {
        const uint32_t r = CRS->ISR;
        CrsStatus s;
        s.fecap = static_cast<uint16_t>((r & CRS_ISR_FECAP_Msk) >> CRS_ISR_FECAP_Pos);
        s.below = (r & CRS_ISR_FEDIR) != 0u;
        s.sync_ok = (r & CRS_ISR_SYNCOKF) != 0u;
        s.sync_warn = (r & CRS_ISR_SYNCWARNF) != 0u;
        s.expected = (r & CRS_ISR_ESYNCF) != 0u;
        s.error = (r & CRS_ISR_ERRF) != 0u;
        s.sync_miss = (r & CRS_ISR_SYNCMISS) != 0u;
        s.sync_err = (r & CRS_ISR_SYNCERR) != 0u;
        s.trim_overflow = (r & CRS_ISR_TRIMOVF) != 0u;
        return s;
    }

    /// Every flag cleared (CRS_ICR), one store: a reader that wants to see
    /// the next SYNC's verdict clears first.
    static void clear() { CRS->ICR = CRS_ICR_ESYNCC | CRS_ICR_ERRC | CRS_ICR_SYNCWARNC | CRS_ICR_SYNCOKC; }

    /// The last period's error in parts per million of the target, signed
    /// (negative: the oscillator ran slow), from FECAP and FEDIR over a
    /// period of `ratio` ticks (48000 for the USB's frames). The count
    /// resolves one tick, 20.8 ppm at 48000.
    static int32_t error_ppm(uint32_t ratio = 48'000u) {
        const CrsStatus s = status();
        const int32_t ppm = static_cast<int32_t>((static_cast<uint64_t>(s.fecap) * 1'000'000u) / ratio);
        return s.below ? -ppm : ppm;
    }

    /// A SYNC event made by software (CRS_CR.SWSYNC), for a loop run
    /// against a time base the program keeps. A read-modify-write of
    /// CRS_CR: from the context that owns the block's setup.
    static void software_sync() { CRS->CR = CRS->CR | CRS_CR_SWSYNC; }
};

using Crs = CrsOn<>;

} // namespace brio

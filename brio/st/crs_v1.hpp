/*
 * crs_v1.hpp
 *
 * ST's clock recovery system, version 1: the digital loop that trims the
 * internal 48 MHz RC oscillator, the HSI48, against a reference it is given -
 * the start-of-frame packets a USB host sends every millisecond, the LSE
 * crystal, or a pulse on a pad. It is what lets a USB device run from the HSI48
 * with no crystal: the oscillator is calibrated in the factory and wanders by
 * several per cent over temperature, where a full-speed device must hold
 * +-0.25 % (USB 2.0 table 7-9). Before the host's first frame the loop has no
 * reference and the HSI48 runs at its factory trim. `Crs` is a monostate (a
 * class of static members standing for the one block).
 *
 *     brio::Rcc::hsi48_enable(true);                  // the oscillator it trims
 *     if (!brio::Rcc::hsi48_wait_ready()) { ... }
 *     if (!brio::Crs::start({})) { ... }              // trim it to the USB's frames
 *     ...
 *     const brio::CrsStatus s = brio::Crs::status();  // what the last frame measured
 *
 * One driver for every chip that carries the four registers of this version:
 * the STM32G0B1 and G0C1 (RM0444 ch. 6), the STM32G4 (RM0440 ch. 8) and the
 * STM32H5 (RM0481 ch. 12). Sections are cited here from RM0481; the other two
 * manuals number theirs 6.n and 8.n. What the chip decides around the block -
 * its address, its clock gate, how many bits TRIM has, how much a step of it
 * moves the oscillator - comes from the chip's table, the parameter `C`
 * (CrsV1Chip); a program includes its family's crs.hpp, which gives the driver
 * the name Crs.
 *
 * Who calls what. start() and stop() are setup verbs, main context: start()
 * opens the block's bus clock with an unguarded read-modify-write of a register
 * other drivers' gates share, and waits for nothing. The readbacks (trim(),
 * status(), error_ppm()) are single loads, legal from any context; clear() is a
 * single store; software_sync(), autotrim() and set_trim() are
 * read-modify-writes of CRS_CR, setup verbs of one context (main), never mixed
 * with each other from a handler. Nothing here masks interrupts, and the
 * block's interrupt is not used: the loop runs in hardware with no CPU action
 * at all (12.2, "automatic oscillator trimming capability with no need of CPU
 * action").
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
 *    trimming step in ticks, and with the typical step the loop steps on
 *    noise: with the trim still the measured error swings by up to 55 ticks
 *    peak to peak over a hundred SYNCs (an STM32H562 behind the bench's hubs,
 *    docs/st/crs_v1.md), around a mean that is up to half a step off. The
 *    chapter's own remedy is to raise FELIM ("the hysteresis can be increased
 *    by slightly increasing the FELIM value"). crs_usb_felim_for() is half the
 *    MAXIMUM step of the part's data sheet, so that the loop cannot ping-pong
 *    between two trims on any part it covers, plus 30 for that swing; the
 *    chip's table checks it under the 120 ticks that are full speed's 2500
 *    ppm. CFGR's reset value, 34, is a 0.14 % step: "the trimming step size
 *    depends upon the product, check the datasheet".
 * The caution of 12.4.6 - RELOAD must exceed 128 x FELIM - is checked by
 * crs_config_ok() and start() refuses a configuration that breaks it.
 *
 * Facts that shape the code:
 *  - the HSI48 is the RCC's and must run before the loop has anything to trim;
 *    start() checks it and answers false otherwise, never starting the
 *    oscillator behind the caller's back;
 *  - in Stop the CRS's registers freeze and the loop stops until "the HSI48
 *    oscillator is restarted" (table 128): after one the caller starts the
 *    HSI48 again, and the loop resumes at the TRIM it froze with;
 *  - the SYNC input is filtered (two-of-three at 48 MHz) and its source
 *    selected by SYNCSRC. The pad's alternate function is the caller's:
 *    CrsSync::pad selects the input and nothing configures a pin here.
 *
 * Not built, each with its reason (docs/st/crs_v1.md): the interrupts
 * (ESYNC, SYNCOK, SYNCWARN, ERR) - the loop needs no CPU and every flag is
 * readable; a manual trimming loop in software - the hardware's is the
 * one this block is for.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/chip.hpp"
#include "st/regs/crs_v1.hpp"
#include "util/register.hpp"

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
/// oscillator ticks, rounded up. 42 for the USB's 48000 and a
/// step of 1750 ppm.
constexpr uint8_t crs_felim_for(uint32_t ratio, uint32_t step_ppm) {
    return static_cast<uint8_t>((static_cast<uint64_t>(ratio) * step_ppm + 1'999'999u) / 2'000'000u);
}

/// The swing of a SYNC's measured error, in ticks either side of the middle
/// of its range, over a hundred SYNCs: 55 ticks peak to peak at the most, on
/// two STM32H562 boards behind the bench's hubs (docs/st/crs_v1.md), so 28
/// either side, rounded up. The program's own host may be quieter or not.
inline constexpr uint32_t crs_usb_noise_ticks = 30u;
/// The tolerance limit against the USB's frames for an oscillator whose
/// trimming step is at most `step_max_ppm`: half that step and the noise.
constexpr uint8_t crs_usb_felim_for(uint32_t step_max_ppm) {
    return static_cast<uint8_t>(crs_felim_for(48'000u, step_max_ppm) + crs_usb_noise_ticks);
}
/// Full speed's 0.25 % (USB 2.0 7.1.11) in ticks of 48000, and the 500 ns a
/// host's 1 ms frame may be off (7.1.12): the loop follows the host, so its
/// limit and the host's own error must stay under the first together, which
/// the chip's table checks. The specification was not on the desk.
inline constexpr uint32_t crs_usb_limit_ticks = 120u;
inline constexpr uint32_t crs_usb_frame_ticks = 24u;

/// What start() writes into CFGR: the source, the divider (a power of two,
/// 2^divider_log2, 0..7), the edge, and the two limits, by default the
/// USB's. `usb_felim` is the chip's; a family names this type CrsConfig.
template <uint8_t usb_felim>
struct CrsConfigOf {
    CrsSync sync = CrsSync::usb_sof;
    uint8_t divider_log2 = 0;
    bool falling_edge = false;
    uint16_t reload = crs_reload_for(1000u);
    uint8_t felim = usb_felim;
    bool autotrim = true;   ///< AUTOTRIMEN: the hardware moves TRIM (false: TRIM stays the caller's)
};

/// 12.4.6's caution and the fields' widths: RELOAD above 128 x FELIM (the
/// OUTRANGE limit), a non-zero FELIM, a divider of 0..7, a known source.
template <uint8_t usb_felim>
constexpr bool crs_config_ok(const CrsConfigOf<usb_felim>& c) {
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

/// What the driver asks of a chip beside StChip.
template <typename C>
concept CrsV1Chip = StChip<C> && requires(bool on) {
    /// The registers: CrsV1RegsOf the width of this chip's TRIM.
    typename C::Regs;
    { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    /// Its bus clock gate, written and read, and its reset pulse.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    C::reset();
    /// Whether the HSI48 runs.
    { C::oscillator_ready() } -> std::same_as<bool>;
    /// The largest step TRIM moves the HSI48 by, in ppm of 48 MHz, as the
    /// part's data sheet gives it.
    { C::trim_step_max_ppm } -> std::convertible_to<uint32_t>;
};

/// The block: a family's Crs.
template <CrsV1Chip C>
struct CrsV1 {
    CrsV1() = delete;

    using Chip = C;
    using Regs = typename C::Regs;
    using Cr = typename Regs::Cr;
    using Cfgr = typename Regs::Cfgr;
    using Isr = typename Regs::Isr;
    using Icr = typename Regs::Icr;
    using Config = CrsConfigOf<crs_usb_felim_for(C::trim_step_max_ppm)>;

    /// TRIM's top; it stands at trim_middle out of reset.
    static constexpr uint8_t trim_max = static_cast<uint8_t>(Cr::trim.in(Cr::trim.mask));
    static constexpr uint8_t trim_middle = static_cast<uint8_t>(Cr::trim.in(Cr::reg.reset));

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }

    /// The bus clock and a clean block, CFGR written while the counter is
    /// stopped, then the counter and the automatic trimming on. False, with
    /// nothing written, when the HSI48 is not running or the configuration
    /// breaks crs_config_ok(); the clock is left as it was then. Setup verb,
    /// main context; waits for nothing.
    static bool start(const Config& c) {
        if (!crs_config_ok(c) || !C::oscillator_ready()) {
            return false;
        }
        C::bus_clock(true);
        C::reset();   // TRIM back to its middle, CFGR to its reset value
        auto& r = regs();
        r.CFGR = (c.falling_edge ? Cfgr::syncpol.mask : 0u) | Cfgr::syncsrc.of(static_cast<uint32_t>(c.sync)) |
                 Cfgr::syncdiv.of(c.divider_log2) | Cfgr::felim.of(c.felim) | Cfgr::reload.of(c.reload);
        r.CR = Cr::reg.reset | (c.autotrim ? Cr::autotrimen.mask : 0u) | Cr::cen;
        return true;
    }

    /// The counter and the trimming off, the bus clock closed. TRIM keeps
    /// its last value in the oscillator until the next reset of the block.
    static void stop() {
        regs().CR = regs().CR & ~(Cr::cen | Cr::autotrimen);
        C::bus_clock(false);
    }

    static bool running() { return C::bus_clock() && (regs().CR & Cr::cen) != 0u; }

    /// TRIM, 0..trim_max; a higher value is a faster oscillator.
    static uint8_t trim() { return static_cast<uint8_t>(Cr::trim.in(regs().CR)); }

    /// The trim written by hand: only with autotrim off (AUTOTRIMEN makes
    /// TRIM read-only, 12.7.1); false then, or for a value past trim_max.
    static bool set_trim(uint8_t t) {
        const uint32_t cr = regs().CR;
        if (t > trim_max || (cr & Cr::autotrimen) != 0u) {
            return false;
        }
        regs().CR = (cr & ~Cr::trim) | Cr::trim.of(t);
        return true;
    }

    /// AUTOTRIMEN alone, the counter left running: the hardware takes the
    /// trim over from where the caller left it (on), or leaves it where it
    /// stands for set_trim() (off).
    static void autotrim(bool on) {
        const uint32_t c = regs().CR;
        regs().CR = on ? (c | Cr::autotrimen) : (c & ~Cr::autotrimen);
    }
    static bool autotrim() { return (regs().CR & Cr::autotrimen) != 0u; }

    /// CRS_ISR, one load.
    static CrsStatus status() {
        const uint32_t r = regs().ISR;
        CrsStatus s;
        s.fecap = static_cast<uint16_t>(Isr::fecap.in(r));
        s.below = (r & Isr::fedir) != 0u;
        s.sync_ok = (r & Isr::syncokf) != 0u;
        s.sync_warn = (r & Isr::syncwarnf) != 0u;
        s.expected = (r & Isr::esyncf) != 0u;
        s.error = (r & Isr::errf) != 0u;
        s.sync_miss = (r & Isr::syncmiss) != 0u;
        s.sync_err = (r & Isr::syncerr) != 0u;
        s.trim_overflow = (r & Isr::trimovf) != 0u;
        return s;
    }

    /// Every flag cleared (CRS_ICR), one store: a reader that wants to see
    /// the next SYNC's verdict clears first.
    static void clear() { regs().ICR = Icr::all; }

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
    static void software_sync() { regs().CR = regs().CR | Cr::swsync; }
};

} // namespace brio

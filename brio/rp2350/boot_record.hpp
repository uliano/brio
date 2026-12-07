/*
 * boot_record.hpp
 *
 * The RP2350's boot record decoded into util/reset_cause.hpp's
 * vocabulary: what rp2350/reset.hpp reads at the image's start
 * (POWMAN's CHIP_RESET latches grouped by what they say of the supply,
 * WATCHDOG.REASON's two bits and a two-word mark in .noinit), as plain
 * values, and the one function that turns them into a BootCause. It
 * includes nothing of the chip, so the decode is a table the host test
 * walks (test/test_boot_cause) as well as the function Reset::boot_cause()
 * runs; the reading of the registers, and why each one says what it says
 * (datasheet 6.4, 7.3, table 560, 12.9), is reset.hpp's.
 */

#pragma once

#include "util/reset_cause.hpp"

namespace brio {

/// What the image's start found: CHIP_RESET's latches by kind, the
/// watchdog's two reasons and whether the .noinit mark stood whole. A
/// latch that keeps the supply and names nothing below (HAD_SWCORE_PD,
/// HAD_GLITCH_DETECT) has no field: it reads as no latch.
struct Rp2350BootRecord {
    bool power_on = false;         ///< HAD_POR
    bool brown_out = false;        ///< HAD_BOR
    bool run_pin = false;          ///< HAD_RUN_LOW
    bool debugger = false;         ///< HAD_DP_RESET_REQ, HAD_RESCUE or HAD_HZD_SYS_RESET_REQ
    bool chip_watchdog = false;    ///< one of the four HAD_WATCHDOG_*
    bool watchdog_timer = false;   ///< WATCHDOG.REASON.TIMER
    bool watchdog_force = false;   ///< WATCHDOG.REASON.FORCE: Reset::software()
    bool marked = false;           ///< the .noinit mark found whole
};

/// The map rp2350/reset.hpp's Reset::boot_cause() states: a watchdog
/// reason is warm whatever else stands; otherwise the chip-level latch,
/// the supply's two first, and a supply latch with the mark whole is an
/// earlier event's - a restart after it that set no latch, `other`.
constexpr BootCause rp2350_boot_cause(const Rp2350BootRecord& r) {
    if (r.watchdog_timer) {
        return BootCause::watchdog;
    }
    if (r.watchdog_force) {
        return BootCause::software;
    }
    if (r.power_on || r.brown_out) {
        if (r.marked) {
            return BootCause::other;
        }
        return r.power_on ? BootCause::power_on : BootCause::brown_out;
    }
    if (r.run_pin) {
        return BootCause::pin;
    }
    if (r.debugger) {
        return BootCause::debugger;
    }
    return r.chip_watchdog ? BootCause::watchdog : BootCause::other;
}

} // namespace brio

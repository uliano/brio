/*
 * boot_record.hpp
 *
 * The RP2040's boot record decoded into util/reset_cause.hpp's
 * vocabulary: what rp2040/reset.hpp reads at the image's start
 * (CHIP_RESET's three latches, WATCHDOG.REASON's two bits and a two-word
 * mark in .noinit), as plain values, and the one function that turns
 * them into a BootCause. It includes nothing of the chip, so the decode
 * is a table the host test walks (test/test_boot_cause) as well as the
 * function Reset::boot_cause() runs; the reading of the registers, and
 * why each one says what it says (datasheet 2.12.7, 2.13, 4.7), is
 * reset.hpp's.
 */

#pragma once

#include "util/reset_cause.hpp"

namespace brio {

/// What the image's start found: the chip-level latches, the watchdog's
/// two reasons and whether the .noinit mark stood whole.
struct Rp2040BootRecord {
    bool power_on = false;         ///< CHIP_RESET.HAD_POR: a power-on or a brown-out
    bool run_pin = false;          ///< CHIP_RESET.HAD_RUN
    bool rescue = false;           ///< CHIP_RESET.HAD_PSM_RESTART: the rescue debug port
    bool watchdog_timer = false;   ///< WATCHDOG.REASON.TIMER
    bool watchdog_force = false;   ///< WATCHDOG.REASON.FORCE: Reset::software()
    bool marked = false;           ///< the .noinit mark found whole
};

/// The map rp2040/reset.hpp's Reset::boot_cause() states: a watchdog
/// reason is warm whatever else stands, the RUN pin and the rescue port
/// keep the supply, HAD_POR is cold only with the mark lost, and nothing
/// at all is `other`.
constexpr BootCause rp2040_boot_cause(const Rp2040BootRecord& r) {
    if (r.watchdog_timer) {
        return BootCause::watchdog;
    }
    if (r.watchdog_force) {
        return BootCause::software;
    }
    if (r.run_pin) {
        return BootCause::pin;
    }
    if (r.rescue) {
        return BootCause::debugger;
    }
    return r.power_on && !r.marked ? BootCause::power_on : BootCause::other;
}

} // namespace brio

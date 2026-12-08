/*
 * boot_record.hpp
 *
 * The CH32V203's and the CH32V303's boot record decoded into
 * util/reset_cause.hpp's vocabulary: what ch32vx03/reset.hpp reads at the
 * image's start (RCC_RSTSCKR's reset flags, PWR_CSR.SBF and a two-word
 * mark in .noinit), as plain values, and the one function that turns them
 * into a BootCause. It includes nothing of the chip, so the decode is a
 * table the host test walks (test/test_boot_cause) as well as the function
 * Reset::boot_cause() runs; why each register says what it says (RM 3.2,
 * 3.4.10, 2.4.2) is reset.hpp's.
 */

#pragma once

#include "util/reset_cause.hpp"

namespace brio {

/// What the image's start found: each RCC_RSTSCKR flag the decode tells
/// apart (the two watchdogs' as one), the Standby flag, and whether the
/// .noinit mark stood whole.
struct Ch32vx03BootRecord {
    bool watchdog = false;    ///< IWDGRSTF or WWDGRSTF
    bool software = false;    ///< SFTRSTF: PFIC_CFGR.RSTSYS
    bool low_power = false;   ///< LPWRRSTF: a Standby or Stop entry the option bytes turn into a reset
    bool power = false;       ///< PORRSTF: a power-on, a power-down, and a Standby's exit
    bool pin = false;         ///< PINRSTF: the pin, and beside PORRSTF after every power reset
    bool standby = false;     ///< PWR_CSR.SBF: a Standby since the last power-on or CSBF
    bool marked = false;      ///< the .noinit mark found whole
};

/// The map ch32vx03/reset.hpp's Reset::boot_cause() states, row by row: a
/// watchdog, the software reset, a low-power reset or a Standby since the
/// last power-on are warm whatever else stands; PORRSTF is cold only with
/// the mark lost (a system reset keeps SRAM, so the mark of an earlier run
/// survives every reset but a power reset); PINRSTF alone is the pin;
/// nothing at all is `other`.
constexpr BootCause ch32vx03_boot_cause(const Ch32vx03BootRecord& r) {
    if (r.watchdog) {
        return BootCause::watchdog;
    }
    if (r.software) {
        return BootCause::software;
    }
    if (r.low_power || r.standby) {
        return BootCause::other;
    }
    if (r.power) {
        return r.marked ? BootCause::pin : BootCause::power_on;
    }
    return r.pin ? BootCause::pin : BootCause::other;
}

} // namespace brio

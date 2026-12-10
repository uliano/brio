/*
 * boot_record.hpp
 *
 * The STM32F4's boot record decoded into util/reset_cause.hpp's
 * vocabulary: what stm32f4/reset.hpp reads at the image's start (the
 * RCC's reset flags, PWR_CSR.SBF and a two-word mark in .noinit), as
 * plain values, and the one function that turns them into a BootCause.
 * It includes nothing of the chip, so the decode is a table the host test
 * walks (test/test_boot_cause) as well as the function Reset::boot_cause()
 * runs; the reading of the registers, and why each one says what it says
 * (RM0383 6.1.2, 6.3.18, 5.4.2), is reset.hpp's.
 */

#pragma once

#include "util/reset_cause.hpp"

namespace brio {

/// What the image's start found: each RCC_CSR flag that the decode tells
/// apart (the two watchdogs' as one), the Standby flag and whether the
/// .noinit mark stood whole.
struct Stm32f4BootRecord {
    bool watchdog = false;    ///< IWDGRSTF or WWDGRSTF
    bool software = false;    ///< SFTRSTF: the core's SYSRESETREQ
    bool low_power = false;   ///< LPWRRSTF: a Stop or Standby entry the option bytes turn into a reset
    bool power_on = false;    ///< PORRSTF: a power-on or power-down reset
    bool brown_out = false;   ///< BORRSTF: a brown-out, and every power-on beside PORRSTF
    bool pin = false;         ///< PINRSTF: the pin, and beside every internal source
    bool standby = false;     ///< PWR_CSR.SBF: a Standby since the last power-on or CSBF
    bool marked = false;      ///< the .noinit mark found whole
};

/// The map stm32f4/reset.hpp's Reset::boot_cause() states, row by row: a
/// watchdog, the software reset, a low-power reset or a Standby since the
/// last power-on are warm whatever else stands; PORRSTF is a power-on and
/// BORRSTF without it a brown-out, each cold only with the mark lost; with
/// the mark whole either is the history of an earlier supply event and the
/// boot a reset after it that added nothing but PINRSTF; PINRSTF alone is
/// the pin; nothing at all is `other`.
constexpr BootCause stm32f4_boot_cause(const Stm32f4BootRecord& r) {
    if (r.watchdog) {
        return BootCause::watchdog;
    }
    if (r.software) {
        return BootCause::software;
    }
    if (r.low_power || r.standby) {
        return BootCause::other;
    }
    if (r.power_on || r.brown_out) {
        if (r.marked) {
            return BootCause::pin;
        }
        return r.power_on ? BootCause::power_on : BootCause::brown_out;
    }
    return r.pin ? BootCause::pin : BootCause::other;
}

} // namespace brio

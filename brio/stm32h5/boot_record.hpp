/*
 * boot_record.hpp
 *
 * The STM32H5's boot record decoded into util/reset_cause.hpp's
 * vocabulary: what stm32h5/reset.hpp reads at the image's start (the
 * RCC's reset flags, PWR_PMSR.SBF, a two-word mark in .noinit and the
 * option byte that says whether a system reset keeps SRAM1), as plain
 * values, and the one function that turns them into a BootCause. It
 * includes nothing of the chip, so the decode is a table the host test
 * walks (test/test_boot_cause) as well as the function Reset::boot_cause()
 * runs; the reading of the registers, and why each one says what it says
 * (RM0481 11.3, 11.8.46, 10.8.6, 10.11.4, 7.11.23), is reset.hpp's.
 */

#pragma once

#include "util/reset_cause.hpp"

namespace brio {

/// What the image's start found: each RCC_RSR flag that the decode tells
/// apart (the two watchdogs' as one), the Standby flag, whether the
/// .noinit mark stood whole, and whether a system reset keeps SRAM1 on
/// this part (the option byte read where its manual was read, false
/// otherwise).
struct Stm32h5BootRecord {
    bool watchdog = false;     ///< IWDGRSTF or WWDGRSTF
    bool software = false;     ///< SFTRSTF: the core's SYSRESETREQ
    bool low_power = false;    ///< LPWRRSTF: a Stop or Standby entry the option bytes turn into a reset
    bool brownout = false;     ///< BORRSTF: a brown-out, and every power-on
    bool pin = false;          ///< PINRSTF: the pin, and beside every other source
    bool standby = false;      ///< PWR_PMSR.SBF: a Standby since the last power-on or CSSF
    bool marked = false;       ///< the .noinit mark found whole
    bool sram1_kept = false;   ///< FLASH_OPTSR2_CUR.SRAM1_3_RST set: a system reset keeps SRAM1
};

/// The map stm32h5/reset.hpp's Reset::boot_cause() states, row by row:
/// a watchdog, the software reset, a low-power reset or a Standby since
/// the last power-on are warm whatever else stands; BORRSTF is cold only
/// with the mark lost where a system reset would have kept it; PINRSTF
/// alone is the pin; nothing at all is `other`.
constexpr BootCause stm32h5_boot_cause(const Stm32h5BootRecord& r) {
    if (r.watchdog) {
        return BootCause::watchdog;
    }
    if (r.software) {
        return BootCause::software;
    }
    if (r.low_power || r.standby) {
        return BootCause::other;
    }
    if (r.brownout) {
        return !r.marked && r.sram1_kept ? BootCause::power_on : BootCause::pin;
    }
    return r.pin ? BootCause::pin : BootCause::other;
}

} // namespace brio

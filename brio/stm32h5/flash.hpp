/*
 * flash.hpp
 *
 * The STM32H5 flash's read side (RM0481 7.3.4): the number of wait states
 * a read of the flash takes at the system clock's rate, and the prefetch.
 * A program does not call these: the clock task (stm32h5/clock.hpp) sets
 * both whenever it changes the rate, and a suite reads them back. The
 * programming and erasing side - the NV stack's medium - is not here: it
 * waits for the review of the NV stack as a whole
 * (docs/stm32h5/README.md).
 *
 * Who calls what. set() and prefetch(bool) are setup verbs of the main
 * context, called by the clock task between the steps 7.3.4 orders; they
 * write FLASH_ACR and read it back, with no guard: nothing else writes the
 * register. The reads are single loads, legal from any context.
 *
 * The facts that shape it (RM0481 7.3.4, 7.11.1):
 *  - LATENCY is the number of wait states of a flash read, chosen by the
 *    AHB clock's rate and the regulator's voltage scale (table 48 - the
 *    bands live in stm32h5/device_tables.hpp's ladder). No hardware check
 *    exists: a latency too short for the rate is a wrong read, so the
 *    clock raises it BEFORE a rate rises and lowers it AFTER a rate falls,
 *    and each write is read back before the clock moves (7.3.4's two
 *    sequences);
 *  - WRHIGHFREQ is the delay between the flash's signals during
 *    programming, and table 48 ties it to the same bands: 00 for 0 and 1
 *    wait states, 01 for 2 and 3, 10 for 4 and 5. It is written with the
 *    latency, so a later programming operation finds it right;
 *  - out of reset FLASH_ACR is 0x13: LATENCY 3, WRHIGHFREQ 01 - read on
 *    both bench chips;
 *  - PRFTEN, the prefetch, reads the next sequential flash line while the
 *    instruction cache fills the current one, and "must be set only if at
 *    least one wait state is needed" (7.3.4) - so set() decides it from
 *    the latency it writes. What it buys is measured beside the cache's
 *    effect (docs/stm32h5/clock.md).
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

namespace brio {

/// FLASH_ACR's read side as a monostate resource.
struct FlashLatency {
    FlashLatency() = delete;

    /// The largest LATENCY table 48 uses (5 wait states, six flash clock
    /// cycles a read): enough at every rate of every scale.
    static constexpr uint8_t max_wait_states = 5;

    /// Table 48's WRHIGHFREQ for a latency.
    static constexpr uint8_t wrhighfreq_for(uint8_t ws) {
        return ws <= 1u ? 0u : (ws <= 3u ? 1u : 2u);
    }

    /// The wait states in force.
    static uint8_t wait_states() {
        return static_cast<uint8_t>((FLASH->ACR & FLASH_ACR_LATENCY_Msk) >> FLASH_ACR_LATENCY_Pos);
    }

    /// Write LATENCY, its WRHIGHFREQ and the prefetch (on for one wait
    /// state or more), then read the register back: false when the
    /// readback disagrees (or `ws` is above max_wait_states), and the rate
    /// must then not rise.
    static bool set(uint8_t ws) {
        if (ws > max_wait_states) {
            return false;
        }
        const uint32_t v = (FLASH->ACR & ~(FLASH_ACR_LATENCY_Msk | FLASH_ACR_WRHIGHFREQ_Msk | FLASH_ACR_PRFTEN_Msk)) |
                           (static_cast<uint32_t>(ws) << FLASH_ACR_LATENCY_Pos) |
                           (static_cast<uint32_t>(wrhighfreq_for(ws)) << FLASH_ACR_WRHIGHFREQ_Pos) |
                           (ws != 0u ? FLASH_ACR_PRFTEN : 0u);
        FLASH->ACR = v;
        return FLASH->ACR == v;
    }

    /// The prefetch alone, for a measurement that wants it off (or on
    /// again); 7.11.1 asks for the readback, which is the answer.
    static bool prefetch(bool on) {
        const uint32_t v = on ? (FLASH->ACR | FLASH_ACR_PRFTEN) : (FLASH->ACR & ~FLASH_ACR_PRFTEN);
        FLASH->ACR = v;
        return FLASH->ACR == v;
    }
    static bool prefetch() { return (FLASH->ACR & FLASH_ACR_PRFTEN) != 0u; }

    /// WRHIGHFREQ in force (table 48's programming delay code).
    static uint8_t wrhighfreq() {
        return static_cast<uint8_t>((FLASH->ACR & FLASH_ACR_WRHIGHFREQ_Msk) >> FLASH_ACR_WRHIGHFREQ_Pos);
    }
};

/// The device electronic signature (RM0481 ch. 67) and the device's
/// identity code: the 96-bit unique ID at UID_BASE (67.1), the flash size
/// in Kbytes at FLASHSIZE_BASE (67.2) and the package code at
/// PACKAGE_BASE (67.3), all in the flash's read-only area, which the
/// device header locates. Read-only by nature, single loads, any context.
///
/// THE CACHE AND THE READ-ONLY AREA: RM0481 7.3.3 asks for the OTP and
/// read-only areas to be made non-cacheable through the MPU, "by default,
/// all the AHB memory range is cacheable" - and a cacheable DEBUG read of
/// this area fails while the instruction cache is on (measured, the reason
/// the bench's OpenOCD is patched). What a CPU read does there is
/// docs/stm32h5/clock.md's finding; these readers are what measured it.
struct DeviceUid {
    uint32_t word[3];

    static DeviceUid read() {
        const volatile uint32_t* p = reinterpret_cast<const volatile uint32_t*>(UID_BASE);
        return DeviceUid{{p[0], p[1], p[2]}};
    }
};

/// FLASH_SIZE (67.2): the device's flash in Kbytes (0x400 = 1 Mbyte).
inline uint16_t flash_size_kbytes() {
    return *reinterpret_cast<const volatile uint16_t*>(FLASHSIZE_BASE);
}

/// PKG (67.3): the package code (0 the LQFP64, 2 the LQFP100, 5 the
/// LQFP48; stm32h5/device_tables.hpp's package_code()).
inline uint8_t package_register() {
    return static_cast<uint8_t>(*reinterpret_cast<const volatile uint16_t*>(PACKAGE_BASE) & 0x3Fu);
}

/// DBGMCU_IDCODE (RM0481 66.12.4): DEV_ID names the die class (0x484 the
/// H562/H563/H573, 0x478 the H523/H533), REV_ID the silicon revision the
/// errata sheet keys on (ES0565: 0x1007 = revision X; ES0621: 0x1000 =
/// revision A).
struct DeviceIdcode {
    uint16_t dev_id;
    uint16_t rev_id;

    static DeviceIdcode read() {
        const uint32_t v = DBGMCU->IDCODE;
        return DeviceIdcode{static_cast<uint16_t>(v & DBGMCU_IDCODE_DEV_ID_Msk),
                            static_cast<uint16_t>((v & DBGMCU_IDCODE_REV_ID_Msk) >> DBGMCU_IDCODE_REV_ID_Pos)};
    }
};

} // namespace brio

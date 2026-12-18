/*
 * flash.hpp
 *
 * The STM32G4's flash read interface (RM0440 3.3.3 and 3.3.4 for the
 * category 3 parts; the same FLASH_ACR in chapters 4 and 5 for categories
 * 4 and 2): how many wait states a read takes at a rate, and the three
 * things in front of the array that hide them - the prefetch, the
 * instruction cache and the data cache. A program meets it through the
 * clock task, which sets the wait states for its rate and the fetch to
 * its defaults (stm32g4/clock.hpp); it calls FlashAccel::fetch() itself
 * only to leave one of the three off, after the clock's init():
 *
 *     using SysClock = brio::Clock<brio::ClockSource::hsi, 16'000'000>;   // or the board file's
 *     if (!SysClock::init()) { for (;;) {} }
 *     brio::FlashAccel::fetch({.prefetch = false});   // the caches on, the prefetch off
 *
 * Everything here is main-context setup: nothing masks interrupts, and
 * the one wait (the readback of a latency write, 3.3.3 step 2) is bounded.
 *
 * THE WAIT STATES (3.3.3, table 9). A read of the array takes LATENCY + 1
 * HCLK cycles, and the latency a rate needs depends on the core voltage
 * range: up to 34, 68, 102, 136 and 170 MHz for 0..4 wait states in range
 * 1 boost, 30, 60, 90, 120 and 150 MHz in range 1 normal, 12, 24 and 26
 * MHz for 0..2 in range 2. Reset leaves 1 wait state at 16 MHz. A rate
 * going up sets the latency first and reads it back; a rate going down
 * switches first and lowers the latency after (3.3.3's two sequences,
 * which the clock task follows).
 *
 * THE FETCH (3.3.4). The array gives 64 bits a read on a part whose
 * option bit DBANK is set (two banks) and 128 bits with it clear (one
 * bank): two or four 32-bit instructions, four or eight 16-bit ones. In
 * front of it:
 *  - the PREFETCH (PRFTEN, off at reset) reads the next sequential line
 *    while the core executes the current one; the manual calls it useful
 *    from one wait state up;
 *  - the INSTRUCTION CACHE (ICEN, on at reset): 32 lines of 4 x 64 bits
 *    (dual bank) or 2 x 128 bits (single bank), what a loop runs from;
 *  - the DATA CACHE (DCEN, on at reset): 8 lines for the literals and
 *    constants the core reads over the D-bus; the DMA does not use it.
 * The clock task turns all three on: a branch target found in the cache
 * costs no wait state, and a straight run behind 4 wait states without
 * the prefetch waits for every line. What each costs and buys on the
 * bench chip is the platform suite's letter i (docs/stm32g4/clock.md,
 * "Bench findings", "The fetch at 170 MHz"). A cache is RESET (ICRST, DCRST) only while it
 * is off, as 3.3.4 requires, and fetch() resets one it switches off, so
 * that switching it on again starts from no stale line.
 *
 * Not here: the flash's program and erase (no driver on this stratum),
 * and with it ES0430 2.2.2 - the data cache may be corrupted by a read
 * during a write to the other bank, cured by disabling and resetting the
 * data cache around the write: the job of the write driver when it exists
 * (docs/stm32g4/clock.md, "Not covered yet").
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

namespace brio {

/// The core voltage range a rate runs in (RM0440 6.1.5): range 1 boost
/// (up to 170 MHz), range 1 normal (up to 150, the reset state), range 2
/// (up to 26).
enum class PowerRegime : uint8_t { range1_boost, range1, range2 };

/// The wait states a read needs at `hclk` in `regime` (table 9); 0xFF
/// above the range's ceiling.
constexpr uint8_t flash_wait_states_for(uint32_t hclk, PowerRegime regime) {
    constexpr uint32_t boost[] = {34'000'000u, 68'000'000u, 102'000'000u, 136'000'000u, 170'000'000u};
    constexpr uint32_t normal[] = {30'000'000u, 60'000'000u, 90'000'000u, 120'000'000u, 150'000'000u};
    constexpr uint32_t low[] = {12'000'000u, 24'000'000u, 26'000'000u};
    const uint32_t* band = regime == PowerRegime::range1_boost ? boost : (regime == PowerRegime::range1 ? normal : low);
    const uint8_t n = regime == PowerRegime::range2 ? 3u : 5u;
    for (uint8_t ws = 0; ws < n; ++ws) {
        if (hclk <= band[ws]) {
            return ws;
        }
    }
    return 0xFFu;
}

/// The latency in FLASH_ACR.
struct FlashWaitStates {
    FlashWaitStates() = delete;

    /// Write LATENCY and read it back (3.3.3 step 2): false when the
    /// readback disagrees within a bounded number of reads.
    static bool set(uint8_t ws) {
        FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | (static_cast<uint32_t>(ws) << FLASH_ACR_LATENCY_Pos);
        for (uint32_t i = 0; i < 16u; ++i) {
            if (get() == ws) {
                return true;
            }
        }
        return false;
    }
    static uint8_t get() { return static_cast<uint8_t>((FLASH->ACR & FLASH_ACR_LATENCY) >> FLASH_ACR_LATENCY_Pos); }
};

/// The three fetch aids, each on or off. The defaults are the clock
/// task's: all three on.
struct FlashFetch {
    bool prefetch = true;
    bool icache = true;
    bool dcache = true;
};

struct FlashAccel {
    FlashAccel() = delete;

    /// Set the three aids as named. A cache switched off is reset (its
    /// RST bit pulsed while EN is clear, 3.3.4), so that switching it on
    /// later starts empty.
    static void fetch(FlashFetch f) {
        uint32_t acr = FLASH->ACR;
        if (!f.icache) {
            acr &= ~FLASH_ACR_ICEN;
        }
        if (!f.dcache) {
            acr &= ~FLASH_ACR_DCEN;
        }
        FLASH->ACR = acr;
        const uint32_t rst = (f.icache ? 0u : FLASH_ACR_ICRST) | (f.dcache ? 0u : FLASH_ACR_DCRST);
        if (rst != 0u) {
            FLASH->ACR = acr | rst;
            FLASH->ACR = acr;
        }
        if (f.prefetch) {
            acr |= FLASH_ACR_PRFTEN;
        } else {
            acr &= ~FLASH_ACR_PRFTEN;
        }
        if (f.icache) {
            acr |= FLASH_ACR_ICEN;
        }
        if (f.dcache) {
            acr |= FLASH_ACR_DCEN;
        }
        FLASH->ACR = acr;
    }

    /// The three aids as FLASH_ACR holds them now.
    static FlashFetch fetch() {
        const uint32_t acr = FLASH->ACR;
        return {.prefetch = (acr & FLASH_ACR_PRFTEN) != 0u,
                .icache = (acr & FLASH_ACR_ICEN) != 0u,
                .dcache = (acr & FLASH_ACR_DCEN) != 0u};
    }
};

// ---- the device's signature (RM0440 ch. 48, 47.6.1) ------------------------------

/// The 96-bit unique device ID (48.1), factory-programmed.
struct DeviceUid {
    uint32_t word[3];

    static DeviceUid read() {
        const volatile uint32_t* p = reinterpret_cast<const volatile uint32_t*>(UID_BASE);
        return DeviceUid{{p[0], p[1], p[2]}};
    }
};

/// FLASH_SIZE (48.2): the device's flash in Kbytes.
inline uint16_t flash_size_kbytes() { return *reinterpret_cast<const volatile uint16_t*>(FLASHSIZE_BASE); }

/// PKG[4:0] (48.3): the package code (stm32g4/device_tables.hpp's
/// package_code()).
inline uint8_t package_register() {
    return static_cast<uint8_t>(*reinterpret_cast<const volatile uint16_t*>(PACKAGE_BASE) & 0x1Fu);
}

/// DBGMCU_IDCODE (47.6.1): DEV_ID names the category (0x468, 0x469,
/// 0x479), REV_ID the silicon revision the errata sheet keys on (ES0430:
/// 0x2003 = revision X).
struct DeviceIdcode {
    uint16_t dev_id;
    uint16_t rev_id;

    static DeviceIdcode read() {
        const uint32_t v = DBGMCU->IDCODE;
        return DeviceIdcode{static_cast<uint16_t>(v & DBGMCU_IDCODE_DEV_ID_Msk),
                            static_cast<uint16_t>((v & DBGMCU_IDCODE_REV_ID_Msk) >> DBGMCU_IDCODE_REV_ID_Pos)};
    }
};

/// FLASH_OPTR (3.7.8 for category 3): the user option bytes as loaded at
/// the last option-byte load - DBANK, SRAM_PE, CCMSRAM_RST, nSWBOOT0 and
/// the rest, which the crt and the linker script take into account.
inline uint32_t option_register() { return FLASH->OPTR; }

} // namespace brio

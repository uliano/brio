/*
 * icache.hpp
 *
 * The STM32H5's instruction cache (ICACHE, RM0481 ch. 8): the 8-Kbyte
 * cache between the Cortex-M33's code bus and the flash, which turns a
 * fetch that would cost the flash's wait states into a zero-wait hit. It
 * is part of what the platform offers: the clock task enables it after
 * every rate change unless the program asks for it off
 * (`SysClock::init(brio::IcacheMode::off)`, stm32h5/clock.hpp), so a
 * program normally never names this header; a suite does, to measure
 * what the cache buys, and a program that wants it off later calls
 * disable().
 *
 * Who calls what. enable() and disable() are main-context setup verbs:
 * each waits, bounded by ready_spins, for the cache's invalidation to
 * finish, and neither masks interrupts. The hit and miss monitors' verbs
 * are single loads and stores, legal from any context.
 *
 * The facts that shape it:
 *  - what it caches: cacheable reads on the code bus, the address range
 *    0x0000_0000..0x1FFF_FFFF (8.4.6), cacheability being the MPU's
 *    memory attribute - and with the MPU off, the architecture's default
 *    map makes that whole region cacheable. The flash at 0x0800_0000 is
 *    in it; the SRAMs at 0x2000_0000 are not (they are reached on the
 *    system bus), so code copied to SRAM (.fast_text, .ram_text) runs
 *    uncached and needs no cache;
 *  - two ways of 256 lines of 16 bytes: 8 Kbyte (table 91; table 92's
 *    256 lines a way, 512 in the direct-mapped mode of table 93); a
 *    direct-mapped mode (WAYSEL = 0) trades hit rate for power (8.4.4,
 *    8.5) and is a verb here, legal only while the cache is off;
 *  - THE ENABLE SEQUENCE (8.4.5, 8.4.11): the cache invalidates itself
 *    after its reset, when CACHEINV is set and when EN is cleared, BUSYF
 *    set for the length of it and BSYENDF at its end; a cache enabled
 *    while BUSYF is set treats every access as non-cacheable until the
 *    invalidation ends, and "the software must test BUSYF and/or BSYENDF
 *    before enabling". A disabled cache is therefore always empty once
 *    BUSYF has fallen - the reset or the disable emptied it - so enable()
 *    waits for BUSYF low and sets EN. It does NOT set CACHEINV first:
 *    measured on both bench chips (revision X), CACHEINV written while EN
 *    is 0 starts nothing - neither BUSYF nor BSYENDF rises - so a wait for
 *    its BSYENDF would never end; clearing EN, by contrast, sets BSYENDF
 *    at the end of its invalidation, read back the same way;
 *  - THE READ-ONLY AREA MUST NOT BE CACHED. RM0481 7.3.3: "by default, all
 *    the AHB memory range is cacheable. For regions where caching is
 *    unpractical (OTP, read-only, data) use MPU to disable local
 *    cacheability" - those areas are read as 16-bit words with an ECC of
 *    their own (7.3.4, 7.3.9), and a cache line refill is not such a read.
 *    Measured on the bench chips: with the cache on and no MPU region, a
 *    CPU load from 0x08FFF800 (the unique ID) is a precise bus fault,
 *    escalated to a HardFault (CFSR 0x8200). So enable() first gives the
 *    OTP and read-only areas, 0x08FFF000..0x08FFFFFF (7.3.9), an MPU
 *    region of their own - Normal memory, non-cacheable, read-write, never
 *    executed - and switches the MPU on with the default memory map for
 *    every other address (PRIVDEFENA, PM0264 4.5.11): brio runs privileged,
 *    so nothing else changes. It takes the MPU's LAST region (7 of the
 *    eight, PM0264 4.5.10) and attribute index 7 (MPU_MAIR1's top byte,
 *    4.5.17), leaving the low ones to a program that programs the MPU
 *    itself - which must then keep the region. The flash's high-cycle data
 *    area is the third region 7.3.3 names; this stratum does not use it
 *    (the NV stack's chapter, docs/stm32h5/README.md);
 *  - the flash it caches must not change under it: "an enabled ICACHE
 *    detects cacheable write transactions as errors" (8.4.5). Nothing in
 *    this stratum writes the flash today; the programming chapter will
 *    disable the cache around it;
 *  - ES0565 2.2.4 (every revision): a refill from SRAM that meets an AHB
 *    error may corrupt the next access. It concerns cacheable fetches from
 *    SRAM, which this stratum does not make (the SRAM is outside the
 *    cached region, above), and a fetch that faults is a wreck anyway;
 *  - the DCACHE, the other cache of the H5, serves the external memory
 *    interfaces (FMC, OCTOSPI) alone and is not in this stratum
 *    (docs/stm32h5/README.md);
 *  - the bench's debugger meets the cache too: with the ICACHE on, a
 *    cacheable debug read of the read-only area at 0x08FFF000 fails, which
 *    is why the OpenOCD this project uses keeps its accesses non-cacheable
 *    (docs/stm32h5/README.md).
 *
 * What it buys - a fixed loop's cycles from flash at 250 MHz with the
 * cache off and on, beside the six flash clock cycles a read takes there
 * (table 48) - is the platform suite's letter and docs/stm32h5/clock.md's
 * table.
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

namespace brio {

/// Whether the clock task leaves the instruction cache on (the default)
/// or off after it has set the rate.
enum class IcacheMode : uint8_t { on, off };

/// The instruction cache as a monostate resource.
struct Icache {
    Icache() = delete;

    /// Bounded wait on an invalidation: 512 lines take microseconds. A
    /// poll is about ten instructions around a peripheral load, some 10 to
    /// 20 cycles, so a million polls bound a fault, not a slow cache: about
    /// 0.05 to 0.1 s at 250 MHz, 2.5 to 5 s at the CSI's 4 MHz, the slowest
    /// rate enable() can run at.
    static constexpr uint32_t ready_spins = 1'000'000u;

    static bool enabled() { return (ICACHE->CR & ICACHE_CR_EN) != 0u; }
    static bool busy() { return (ICACHE->SR & ICACHE_SR_BUSYF) != 0u; }

    /// Enable, once any invalidation in progress has ended (the sequence
    /// above). True at once when already enabled - the flash it caches has
    /// not changed, so there is nothing to invalidate; false when BUSYF
    /// does not fall within ready_spins polls, and the cache is then left
    /// off.
    static bool enable() {
        if (enabled()) {
            return true;
        }
        read_only_area_uncached();
        if (!wait_idle()) {
            return false;
        }
        ICACHE->FCR = ICACHE_FCR_CBSYENDF;
        ICACHE->CR |= ICACHE_CR_EN;
        return true;
    }

    /// Disable: every fetch then goes to the flash. Clearing EN starts an
    /// invalidation (8.4.5); this waits for its end, so a later enable()
    /// finds the cache empty and idle. False when it does not end within
    /// ready_spins.
    static bool disable() {
        if (!enabled()) {
            return wait_idle();
        }
        ICACHE->FCR = ICACHE_FCR_CBSYENDF;
        ICACHE->CR &= ~ICACHE_CR_EN;
        for (uint32_t i = 0; i < ready_spins; ++i) {
            const uint32_t sr = ICACHE->SR;
            if ((sr & ICACHE_SR_BSYENDF) != 0u && (sr & ICACHE_SR_BUSYF) == 0u) {
                ICACHE->FCR = ICACHE_FCR_CBSYENDF;
                return true;
            }
        }
        return false;
    }

    /// Two ways (the reset state) or direct-mapped: WAYSEL, written only
    /// while the cache is off (8.7.1) - false, nothing written, while it
    /// is on.
    static bool two_way(bool on) {
        if (enabled()) {
            return false;
        }
        ICACHE->CR = on ? (ICACHE->CR | ICACHE_CR_WAYSEL) : (ICACHE->CR & ~ICACHE_CR_WAYSEL);
        return true;
    }
    static bool two_way() { return (ICACHE->CR & ICACHE_CR_WAYSEL) != 0u; }

    // ---- the performance monitors (8.4.12): off at reset --------------------------
    /// Reset both monitors to zero and start them counting. The hit
    /// monitor is 32 bits, the miss monitor 16, and neither wraps: each
    /// stops at its maximum.
    static void monitors_start() {
        ICACHE->CR |= ICACHE_CR_HITMRST | ICACHE_CR_MISSMRST;
        ICACHE->CR = (ICACHE->CR & ~(ICACHE_CR_HITMRST | ICACHE_CR_MISSMRST)) | ICACHE_CR_HITMEN |
                     ICACHE_CR_MISSMEN;
    }
    /// Stop both (the counts are kept).
    static void monitors_stop() { ICACHE->CR &= ~(ICACHE_CR_HITMEN | ICACHE_CR_MISSMEN); }
    static uint32_t hits() { return ICACHE->HMONR; }
    static uint16_t misses() { return static_cast<uint16_t>(ICACHE->MMONR & 0xFFFFu); }

    /// The MPU region the read-only area takes (the header comment).
    static constexpr uint32_t mpu_region = 7u;
    static constexpr uint32_t read_only_base = 0x08FFF000u;
    static constexpr uint32_t read_only_last = 0x08FFFFFFu;

    /// Whether the region is in place and the MPU on.
    static bool read_only_area_protected() {
        if ((MPU->CTRL & MPU_CTRL_ENABLE_Msk) == 0u) {
            return false;
        }
        MPU->RNR = mpu_region;
        return (MPU->RBAR & MPU_RBAR_BASE_Msk) == read_only_base && (MPU->RLAR & MPU_RLAR_EN_Msk) != 0u;
    }

private:
    /// Region 7: 0x08FFF000..0x08FFFFFF, attribute index 7 = 0x44 (Normal,
    /// inner and outer non-cacheable, PM0264 4.5.17), non-shareable,
    /// read-write at any privilege, execute-never; then the MPU on with
    /// the default map behind it. The DSB and ISB put the new map in force
    /// before the next access (PM0264 4.5.19).
    static void read_only_area_uncached() {
        if (read_only_area_protected()) {
            return;
        }
        MPU->CTRL = MPU->CTRL & ~MPU_CTRL_ENABLE_Msk;
        __DSB();
        __ISB();
        MPU->MAIR1 = (MPU->MAIR1 & 0x00FFFFFFu) | (0x44u << 24);
        MPU->RNR = mpu_region;
        MPU->RBAR = read_only_base | (1u << MPU_RBAR_AP_Pos) | MPU_RBAR_XN_Msk;
        MPU->RLAR = (read_only_last & MPU_RLAR_LIMIT_Msk) | (7u << MPU_RLAR_AttrIndx_Pos) | MPU_RLAR_EN_Msk;
        MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
        __DSB();
        __ISB();
    }

    static bool wait_idle() {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((ICACHE->SR & ICACHE_SR_BUSYF) == 0u) {
                return true;
            }
        }
        return false;
    }
};

} // namespace brio

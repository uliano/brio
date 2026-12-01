/*
 * pwr.hpp
 *
 * The STM32H5 regulator's Run voltage scale (RM0481 10.7.1, 10.11.5,
 * 10.11.6): the core supply level a system clock rate needs. A program
 * does not call this: the clock task (stm32h5/clock.hpp) sets the scale
 * its rate needs, and a suite reads it back. The rest of the PWR chapter -
 * Sleep, Stop and Standby, the supply monitors, the backup domain's
 * regulator - is not here (docs/stm32h5/README.md).
 *
 * Who calls what. Pwr::set_scale() is a setup verb of the main context,
 * called by the clock task while the system runs on the HSI; it masks
 * interrupts for the length of the change (below) and waits, bounded by
 * ready_spins, for the supply to settle. The reads are single loads,
 * legal from any context.
 *
 * The facts that shape it:
 *  - four Run scales, VOS3 (the reset scale, up to 100 MHz) to VOS0 (up
 *    to 250 MHz), DS14258's general operating conditions; the scale is
 *    raised BEFORE the rate rises and lowered AFTER it falls (10.11.5);
 *  - raising: VOSRDY says the supply has reached the new level, and is to
 *    be used only for a rise (10.11.6); in both directions ACTVOS reports
 *    the scale applied and ACTVOSRDY that the supply sits at it, which is
 *    what a fall waits for;
 *  - ES0565 2.2.18 (silicon revisions A and Z; not X, the bench chips',
 *    nor W): a flash read or fetch at VOS1 or VOS2 may fail with an ECC
 *    double error and an NMI, and the change from VOS3 to VOS0 is to run
 *    from SRAM so that no flash read happens during the transition. The
 *    stratum compiles for every revision and cannot know at compile time
 *    which one it will run on, so it takes the workaround whole on every
 *    part: the clock task uses VOS3 and VOS0 ALONE (a rate above 100 MHz
 *    runs at VOS0, never at VOS1 or VOS2), and the change of scale runs
 *    from SRAM in both directions with interrupts masked - the vector
 *    table and every handler are in flash, so an interrupt during the
 *    transition would be the flash read the workaround forbids. What it
 *    costs: a rate between 100 and 200 MHz runs at a higher core voltage
 *    than a revision-X part needs (the current figures are DS14258's
 *    tables), and the change masks interrupts for the supply's settling
 *    time, measured by the platform suite (docs/stm32h5/clock.md).
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

namespace brio {

/// PWR_VOSCR.VOS / PWR_VOSSR.ACTVOS codes (10.11.5): the enumerator's
/// value is the register's.
enum class VoltageScale : uint8_t { vos3 = 0, vos2 = 1, vos1 = 2, vos0 = 3 };

/// The regulator's Run scale as a monostate resource.
struct Pwr {
    Pwr() = delete;

    /// Bounded wait on the supply: the regulator settles in microseconds
    /// (35 us measured, docs/stm32h5/clock.md). A poll is about ten
    /// instructions around a peripheral load, some 10 to 20 cycles, so a
    /// million polls bound a hardware fault, not a slow supply - and that
    /// bound is long, since the wait runs with interrupts masked: about
    /// 0.15 to 0.3 s at 64 MHz, 1.25 to 2.5 s at the 8 MHz the slowest
    /// `hsi` rate runs the change at.
    static constexpr uint32_t ready_spins = 1'000'000u;

    /// The scale requested (PWR_VOSCR).
    static VoltageScale scale() {
        return static_cast<VoltageScale>((PWR->VOSCR & PWR_VOSCR_VOS_Msk) >> PWR_VOSCR_VOS_Pos);
    }

    /// The scale the supply is at (PWR_VOSSR.ACTVOS), and whether it has
    /// settled there.
    static VoltageScale active_scale() {
        return static_cast<VoltageScale>((PWR->VOSSR & PWR_VOSSR_ACTVOS_Msk) >> PWR_VOSSR_ACTVOS_Pos);
    }
    static bool active_ready() { return (PWR->VOSSR & PWR_VOSSR_ACTVOSRDY) != 0u; }

    /// Change the scale and wait until the supply has settled at it: false
    /// when it does not within ready_spins polls, or when `s` is VOS1 or
    /// VOS2, which this stratum never uses (the header comment says why).
    /// Main context, with the system on a clock the LOWER of the two
    /// scales allows; it masks interrupts for the whole change and runs it
    /// from SRAM.
    static bool set_scale(VoltageScale s) {
        if (s != VoltageScale::vos3 && s != VoltageScale::vos0) {
            return false;
        }
        if (scale() == s && active_scale() == s && active_ready()) {
            return true;
        }
        return change_in_ram(static_cast<uint32_t>(s) << PWR_VOSCR_VOS_Pos, s == VoltageScale::vos0);
    }

private:
    // ES0565 2.2.18's window, in SRAM: not inlined into a caller in flash,
    // flattened so that nothing it calls is a call into flash (the CMSIS
    // intrinsics fold in), never cloned, in `.ram_text.brio` - the name a
    // header's function takes, because GCC emits it in a COMDAT group and
    // refuses one section name for a grouped and a plain function in one
    // translation unit (util/placement.hpp says the same). The linker
    // scripts carry `.ram_text.*` in `.data`, which the crt copies.
    [[gnu::section(".ram_text.brio"), gnu::noinline, gnu::noclone, gnu::flatten]]
    static bool change_in_ram(uint32_t vos_bits, bool rising) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        PWR->VOSCR = (PWR->VOSCR & ~PWR_VOSCR_VOS_Msk) | vos_bits;
        const uint32_t want = (vos_bits >> PWR_VOSCR_VOS_Pos) << PWR_VOSSR_ACTVOS_Pos;
        bool ok = false;
        for (uint32_t i = 0; i < ready_spins; ++i) {
            const uint32_t sr = PWR->VOSSR;
            if ((!rising || (sr & PWR_VOSSR_VOSRDY) != 0u) &&
                (sr & PWR_VOSSR_ACTVOS_Msk) == want && (sr & PWR_VOSSR_ACTVOSRDY) != 0u) {
                ok = true;
                break;
            }
        }
        __set_PRIMASK(primask);
        return ok;
    }
};

} // namespace brio

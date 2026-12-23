/*
 * pwr.hpp
 *
 * Power control on the STM32H5 (RM0481 ch. 10): the regulator's Run
 * voltage scale the clock task sets, which low-power mode the next WFI
 * takes - Sleep, Stop with its regulator scale, its flash mode and its
 * SRAM shut-offs, or Standby - the flags that say which mode the chip
 * came back from, the eight wake-up pins, the I/O retention through
 * Standby, the supply monitors and the backup domain's VBAT charger and
 * monitors.
 *
 *  Pwr   the block, whole, as a monostate (a type of static members only,
 *        nothing to instantiate). Every register of 10.11 this stratum
 *        writes, and nothing that pretends to be a policy.
 *
 * A brio program rarely drives the low-power half directly: the kernel's
 * idle is a WFI that takes whatever is armed (stm32h5/platform.hpp), and
 * what arms a Stop is a sleep site of stm32h5/sleep.hpp under
 * util/power.hpp's power manager. The verbs a program does call are the
 * one-shot that ends it in Standby and the readbacks:
 *
 *     brio::Pwr::enter(brio::PwrMode::standby);    // back through the reset vector
 *     brio::PwrMode armed = brio::Pwr::mode();     // what a WFI would take
 *     const bool from_standby = brio::Pwr::standby_flag();
 *
 * Which context calls what. Pwr::set_scale() is a setup verb of the main
 * context, called by the clock task while the system runs on the HSI; it
 * masks interrupts for the length of the change (below) and waits, bounded
 * by ready_spins, for the supply to settle. Every other writing verb is a
 * read-modify-write of a register with no set/clear twin (PWR_PMCR,
 * PWR_WUCR, PWR_VMCR, PWR_BDCR, SCB->SCR, DBGMCU_CR), so the block has one
 * owner at a time - setup in main(), then the power manager and its site
 * in an active object's handler (an object the kernel serves one event at
 * a time), and the site's wake interrupt body; keeping those two from
 * writing one register at the same moment is the site's arrangement, not a
 * check here. enter() blocks in the WFI until a wake, or for ever when the
 * mode returns through the reset vector; nothing else waits and nothing
 * else masks. The readbacks are plain loads, legal from any context.
 *
 * THE RUN VOLTAGE SCALE (10.7.1, 10.11.5, 10.11.6):
 *  - four Run scales, VOS3 (the reset scale, up to 100 MHz) to VOS0 (up
 *    to 250 MHz), the general operating conditions of DS14258 (table 20)
 *    and DS14540 (table 19), the same four ceilings; the scale is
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
 *    which one it will run on, so by default it takes the workaround whole
 *    on every part: the clock task uses VOS3 and VOS0 ALONE (a rate above
 *    100 MHz runs at VOS0, never at VOS1 or VOS2; a program that asks for
 *    the four scales, RunScales in stm32h5/clock.hpp, has the revision read
 *    at run time and is refused on A and Z), and the change of scale runs
 *    from SRAM in both directions with interrupts masked - the vector
 *    table and every handler are in flash, so an interrupt during the
 *    transition would be the flash read the workaround forbids. What it
 *    costs: a rate between 100 and 200 MHz runs at a higher core voltage
 *    than a revision-X part needs (the current figures are DS14258's
 *    tables), and the change masks interrupts for the supply's settling
 *    time, measured by the platform suite (docs/stm32h5/clock.md). The
 *    STM32H523's errata sheet (ES0621 Rev 3, revision A) has no such
 *    item, so there the rule is a cost with no erratum behind it: the
 *    stratum keeps one default for the family (docs/stm32h5/clock.md).
 *  - 10.5.2: "When exiting the Stop or Standby mode, the voltage range is
 *    the VOS3" - so a program at VOS0 comes back from a Stop at VOS3, and
 *    the clock task's re-run (stm32h5/sleep.hpp) raises it again.
 *
 * THE LOW-POWER MODES - the facts of this chapter that shape the verbs:
 *
 * 1. Three modes, one of them a reset (10.8, table 107). Sleep stops the
 *    CPU's clock and nothing else; Stop stops every clock of the core
 *    domain and keeps SRAM and registers; Standby powers the core domain
 *    off, and the wake is a reset - "the program execution restarts in the
 *    same way as after a reset" (10.8.3). Nothing lies between Sleep and
 *    Stop: this family has no low-power run or low-power sleep mode.
 *
 * 2. The mode is two bits in two places. The Cortex-M33's SCR.SLEEPDEEP
 *    says "the next WFI is a deep sleep", PWR_PMCR.LPMS says which (0
 *    Stop, 1 Standby). Pwr owns both - SLEEPDEEP is written here and
 *    nowhere else in this stratum - so "what is armed" is one question
 *    with one answer (mode()) and stm32h5/platform.hpp's idle() stays a
 *    DSB, a WFI and an unmask that take whatever somebody else armed.
 *
 * 3. Stop is ONE mode with prices (10.8.5, 10.11.1, table 39 of DS14258):
 *    the regulator's Stop scale SVOS3 (the reset value), SVOS4 or SVOS5,
 *    lower and cheaper and slower to leave; the flash in normal or low-
 *    power mode (FLPS; forced to low power at SVOS5); and any SRAM block
 *    shut off, its content lost (table 110). StopConfig names the three,
 *    and the readback says what is written. The one rule the chapter
 *    attaches to the scale: "When wake-up from Stop with peripherals is
 *    needed, SVOS3 must be selected" (10.8.5's note; table 108 gives the
 *    LPTIMs, the USARTs, the LPUART, the I2Cs and the SPIs a wake column
 *    at SVOS3 only, the RTC/TAMP, the IWDG and the EXTI at all three).
 *    That is a property of the wake source, so it is the site's and the
 *    application's to honour, and the documents say which source is which
 *    (docs/stm32h5/pwr.md measures it).
 *
 * 4. What comes back from a Stop is not what went in (10.8.5, 11.4.9):
 *    the system clock is the HSI at the rate HSIDIV gave it before the
 *    Stop, or the CSI when RCC_CFGR1.STOPWUCK is set; PLL1..3, the HSE and
 *    the HSI48 are off (their ON bits read 0), and so is the CSI, which
 *    11.4.9 does not list (CSION reads 0 on both bench chips); the regulator
 *    is at VOS3. The RCC's other registers keep their contents. A
 *    program at 250 MHz therefore resumes at 32 MHz with a SysTick
 *    reload and a USART divisor meant for eight times that, which
 *    stm32h5/sleep.hpp's sites answer by re-running the clock task.
 *
 * 5. A Stop is entered only if nothing is pending (10.8.3; table 111's
 *    note: every EXTI pending bit and "the peripheral flags generating
 *    wake-up interrupts must be cleared"). A Stop that does not happen is
 *    no error anywhere in the silicon - the WFI falls through - so this
 *    file reports, rather than assumes: PWR_PMSR.STOPF says "the system
 *    has been in Stop mode" (cleared by any reset or by CSSF), SBF the
 *    same for Standby (cleared by a power-on reset or by CSSF).
 *
 * 6. Standby needs its wake-up flags clear to be entered at all (table
 *    112: "WUFx bits cleared in PWR_WUSR", and the RTC/TAMP flag of the
 *    chosen wake source) - a stale flag is an entry that silently does not
 *    happen. enter(standby) clears the WUFx; the RTC's and TAMP's flags
 *    are their owners' (stm32h5/rtc.hpp). Everything but the backup
 *    domain, PWR_BDCR and PWR_IORETR is reset by the wake (10.8.6): the
 *    SRAMs are lost on every class (table 108 has no SRAM row in
 *    Standby), the 32 backup registers survive, and the backup SRAM
 *    survives only with its regulator on (PWR_BDCR.BREN, stm32h5/rtc.hpp's
 *    BackupSram::retention()).
 *
 * 7. The I/Os float in Standby unless IORETEN is set (10.8.6, 10.11.18):
 *    then every pad but the wake-up pins and the JTAG pads (PA13, PA14,
 *    PA15, PB4; JTAGIORETEN for those) is sampled at the entry and held by
 *    its pull-up or pull-down, through the Standby and after the wake
 *    until IORETEN is cleared. The note that matters: "The IO state is not
 *    retained if the DBG_STANDBY bit is set in DBGMCU_CR register" - one
 *    more reason the bench clears the debug bits after every flash.
 *
 * 8. The debugger keeps the clocks (10.8, "Debug mode"; 11.6): with
 *    DBGMCU_CR.DBG_STOP or DBG_STANDBY set, the deep sleep is overridden
 *    and the core keeps a clock. OpenOCD's stm32h5x.cfg sets both at every
 *    examine, and only a power-on reset clears them, so a Stop measured on
 *    a board a session has touched since its last flash is not a Stop:
 *    debug_in_stop() and debug_in_standby() read the bits, and bin/brio
 *    clears them after every flash (docs/stm32h5/README.md).
 *
 * The wake-up pins (10.11.15 to 10.11.17): eight on every class RM0481
 * covers (five on the H503, whose header stops at WUPEN5), each with an
 * enable, an edge (rising or falling) and a pull applied while it is
 * enabled; they wake the chip from Standby (10.8.3; table 157 gives them
 * no EXTI line, so a Stop is not theirs to end - docs/stm32h5/pwr.md
 * says what the bench saw). The pad each one is on is a data sheet's
 * (stm32h5/device_tables.hpp's pwr_wakeup_pad(), read for the H562/H563
 * and the H523, which has no WKUP3); a pad the build's package does not
 * bond is refused. 10.11.17's note: enabling a pin whose level
 * already stands at the active edge's far side counts as an edge, a wake
 * at once - the caller arms the pin at its idle level.
 *
 * Errata, ES0565 Rev 9, read on revision X, the bench chips': 2.2.5 (no
 * exit from Standby but a power-on) and 2.2.7 (40 uA more on a floating
 * PA11/PA12 in Stop and Standby) are revision A only; 2.2.32 (LPTIM2_CH1
 * on EXTI line 49 holding the chip out of low power) is acted on where its
 * subject lives, stm32h5/lptim.hpp; 2.12.1 (the IWDG's early interrupt
 * does not wake from Stop) and 2.11.1 (stuck in an LPTIM interrupt at a
 * Stop entry after an ENABLE clear) are the watchdog's and the LPTIM's,
 * stm32h5/reset.hpp and stm32h5/lptim.hpp; 2.2.33 (the first flash erase
 * or program after a wake from Standby freezes the CPU about 120 us)
 * concerns nothing here - this stratum neither erases nor programs the
 * flash (docs/stm32h5/README.md, the chapters left for later).
 * ES0621 Rev 3 (the STM32H523, revision A) carries neither 2.2.5 nor
 * 2.2.7; its 2.2.17, 2.11.1, 2.10.1 and 2.2.18 are ES0565's 2.2.32,
 * 2.12.1, 2.11.1 and 2.2.33, word for word, and are met where the same
 * items are.
 *
 * THE MANUAL'S FACTS ARE RM0481's: the Stop scales, the SRAM blocks, the
 * wake-up pins' behaviour. On the classes whose manual was not read (the
 * H503's RM0492, the H5Ex/H5Fx) the low-power verbs do not compile - the
 * voltage scale, which the clock task needs at the reset state, does
 * (device_tables.hpp's rm0481_class).
 *
 * Not built, each with its reason in docs/stm32h5/pwr.md: the security
 * and privilege configuration (PWR_SECCFGR, PWR_PRIVCFGR: TrustZone is
 * off), the supply configuration (PWR_SCCR: written once after a power-on
 * and the bench parts run their one LDO; read only), UCPD_STBY (born with the UCPD;
 * the dead-battery release is stm32h5/pin.hpp's), the analog switch
 * booster (BOOSTE, AVD_READY: born with an ADC below 2.7 V).
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/device_tables.hpp"

// The linker scripts' symbols an SRAM shut-off is checked against: the end
// of the image's static data and the top of its stack (stm32h5/ld/), under
// names of this header's own (an assembler label), so that a crt or a
// program declaring the same symbols with another type does not clash.
namespace brio::pwr_detail {
extern "C++" char image_bss_end[] __asm__("__bss_end");
extern "C++" char image_stack_top[] __asm__("__stack_top");
} // namespace brio::pwr_detail

namespace brio {

/// PWR_VOSCR.VOS / PWR_VOSSR.ACTVOS codes (10.11.5): the enumerator's
/// value is the register's.
enum class VoltageScale : uint8_t { vos3 = 0, vos2 = 1, vos1 = 2, vos0 = 3 };

/// What the next WFI takes (fact 1). `sleep` is SLEEPDEEP clear; the two
/// others set it, LPMS choosing between them.
enum class PwrMode : uint8_t { sleep, stop, standby };

/// Does this mode come back through the reset vector rather than the
/// instruction after the WFI? The one distinction anything above this file
/// cares about.
constexpr bool pwr_mode_resets(PwrMode m) { return m == PwrMode::standby; }

/// PWR_PMCR.SVOS (10.11.1): the regulator's level in Stop. The enumerator
/// is the register's code; 00 is reserved.
enum class StopScale : uint8_t { svos5 = 1, svos4 = 2, svos3 = 3 };

/// The SRAM blocks a Stop may shut off (table 110), as PWR_PMCR bits; each
/// 0 where the class has no such block or bit (stm32h5/device_tables.hpp).
/// `sram2` is every SRAM2 part the class splits it into.
struct PwrSram {
    static constexpr uint32_t sram1 = pwr_pmcr_sram1_off;
    static constexpr uint32_t sram2 = pwr_pmcr_sram2_off;
    static constexpr uint32_t sram3 = pwr_pmcr_sram3_off;
    static constexpr uint32_t ethernet = pwr_pmcr_ethernet_off;
    static constexpr uint32_t all = sram1 | sram2 | sram3 | ethernet;
};

/// One Stop's price (fact 3). Default: the reset state, SVOS3 with the
/// flash in normal mode and every SRAM kept - the fastest wake and the one
/// every wake source works from.
struct StopConfig {
    StopScale scale = StopScale::svos3;
    /// FLPS: the flash in low-power mode while stopped (cheaper, slower to
    /// leave). SVOS5 forces it (10.11.1's note), so a config at SVOS5 must
    /// say so.
    bool flash_low_power = false;
    /// PwrSram bits: the blocks whose content the Stop may lose.
    uint32_t sram_off = 0u;
};

/// The register facts: a scale code that exists, SVOS5 stated with its
/// forced flash mode, and shut-off bits this class has. Whether a block
/// holds the program's data is a run-time fact, Pwr::stop_config()'s.
constexpr bool stop_config_valid(const StopConfig& c) {
    const uint8_t s = static_cast<uint8_t>(c.scale);
    if (s < 1u || s > 3u) {
        return false;
    }
    if (c.scale == StopScale::svos5 && !c.flash_low_power) {
        return false;
    }
    return (c.sram_off & ~PwrSram::all) == 0u;
}

/// PWR_VMCR.PLS (10.11.12): the PVD's threshold on VDD, rising thresholds
/// as RM0481 names them (DS14258 gives each its rise and fall); `pvd_in`
/// compares the PVD_IN pad with VREFINT instead.
enum class PvdLevel : uint8_t { v1_95 = 0, v2_10, v2_25, v2_40, v2_55, v2_70, v2_85, pvd_in };

/// PWR_VMCR.ALS: the AVD's threshold on VDDA.
enum class AvdLevel : uint8_t { v1_7 = 0, v2_1, v2_5, v2_8 };

/// PWR_WUCR.WUPPUPDx: the pull a wake-up pin's pad takes while the pin is
/// enabled (10.11.17). The GPIO's own pull for the pad must be the same or
/// none - a requirement on the caller, not checked here.
enum class WakeupPull : uint8_t { none = 0, up = 1, down = 2 };

/**
 * The block as a monostate. A class template only so that the low-power
 * verbs - RM0481's facts - are refused on USE on a class whose manual was
 * not read (the static_assert in each sits in a member a template
 * instantiates only when called), while the voltage scale the clock task
 * needs compiles everywhere; programs name it `Pwr`.
 */
template <bool known = rm0481_class>
struct PwrOn {
    PwrOn() = delete;

    /// Bounded wait on the supply: the regulator settles in microseconds
    /// (35 us measured, docs/stm32h5/clock.md). A poll is about ten
    /// instructions around a peripheral load, some 10 to 20 cycles, so a
    /// million polls bound a hardware fault, not a slow supply - and that
    /// bound is long, since the wait runs with interrupts masked: about
    /// 0.15 to 0.3 s at 64 MHz, 1.25 to 2.5 s at the 8 MHz the slowest
    /// `hsi` rate runs the change at.
    static constexpr uint32_t ready_spins = 1'000'000u;

    // ---- the Run voltage scale ----------------------------------------------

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
    /// when it does not within ready_spins polls, or, nothing written, when
    /// `s` is VOS1 or VOS2, which are set_scale<s>()'s below.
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

    /// The same for a scale known at compile time, any of the four: what the
    /// clock task calls. VOS1 and VOS2 are refused, nothing written, on a
    /// silicon revision that may not run there (middle_scales_barred():
    /// ES0565 2.2.18) and on a class whose errata sheet was not read; a
    /// program that names neither carries no code for them.
    template <VoltageScale s>
    static bool set_scale() {
        if constexpr (s == VoltageScale::vos1 || s == VoltageScale::vos2) {
            if (!middle_scales_allowed()) {
                return false;
            }
            if (scale() == s && active_scale() == s && active_ready()) {
                return true;
            }
            // VOSRDY is for a rise alone (10.11.6).
            return change_in_ram(static_cast<uint32_t>(s) << PWR_VOSCR_VOS_Pos,
                                 static_cast<uint8_t>(s) > static_cast<uint8_t>(active_scale()));
        } else {
            return set_scale(s);
        }
    }

    /// Whether this chip may run at VOS1 and VOS2: its class's errata sheet
    /// was read, and its silicon revision, read from DBGMCU_IDCODE, is not
    /// one that sheet bars.
    static bool middle_scales_allowed() {
        return middle_scales_read &&
               !middle_scales_barred((DBGMCU->IDCODE & DBGMCU_IDCODE_REV_ID_Msk) >> DBGMCU_IDCODE_REV_ID_Pos);
    }

    // ---- the raw registers, for a suite -------------------------------------

    static uint32_t pmcr() { return PWR->PMCR; }
    static uint32_t pmsr() { return PWR->PMSR; }
    static uint32_t wucr() { return PWR->WUCR; }
    static uint32_t wusr() { return PWR->WUSR; }
    static uint32_t vmcr() { return PWR->VMCR; }
    static uint32_t vmsr() { return PWR->VMSR; }
    static uint32_t bdcr() { return PWR->BDCR; }
    static uint32_t bdsr() { return PWR->BDSR; }
    static uint32_t ioretr() { return PWR->IORETR; }
    /// PWR_SCCR, read only: the supply configuration is written once after a
    /// power-on (10.5.1) and nothing here writes it.
    static uint32_t sccr() { return PWR->SCCR; }

    // ---- the mode (facts 1 and 2) -------------------------------------------

    /// The Cortex's SLEEPDEEP, written HERE and nowhere else in this
    /// stratum (fact 2).
    static void deep_sleep(bool on) {
        SCB->SCR = on ? (SCB->SCR | SCB_SCR_SLEEPDEEP_Msk) : (SCB->SCR & ~SCB_SCR_SLEEPDEEP_Msk);
    }
    static bool deep_sleep() { return (SCB->SCR & SCB_SCR_SLEEPDEEP_Msk) != 0u; }

    /// SLEEPONEXIT: the core sleeps again on the return from the last
    /// handler (10.8.3). Offered; nothing in brio sets it - the kernel's
    /// loop is what sleeps.
    static void sleep_on_exit(bool on) {
        SCB->SCR = on ? (SCB->SCR | SCB_SCR_SLEEPONEXIT_Msk) : (SCB->SCR & ~SCB_SCR_SLEEPONEXIT_Msk);
    }
    static bool sleep_on_exit() { return (SCB->SCR & SCB_SCR_SLEEPONEXIT_Msk) != 0u; }

    /// SEVONPEND: every pending interrupt, enabled in the NVIC or not, is
    /// an event that ends a WFE (10.8.3).
    static void event_on_pending(bool on) {
        SCB->SCR = on ? (SCB->SCR | SCB_SCR_SEVONPEND_Msk) : (SCB->SCR & ~SCB_SCR_SEVONPEND_Msk);
    }
    static bool event_on_pending() { return (SCB->SCR & SCB_SCR_SEVONPEND_Msk) != 0u; }

    /**
     * Write the Stop's price (fact 3): SVOS, FLPS and the shut-off bits.
     * False, nothing written, for a config stop_config_valid() refuses, and
     * for a shut-off of a block that holds the program: SRAM1 (where the
     * linker scripts put .noinit, .data and .bss), and any block the
     * image's static data reach (`__bss_end`) or its stack's top
     * (`__stack_top`) lies in - on every image of this stratum's linker
     * scripts that is SRAM3, the top of the one region (640 KB on the
     * STM32H562, 272 KB on the STM32H523) - so what is left to shut off
     * is SRAM2 while the static data stay under it, and the ETHERNET SRAM
     * where the class has one. The stack is taken to stay in the block its
     * top is in. Does not arm anything: arm(PwrMode::stop, c) does both.
     */
    static bool stop_config(const StopConfig& c) {
        static_assert(known, "brio Pwr: the low-power modes are RM0481's, and this part's reference "
                             "manual was not read (the H503's RM0492, the H5Ex/H5Fx classes')");
        if (!stop_config_valid(c) || !shut_off_allowed(c.sram_off)) {
            return false;
        }
        constexpr uint32_t mask = PWR_PMCR_SVOS_Msk | PWR_PMCR_FLPS | PwrSram::all;
        const uint32_t v = (static_cast<uint32_t>(c.scale) << PWR_PMCR_SVOS_Pos) |
                           (c.flash_low_power ? PWR_PMCR_FLPS : 0u) | c.sram_off;
        PWR->PMCR = (PWR->PMCR & ~mask) | v;
        return true;
    }

    /// The Stop price written, read back.
    static StopConfig stop_config() {
        const uint32_t r = PWR->PMCR;
        return StopConfig{static_cast<StopScale>((r & PWR_PMCR_SVOS_Msk) >> PWR_PMCR_SVOS_Pos),
                          (r & PWR_PMCR_FLPS) != 0u, r & PwrSram::all};
    }

    /// Whether a shut-off mask spares every block the program lives in (the
    /// rule stop_config() applies).
    static bool shut_off_allowed(uint32_t sram_off) {
        if ((sram_off & PwrSram::sram1) != 0u) {
            return false;
        }
        const uint32_t bss_end = reinterpret_cast<uint32_t>(pwr_detail::image_bss_end);
        const uint32_t stack_top = reinterpret_cast<uint32_t>(pwr_detail::image_stack_top);
        auto holds = [&](uint32_t base, uint32_t bytes) {
            return bytes != 0u && (bss_end > base || (stack_top > base && stack_top <= base + bytes));
        };
        if ((sram_off & PwrSram::sram2) != 0u && holds(sram2_base, sram2_bytes)) {
            return false;
        }
        if ((sram_off & PwrSram::sram3) != 0u && holds(sram3_base, sram3_bytes)) {
            return false;
        }
        return true;
    }

    /// Arm a mode for the next WFI: SLEEPDEEP and LPMS (fact 2). For `stop`
    /// the price is left as it stands (the reset value, SVOS3); the
    /// two-argument form writes it first. False only where a config is
    /// refused.
    static bool arm(PwrMode m) {
        static_assert(known, "brio Pwr: the low-power modes are RM0481's, and this part's reference "
                             "manual was not read (the H503's RM0492, the H5Ex/H5Fx classes')");
        switch (m) {
            case PwrMode::sleep:
                deep_sleep(false);
                return true;
            case PwrMode::stop:
                PWR->PMCR = PWR->PMCR & ~PWR_PMCR_LPMS;
                deep_sleep(true);
                return true;
            case PwrMode::standby:
                PWR->PMCR = PWR->PMCR | PWR_PMCR_LPMS;
                deep_sleep(true);
                return true;
        }
        return false;
    }
    static bool arm(PwrMode m, const StopConfig& c) {
        if (m == PwrMode::stop && !stop_config(c)) {
            return false;
        }
        return arm(m);
    }

    /// What a following WFI would take: a pure read of SLEEPDEEP and LPMS.
    static PwrMode mode() {
        if (!deep_sleep()) {
            return PwrMode::sleep;
        }
        return (PWR->PMCR & PWR_PMCR_LPMS) != 0u ? PwrMode::standby : PwrMode::stop;
    }

    /**
     * Arm `m` and stop, here and now: the deliberate one-shot for Standby
     * (which no sleep site arms, its wake being a reset) and for a program
     * with no kernel under it. Beyond arm(): for Standby the wake-up pins'
     * flags cleared (fact 6) - the RTC's and TAMP's flags of the chosen
     * wake source are their owners' -, a DSB so the posted writes retire,
     * then the WFI, or the WFE with `use_wfe`. It clears nothing that also
     * blocks a Stop entry (fact 5): those flags belong to whoever set them.
     * Blocks with interrupts as the caller left them. Not [[noreturn]]
     * even for Standby: an entry whose conditions were not met falls
     * through, and a caller that means to end here says so with a spin of
     * its own.
     */
    static void enter(PwrMode m, bool use_wfe = false) {
        if (!arm(m)) {
            return;
        }
        if (pwr_mode_resets(m)) {
            clear_wakeup_flags();
        }
        __DSB();
        if (use_wfe) {
            __WFE();
        } else {
            __WFI();
        }
    }

    // ---- what the chip came back from (fact 5) ------------------------------

    /// PWR_PMSR.STOPF: the system has been in Stop since the last reset or
    /// clear_mode_flags().
    static bool stop_flag() { return (PWR->PMSR & PWR_PMSR_STOPF) != 0u; }
    /// PWR_PMSR.SBF: the system has been in Standby since the last power-on
    /// or clear_mode_flags() - what tells a boot after a Standby from a boot
    /// after a reset.
    static bool standby_flag() { return (PWR->PMSR & PWR_PMSR_SBF) != 0u; }
    /// CSSF: STOPF and SBF cleared. Reset::boot_cause() read SBF at the
    /// image's start (stm32h5/reset.hpp, fact 7), so a clear at any moment
    /// leaves its answer as it is.
    static void clear_mode_flags() { PWR->PMCR = PWR->PMCR | PWR_PMCR_CSSF; }

    // ---- the wake-up pins ---------------------------------------------------

    static constexpr uint8_t wakeup_pin_count = pwr_wakeup_pin_count;
    static constexpr bool wakeup_pin_present(uint8_t n) { return pwr_wakeup_pin_present(n); }
    static constexpr PwrWakeupPad wakeup_pad(uint8_t n) { return pwr_wakeup_pad(n); }

    /**
     * Enable or disable wake-up pin `n` (1-based): the edge (`falling`
     * clear is a high level or a rising edge, 10.11.17's WUPPx), the pull
     * the pad takes while the pin is enabled, then the enable, and its own
     * flag cleared after (an enable with the pad already past the edge
     * counts as one, the register's note). False, nothing written, for a
     * pin the part or the package does not have.
     */
    static bool wakeup_pin(uint8_t n, bool on, bool falling = false, WakeupPull pull = WakeupPull::none) {
        static_assert(known, "brio Pwr: the wake-up pins are RM0481's, and this part's reference "
                             "manual was not read (the H503's RM0492, the H5Ex/H5Fx classes')");
        if (!wakeup_pin_present(n)) {
            return false;
        }
        const uint32_t i = n - 1u;
        const uint32_t en = 1u << i;
        const uint32_t pol = 1u << (8u + i);
        const uint32_t pupd = 3u << (16u + 2u * i);
        uint32_t v = PWR->WUCR & ~en;
        if (on) {
            v = (v & ~(pol | pupd)) | (falling ? pol : 0u) |
                (static_cast<uint32_t>(pull) << (16u + 2u * i));
            PWR->WUCR = v;
            PWR->WUCR = v | en;
        } else {
            PWR->WUCR = v;
        }
        PWR->WUSCR = en;
        return true;
    }

    /// The same with the pin a constant, refused at compile time.
    template <uint8_t n>
    static bool wakeup_pin(bool on, bool falling = false, WakeupPull pull = WakeupPull::none) {
        static_assert(pwr_wakeup_pin_present(n),
                      "brio Pwr: no such wake-up pin on this part or in the build's package (WKUP3 is PI8, "
                      "on neither the LQFP64 nor the LQFP100; WKUP8 is PD3, not on the LQFP64)");
        return wakeup_pin(n, on, falling, pull);
    }

    static bool wakeup_pin_enabled(uint8_t n) {
        return n >= 1u && n <= wakeup_pin_count && (PWR->WUCR & (1u << (n - 1u))) != 0u;
    }

    /// PWR_WUSR.WUFn: pin n saw its edge. Cleared only by the pin reset or
    /// by clear_wakeup_flags() (10.11.16) - so it survives the wake from
    /// Standby, and the boot after one reads which pin it was.
    static bool wakeup_flag(uint8_t n) {
        return n >= 1u && n <= wakeup_pin_count && (PWR->WUSR & (1u << (n - 1u))) != 0u;
    }
    static uint32_t wakeup_flags() { return PWR->WUSR & ((1u << wakeup_pin_count) - 1u); }
    static void clear_wakeup_flags() { PWR->WUSCR = (1u << wakeup_pin_count) - 1u; }

    // ---- I/O retention through Standby (fact 7) -----------------------------

    /// IORETEN: every pad but the wake-up pins and the JTAG pads held at
    /// its sampled level through Standby and after the wake, until cleared.
    /// PWR_IORETR is not reset by the wake (10.8.6).
    static void io_retention(bool on) {
        PWR->IORETR = on ? (PWR->IORETR | PWR_IORETR_IORETEN) : (PWR->IORETR & ~PWR_IORETR_IORETEN);
    }
    static bool io_retention() { return (PWR->IORETR & PWR_IORETR_IORETEN) != 0u; }
    /// JTAGIORETEN: the same for PA13, PA14, PA15 and PB4.
    static void jtag_io_retention(bool on) {
        PWR->IORETR = on ? (PWR->IORETR | PWR_IORETR_JTAGIORETEN) : (PWR->IORETR & ~PWR_IORETR_JTAGIORETEN);
    }
    static bool jtag_io_retention() { return (PWR->IORETR & PWR_IORETR_JTAGIORETEN) != 0u; }

    // ---- the supply monitors (10.6.3 to 10.6.5) -----------------------------

    /// The PVD's threshold, then its enable. PVDE and PLS can be locked by
    /// SBS_CFGR2.PVDL (10.11.12), which nothing in brio sets: the store is
    /// read back, false when it did not land.
    static bool pvd(bool on, PvdLevel level = PvdLevel::v1_95) {
        static_assert(known, "brio Pwr: the supply monitors are RM0481's, and this part's reference "
                             "manual was not read (the H503's RM0492, the H5Ex/H5Fx classes')");
        const uint32_t v = (PWR->VMCR & ~(PWR_VMCR_PLS_Msk | PWR_VMCR_PVDEN)) |
                           (static_cast<uint32_t>(level) << PWR_VMCR_PLS_Pos) | (on ? PWR_VMCR_PVDEN : 0u);
        PWR->VMCR = v;
        return PWR->VMCR == v;
    }
    static bool pvd_enabled() { return (PWR->VMCR & PWR_VMCR_PVDEN) != 0u; }
    /// PVDO: VDD (or PVD_IN) BELOW the threshold. Valid only with the PVD
    /// on; 0 after a reset or a Standby until it is enabled.
    static bool pvd_below() { return (PWR->VMSR & PWR_VMSR_PVDO) != 0u; }

    /// The AVD on VDDA: threshold, then enable.
    static void avd(bool on, AvdLevel level = AvdLevel::v1_7) {
        static_assert(known, "brio Pwr: the supply monitors are RM0481's, and this part's reference "
                             "manual was not read (the H503's RM0492, the H5Ex/H5Fx classes')");
        PWR->VMCR = (PWR->VMCR & ~(PWR_VMCR_ALS_Msk | PWR_VMCR_AVDEN)) |
                    (static_cast<uint32_t>(level) << PWR_VMCR_ALS_Pos) | (on ? PWR_VMCR_AVDEN : 0u);
    }
    static bool avd_enabled() { return (PWR->VMCR & PWR_VMCR_AVDEN) != 0u; }
    /// AVDO: VDDA BELOW the threshold (valid with the AVD on).
    static bool avd_below() { return (PWR->VMSR & PWR_VMSR_AVDO) != 0u; }

    /// VDDIO2RDY: the second I/O supply at 1.2 V or above (10.6.5).
    static bool vddio2_ready() { return (PWR->VMSR & PWR_VMSR_VDDIO2RDY) != 0u; }

    // ---- the USB transceivers' supply (10.4.6, 10.11.13) --------------------
    //
    // VDDUSB is a pin of its own, 3.0 to 3.6 V, independent of VDD, and the
    // USB block stays electrically and logically isolated from it until
    // USB33SV says it is valid: "setting this bit is mandatory to use the
    // USBFS peripheral". 10.4.6 orders the steps: the level detector on
    // (USB33DEN), USB33RDY seen, then USB33SV. The USB device driver
    // (stm32h5/usb.hpp) calls usb_supply(true) in its init().

    /// The detector on, USB33RDY waited for (at most `ready_spins` reads),
    /// then the isolation lifted - or, with `on` false, the isolation put
    /// back and the detector off. False when VDDUSB never read ready, and
    /// then USB33SV is left clear. Setup verb, main context; an unguarded
    /// read-modify-write of PWR_USBSCR, which nothing else in brio writes.
    static bool usb_supply(bool on) {
        static_assert(known && pwr_usbscr_address != 0u,
                      "brio Pwr: the USB supply is RM0481's PWR_USBSCR; this part's reference manual "
                      "was not read or its header has no such register (the H503)");
        volatile uint32_t& usbscr = *reinterpret_cast<volatile uint32_t*>(pwr_usbscr_address);
        if (!on) {
            usbscr = usbscr & ~(pwr_usb33sv_bit | pwr_usb33den_bit);
            return true;
        }
        usbscr = usbscr | pwr_usb33den_bit;
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((PWR->VMSR & pwr_usb33rdy_bit) != 0u) {
                usbscr = usbscr | pwr_usb33sv_bit;
                return true;
            }
        }
        return false;
    }
    /// USB33RDY: VDDUSB at or above the detector's threshold (valid with
    /// the detector on).
    static bool usb_supply_ready() { return (PWR->VMSR & pwr_usb33rdy_bit) != 0u; }
    /// USB33SV: the isolation lifted.
    static bool usb_supply_valid() {
        return pwr_usbscr_address != 0u &&
               (*reinterpret_cast<volatile uint32_t*>(pwr_usbscr_address) & pwr_usb33sv_bit) != 0u;
    }

    /// The EXTI line the PVD and the AVD outputs share (table 115): line 16.
    static constexpr uint8_t monitor_exti_line = 16;

    // ---- the backup domain's supply (10.4.7, 10.6.6, 10.6.7) ---------------
    //
    // PWR_BDCR's bits are behind PWR_DBPCR.DBP (stm32h5/rtc.hpp's
    // RtcDomain::unlock()), and BREN, the backup SRAM's regulator, is
    // stm32h5/rtc.hpp's BackupSram::retention(): one register, two owners
    // of disjoint bits, both read-modify-writes from setup.

    /// MONEN: the VBAT and temperature monitors on (they cost current,
    /// 10.6.6). False when DBP is clear and the store did not land.
    static bool backup_monitors(bool on) {
        PWR->BDCR = on ? (PWR->BDCR | PWR_BDCR_MONEN) : (PWR->BDCR & ~PWR_BDCR_MONEN);
        return ((PWR->BDCR & PWR_BDCR_MONEN) != 0u) == on;
    }
    static bool backup_monitors() { return (PWR->BDCR & PWR_BDCR_MONEN) != 0u; }
    /// The monitors' four outputs (PWR_BDSR), valid with MONEN set. The
    /// backup domain's supply is VDD when VDD is present (10.6.6's note).
    static bool vbat_low() { return (PWR->BDSR & PWR_BDSR_VBATL) != 0u; }
    static bool vbat_high() { return (PWR->BDSR & PWR_BDSR_VBATH) != 0u; }
    static bool temperature_low() { return (PWR->BDSR & PWR_BDSR_TEMPL) != 0u; }
    static bool temperature_high() { return (PWR->BDSR & PWR_BDSR_TEMPH) != 0u; }

    /// VBE and VBRS: charge a battery on VBAT from VDD through 5 kOhm, or
    /// 1.5 kOhm with `low_resistance` (10.4.7). Off by itself in VBAT
    /// mode. False when DBP is clear and the store did not land.
    static bool vbat_charging(bool on, bool low_resistance = false) {
        const uint32_t v = (PWR->BDCR & ~(PWR_BDCR_VBE | PWR_BDCR_VBRS)) | (on ? PWR_BDCR_VBE : 0u) |
                           (low_resistance ? PWR_BDCR_VBRS : 0u);
        PWR->BDCR = v;
        return (PWR->BDCR & (PWR_BDCR_VBE | PWR_BDCR_VBRS)) == (v & (PWR_BDCR_VBE | PWR_BDCR_VBRS));
    }
    static bool vbat_charging() { return (PWR->BDCR & PWR_BDCR_VBE) != 0u; }

    // ---- the debugger's override (fact 8) -----------------------------------

    /// DBGMCU_CR.DBG_STOP / DBG_STANDBY (66.12.4): a debugger keeping the
    /// core clocked through a deep sleep. Only a power-on reset clears them.
    static bool debug_in_stop() { return (DBGMCU->CR & DBGMCU_CR_DBG_STOP) != 0u; }
    static bool debug_in_standby() { return (DBGMCU->CR & DBGMCU_CR_DBG_STANDBY) != 0u; }
    static void debug_low_power(bool on) {
        constexpr uint32_t bits = DBGMCU_CR_DBG_STOP | DBGMCU_CR_DBG_STANDBY;
        DBGMCU->CR = on ? (DBGMCU->CR | bits) : (DBGMCU->CR & ~bits);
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

/// The block, as programs name it.
using Pwr = PwrOn<>;

} // namespace brio

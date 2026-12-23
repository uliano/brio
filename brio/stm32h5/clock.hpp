/*
 * clock.hpp
 *
 * The STM32H5's clock for a program: the one place the system clock's
 * rate is stated, and the task that brings the chip to that rate. A
 * program names its rate as a type and calls init() first thing in
 * main():
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000,
 *                                  8'000'000>;      // PLL1 on an 8 MHz crystal
 *     constexpr SysClock clock;
 *     const bool clock_ok = SysClock::init();      // false: a root did not come up
 *
 * A program that also wants PLL outputs as kernel clocks for its
 * peripherals names their rates in a fifth argument, PllOutputs (here the
 * USB's 48 MHz from PLL3 on the same crystal):
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000,
 *                                  8'000'000, brio::HseMode::crystal,
 *                                  brio::PllOutputs{.pll3_q = 48'000'000}>;
 *
 * Every driver then takes `clock` (an empty tag object of the type) in its
 * own init and derives its divisors from the rates the type states - `hz`,
 * `apb_hz(clock, bus)` for a peripheral's bus, `pll_output_hz()` for a PLL
 * output - never from the hardware, which is why init() comes first: a
 * driver set up while the chip still runs at its reset rate is wrong by
 * the ratio of the rates, and nothing refuses it. The model is
 * docs/design/clock.md, the reference docs/stm32h5/clock.md.
 *
 * Terms. A KERNEL CLOCK is the clock a peripheral's own logic runs on,
 * chosen by a multiplexer in the RCC, distinct from the bus clock its
 * registers are read on. A PLL's or the system clock's ROOT is the
 * oscillator that feeds it (the HSI, the CSI or the HSE). A KERNEL PLL is
 * a PLL the type runs for the peripherals and not for the system clock:
 * PLL2 and PLL3 where the type asks for one of their outputs, and PLL1
 * where the type asks for its Q or R and takes the system clock from
 * somewhere else.
 *
 * Who calls what. Clock::init() is a main-context verb: it masks
 * interrupts only inside the change of voltage scale (stm32h5/pwr.hpp),
 * and each of its waits on a ready flag or on SWS is bounded by
 * Rcc::ready_spins and turns into a false answer. init() may be called
 * again with another Clock type - it starts by parking the system on the
 * HSI, so it works from any state the tree is in, not only from the reset
 * state - but every driver set up for the old rate is then wrong until
 * set up again, and an oscillator a driver had started for itself is
 * turned off if the type does not use it (the CSI an I2C runs on): init()
 * asks for every driver to be set up again. restore() is the verb for the
 * other occasion, the same type put back after a Stop: the CSI a driver had
 * started comes back with the tree, and no driver whose kernel clock it
 * brings back is to be set up again (docs/stm32h5/pwr.md, "The clock a Stop
 * gives back"). A rate change that tells its users is a DynamicClock's
 * business (below): a pack of Clock types switched while the program runs,
 * through the power manager's clock round, by a sequence of its own that
 * never stops PLL2 and PLL3. The Rcc verbs are register accessors with no guard
 * of their own: setup verbs, and a read-modify-write of a register another
 * context also writes is the caller's to serialize. LseRuler is an
 * instrument for a suite and says what it borrows.
 *
 * The header is the STM32H5 clock tree (RCC, RM0481 ch. 11) in the two
 * layers every brio target uses (docs/design/clock.md):
 *
 *  Resources - monostates (all-static types with no instances):
 *    Rcc       the HSI with its divider, the CSI, the HSE (crystal or
 *              bypass, analog or digital), PLL1, PLL2 and PLL3 (configure,
 *              start, lock), the SYSCLK switch with its status readback,
 *              the AHB/APB prescalers, the peripheral clock enables and
 *              resets, the kernel clock multiplexers, the LSE, SysTick's
 *              clock select
 *    (the regulator's voltage scale is stm32h5/pwr.hpp's, the flash
 *    latency stm32h5/flash.hpp's, the instruction cache
 *    stm32h5/icache.hpp's: one chapter, one owner)
 *    LseRuler  the core clock counted against the LSE crystal, for a
 *              suite that measures a rate against an independent ruler
 *
 *  Task - what an application names:
 *    Clock<source, hz, hse_hz, hse_mode, plls>   the static main clock:
 *              one constexpr truth `hz` every driver derives from (there is
 *              no F_CPU in this build), and one per PLL output it runs
 *              (`pll1_q_hz` .. `pll3_r_hz`); init() composes the resources
 *              and reports whether the requested roots and PLLs run.
 *    DynamicClock<Rates<R0, R1, ...>, Users...>   the main clock a program
 *              moves while it runs: a pack of static Clock types, R0 the
 *              boot rate, and the drivers told of each switch; the pack's
 *              kernel PLLs, HSI divider and PLL1 root held still.
 *
 * THE CLOCK MODEL. One SYSCLK, an AHB prescaler (HPRE) below it, three
 * APB prescalers below that, and an enable bit per peripheral that gates
 * its bus clock. Every bus of this family has the same 250 MHz ceiling as
 * the core (11.4: "the maximum frequency of the AHB and APB domains is
 * 250 MHz"), so the task keeps EVERY prescaler at 1: HCLK = PCLK1 = PCLK2
 * = PCLK3 = SYSCLK = `hz`, at every rate, and `apb_hz()` answers `hz`. A
 * peripheral with a kernel-clock multiplexer runs on the source its own
 * driver selects, and each driver's page names its default: the bus clock
 * for the USARTs and the LPTIMs, the HSI for the SPIs and the I2Cs, the
 * HSI48 for the RNG and the USB. The reset selection is not always a clock
 * that runs: SPI1 to SPI3 come out of reset on PLL1's Q output (11.8.42),
 * which does not run unless the type asks for it.
 *
 * THE ORDER, from RM0481 7.3.4, 10.7.2 and 11.4.8, and the facts that
 * decide it:
 *   0. the flash latency is raised to its maximum, five wait states:
 *      enough for every rate at every scale, so nothing below can outrun
 *      the flash (7.3.4: the latency rises before the rate);
 *   1. the HSI on and the system switched to it (a no-op from reset): the
 *      HSI is up within microseconds, and with SYSCLK on it PLL1, the HSI
 *      divider and the scale may all be written - PLL1 cannot be turned
 *      off while it is SYSCLK (11.8.1), HSIDIV is ignored while the HSI
 *      feeds an enabled PLL (11.8.1), and a scale falls only after the
 *      rate has fallen (10.11.5);
 *   2. every PLL off and its ready flag low - PLL1, then PLL2 and PLL3,
 *      whatever the type asks for: PLLxSRC is written only while every PLL
 *      is off (11.8.7 .. 11.8.9), and a PLL left running by an earlier
 *      type would also hold HSIDIV (11.8.1) - and the configuration of
 *      each PLL the type does not run, PLL1 among them, cleared (M = 0, no
 *      root, the R divider 0: 11.8.7 .. 11.8.9, "to save power"); the
 *      system is on the HSI here, so PLL1 is nobody's clock;
 *   3. HSIDIV for the target (8, 16, 32 or 64 MHz; 32 for every target but
 *      an `hsi` one), HSIDIVF waited for;
 *   4. the voltage scale for the target - VOS3 up to 100 MHz, VOS0 above,
 *      never VOS1 or VOS2 (ES0565 2.2.18, stm32h5/pwr.hpp says why, and
 *      what it means on the STM32H523, whose errata sheet has no such
 *      item) unless the type asks for the four scales (RunScales, below) -
 *      in SRAM with interrupts masked;
 *   5. the roots the type uses - the system's and every PLL's: the HSE
 *      (its bypass bits written while it is off, 11.8.1) and the CSI,
 *      waited for;
 *   6. each PLL the type runs configured while off - source, input divider
 *      M and the input range RGE, the VCO range, DIVN and the output
 *      dividers, integer mode, each output enabled where the type asks for
 *      it (11.4.5, 11.8.7 .. 11.8.15) - then all of them started with one
 *      store and their ready flags waited for together (bounded);
 *   7. the AHB and APB prescalers at 1, then the switch, and SWS read back
 *      (11.4.8: the switch takes effect when the target is ready);
 *   8. the flash latency lowered to the target's band (7.3.4: after the
 *      rate) with the prefetch on wherever there is a wait state - never
 *      under the wait states the HSI needs (`wait_states`), since a Stop's
 *      wake and the security system's fall put the core on the HSI with
 *      the latency as it was;
 *   9. the oscillators nothing in the type uses turned off - the HSE, the
 *      CSI (one a PLL of the type runs from stays on); the HSI is kept on
 *      (it is the clock a Stop wakes on and a kernel clock a driver may
 *      select);
 *  10. the instruction cache enabled (stm32h5/icache.hpp), unless the
 *      caller passes IcacheMode::off.
 * restore() is steps 0 to 8, and the CSI where the program had it on.
 *
 * THE PLL RATIO is searched at compile time under 11.4.5 and DS14258
 * tables 48 and 49, one search per PLL over every output the type asks of
 * it (pll_config_for()): the reference (the root over M, M in 1..63) in
 * 2..16 MHz for the wide VCO (128..560 MHz) - tried first, smallest M
 * first, so the largest reference the window allows - or in 1..2 MHz for
 * the medium VCO (150..420 MHz, an output of 210 MHz at most at VOS0 and
 * 88 MHz at VOS3, DS14258 table 49), tried only where the wide range has
 * no ratio; for each M the lowest VCO that is a multiple of every output.
 * DIVN in 4..512; DIVQ and DIVR, and PLL2's and PLL3's DIVP, 1..128;
 * PLL1's DIVP even, 2..128 ("for PLL1, DIVP can only take odd values" of
 * the register: an even division); an exact ratio or a compile error
 * naming the rule. 11.4.5 also recommends the smaller VCO range "to reduce
 * the power consumption", which the search does not follow: the medium VCO
 * takes a reference of 1..2 MHz alone and its outputs stop at 210 MHz, and
 * what it saves is small beside what the VCO's frequency costs - typically
 * 325 uA (VDD and VCORE) at 150 MHz and 725 at 420 (DS14258 table 49),
 * where the wide VCO takes 325 at 128 and 960 at 560 (table 48). The lowest
 * VCO of the chosen reference is the half of the saving it takes.
 * 250 MHz from an 8 MHz crystal is M = 2, N = 125, P = 2:
 * a 4 MHz reference, a 500 MHz VCO, which also makes 25, 50, 100 and
 * 125 MHz on Q or R and never 48 (no VCO in the window is a multiple of
 * 250 and 48 MHz together: the USB's 48 MHz is PLL3's, or PLL1's beside a
 * system clock of 240 MHz). Every kernel output is held to table 48's
 * window at the system clock's scale (1 MHz up to 250 MHz at VOS0, 100 MHz
 * at VOS3) with a message of its own. Those windows are the STM32H562's and
 * H563's data sheet's, and the STM32H523's gives the same figures (DS14540
 * tables 46 and 47, its general operating conditions in table 19); they
 * are enforced on every RM0481 class: the other classes' data sheets were
 * not read (docs/stm32h5/clock.md, "Not covered yet").
 * Integer mode only. The USB's 48 MHz, the one rate a driver here demands
 * exactly, has an integer ratio from every crystal of a whole number of
 * megahertz (test/family_stm32h5/clock.cpp walks them) and none from a
 * UART crystal (11.0592 MHz and the like); the fractional mode, which would
 * come near it, is not built.
 *
 * What is built: `hsi` (the HSI through its divider: 64, 32, 16 or 8 MHz;
 * 32 MHz is the reset state), `csi` (4 MHz), `hse` (the crystal or the
 * bypassed clock undivided), and `pll_hsi`, `pll_csi`, `pll_hse` (PLL1's P
 * output from either root, the HSI at 32 MHz); beside any of them, PLL1's
 * Q and R and PLL2's and PLL3's P, Q and R as kernel clocks, each PLL from
 * the system's root or one named (PllOutputs). The fractional mode, the
 * HSI48, the AHB prescaler and the MCO outputs are not this task's
 * (docs/stm32h5/clock.md says why for each). The AHB prescaler is not
 * built, so an `hsi` rate HSIDIV alone cannot make (anything but 64, 32,
 * 16 or 8 MHz) does not compile.
 *
 * Facts that shape the code (RM0481 11.4, 11.8; ES0565 Rev 9 for the
 * STM32H562 and H563, ES0621 Rev 3 for the STM32H523):
 *  - out of reset the system runs on the HSI with HSIDIV = /2, 32 MHz, at
 *    VOS3 with FLASH_ACR.LATENCY 3 (RCC_CR 0x0000002B and FLASH_ACR 0x13
 *    read on both bench chips; 11.4 says "configured at 32 MHz". 7.3.4's
 *    prose says the flash is clocked "by the 64 MHz HSI" after power-on:
 *    the register and the measured rate say 32, docs/stm32h5/clock.md);
 *  - the HSE takes a crystal or an external clock of 4..50 MHz (DS14258
 *    table 42, DS14540 table 40, and the external clock's tables); HSEBYP
 *    and HSEEXT are
 *    written only while the HSE is off (11.8.1);
 *  - ES0565 2.2.3 (revision A only): the HSE does not oscillate with a
 *    crystal. Not the bench chips' revision (X); a revision-A part would
 *    answer init() with false at the HSE's ready wait, which is the
 *    answer. ES0621 has no such item: the STM32H523's HSE works;
 *  - ES0565 2.2.27 and ES0621 2.2.13 (every revision): PLL1PEN is unprotected while PLL1P
 *    is SYSCLK, and clearing it then deadlocks the system (the protection
 *    acts on PLL1QEN instead). Nothing here writes PLL1CFGR while PLL1
 *    runs - PLL1's three output enables take a write only with PLL1 off
 *    anyway (11.8.7) - and every configuration written for a `pll_*`
 *    source keeps PLL1PEN set; a type that runs PLL1 for Q or R alone
 *    writes PLL1PEN clear, PLL1 being off;
 *  - every PLL stops in Stop and Standby (11.4.5; 11.4.9 clears PLL1ON,
 *    PLL2ON and PLL3ON), so a kernel clock on a PLL output cannot wake its
 *    peripheral from Stop, and the sleep sites' resume_clock() calls
 *    restore() when a kernel PLL reads unlocked (stm32h5/sleep.hpp);
 *  - ES0565 2.2.17 and ES0621 2.2.8 (every revision): the LSE's lowest
 *    drive (LSEDRV = 00, the reset value) is not functional; LseDrive has
 *    no such member and Rcc::lse_enable() writes the drive before LSEON;
 *  - ES0565 2.2.1 and ES0621 2.2.1: on the LQFP packages the LSE may be
 *    disturbed when PC13 toggles - the user key of the STM32H562 boards
 *    and the LED of the STM32H523 board sit on PC13, so a measurement
 *    against the LSE is taken with the key untouched and the LED still;
 *  - 11.4.16: a peripheral's registers may be accessed only two bus-clock
 *    cycles after its enable bit is set; every enable verb below reads
 *    the register back, a load that takes longer than that at the
 *    undivided bus rates this task keeps.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/device_tables.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/watchdog_wait.hpp"
#include "util/clock.hpp"

namespace brio {

// ---- vocabulary -------------------------------------------------------------------

/// RCC_CFGR1.SW / SWS encodings (11.8.5).
enum class SysclkSource : uint8_t { hsi = 0, csi = 1, hse = 2, pll1 = 3 };

/// The root a Clock task runs SYSCLK from.
enum class ClockSource : uint8_t {
    hsi,        ///< the HSI through HSIDIV: 64, 32 (the reset state), 16 or 8 MHz
    csi,        ///< the CSI, 4 MHz
    hse,        ///< the HSE root undivided (crystal or bypass)
    pll_hsi,    ///< PLL1 fed by the HSI at 32 MHz
    pll_csi,    ///< PLL1 fed by the CSI
    pll_hse,    ///< PLL1 fed by the HSE
};

/// How the HSE pins are used (11.8.1): a crystal between OSC_IN and
/// OSC_OUT, an external analog clock into OSC_IN (HSEBYP), or an external
/// digital clock (HSEBYP with HSEEXT).
enum class HseMode : uint8_t { crystal, bypass, bypass_digital };

inline constexpr uint32_t hsi_undivided_hz = 64'000'000u;
inline constexpr uint32_t hsi_reset_hz = 32'000'000u;
inline constexpr uint32_t csi_hz = 4'000'000u;
inline constexpr uint32_t hse_min_hz = 4'000'000u;
inline constexpr uint32_t hse_max_hz = 50'000'000u;

/// RCC_CR.HSIDIV for an HSI rate: 0 for 64 MHz, 1 for 32, 2 for 16, 3 for
/// 8 (11.8.1); 0xFF for a rate the divider cannot make.
constexpr uint8_t hsidiv_code_for(uint32_t hz) {
    switch (hz) {
        case 64'000'000u: return 0;
        case 32'000'000u: return 1;
        case 16'000'000u: return 2;
        case 8'000'000u: return 3;
        default: return 0xFFu;
    }
}

/// PLL1's integer configuration (11.8.7, 11.8.10). `m == 0` means "no
/// configuration". `rge` is PLL1RGE's code for the reference, `medium` the
/// VCO range (PLL1VCOSEL).
struct Pll1Config {
    uint8_t m = 0;
    uint16_t n = 0;
    uint8_t p = 0;
    uint8_t rge = 0;
    bool medium = false;
};

inline constexpr uint32_t pll_wide_ref_min_hz = 2'000'000u;
inline constexpr uint32_t pll_wide_ref_max_hz = 16'000'000u;
inline constexpr uint32_t pll_wide_vco_min_hz = 128'000'000u;
inline constexpr uint32_t pll_wide_vco_max_hz = 560'000'000u;
inline constexpr uint32_t pll_medium_ref_min_hz = 1'000'000u;
inline constexpr uint32_t pll_medium_ref_max_hz = 2'000'000u;
inline constexpr uint32_t pll_medium_vco_min_hz = 150'000'000u;
inline constexpr uint32_t pll_medium_vco_max_hz = 420'000'000u;
/// The medium VCO's output ceiling by scale (DS14258 table 49): 210 MHz
/// at VOS0, 88 MHz at VOS3, the clock task's two default scales, VOS3 for
/// every rate up to 100 MHz (stm32h5/pwr.hpp).
inline constexpr uint32_t pll_medium_out_max_hz = 210'000'000u;
inline constexpr uint32_t pll_medium_out_max_vos3_hz = 88'000'000u;
inline constexpr uint32_t pll_vos3_max_hz = 100'000'000u;

/// PLL1RGE for a reference (11.8.7): 00 1..2 MHz, 01 2..4, 10 4..8, 11
/// 8..16 - a reference on a boundary takes the range above it.
constexpr uint8_t pll_rge_for(uint32_t ref_hz) {
    return ref_hz < 2'000'000u ? 0u : (ref_hz < 4'000'000u ? 1u : (ref_hz < 8'000'000u ? 2u : 3u));
}

/// The three PLLs' roots (PLLxSRC, 11.8.7 .. 11.8.9, the enumerators' values
/// the field's codes). `system` is a request's default: the root the clock
/// task's source names - the HSI after HSIDIV, the CSI or the HSE.
enum class PllRoot : uint8_t { system = 0, hsi = 1, csi = 2, hse = 3 };

/**
 * What a program asks of the PLLs beside the system clock, as RATES: each
 * output's frequency in Hz, 0 for an output that does not run. The fifth
 * template argument of Clock (a structural aggregate, so it can be one):
 *
 *     brio::PllOutputs{.pll3_q = 48'000'000}                // the USB's 48 MHz
 *     brio::PllOutputs{.pll2_p = 80'000'000, .pll2_root = brio::PllRoot::hse}
 *
 * The task searches each PLL's ratio at compile time (pll_config_for()):
 * an exact integer ratio for every output that PLL runs, or a compile
 * error. PLL1's P output is the system clock under a `pll_*` source and is
 * named by the Clock's rate, never here. A root left at `system` is the
 * task's own; PLL1's must be when PLL1 feeds the system clock.
 */
struct PllOutputs {
    uint32_t pll1_q = 0;
    uint32_t pll1_r = 0;
    uint32_t pll2_p = 0;
    uint32_t pll2_q = 0;
    uint32_t pll2_r = 0;
    uint32_t pll3_p = 0;
    uint32_t pll3_q = 0;
    uint32_t pll3_r = 0;
    PllRoot pll1_root = PllRoot::system;
    PllRoot pll2_root = PllRoot::system;
    PllRoot pll3_root = PllRoot::system;
};

/// A PLL output by name: what a driver asks the clock type the rate of
/// (pll_output_hz()).
enum class PllOutput : uint8_t { pll1_p, pll1_q, pll1_r, pll2_p, pll2_q, pll2_r, pll3_p, pll3_q, pll3_r };

/// One PLL's integer configuration (11.8.7 .. 11.8.15): the input divider
/// M (1..63; 0 means "no configuration"), the loop divider N (4..512), the
/// three output dividers as division factors (1..128; 0 for an output that
/// does not run), the reference's range code RGE and the VCO range.
struct PllConfig {
    uint8_t m = 0;
    uint16_t n = 0;
    uint8_t p = 0;
    uint8_t q = 0;
    uint8_t r = 0;
    uint8_t rge = 0;
    bool medium = false;
};

/// DS14258 table 48: a wide-range PLL's P, Q and R outputs, 1 MHz at least
/// and at most 250, 200, 150 or 100 MHz at VOS0..VOS3 (note 2: "limited to
/// the maximum frequency due to the product limitation").
inline constexpr uint32_t pll_out_min_hz = 1'000'000u;
constexpr uint32_t pll_out_max_hz(VoltageScale s) {
    switch (s) {
        case VoltageScale::vos0: return 250'000'000u;
        case VoltageScale::vos1: return 200'000'000u;
        case VoltageScale::vos2: return 150'000'000u;
        default: return 100'000'000u;
    }
}
/// DS14258 table 49: a medium-range PLL's outputs, 1.17 MHz at least and at
/// most 210, 210, 160 or 88 MHz at VOS0..VOS3.
inline constexpr uint32_t pll_medium_out_min_hz = 1'170'000u;
constexpr uint32_t pll_medium_out_max_hz_at(VoltageScale s) {
    switch (s) {
        case VoltageScale::vos0:
        case VoltageScale::vos1: return 210'000'000u;
        case VoltageScale::vos2: return 160'000'000u;
        default: return 88'000'000u;
    }
}

/// Whether `vco` divides into `out` with a factor the divider has (1..128;
/// PLL1's P 2..128 and even, 11.8.10), the factor through `div`. An output
/// of 0 does not run and always fits (`div` 0).
constexpr bool pll_divides(uint64_t vco, uint32_t out, bool even, uint8_t& div) {
    div = 0;
    if (out == 0u) {
        return true;
    }
    if (vco % out != 0u) {
        return false;
    }
    const uint64_t d = vco / out;
    if (d < (even ? 2u : 1u) || d > 128u || (even && (d & 1u) != 0u)) {
        return false;
    }
    div = static_cast<uint8_t>(d);
    return true;
}

/// The exact integer configuration that makes every requested output of
/// one PLL from an `in_hz` root - `p_hz`, `q_hz`, `r_hz`, 0 for an output
/// that does not run; `p_even` for PLL1, whose P divides by even factors
/// only - or a config with m == 0 when none exists (RM0481 11.4.5, DS14258
/// tables 48 and 49): the reference, root / M with M in 1..63 and no
/// remainder, in 2..16 MHz for the wide VCO (128..560 MHz), tried first and
/// smallest M first, or in 1..2 MHz for the medium VCO (150..420 MHz), tried
/// only where the wide range has no ratio and only when every output is
/// inside the medium range's window at `scale`; N in 4..512; for each M the
/// lowest VCO that serves every output. The wide range's output ceiling is
/// the scale's, which the caller judges with a message of its own
/// (pll_out_max_hz()): the search does not refuse on it.
constexpr PllConfig pll_config_for(uint32_t in_hz, uint32_t p_hz, uint32_t q_hz, uint32_t r_hz,
                                   VoltageScale scale, bool p_even) {
    for (uint8_t pass = 0; pass < 2; ++pass) {
        const bool medium = pass == 1;
        if (medium) {
            const uint32_t hi = pll_medium_out_max_hz_at(scale);
            bool fits = true;
            const uint32_t outs[3] = {p_hz, q_hz, r_hz};
            for (uint32_t out : outs) {
                if (out != 0u && (out > hi || out < pll_medium_out_min_hz)) {
                    fits = false;
                }
            }
            if (!fits) {
                break;
            }
        }
        const uint32_t ref_min = medium ? pll_medium_ref_min_hz : pll_wide_ref_min_hz;
        const uint32_t ref_max = medium ? pll_medium_ref_max_hz : pll_wide_ref_max_hz;
        const uint32_t vco_min = medium ? pll_medium_vco_min_hz : pll_wide_vco_min_hz;
        const uint32_t vco_max = medium ? pll_medium_vco_max_hz : pll_wide_vco_max_hz;
        for (uint8_t m = 1; m <= 63; ++m) {
            if (in_hz % m != 0u) {
                continue;
            }
            const uint32_t ref = in_hz / m;
            if (ref < ref_min || ref > ref_max) {
                continue;
            }
            for (uint32_t n = 4; n <= 512u; ++n) {
                const uint64_t vco = static_cast<uint64_t>(ref) * n;
                if (vco < vco_min) {
                    continue;
                }
                if (vco > vco_max) {
                    break;
                }
                uint8_t dp = 0;
                uint8_t dq = 0;
                uint8_t dr = 0;
                if (pll_divides(vco, p_hz, p_even, dp) && pll_divides(vco, q_hz, false, dq) &&
                    pll_divides(vco, r_hz, false, dr)) {
                    return PllConfig{m, static_cast<uint16_t>(n), dp, dq, dr,
                                     medium ? uint8_t{0} : pll_rge_for(ref), medium};
                }
            }
        }
    }
    return PllConfig{};
}

/// Which of the regulator's Run scales a clock may use.
///
/// `two`, the default: VOS3 to 100 MHz and VOS0 above, right on every
/// silicon revision. `four`: each rate at the lowest scale that allows it -
/// VOS3 to 100 MHz, VOS2 to 150, VOS1 to 200, VOS0 to 250 (DS14258 table
/// 20) - so that a rate of 100 to 200 MHz runs at a lower core voltage.
///
/// ES0565 2.2.18 bars VOS1 and VOS2 on revisions A and Z of the STM32H562,
/// H563 and H573, where a flash read there may fail. The revision is the
/// chip's and not the build's, so a rate that needs either scale is refused
/// when it is asked for: init() answers false on such a chip, and a
/// DynamicClock's switch `failed`, the clock back at the rate it left.
enum class RunScales : uint8_t { two, four };

/// The Run scale of a system clock of `hz` under a choice of scales.
constexpr VoltageScale scale_for(uint32_t hz, RunScales scales) {
    if (hz <= pll_vos3_max_hz) {
        return VoltageScale::vos3;
    }
    if (scales == RunScales::four && hz <= pll_out_max_hz(VoltageScale::vos2)) {
        return VoltageScale::vos2;
    }
    if (scales == RunScales::four && hz <= pll_out_max_hz(VoltageScale::vos1)) {
        return VoltageScale::vos1;
    }
    return VoltageScale::vos0;
}

/// The exact integer ratio for `out_hz` from an `in_hz` root on PLL1's P
/// output alone, or a config with m == 0 when none exists: pll_config_for()
/// with the scale `out_hz` itself runs at (scale_for()).
constexpr Pll1Config pll1_config_for(uint32_t in_hz, uint32_t out_hz, RunScales scales = RunScales::two) {
    const PllConfig c = pll_config_for(in_hz, out_hz, 0u, 0u, scale_for(out_hz, scales), true);
    return Pll1Config{c.m, c.n, c.p, c.rge, c.medium};
}

/// What a rate needs from the regulator and the flash: the scale and the
/// wait states. `known == false` where the ladder does not reach the rate
/// or the class's manual was not read.
struct RateRegime {
    bool known = false;
    VoltageScale scale = VoltageScale::vos3;
    uint8_t wait_states = 0;
};

/// The rate's scale (scale_for()) over table 48's bands. On a class whose manual was not read, the reset
/// rate alone, at the reset scale and latency.
constexpr RateRegime regime_for(uint32_t hz, RunScales scales = RunScales::two) {
    constexpr SysclkLadder l = sysclk_ladder();
    if (!l.known) {
        return hz == hsi_reset_hz ? RateRegime{true, VoltageScale::vos3, 3} : RateRegime{};
    }
    if (hz > l.vos0_hz) {
        return RateRegime{};
    }
    const VoltageScale scale = scale_for(hz, scales);
    const uint32_t* bands = scale == VoltageScale::vos3   ? l.vos3_band_hz
                            : scale == VoltageScale::vos2 ? l.vos2_band_hz
                            : scale == VoltageScale::vos1 ? l.vos1_band_hz
                                                          : l.vos0_band_hz;
    for (uint8_t ws = 0; ws < 6; ++ws) {
        if (bands[ws] != 0u && hz <= bands[ws]) {
            return RateRegime{true, scale, ws};
        }
    }
    return RateRegime{};
}

/// The APB buses (11.4). Every one runs at HCLK under this task.
enum class ApbBus : uint8_t { apb1, apb2, apb3 };

/// The LSE oscillator's drive (RCC_BDCR.LSEDRV, 11.8.45). The lowest
/// drive, the register's reset value, is missing on purpose: ES0565
/// 2.2.17 forbids it.
enum class LseDrive : uint8_t { medium_low = 1, medium_high = 2, high = 3 };

/// How the LSE pins are used (RCC_BDCR.LSEBYP and LSEEXT, 11.4.6): a
/// crystal between OSC32_IN and OSC32_OUT, or a digital clock into
/// OSC32_IN. The analog (low-swing) bypass is missing on purpose: ES0565
/// 2.2.25 says it may not work and names the digital bypass as the
/// workaround.
enum class LseMode : uint8_t { crystal, bypass_digital };

/// SysTick's external clock (RCC_CCIPR4.SYSTICKSEL, 11.8.43). The kernel
/// ticker counts the processor clock instead and never reads this.
enum class SysTickClock : uint8_t { hclk_div8 = 0, lsi = 1, lse = 2 };

// ---- the RCC resource -------------------------------------------------------------

/// What a bounded wait of a rate's sequence asks at every turn, beside the
/// flag it waits for: whether the crystal has failed since the sequence
/// began (DynamicClock's FailureWatch). A wait that asks ends with false as
/// soon as it has. This is the answer of a wait nobody asks for, which is
/// every wait of a fixed clock: never, and no code.
struct Unwatched {
    static constexpr bool fell() { return false; }
};

/// Which memories lose their clock while the core sleeps (Rcc::sleep_gate(),
/// whose WARNING about DMA is to be read before choosing). A Sleep stops the
/// CPU's clock alone: the flash interface and the SRAMs keep theirs out of
/// reset, and take current for it. `flash` stops the flash interface's,
/// `memories` the flash's and every SRAM's.
enum class SleepGate : uint8_t { none, flash, memories };

/// The reset and clock control block as a monostate resource.
struct Rcc {
    Rcc() = delete;

    /// Bounded waits on a ready flag: the HSI and the CSI are ready in
    /// microseconds, a crystal in about 2 ms (DS14258 table 42's tSU(HSE)),
    /// PLL1 in 100 us at most (table 48's tLOCK). A poll is about ten
    /// instructions around a peripheral load, some 10 to 20 cycles, so a
    /// million polls is a fault's bound, not a start's: about 0.3 to 0.6 s
    /// on the HSI at 32 MHz, where most of init()'s waits run, and 1 to
    /// 2.5 s at the 8 MHz the slowest `hsi` target leaves it at.
    static constexpr uint32_t ready_spins = 1'000'000u;

    // ---- HSI and its divider (11.4.2, 11.8.1) ------------------------------------
    static void hsi_enable(bool on) { bit(RCC->CR, RCC_CR_HSION, on); }
    static bool hsi_ready() { return (RCC->CR & RCC_CR_HSIRDY) != 0u; }
    static bool hsi_wait_ready() { return wait(RCC->CR, RCC_CR_HSIRDY, true); }

    /// HSIDIV's code (0 = /1 .. 3 = /8) and the rate it gives.
    static uint8_t hsi_divider_code() {
        return static_cast<uint8_t>((RCC->CR & RCC_CR_HSIDIV_Msk) >> RCC_CR_HSIDIV_Pos);
    }
    static uint32_t hsi_hz() { return hsi_undivided_hz >> hsi_divider_code(); }

    /// Write HSIDIV and wait for HSIDIVF: false when the new ratio does not
    /// propagate - which is also what the silicon does while the HSI feeds
    /// an enabled PLL (11.8.1: the write is ignored).
    static bool hsi_divider(uint8_t code) {
        RCC->CR = (RCC->CR & ~RCC_CR_HSIDIV_Msk) | (static_cast<uint32_t>(code & 0x3u) << RCC_CR_HSIDIV_Pos);
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((RCC->CR & RCC_CR_HSIDIVF) != 0u && hsi_divider_code() == (code & 0x3u)) {
                return true;
            }
        }
        return false;
    }

    // ---- CSI (11.4.3) -------------------------------------------------------------------
    /// CSION, and the request remembered: a Stop clears CSION on the bench
    /// chips, where 11.4.9 lists what it clears without it
    /// (docs/stm32h5/pwr.md), so what the program asked for is kept in a
    /// byte of RAM and csi_restore() puts it back.
    static void csi_enable(bool on) {
        csi_asked_ = on;
        bit(RCC->CR, RCC_CR_CSION, on);
    }
    /// The CSI on again and ready if the program had asked for it and a Stop
    /// took it away; nothing otherwise. False when it does not come up.
    static bool csi_restore() {
        if (!csi_asked_ || (RCC->CR & RCC_CR_CSION) != 0u) {
            return true;
        }
        bit(RCC->CR, RCC_CR_CSION, true);
        return csi_wait_ready();
    }
    static bool csi_ready() { return (RCC->CR & RCC_CR_CSIRDY) != 0u; }
    static bool csi_wait_ready() { return wait(RCC->CR, RCC_CR_CSIRDY, true); }
    /// Whether a driver asked for the CSI (csi_enable(true) since the last
    /// csi_enable(false)): what a DynamicClock's switch reads before it
    /// turns the CSI off, so that it never takes a driver's kernel clock.
    static bool csi_asked() { return csi_asked_; }
    /// CSION set or cleared WITHOUT the memory: the clock task's own use of
    /// the CSI as a root (a DynamicClock's switch), which is not a driver's
    /// request and must not keep the CSI on after the rate that used it.
    static void csi_start() { bit(RCC->CR, RCC_CR_CSION, true); }
    static void csi_stop() { bit(RCC->CR, RCC_CR_CSION, false); }

    // ---- HSE (11.4.1, 11.8.1) -----------------------------------------------------------
    /// HSEBYP and HSEEXT are written before HSEON, while the HSE is off
    /// (11.8.1). A HSE already on in another mode is turned off and its
    /// ready flag waited low first; false when it does not go - it is then
    /// in use (SYSCLK, or PLL1's root with PLL1 on) and the hardware keeps
    /// it. Nothing protects the root of PLL2 or PLL3 (11.8.1 names PLL1
    /// alone): this verb with another mode, hse_disable() and
    /// csi_enable(false) take it from under a running one.
    static bool hse_enable(HseMode mode) {
        const uint32_t want = (mode != HseMode::crystal ? RCC_CR_HSEBYP : 0u) |
                              (mode == HseMode::bypass_digital ? RCC_CR_HSEEXT : 0u);
        if ((RCC->CR & RCC_CR_HSEON) != 0u) {
            if ((RCC->CR & (RCC_CR_HSEBYP | RCC_CR_HSEEXT)) == want) {
                return true;
            }
            RCC->CR &= ~RCC_CR_HSEON;
            if (!wait(RCC->CR, RCC_CR_HSERDY, false)) {
                return false;
            }
        }
        RCC->CR = (RCC->CR & ~(RCC_CR_HSEBYP | RCC_CR_HSEEXT)) | want;
        RCC->CR |= RCC_CR_HSEON;
        return true;
    }
    static void hse_disable() { RCC->CR &= ~RCC_CR_HSEON; }
    static bool hse_ready() { return (RCC->CR & RCC_CR_HSERDY) != 0u; }
    /// Bounded wait for HSERDY (ready_spins polls), a running watchdog
    /// served meanwhile where a kick is always safe, the wait cut or
    /// refused where it is not (stm32h5/watchdog_wait.hpp): a crystal or a
    /// clock that never comes makes this the clock init's long wait. Under
    /// an IWDG with a window it asks once and answers false - which is
    /// every wake from a Standby the window was armed before, the IWDG
    /// keeping its registers through it (the same header).
    static bool hse_wait_ready() {
        const uint32_t spins = ready_spins;
        if (hse_ready()) {
            return true;
        }
        WatchdogDuringWait w;
        for (uint32_t i = 0; i < spins; ++i) {
            if (hse_ready()) {
                return true;
            }
            if (!w.serve()) {
                return false;
            }
        }
        return false;
    }
    /// The same wait, ended by `watch` too (Unwatched, above): a sequence's
    /// that asks at every turn whether the crystal has failed. With
    /// Unwatched it is the verb above.
    template <typename Watch>
    static bool hse_wait_ready(Watch watch) {
        if constexpr (std::same_as<Watch, Unwatched>) {
            return hse_wait_ready();
        } else {
            if (hse_ready()) {
                return true;
            }
            WatchdogDuringWait w;
            for (uint32_t i = 0; i < ready_spins; ++i) {
                if (hse_ready()) {
                    return true;
                }
                if (watch.fell() || !w.serve()) {
                    return false;
                }
            }
            return false;
        }
    }
    static bool hse_bypassed() { return (RCC->CR & RCC_CR_HSEBYP) != 0u; }
    /// The HSE's clock security system (11.4.10): armed, it watches the
    /// HSE once it is ready, and a failure stops the HSE (and the PLLs it
    /// feeds), moves the system clock to the HSI or the CSI as STOPWUCK
    /// says, and raises the non-maskable interrupt, HSECSSF standing until
    /// HSECSSC clears it (RCC_CIFR, RCC_CICR) - the NMI runs again until
    /// then. HSECSSON cannot be cleared by software: only a reset or a
    /// Standby disarms it, so this verb only arms.
    static void css_arm() { RCC->CR |= RCC_CR_HSECSSON; }
    static bool css_failed() { return (RCC->CIFR & RCC_CIFR_HSECSSF) != 0u; }
    static void clear_css() { RCC->CICR = RCC_CICR_HSECSSC; }

    /// The PLLs' lock flags as the silicon counts them (11.8.16 to
    /// 11.8.18): PLLxRDYF is "set by hardware when the PLLx locks and
    /// PLLxRDYIE is set", and stays set until PLLxRDYC clears it. With the
    /// RCC's line left disabled in the NVIC, the enable bits make the flags
    /// a record of every lock since the last clear - an instrument a suite
    /// reads to prove a PLL was never stopped. `bits` are pll_lock_flag(i)
    /// values; the CSS's bit is untouched.
    static constexpr uint32_t pll_lock_flag(uint8_t i) {
        return pll_exists(i) ? RCC_CIER_PLL1RDYIE << (i - 1u) : 0u;
    }
    static constexpr uint32_t lock_flag_mask() { return pll_lock_flag(1) | pll_lock_flag(2) | pll_lock_flag(3); }
    static uint32_t lock_flags_watched() { return RCC->CIER & lock_flag_mask(); }
    static void lock_flags_watch(uint32_t bits) {
        RCC->CIER = (RCC->CIER & ~lock_flag_mask()) | (bits & lock_flag_mask());
    }
    static uint32_t lock_flags() { return RCC->CIFR & lock_flag_mask(); }
    static void clear_lock_flags(uint32_t bits) { RCC->CICR = bits & lock_flag_mask(); }
    /// The RCC's own line (the PLL-ready and oscillator-ready interrupts;
    /// the CSS goes to the NMI instead, 11.4.10).
    static constexpr IRQn_Type irq() { return RCC_IRQn; }

    // ---- PLL1 (11.4.5, 11.8.7, 11.8.10, 11.8.11) ------------------------------------------
    static void pll1_enable(bool on) { bit(RCC->CR, RCC_CR_PLL1ON, on); }
    static bool pll1_ready() { return (RCC->CR & RCC_CR_PLL1RDY) != 0u; }
    static bool pll1_wait(bool ready) { return wait(RCC->CR, RCC_CR_PLL1RDY, ready); }

    /// Write PLL1's configuration from a ratio and a root (PLL1SRC: 1 the
    /// HSI, 2 the CSI, 3 the HSE). Refused (false, nothing written) while
    /// PLL1 is on or not yet unlocked - 11.8.7 allows the writes only then -
    /// or when the ratio is empty. pll_configure(1, ...) with the P output
    /// alone: Q and R disabled.
    static bool pll1_configure(const Pll1Config& c, uint8_t src) {
        return pll_configure(1, PllConfig{c.m, c.n, c.p, 0, 0, c.rge, c.medium}, src);
    }

    /// What PLL1's registers hold, as a ratio (`m == 0` when PLL1M is 0,
    /// the prescaler disabled).
    static Pll1Config pll1_config() {
        const uint32_t cfg = RCC->PLL1CFGR;
        const uint32_t div = RCC->PLL1DIVR;
        Pll1Config c{};
        c.m = static_cast<uint8_t>((cfg & RCC_PLL1CFGR_PLL1M_Msk) >> RCC_PLL1CFGR_PLL1M_Pos);
        c.rge = static_cast<uint8_t>((cfg & RCC_PLL1CFGR_PLL1RGE_Msk) >> RCC_PLL1CFGR_PLL1RGE_Pos);
        c.medium = (cfg & RCC_PLL1CFGR_PLL1VCOSEL) != 0u;
        c.n = static_cast<uint16_t>(((div & RCC_PLL1DIVR_PLL1N_Msk) >> RCC_PLL1DIVR_PLL1N_Pos) + 1u);
        c.p = static_cast<uint8_t>(((div & RCC_PLL1DIVR_PLL1P_Msk) >> RCC_PLL1DIVR_PLL1P_Pos) + 1u);
        return c;
    }
    static uint8_t pll1_source() {
        return static_cast<uint8_t>((RCC->PLL1CFGR & RCC_PLL1CFGR_PLL1SRC_Msk) >> RCC_PLL1CFGR_PLL1SRC_Pos);
    }

    // ---- the three PLLs as one kind (11.4.5, 11.8.1, 11.8.7 .. 11.8.15) ------------------
    // PLL1, PLL2 and PLL3 (`i` 1..3; PLL3 where pll3_present) have one
    // register layout: RCC_PLLxCFGR at 0x28 + 4 (i - 1), RCC_PLLxDIVR at
    // 0x34 + 8 (i - 1), RCC_PLLxFRACR four bytes after it, every field at
    // PLL1's position, and PLLxON / PLLxRDY two bits apart in RCC_CR from
    // bit 24. The verbs below address them by that layout, with PLL1's
    // field names; the static_asserts after this class hold it on every
    // header (pll_layout_holds).
    //
    // Each verb refuses a PLL the part has not got (`i` outside 1..3, and 3
    // on the H543/H553, whose RCC_PLL3CFGR is "not available", 11.8.9):
    // nothing is written, and the answer is false, 0 or an empty
    // configuration. A constant `i` folds the test away.
    static constexpr bool pll_exists(uint8_t i) { return i >= 1u && i <= (pll3_present ? 3u : 2u); }
    static constexpr uint32_t pll_on_bit(uint8_t i) {
        return pll_exists(i) ? RCC_CR_PLL1ON << (2u * (i - 1u)) : 0u;
    }
    static constexpr uint32_t pll_ready_bit(uint8_t i) {
        return pll_exists(i) ? RCC_CR_PLL1RDY << (2u * (i - 1u)) : 0u;
    }
    static void pll_enable(uint8_t i, bool on) {
        if (pll_exists(i)) {
            bit(RCC->CR, pll_on_bit(i), on);
        }
    }
    static bool pll_ready(uint8_t i) { return pll_exists(i) && (RCC->CR & pll_ready_bit(i)) != 0u; }
    static bool pll_wait(uint8_t i, bool ready) {
        return pll_exists(i) && wait(RCC->CR, pll_ready_bit(i), ready);
    }
    /// Several PLLs started with one store (`on_bits`: pll_on_bit()s ORed),
    /// and their ready flags waited for together (`ready_bits`), bounded by
    /// ready_spins; false when one does not lock.
    static void plls_start(uint32_t on_bits) { RCC->CR |= on_bits; }
    static bool plls_wait(uint32_t ready_bits) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((RCC->CR & ready_bits) == ready_bits) {
                return true;
            }
        }
        return false;
    }
    /// The same, ended by `watch` too, as hse_wait_ready()'s.
    template <typename Watch>
    static bool plls_wait(uint32_t ready_bits, Watch watch) {
        if constexpr (std::same_as<Watch, Unwatched>) {
            return plls_wait(ready_bits);
        } else {
            for (uint32_t i = 0; i < ready_spins; ++i) {
                if ((RCC->CR & ready_bits) == ready_bits) {
                    return true;
                }
                if (watch.fell()) {
                    return false;
                }
            }
            return false;
        }
    }

    /// PLL2 and PLL3 (where the part has it) off and their ready flags low:
    /// PLLxSRC is written only while EVERY PLL is off (11.8.7 .. 11.8.9), so
    /// a clock task clears the kernel PLLs before it configures any. False
    /// when a ready flag stays up.
    static bool kernel_plls_off() {
        constexpr uint32_t on = RCC_CR_PLL2ON | (pll3_present ? (RCC_CR_PLL2ON << 2u) : 0u);
        constexpr uint32_t rdy = RCC_CR_PLL2RDY | (pll3_present ? (RCC_CR_PLL2RDY << 2u) : 0u);
        RCC->CR &= ~on;
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((RCC->CR & rdy) == 0u) {
                return true;
            }
        }
        return false;
    }

    /// Write PLL i's configuration from a ratio and a root (`src`: 1 the HSI,
    /// 2 the CSI, 3 the HSE): integer mode (FRACEN 0, FRACN 0), each output
    /// enabled where its divider is non-zero. An output that does not run has
    /// its enable clear, and its divider at the reset value (/2) for P and Q
    /// - 0 in PLL1's DIVP is "not allowed" (11.8.10) - and at 0 for R, which
    /// 11.8.7 .. 11.8.9 ask ("DIVR1EN and DIVR1 bits must be set to 0 when
    /// the pll1_r_ck is not used"). Refused (false, nothing written) while
    /// PLL i is on or not yet unlocked - 11.8.7 .. 11.8.15 take M, the
    /// ranges, N and the dividers only then - or when the ratio is empty.
    /// PLLxSRC itself is taken only while every PLL is off (11.8.7): the
    /// caller's order, Clock::init()'s.
    static bool pll_configure(uint8_t i, const PllConfig& c, uint8_t src) {
        if (!pll_exists(i) || c.m == 0u || (RCC->CR & (pll_on_bit(i) | pll_ready_bit(i))) != 0u) {
            return false;
        }
        const auto div = [](uint8_t d) { return static_cast<uint32_t>(d == 0u ? 1u : d - 1u); };
        pll_cfgr(i) = (static_cast<uint32_t>(src & 0x3u) << RCC_PLL1CFGR_PLL1SRC_Pos) |
                      (static_cast<uint32_t>(c.rge) << RCC_PLL1CFGR_PLL1RGE_Pos) |
                      (c.medium ? RCC_PLL1CFGR_PLL1VCOSEL : 0u) |
                      (static_cast<uint32_t>(c.m) << RCC_PLL1CFGR_PLL1M_Pos) |
                      (c.p != 0u ? RCC_PLL1CFGR_PLL1PEN : 0u) | (c.q != 0u ? RCC_PLL1CFGR_PLL1QEN : 0u) |
                      (c.r != 0u ? RCC_PLL1CFGR_PLL1REN : 0u);
        pll_fracr(i) = 0u;
        pll_divr(i) = ((c.r == 0u ? 0u : div(c.r)) << RCC_PLL1DIVR_PLL1R_Pos) |
                      (div(c.q) << RCC_PLL1DIVR_PLL1Q_Pos) |
                      (div(c.p) << RCC_PLL1DIVR_PLL1P_Pos) |
                      (static_cast<uint32_t>(c.n - 1u) << RCC_PLL1DIVR_PLL1N_Pos);
        return true;
    }
    /// PLL i's configuration cleared - no root, M = 0, every output off and
    /// the R divider at 0 - which 11.8.7 .. 11.8.9 ask of a PLL nobody uses
    /// ("to save power"). Only while every PLL is off, as PLLxSRC requires.
    static void pll_unconfigure(uint8_t i) {
        if (pll_exists(i)) {
            pll_cfgr(i) = 0u;
            pll_divr(i) = pll_divr(i) & ~RCC_PLL1DIVR_PLL1R_Msk;
        }
    }
    /// The same, PLLxSRC written with the root code `src` instead of 0: a
    /// DynamicClock whose pack runs PLL2 or PLL3 leaves PLL1's field at the
    /// code it already holds - the field takes a write only while every PLL
    /// is off (11.8.7), and the kernel PLLs run through the switch.
    static void pll_unconfigure(uint8_t i, uint8_t src) {
        if (pll_exists(i)) {
            pll_cfgr(i) = static_cast<uint32_t>(src & 0x3u) << RCC_PLL1CFGR_PLL1SRC_Pos;
            pll_divr(i) = pll_divr(i) & ~RCC_PLL1DIVR_PLL1R_Msk;
        }
    }

    /// What PLL i's registers hold: M, N, the range bits, and each output's
    /// division factor where its enable bit is set (0 where it is clear);
    /// PllConfig{} for a PLL the part has not got.
    static PllConfig pll_config(uint8_t i) {
        if (!pll_exists(i)) {
            return PllConfig{};
        }
        const uint32_t cfg = pll_cfgr(i);
        const uint32_t div = pll_divr(i);
        const auto factor = [&](uint32_t en, uint32_t pos) {
            return static_cast<uint8_t>((cfg & en) != 0u ? ((div >> pos) & 0x7Fu) + 1u : 0u);
        };
        PllConfig c{};
        c.m = static_cast<uint8_t>((cfg & RCC_PLL1CFGR_PLL1M_Msk) >> RCC_PLL1CFGR_PLL1M_Pos);
        c.n = static_cast<uint16_t>(((div & RCC_PLL1DIVR_PLL1N_Msk) >> RCC_PLL1DIVR_PLL1N_Pos) + 1u);
        c.p = factor(RCC_PLL1CFGR_PLL1PEN, RCC_PLL1DIVR_PLL1P_Pos);
        c.q = factor(RCC_PLL1CFGR_PLL1QEN, RCC_PLL1DIVR_PLL1Q_Pos);
        c.r = factor(RCC_PLL1CFGR_PLL1REN, RCC_PLL1DIVR_PLL1R_Pos);
        c.rge = static_cast<uint8_t>((cfg & RCC_PLL1CFGR_PLL1RGE_Msk) >> RCC_PLL1CFGR_PLL1RGE_Pos);
        c.medium = (cfg & RCC_PLL1CFGR_PLL1VCOSEL) != 0u;
        return c;
    }
    /// PLLxSRC, 0 for a PLL the part has not got.
    static uint8_t pll_source(uint8_t i) {
        if (!pll_exists(i)) {
            return 0u;
        }
        return static_cast<uint8_t>((pll_cfgr(i) & RCC_PLL1CFGR_PLL1SRC_Msk) >> RCC_PLL1CFGR_PLL1SRC_Pos);
    }

    // ---- SYSCLK (11.4.8, 11.8.5) and the prescalers (11.8.6) ------------------------------
    static void sysclk_select(SysclkSource s) {
        RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_SW_Msk) | (static_cast<uint32_t>(s) << RCC_CFGR1_SW_Pos);
    }
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((RCC->CFGR1 & RCC_CFGR1_SWS_Msk) >> RCC_CFGR1_SWS_Pos);
    }
    static bool sysclk_wait(SysclkSource s) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if (sysclk_status() == s) {
                return true;
            }
        }
        return false;
    }
    /// The same, ended by `watch` too, as hse_wait_ready()'s.
    template <typename Watch>
    static bool sysclk_wait(SysclkSource s, Watch watch) {
        if constexpr (std::same_as<Watch, Unwatched>) {
            return sysclk_wait(s);
        } else {
            for (uint32_t i = 0; i < ready_spins; ++i) {
                if (sysclk_status() == s) {
                    return true;
                }
                if (watch.fell()) {
                    return false;
                }
            }
            return false;
        }
    }

    /// The AHB prescaler and the three APB prescalers at 1 - the only
    /// setting this task uses (the header comment) - keeping the bus
    /// disable bits as they are.
    static void prescalers_undivided() {
        RCC->CFGR2 &= ~(RCC_CFGR2_HPRE_Msk | RCC_CFGR2_PPRE1_Msk | RCC_CFGR2_PPRE2_Msk | RCC_CFGR2_PPRE3_Msk);
    }
    /// Whether HPRE and the three PPREs all divide by 1 (PPREx 0xx, HPRE
    /// 0xxx are division by one).
    static bool prescalers_are_undivided() {
        const uint32_t v = RCC->CFGR2;
        return (v & RCC_CFGR2_HPRE_3) == 0u && (v & RCC_CFGR2_PPRE1_2) == 0u &&
               (v & RCC_CFGR2_PPRE2_2) == 0u && (v & RCC_CFGR2_PPRE3_2) == 0u;
    }

    // ---- peripheral bus clocks and resets (11.8.19 .. 11.8.32) ----------------------------
    // One verb per register. Each enable reads the register back: 11.4.16's
    // two bus-clock cycles before the peripheral's registers may be used.
    static void ahb1_clock(uint32_t bits, bool on) { gate(RCC->AHB1ENR, bits, on); }
    static void ahb2_clock(uint32_t bits, bool on) { gate(RCC->AHB2ENR, bits, on); }
    static void apb1l_clock(uint32_t bits, bool on) { gate(RCC->APB1LENR, bits, on); }
    static void apb1h_clock(uint32_t bits, bool on) { gate(RCC->APB1HENR, bits, on); }
    static void apb2_clock(uint32_t bits, bool on) { gate(RCC->APB2ENR, bits, on); }
    static void apb3_clock(uint32_t bits, bool on) { gate(RCC->APB3ENR, bits, on); }
    static bool ahb1_clock(uint32_t bits) { return (RCC->AHB1ENR & bits) == bits; }
    static bool ahb2_clock(uint32_t bits) { return (RCC->AHB2ENR & bits) == bits; }
    static bool apb1l_clock(uint32_t bits) { return (RCC->APB1LENR & bits) == bits; }
    static bool apb1h_clock(uint32_t bits) { return (RCC->APB1HENR & bits) == bits; }
    static bool apb2_clock(uint32_t bits) { return (RCC->APB2ENR & bits) == bits; }
    static bool apb3_clock(uint32_t bits) { return (RCC->APB3ENR & bits) == bits; }

    /// A peripheral's reset pulse: set, then clear, in its RSTR register.
    static void ahb1_reset(uint32_t bits) { pulse(RCC->AHB1RSTR, bits); }
    static void ahb2_reset(uint32_t bits) { pulse(RCC->AHB2RSTR, bits); }
    static void apb1l_reset(uint32_t bits) { pulse(RCC->APB1LRSTR, bits); }
    static void apb1h_reset(uint32_t bits) { pulse(RCC->APB1HRSTR, bits); }
    static void apb2_reset(uint32_t bits) { pulse(RCC->APB2RSTR, bits); }
    static void apb3_reset(uint32_t bits) { pulse(RCC->APB3RSTR, bits); }

    // ---- the memories' clocks in Sleep (11.4.16, 11.8.33, 11.8.34) ------------------------
    /// Choose the memories whose clock stops in Sleep: a setup verb of the
    /// main context, called once - the hardware then stops the clock at
    /// every WFI and starts it at every wake. Out of reset: `none`.
    ///
    /// WARNING: A DMA TRANSFER THAT TOUCHES A STOPPED MEMORY IS CORRUPTED
    /// IN SILENCE. The channel does not wait for the wake: it runs to its
    /// end during the Sleep, reads stale data, loses what it writes, and
    /// reports a complete transfer with no error flag (measured,
    /// docs/stm32h5/pwr.md). Nothing here or in the DMA driver checks it;
    /// the choice is the program's to get right:
    ///  - `flash`: no DMA may read the flash while the core sleeps - a
    ///    constant table, or a string literal handed to a transmit engine,
    ///    is in flash;
    ///  - `memories`: no DMA at all may be in flight while the core sleeps -
    ///    a serial receive ring on a DMA channel always is.
    /// In doubt, leave `none`.
    ///
    /// The peripherals' own enables (the other LPEN bits) are left set: a
    /// peripheral whose clock is off in Run has none in Sleep either.
    static void sleep_gate(SleepGate g) {
        gate(RCC->AHB1LPENR, RCC_AHB1LPENR_FLITFLPEN, g == SleepGate::none);
        gate(RCC->AHB1LPENR, RCC_AHB1LPENR_SRAM1LPEN, g != SleepGate::memories);
        gate(RCC->AHB2LPENR, rcc_ahb2_sleep_sram, g != SleepGate::memories);
    }
    /// The choice the registers hold, read from the flash's and SRAM1's bits.
    static SleepGate sleep_gate() {
        const uint32_t v = RCC->AHB1LPENR;
        if ((v & RCC_AHB1LPENR_SRAM1LPEN) == 0u) {
            return SleepGate::memories;
        }
        return (v & RCC_AHB1LPENR_FLITFLPEN) == 0u ? SleepGate::flash : SleepGate::none;
    }

    // ---- kernel clock multiplexers (11.4.12, RCC_CCIPR1..5) ------------------------------
    /// Write a kernel-clock selector field: `reg` is the CCIPR's number,
    /// 1..5, `pos` and `width` the field's place, `code` the source's
    /// value from 11.8.40..11.8.44. The driver that owns the peripheral
    /// knows the field; false for a register number outside 1..5.
    static bool kernel_clock(uint8_t reg, uint32_t pos, uint32_t width, uint32_t code) {
        volatile uint32_t* r = ccipr(reg);
        if (r == nullptr) {
            return false;
        }
        const uint32_t mask = ((1u << width) - 1u) << pos;
        *r = (*r & ~mask) | ((code << pos) & mask);
        return true;
    }
    static uint32_t kernel_clock(uint8_t reg, uint32_t pos, uint32_t width) {
        volatile uint32_t* r = ccipr(reg);
        return r == nullptr ? 0u : ((*r >> pos) & ((1u << width) - 1u));
    }

    // ---- the LSE (11.4.6, 11.8.45) and SysTick's clock (11.8.43) --------------------------
    /// Start the LSE crystal: backup-domain writes enabled (PWR_DBPCR.DBP,
    /// RM0481 10.11.8), the drive written while the oscillator is off,
    /// then LSEON. It does not wait - a crystal takes about 2 s to start
    /// (DS14258's tSU(LSE)) - so the caller polls lse_ready() under its
    /// own time-out. False when the LSE already runs at another drive or
    /// bypassed (the drive and the mode are written only while it is off),
    /// and for a drive code outside 1..3 cast into the enum (ES0565
    /// 2.2.17's 00 among them); true at once when it runs at this one.
    static bool lse_enable(LseDrive drive) {
        if (static_cast<uint8_t>(drive) < 1u || static_cast<uint8_t>(drive) > 3u) {
            return false;
        }
        PWR->DBPCR |= PWR_DBPCR_DBP;
        const uint32_t readback = PWR->DBPCR;   // the write in force before the BDCR access
        (void)readback;
        const uint32_t drv = static_cast<uint32_t>(drive) << RCC_BDCR_LSEDRV_Pos;
        if ((RCC->BDCR & (RCC_BDCR_LSEON | RCC_BDCR_LSERDY)) != 0u) {
            return (RCC->BDCR & (RCC_BDCR_LSEDRV_Msk | RCC_BDCR_LSEBYP)) == drv;
        }
        RCC->BDCR = (RCC->BDCR & ~(RCC_BDCR_LSEDRV_Msk | RCC_BDCR_LSEBYP | RCC_BDCR_LSEEXT)) | drv;
        RCC->BDCR |= RCC_BDCR_LSEON;
        return true;
    }
    static bool lse_ready() { return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u; }

    /// Start the LSE from a digital clock driven into OSC32_IN (11.4.6:
    /// LSEBYP and LSEEXT written while the oscillator is off, then LSEON;
    /// the drive does not apply). The analog bypass is not offered (LseMode
    /// says why). Like lse_enable() it sets DBP and does not wait. False
    /// when the LSE already runs as a crystal; true at once when it runs
    /// bypassed.
    static bool lse_enable_bypass() {
        PWR->DBPCR |= PWR_DBPCR_DBP;
        const uint32_t readback = PWR->DBPCR;
        (void)readback;
        constexpr uint32_t want = RCC_BDCR_LSEBYP | RCC_BDCR_LSEEXT;
        if ((RCC->BDCR & (RCC_BDCR_LSEON | RCC_BDCR_LSERDY)) != 0u) {
            return (RCC->BDCR & want) == want;
        }
        RCC->BDCR = RCC->BDCR | want;
        RCC->BDCR |= RCC_BDCR_LSEON;
        return true;
    }
    /// Stop the LSE (LSEON clear; LSERDY falls six LSE cycles later,
    /// 11.8.45). Needs DBP, which lse_enable() leaves set.
    static void lse_disable() { RCC->BDCR &= ~RCC_BDCR_LSEON; }
    static bool lse_enabled() { return (RCC->BDCR & RCC_BDCR_LSEON) != 0u; }
    static LseMode lse_mode() {
        return (RCC->BDCR & RCC_BDCR_LSEBYP) != 0u ? LseMode::bypass_digital : LseMode::crystal;
    }
    /// LSEDRV as the register holds it, 0..3 (0, the forbidden lowest drive,
    /// is the backup-domain reset value).
    static uint8_t lse_drive_code() {
        return static_cast<uint8_t>((RCC->BDCR & RCC_BDCR_LSEDRV_Msk) >> RCC_BDCR_LSEDRV_Pos);
    }

    /// RCC_CFGR1.RTCPRE: the HSE divided by `div`, 2..63, is the RTC's
    /// clock when RTCSEL selects the HSE (11.8.5: written before RTCSEL,
    /// and the result kept under 1 MHz - the caller's, who knows the HSE's
    /// rate; stm32h5/rtc.hpp's rtc_hse_divider_for() computes one). False,
    /// nothing written, outside 2..63 (0 and 1 are "no clock").
    static bool rtc_hse_divider(uint8_t div) {
        if (div < 2u || div > 63u) {
            return false;
        }
        RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_RTCPRE_Msk) | (static_cast<uint32_t>(div) << RCC_CFGR1_RTCPRE_Pos);
        return true;
    }
    static uint8_t rtc_hse_divider() {
        return static_cast<uint8_t>((RCC->CFGR1 & RCC_CFGR1_RTCPRE_Msk) >> RCC_CFGR1_RTCPRE_Pos);
    }

    // ---- the LSI (11.4.7, RCC_BDCR) and the HSI48 (11.4.4, RCC_CR) -----------------------
    /// The LSI, the IWDG's clock (the IWDG's start key turns it on by
    /// itself and holds it on while the watchdog runs) and a kernel clock
    /// of the RTC, the RNG and SysTick. It does not wait: the caller polls
    /// lsi_ready() under its own time-out (DS14258's tSU(LSI)).
    static void lsi_enable(bool on) { bit(RCC->BDCR, RCC_BDCR_LSION, on); }
    static bool lsi_ready() { return (RCC->BDCR & RCC_BDCR_LSIRDY) != 0u; }
    /// The HSI48, the RNG's kernel clock at reset (RCC_CCIPR5.RNGSEL = 00)
    /// and the USB's. Bounded wait for its ready flag.
    static void hsi48_enable(bool on) { bit(RCC->CR, RCC_CR_HSI48ON, on); }
    static bool hsi48_ready() { return (RCC->CR & RCC_CR_HSI48RDY) != 0u; }
    static bool hsi48_wait_ready() { return wait(RCC->CR, RCC_CR_HSI48RDY, true); }

    // ---- the clocks of a Stop (11.4.9, tables 119 and 120) ----------------------------
    /// RCC_CFGR1.STOPWUCK: the system clock a wake from Stop starts on - the
    /// HSI at the rate HSIDIV gave it before the Stop (clear, the reset
    /// value) or the CSI at 4 MHz (set), which 10.8.5 says wakes sooner.
    /// 11.8.5's caution: not to be changed while the HSE's clock security
    /// system is on (css_arm()) with the HSE the system clock - a program
    /// that arms the system sets this first.
    static void stop_wake_on_csi(bool on) { bit(RCC->CFGR1, RCC_CFGR1_STOPWUCK, on); }
    static bool stop_wake_on_csi() { return (RCC->CFGR1 & RCC_CFGR1_STOPWUCK) != 0u; }
    /// RCC_CFGR1.STOPKERWUCK: the kernel clock a wake from Stop starts, the
    /// HSI (clear, the reset value) or the CSI (set); table 119: where it
    /// differs from STOPWUCK both oscillators start at the wake.
    static void stop_kernel_wake_on_csi(bool on) { bit(RCC->CFGR1, RCC_CFGR1_STOPKERWUCK, on); }
    static bool stop_kernel_wake_on_csi() { return (RCC->CFGR1 & RCC_CFGR1_STOPKERWUCK) != 0u; }
    /// RCC_CR.HSIKERON / CSIKERON: the oscillator kept running, its output
    /// gated, through a Stop - available at once at the wake or to a
    /// peripheral's kernel-clock request, at its running current (table 120).
    static void hsi_on_in_stop(bool on) { bit(RCC->CR, RCC_CR_HSIKERON, on); }
    static bool hsi_on_in_stop() { return (RCC->CR & RCC_CR_HSIKERON) != 0u; }
    static void csi_on_in_stop(bool on) { bit(RCC->CR, RCC_CR_CSIKERON, on); }
    static bool csi_on_in_stop() { return (RCC->CR & RCC_CR_CSIKERON) != 0u; }

    /// SysTick's external clock (SYSTICKSEL). 11.8.43's note: HCLK at least
    /// four times the LSE or LSI, which every rate of this task is.
    static void systick_clock(SysTickClock c) {
        RCC->CCIPR4 = (RCC->CCIPR4 & ~RCC_CCIPR4_SYSTICKSEL_Msk) |
                      (static_cast<uint32_t>(c) << RCC_CCIPR4_SYSTICKSEL_Pos);
    }

private:
    static inline bool csi_asked_ = false;

    static void bit(volatile uint32_t& reg, uint32_t mask, bool on) {
        if (on) {
            reg |= mask;
        } else {
            reg &= ~mask;
        }
    }
    static bool wait(volatile uint32_t& reg, uint32_t mask, bool set) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if (((reg & mask) != 0u) == set) {
                return true;
            }
        }
        return false;
    }
    static void gate(volatile uint32_t& reg, uint32_t bits, bool on) {
        bit(reg, bits, on);
        const uint32_t readback = reg;      // 11.4.16's two cycles
        (void)readback;
    }
    static void pulse(volatile uint32_t& reg, uint32_t bits) {
        reg |= bits;
        const uint32_t readback = reg;
        (void)readback;
        reg &= ~bits;
    }
    static volatile uint32_t& pll_cfgr(uint8_t i) {
        return *reinterpret_cast<volatile uint32_t*>(reinterpret_cast<uintptr_t>(&RCC->PLL1CFGR) + 4u * (i - 1u));
    }
    static volatile uint32_t& pll_divr(uint8_t i) {
        return *reinterpret_cast<volatile uint32_t*>(reinterpret_cast<uintptr_t>(&RCC->PLL1DIVR) + 8u * (i - 1u));
    }
    static volatile uint32_t& pll_fracr(uint8_t i) {
        return *reinterpret_cast<volatile uint32_t*>(reinterpret_cast<uintptr_t>(&RCC->PLL1FRACR) + 8u * (i - 1u));
    }
    static volatile uint32_t* ccipr(uint8_t reg) {
        switch (reg) {
            case 1: return &RCC->CCIPR1;
            case 2: return &RCC->CCIPR2;
            case 3: return &RCC->CCIPR3;
            case 4: return &RCC->CCIPR4;
            case 5: return &RCC->CCIPR5;
            default: return nullptr;
        }
    }
};

/// The layout Rcc's numbered PLL verbs compute their addresses and bits
/// from (4 (i - 1) and 8 (i - 1) bytes, PLLxON and PLLxRDY two bits apart,
/// every field at PLL1's position), held against this header's own
/// register names; PLL3's half is pll3_layout_holds in
/// stm32h5/device_tables.hpp, where the part's macros are asked.
static_assert(offsetof(RCC_TypeDef, PLL2CFGR) - offsetof(RCC_TypeDef, PLL1CFGR) == 4u &&
                  offsetof(RCC_TypeDef, PLL2DIVR) - offsetof(RCC_TypeDef, PLL1DIVR) == 8u &&
                  offsetof(RCC_TypeDef, PLL2FRACR) - offsetof(RCC_TypeDef, PLL1FRACR) == 8u,
              "brio Rcc: RCC_PLL2CFGR, PLL2DIVR and PLL2FRACR sit at PLL1's place plus 4, 8 and 8 bytes");
static_assert(RCC_CR_PLL2ON == (RCC_CR_PLL1ON << 2) && RCC_CR_PLL2RDY == (RCC_CR_PLL1RDY << 2),
              "brio Rcc: PLL2ON and PLL2RDY sit two bits above PLL1's");
static_assert(RCC_PLL2CFGR_PLL2SRC_Msk == RCC_PLL1CFGR_PLL1SRC_Msk &&
                  RCC_PLL2CFGR_PLL2RGE_Msk == RCC_PLL1CFGR_PLL1RGE_Msk &&
                  RCC_PLL2CFGR_PLL2VCOSEL == RCC_PLL1CFGR_PLL1VCOSEL &&
                  RCC_PLL2CFGR_PLL2M_Msk == RCC_PLL1CFGR_PLL1M_Msk &&
                  RCC_PLL2CFGR_PLL2PEN == RCC_PLL1CFGR_PLL1PEN && RCC_PLL2CFGR_PLL2QEN == RCC_PLL1CFGR_PLL1QEN &&
                  RCC_PLL2CFGR_PLL2REN == RCC_PLL1CFGR_PLL1REN &&
                  RCC_PLL2DIVR_PLL2N_Msk == RCC_PLL1DIVR_PLL1N_Msk && RCC_PLL2DIVR_PLL2P_Msk == RCC_PLL1DIVR_PLL1P_Msk &&
                  RCC_PLL2DIVR_PLL2Q_Msk == RCC_PLL1DIVR_PLL1Q_Msk && RCC_PLL2DIVR_PLL2R_Msk == RCC_PLL1DIVR_PLL1R_Msk,
              "brio Rcc: PLL2's fields sit at PLL1's positions");
static_assert(pll3_layout_holds, "brio Rcc: PLL3's registers, bits and fields follow PLL1's and PLL2's layout");

/// A request's root resolved: `system` stands for the source's oscillator.
constexpr PllRoot pll_root_resolved(PllRoot r, PllRoot system) { return r == PllRoot::system ? system : r; }

/// What a root feeds a PLL: the HSI after HSIDIV (`hsidiv`'s code), the CSI,
/// the HSE at `hse_hz`.
constexpr uint32_t pll_root_hz(PllRoot r, uint32_t hse_hz, uint8_t hsidiv) {
    return r == PllRoot::hse ? hse_hz : (r == PllRoot::csi ? csi_hz : (hsi_undivided_hz >> hsidiv));
}

/// DS14258 table 48's window on a kernel output at the scale the system
/// clock runs at: 1 MHz at least, pll_out_max_hz() at most - 250 MHz at
/// VOS0, 100 MHz at VOS3, the task's two default scales. 0 (not run) fits.
constexpr bool pll_out_in_window(uint32_t out, VoltageScale s) {
    return out == 0u || (out >= pll_out_min_hz && out <= pll_out_max_hz(s));
}

// ---- the clock TASK -------------------------------------------------------------------

/// The dynamic clock (below): declared here, so that a static Clock can name
/// it the one friend that brings a member of its pack up.
template <typename RateList, ClockUser... Users>
struct DynamicClock;

/**
 * Clock<source, hz, hse_hz, hse_mode, plls>: the static main clock.
 *
 *   using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
 *   constexpr SysClock clock;
 *   if (!SysClock::init()) { for (;;) {} }   // false: a root did not come up
 *
 * `hz` is SYSCLK = HCLK = every PCLK. All constexpr, so every divisor
 * built from it folds. `plls` (PllOutputs, empty by default) names the
 * kernel clocks the task also runs: the rate of each PLL output it asks
 * for, and each PLL's root; `pll1_q_hz` .. `pll3_r_hz` state them back, 0
 * for an output the type does not run, and a driver that selects an output
 * checks it against that rate (pll_output_hz()). `scales` is the choice of
 * the regulator's Run scales (RunScales, above; FourScaleClock below names
 * the other one).
 */
template <ClockSource src, uint32_t sys_hz, uint32_t hse_hz = 0, HseMode hse_mode = HseMode::crystal,
          PllOutputs outs = PllOutputs{}, RunScales scales = RunScales::two>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = sys_hz;
    static constexpr bool is_static = true;
    /// How the HSE pins are used, where the type runs the HSE.
    static constexpr HseMode hse_pins = hse_mode;

    /// Whether `f.template operator()<R>()` holds for every rate this clock
    /// runs at: this type alone (a static clock is a pack of one). The one
    /// question a driver asks of a check that depends on the rate or its
    /// scale (clock_every_rate(), below).
    template <typename F>
    static constexpr bool every_rate(F f) {
        return f.template operator()<Clock>();
    }

    static constexpr bool uses_hse = src == ClockSource::hse || src == ClockSource::pll_hse;
    static constexpr bool uses_csi = src == ClockSource::csi || src == ClockSource::pll_csi;
    static constexpr bool uses_pll =
        src == ClockSource::pll_hsi || src == ClockSource::pll_csi || src == ClockSource::pll_hse;

    static_assert(rm0481_class || (src == ClockSource::hsi && sys_hz == hsi_reset_hz),
                  "brio Clock: this part's reference manual was not read (the H503's RM0492, the "
                  "H5Ex/H5Fx classes'): only the reset state, ClockSource::hsi at 32 MHz, compiles "
                  "(stm32h5/device_tables.hpp)");
    static_assert(!uses_hse || hse_hz != 0u,
                  "brio Clock: an HSE root needs its rate as the third argument");
    static_assert(!uses_hse || (hse_hz >= hse_min_hz && hse_hz <= hse_max_hz),
                  "brio Clock: the HSE takes a crystal or a clock of 4..50 MHz (DS14258 table 42)");
    static_assert(src != ClockSource::hsi || hsidiv_code_for(sys_hz) != 0xFFu,
                  "brio Clock: the hsi root runs at 64, 32, 16 or 8 MHz (HSIDIV) - the AHB "
                  "prescaler is declared and not built");
    static_assert(src != ClockSource::csi || sys_hz == csi_hz,
                  "brio Clock: the csi root runs 4 MHz undivided");
    static_assert(src != ClockSource::hse || sys_hz == hse_hz,
                  "brio Clock: the hse root runs the HSE rate undivided");

    /// HSIDIV's code for this task: the target's for `hsi`, /2 (32 MHz, the
    /// reset value) for every other root.
    static constexpr uint8_t hsidiv = src == ClockSource::hsi ? hsidiv_code_for(sys_hz) : uint8_t{1};

    static constexpr uint32_t root_hz =
        uses_hse ? hse_hz : (uses_csi ? csi_hz : (hsi_undivided_hz >> hsidiv));

    static constexpr RateRegime regime = regime_for(sys_hz, scales);
    static_assert(scales == RunScales::two || middle_scales_read,
                  "brio Clock: the four Run scales are offered where the class's errata sheet was read "
                  "for VOS1 and VOS2 (the STM32H562, H563, H573, H523 and H533) - take the default two");
    static_assert(!rm0481_class || regime.known,
                  "brio Clock: this rate is above the part's ceiling (250 MHz at VOS0, RM0481 "
                  "table 48)");
    /// The wait states the task writes for this rate: table 48's for it
    /// (`regime`), and never fewer than the HSI at this type's HSIDIV needs
    /// at VOS3. A Stop's wake (11.4.9, 10.5.2: VOS3) and the clock security
    /// system (11.4.10) put the core on the HSI with FLASH_ACR as it was,
    /// so a rate of 20 MHz or less (0 WS at VOS3) would otherwise fetch at
    /// 32 MHz with no wait state until the tree is put back: it keeps 1.
    /// STOPWUCK's CSI, 4 MHz, needs none.
    static constexpr uint8_t wait_states = regime.wait_states > regime_for(hsi_undivided_hz >> hsidiv).wait_states
                                               ? regime.wait_states
                                               : regime_for(hsi_undivided_hz >> hsidiv).wait_states;

    // ---- the kernel PLLs (PllOutputs) ------------------------------------------------
    static constexpr PllOutputs plls = outs;
    /// Whether PLL1 runs Q or R for a peripheral, and whether PLL2 and PLL3 run.
    static constexpr bool pll1_kernel = outs.pll1_q != 0u || outs.pll1_r != 0u;
    static constexpr bool pll1_runs = uses_pll || pll1_kernel;
    static constexpr bool pll2_runs = outs.pll2_p != 0u || outs.pll2_q != 0u || outs.pll2_r != 0u;
    static constexpr bool pll3_runs = outs.pll3_p != 0u || outs.pll3_q != 0u || outs.pll3_r != 0u;
    /// Whether this type asks for any PLL output beyond the system clock.
    static constexpr bool requests_plls = pll1_kernel || pll2_runs || pll3_runs;

    static_assert(!requests_plls || rm0481_class,
                  "brio Clock: the PLL outputs are offered where RM0481 is the part's manual; on this "
                  "class only the reset state compiles (stm32h5/device_tables.hpp)");
    static_assert(!pll3_runs || pll3_present,
                  "brio Clock: this part has no PLL3 (the H543/H553, RM0481 11.4.5 note a); its kernel "
                  "fields name a PLL2 output at PLL3's code where they have one (11.8.43)");
    static_assert(!uses_pll || outs.pll1_root == PllRoot::system,
                  "brio Clock: PLL1 runs the system clock under this source, so its root is the source's: "
                  "leave PllOutputs::pll1_root at system");

    /// The root a request's `system` stands for: the source's oscillator.
    static constexpr PllRoot system_root =
        uses_hse ? PllRoot::hse : (uses_csi ? PllRoot::csi : PllRoot::hsi);
    static constexpr PllRoot pll1_root = pll_root_resolved(outs.pll1_root, system_root);
    static constexpr PllRoot pll2_root = pll_root_resolved(outs.pll2_root, system_root);
    static constexpr PllRoot pll3_root = pll_root_resolved(outs.pll3_root, system_root);
    /// PLL i's root (1..3) as the type resolves it.
    static constexpr PllRoot pll_root(uint8_t i) { return i == 1u ? pll1_root : (i == 2u ? pll2_root : pll3_root); }

    /// Whether the task keeps the HSE and the CSI running: the system's root,
    /// or the root of a PLL the type runs (step 9 of init() turns off only
    /// what nobody uses).
    static constexpr bool hse_runs = uses_hse || (pll1_runs && pll1_root == PllRoot::hse) ||
                                     (pll2_runs && pll2_root == PllRoot::hse) ||
                                     (pll3_runs && pll3_root == PllRoot::hse);
    static constexpr bool csi_runs = uses_csi || (pll1_runs && pll1_root == PllRoot::csi) ||
                                     (pll2_runs && pll2_root == PllRoot::csi) ||
                                     (pll3_runs && pll3_root == PllRoot::csi);
    /// The HSE's rate while the task keeps it running, 0 otherwise.
    static constexpr uint32_t hse_clock_hz = hse_runs ? hse_hz : 0u;
    /// Whether every root a PLL is asked to run from has a rate (the HSE's,
    /// for a PLL on it under a source that does not use it): the searches
    /// below are judged only then, so a missing rate fails on its own message.
    static constexpr bool pll_roots_known = uses_hse || !hse_runs || (hse_hz >= hse_min_hz && hse_hz <= hse_max_hz);
    static_assert(pll_roots_known,
                  "brio Clock: a PLL on the HSE needs the HSE's rate as the third argument, a crystal or "
                  "a clock of 4..50 MHz (DS14258 table 42)");

    /// The rates of the outputs the type runs, 0 for the others.
    static constexpr uint32_t pll1_p_hz = uses_pll ? sys_hz : 0u;
    static constexpr uint32_t pll1_q_hz = outs.pll1_q;
    static constexpr uint32_t pll1_r_hz = outs.pll1_r;
    static constexpr uint32_t pll2_p_hz = outs.pll2_p;
    static constexpr uint32_t pll2_q_hz = outs.pll2_q;
    static constexpr uint32_t pll2_r_hz = outs.pll2_r;
    static constexpr uint32_t pll3_p_hz = outs.pll3_p;
    static constexpr uint32_t pll3_q_hz = outs.pll3_q;
    static constexpr uint32_t pll3_r_hz = outs.pll3_r;

    static_assert(pll_out_in_window(outs.pll1_q, regime.scale) && pll_out_in_window(outs.pll1_r, regime.scale) &&
                      pll_out_in_window(outs.pll2_p, regime.scale) && pll_out_in_window(outs.pll2_q, regime.scale) &&
                      pll_out_in_window(outs.pll2_r, regime.scale) && pll_out_in_window(outs.pll3_p, regime.scale) &&
                      pll_out_in_window(outs.pll3_q, regime.scale) && pll_out_in_window(outs.pll3_r, regime.scale),
                  "brio Clock: a PLL output is outside DS14258 table 48's window at the scale the system "
                  "clock runs at - 1 MHz at least, 250 MHz at VOS0 (above 100 MHz of system clock) and "
                  "100 MHz at VOS3 at most");

    /// Each PLL's searched configuration (pll_config_for()); PLL1's covers
    /// P (the system clock, under a `pll_*` source) with Q and R.
    static constexpr PllConfig pll1_config =
        pll1_kernel ? pll_config_for(pll_root_hz(pll1_root, hse_hz, hsidiv), pll1_p_hz, outs.pll1_q, outs.pll1_r, regime.scale, true)
                    : PllConfig{};
    static constexpr PllConfig pll2_config =
        pll2_runs ? pll_config_for(pll_root_hz(pll2_root, hse_hz, hsidiv), outs.pll2_p, outs.pll2_q, outs.pll2_r, regime.scale, false)
                  : PllConfig{};
    static constexpr PllConfig pll3_config =
        pll3_runs ? pll_config_for(pll_root_hz(pll3_root, hse_hz, hsidiv), outs.pll3_p, outs.pll3_q, outs.pll3_r, regime.scale, false)
                  : PllConfig{};
    static_assert(!pll1_kernel || !pll_roots_known || pll1_config.m != 0u,
                  "brio Clock: no exact PLL1 ratio makes the system clock and the PLL1 outputs asked for "
                  "together (RM0481 11.4.5: one VCO, a multiple of every output, reference root / M in 2..16 "
                  "MHz with a 128..560 MHz VCO or 1..2 MHz with 150..420 MHz; DIVN 4..512; DIVP even, "
                  "DIVQ and DIVR 1..128) - another PLL, PLL3 for the USB's 48 MHz, may make it");
    static_assert(!pll2_runs || !pll_roots_known || pll2_config.m != 0u,
                  "brio Clock: no exact PLL2 ratio makes the PLL2 outputs asked for together (RM0481 "
                  "11.4.5: one VCO, a multiple of every output, reference root / M in 2..16 MHz with a "
                  "128..560 MHz VCO or 1..2 MHz with 150..420 MHz; DIVN 4..512; DIVP, DIVQ, DIVR 1..128)");
    static_assert(!pll3_runs || !pll_roots_known || pll3_config.m != 0u,
                  "brio Clock: no exact PLL3 ratio makes the PLL3 outputs asked for together (RM0481 "
                  "11.4.5: one VCO, a multiple of every output, reference root / M in 2..16 MHz with a "
                  "128..560 MHz VCO or 1..2 MHz with 150..420 MHz; DIVN 4..512; DIVP, DIVQ, DIVR 1..128)");

    /// PLL1's P ratio (Pll1Config): the P-only search's, or the searched
    /// pll1_config's view where PLL1 also runs Q or R.
    static constexpr Pll1Config pll =
        uses_pll ? (pll1_kernel ? Pll1Config{pll1_config.m, pll1_config.n, pll1_config.p, pll1_config.rge,
                                             pll1_config.medium}
                                : pll1_config_for(root_hz, sys_hz, scales))
                 : Pll1Config{};
    static_assert(!uses_pll || pll1_kernel || pll.m != 0u,
                  "brio Clock: no exact PLL1 ratio for this rate (RM0481 11.4.5: the reference "
                  "root / M in 2..16 MHz with a 128..560 MHz VCO, or in 1..2 MHz with a 150..420 "
                  "MHz VCO; DIVN 4..512; DIVP even, 2..128)");
    static constexpr uint8_t pll_source =
        src == ClockSource::pll_hse ? uint8_t{3} : (src == ClockSource::pll_csi ? uint8_t{2} : uint8_t{1});
    /// PLL1's whole configuration as init() writes it, whatever runs it.
    static constexpr PllConfig pll1_written =
        pll1_kernel ? pll1_config : PllConfig{pll.m, pll.n, pll.p, 0, 0, pll.rge, pll.medium};

    /// The ready flags of the kernel PLLs this type runs (the header comment's
    /// term: PLL2, PLL3, and PLL1 where it is not the system clock's);
    /// resume_clock() after a Stop, which clears every PLLxON, reads them.
    static constexpr uint32_t kernel_pll_ready_bits =
        ((pll1_kernel && !uses_pll) ? Rcc::pll_ready_bit(1) : 0u) | (pll2_runs ? Rcc::pll_ready_bit(2) : 0u) |
        (pll3_runs ? Rcc::pll_ready_bit(3) : 0u);
    /// Whether every kernel PLL this type runs is locked now: one load of
    /// RCC_CR, none for a type that runs none.
    static bool kernel_plls_running() {
        if constexpr (kernel_pll_ready_bits == 0u) {
            return true;
        } else {
            return (RCC->CR & kernel_pll_ready_bits) == kernel_pll_ready_bits;
        }
    }

    /// Every bus at HCLK (the header comment).
    static constexpr uint32_t hclk_hz = sys_hz;
    static constexpr uint32_t pclk1_hz = sys_hz;
    static constexpr uint32_t pclk2_hz = sys_hz;
    static constexpr uint32_t pclk3_hz = sys_hz;

    static constexpr SysclkSource sysclk_source =
        uses_pll ? SysclkSource::pll1
                 : (src == ClockSource::hse ? SysclkSource::hse
                                            : (src == ClockSource::csi ? SysclkSource::csi : SysclkSource::hsi));

    /// The clock security system's interrupt body under this fixed clock,
    /// for a program that armed the system (Rcc::css_arm()) over an HSE
    /// rate: its NMI handler calls it. False when the security system was
    /// not the reason (its flag down: the caller's to handle). Otherwise
    /// the flag is cleared and OnFault::fault() runs: the silicon has moved
    /// the system clock to the HSI (or the CSI, by STOPWUCK), nothing in a program with a fixed clock
    /// can follow the new rate, so the default (util/clock.hpp's
    /// CrystalFaultPanic) stops the program on platform P; a program that
    /// would rather carry on names a type of its own with a static fault().
    /// True if fault() returns.
    template <Platform P, class OnFault = CrystalFaultPanic<P>>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(uses_hse, "brio Clock: the failure body watches the HSE, and this rate does not use it");
        if (!Rcc::css_failed()) {
            return false;
        }
        Rcc::clear_css();
        OnFault::fault();
        return true;
    }

    /// Bring the tree to the named rate, from whatever state it is in (the
    /// header comment's steps). False, and the tree left where it stopped,
    /// when a root does not come up, a PLL does not lock or a readback does
    /// not agree - the program is then not at the rate this type states, so
    /// the answer is read. Main context, first thing in main() and before
    /// any driver's init(clock); it masks interrupts only inside the change
    /// of scale, and every wait is bounded. `cache` leaves the instruction
    /// cache on (the default) or off. An oscillator the type does not use is
    /// turned off, one a driver started for itself among them (the CSI of an
    /// I2C): every driver is set up again after an init().
    static bool init(IcacheMode cache = IcacheMode::on) {
        if (!bring_up()) {
            return false;
        }
        // 9. what the target does not use, off.
        if constexpr (!hse_runs) {
            Rcc::hse_disable();
        }
        if constexpr (!csi_runs) {
            Rcc::csi_enable(false);
        }
        // 10. the instruction cache.
        return cache == IcacheMode::on ? Icache::enable() : Icache::disable();
    }

    /// Put the same type's tree back after a Stop (stm32h5/sleep.hpp's
    /// resume_clock() calls it): the header comment's steps 0 to 8, then the
    /// CSI on again if the program had asked for it with Rcc::csi_enable()
    /// (the Stop cleared CSION), the instruction cache left as it is (a Stop
    /// keeps ICACHE_CR) - so a driver that runs on the CSI it started itself,
    /// or on a PLL output of the type, has its kernel clock again and needs
    /// no new setup. An HSE the type does not use and the HSI48, both of
    /// which a Stop turns off, are not this task's: their users bring them
    /// back (docs/stm32h5/pwr.md). The answer, the context and the waits are
    /// init()'s.
    static bool restore() { return bring_up() && Rcc::csi_restore(); }

private:
    template <typename RateList, ClockUser... Users>
    friend struct DynamicClock;

    /// init() for a member of a DynamicClock's pack - its boot; the pack's
    /// restore() is its own switch's sequence - the same steps, two facts
    /// of the pack apart. `pll1_idle_src` is the root code
    /// PLL1SRC is written with where this rate does not run PLL1 - the code
    /// the pack's PLL1 rates use while a kernel PLL runs through every
    /// switch, since PLL1SRC takes a write only while every PLL is off
    /// (11.8.7), 0 otherwise. The CSI this rate runs from is started
    /// without Rcc's memory of a driver's request, so that a later switch
    /// to a rate that does not use it turns it off.
    /// `Watch` ends the sequence's waits once the crystal has failed.
    template <uint8_t pll1_idle_src, typename Watch>
    static bool init_in_pack(IcacheMode cache) {
        if (!bring_up<pll1_idle_src, false, Watch>()) {
            return false;
        }
        if constexpr (!hse_runs) {
            Rcc::hse_disable();
        }
        if constexpr (!csi_runs) {
            Rcc::csi_enable(false);
        }
        return cache == IcacheMode::on ? Icache::enable() : Icache::disable();
    }

    /// The steps init() and restore() share, 0 to 8. `pll1_idle_src` and
    /// `remember_csi` are init_in_pack()'s; a static clock's are 0 and true.
    /// `Watch` is asked at every turn of the waits a failure of the crystal
    /// could keep waiting (Unwatched, above: a static clock's, no code):
    /// HSERDY and the PLLs' ready flags, which never rise then - the
    /// security system stops every PLL the HSE feeds (11.4.10) - and SWS,
    /// which it moves to the HSI, or to the CSI where STOPWUCK says so. The
    /// rest are no crystal's: the HSI's and the CSI's own ready flags, a
    /// stopped PLL's falling one, HSIDIVF, the voltage scale's
    /// (PWR_VOSSR) and a register read back.
    template <uint8_t pll1_idle_src = 0u, bool remember_csi = true, typename Watch = Unwatched>
    static bool bring_up() {
        // 0. the flash slow enough for anything below.
        if (!FlashLatency::set(FlashLatency::max_wait_states)) {
            return false;
        }
        // 1. park on the HSI.
        Rcc::hsi_enable(true);
        if (!Rcc::hsi_wait_ready()) {
            return false;
        }
        Rcc::sysclk_select(SysclkSource::hsi);
        if (!Rcc::sysclk_wait(SysclkSource::hsi, Watch{})) {
            return false;
        }
        // 2. every PLL off, those this type does not run cleared.
        Rcc::pll1_enable(false);
        if (!Rcc::pll1_wait(false)) {
            return false;
        }
        if (!Rcc::kernel_plls_off()) {
            return false;
        }
        if constexpr (!pll1_runs && pll1_idle_src == 0u) {
            Rcc::pll_unconfigure(1);
        } else if constexpr (!pll1_runs) {
            Rcc::pll_unconfigure(1, pll1_idle_src);
        }
        if constexpr (!pll2_runs) {
            Rcc::pll_unconfigure(2);
        }
        if constexpr (pll3_present && !pll3_runs) {
            Rcc::pll_unconfigure(3);
        }
        // 3. the HSI's divider.
        if (Rcc::hsi_divider_code() != hsidiv && !Rcc::hsi_divider(hsidiv)) {
            return false;
        }
        // 4. the voltage scale.
        if (!Pwr::set_scale<regime.scale>()) {
            return false;
        }
        // 5. the roots.
        if constexpr (hse_runs) {
            if (!Rcc::hse_enable(hse_mode) || !Rcc::hse_wait_ready(Watch{})) {
                return false;
            }
        }
        if constexpr (csi_runs) {
            if constexpr (remember_csi) {
                Rcc::csi_enable(true);
            } else {
                Rcc::csi_start();
            }
            if (!Rcc::csi_wait_ready()) {
                return false;
            }
        }
        // 6. the PLLs, each configured while off, then started together.
        if constexpr (pll1_runs || pll2_runs || pll3_runs) {
            constexpr uint32_t on = (pll1_runs ? Rcc::pll_on_bit(1) : 0u) | (pll2_runs ? Rcc::pll_on_bit(2) : 0u) |
                                    (pll3_runs ? Rcc::pll_on_bit(3) : 0u);
            constexpr uint32_t ready = (pll1_runs ? Rcc::pll_ready_bit(1) : 0u) |
                                       (pll2_runs ? Rcc::pll_ready_bit(2) : 0u) |
                                       (pll3_runs ? Rcc::pll_ready_bit(3) : 0u);
            if constexpr (pll1_runs) {
                if (!Rcc::pll_configure(1, pll1_written, static_cast<uint8_t>(pll1_root))) {
                    return false;
                }
            }
            if constexpr (pll2_runs) {
                if (!Rcc::pll_configure(2, pll2_config, static_cast<uint8_t>(pll2_root))) {
                    return false;
                }
            }
            if constexpr (pll3_runs) {
                if (!Rcc::pll_configure(3, pll3_config, static_cast<uint8_t>(pll3_root))) {
                    return false;
                }
            }
            Rcc::plls_start(on);
            if (!Rcc::plls_wait(ready, Watch{})) {
                return false;
            }
        }
        // 7. the buses, then the switch.
        Rcc::prescalers_undivided();
        Rcc::sysclk_select(sysclk_source);
        if (!Rcc::sysclk_wait(sysclk_source, Watch{})) {
            return false;
        }
        // 8. the flash at the target's band, the HSI's floor kept.
        return FlashLatency::set(wait_states);
    }
};

/// The same clock with the regulator's four Run scales (RunScales::four): a
/// rate of 100 to 200 MHz at the lowest core voltage that allows it, refused
/// at run time on a silicon revision that may not.
///
///     using SysClock = brio::FourScaleClock<brio::ClockSource::pll_hse, 200'000'000, 8'000'000>;
template <ClockSource src, uint32_t sys_hz, uint32_t hse_hz = 0, HseMode hse_mode = HseMode::crystal,
          PllOutputs outs = PllOutputs{}>
using FourScaleClock = Clock<src, sys_hz, hse_hz, hse_mode, outs, RunScales::four>;

/// The rate of PLL output `o` under clock type C: the rate the type states,
/// 0 for an output it does not run. What a driver's kernel choice is
/// checked against at compile time.
template <typename C>
constexpr uint32_t pll_output_hz(PllOutput o) {
    switch (o) {
        case PllOutput::pll1_p: return C::pll1_p_hz;
        case PllOutput::pll1_q: return C::pll1_q_hz;
        case PllOutput::pll1_r: return C::pll1_r_hz;
        case PllOutput::pll2_p: return C::pll2_p_hz;
        case PllOutput::pll2_q: return C::pll2_q_hz;
        case PllOutput::pll2_r: return C::pll2_r_hz;
        case PllOutput::pll3_p: return C::pll3_p_hz;
        case PllOutput::pll3_q: return C::pll3_q_hz;
        case PllOutput::pll3_r: return C::pll3_r_hz;
    }
    return 0u;
}

/// The root of the PLL behind output `o` under clock type C.
template <typename C>
constexpr PllRoot pll_output_root(PllOutput o) {
    return C::pll_root(static_cast<uint8_t>(static_cast<uint8_t>(o) / 3u + 1u));
}

/// The rate a peripheral's bus runs at: HCLK on every bus under this task.
/// Folds for a static clock.
template <typename C>
constexpr uint32_t apb_hz(C, ApbBus) {
    return clock_hz(C{});
}

/// Whether `f.template operator()<R>()` holds for EVERY rate clock type C
/// runs at - the type itself for a static Clock, each member of the pack
/// for a DynamicClock. A driver's compile-time check that depends on the
/// rate or its scale (a kernel clock under the scale's ceiling, a ratio to
/// HCLK) is asked through it, so one line serves both kinds of clock:
///
///     static_assert(clock_every_rate<Clock>([]<typename R>() {
///         return spi_kernel_hz<R>(n, kernel) <= spi_kernel_ceiling_hz(R::regime.scale); }), "...");
template <typename C, typename F>
constexpr bool clock_every_rate(F f) {
    return C::every_rate(f);
}

/// The fastest rate clock type C runs at: `hz` for a static Clock, the
/// pack's fastest for a DynamicClock. What a wait counted in core cycles
/// takes as its bound when it must last AT LEAST a time at any rate.
template <typename C>
constexpr uint32_t clock_fastest_hz() {
    if constexpr (C::is_static) {
        return C::hz;
    } else {
        uint32_t top = 0u;
        for (uint8_t i = 0; i < C::rate_count; ++i) {
            top = C::rate_hz(i) > top ? C::rate_hz(i) : top;
        }
        return top;
    }
}

// ---- the dynamic clock ---------------------------------------------------------------

/// The pack of rates a DynamicClock may run at: static Clock tasks, the
/// FIRST the boot rate. A type list and nothing else.
template <typename... Rs>
struct Rates {
    static constexpr uint8_t count = sizeof...(Rs);
};

/// The rules a pack of rates obeys to be one DynamicClock (the class
/// comment below says why each holds), each a fact of the pack the
/// static_asserts there read with their own message.
namespace detail {
constexpr bool same_pll(const PllConfig& a, const PllConfig& b) {
    return a.m == b.m && a.n == b.n && a.p == b.p && a.q == b.q && a.r == b.r && a.rge == b.rge &&
           a.medium == b.medium;
}
/// Rule b: rate R runs PLL2 and PLL3 as R0 does - root as resolved, ratio
/// and output rates.
template <typename R0, typename R>
constexpr bool same_kernel_plls() {
    return R::pll2_runs == R0::pll2_runs && R::pll3_runs == R0::pll3_runs &&
           (!R0::pll2_runs || (R::pll2_root == R0::pll2_root && same_pll(R::pll2_config, R0::pll2_config) &&
                               R::pll2_p_hz == R0::pll2_p_hz && R::pll2_q_hz == R0::pll2_q_hz &&
                               R::pll2_r_hz == R0::pll2_r_hz)) &&
           (!R0::pll3_runs || (R::pll3_root == R0::pll3_root && same_pll(R::pll3_config, R0::pll3_config) &&
                               R::pll3_p_hz == R0::pll3_p_hz && R::pll3_q_hz == R0::pll3_q_hz &&
                               R::pll3_r_hz == R0::pll3_r_hz));
}
template <typename R0, typename... Rs>
struct PackHead {
    using First = R0;
};
}  // namespace detail

/**
 * DynamicClock<Rates<R0, R1, ...>, Users...>: the clock a program moves at
 * run time. `Rates` names the rates - each a static `Clock<source, hz,
 * hse_hz, hse_mode, plls>`, R0 the boot rate - and Users the drivers whose
 * figures follow the rate, each a ClockUser (util/clock.hpp: serves,
 * prepare, commit), checked by the concept where the list is written and
 * their serves() checked here for every rate of the pack.
 *
 *   using Top  = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
 *   using Mid  = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 8'000'000>;
 *   using Low  = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
 *   using Bare = brio::Clock<brio::ClockSource::hse, 8'000'000, 8'000'000>;
 *   using SysClock = brio::DynamicClock<brio::Rates<Top, Mid, Low, Bare>, brio::Ticker, Serial>;
 *   constexpr SysClock clock;
 *   SysClock::init();                  // Top's own init: the tree, every PLL, the cache
 *   // or SysClock::init<32'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(2), brio::reply_to<Me, brio::RateOutcome>()});
 *
 * A switch asks, then tells (docs/design/clock.md): every user's prepare()
 * answers ready, busy or cannot, waiting for nothing; the switch runs the
 * sequence below, then every user's commit() is told the rate reached, in
 * list order. The answer is a RateChange: done; busy (a user had work in
 * flight, nothing moved); refused (not a rate of the pack, a user cannot
 * follow it, or the switch is not the caller's); failed (a bounded wait of
 * the sequence ran out - the HSE, PLL1 or a kernel PLL did not start - and
 * the clock went back to the rate it left, telling only the tick).
 *
 * THREE ENTRIES, three sequences:
 *  - init() / init(hz) / init<hz>(): the boot act, the rate's own Clock
 *    init() - the whole tree from any state, every PLL, the instruction
 *    cache - telling nobody (nothing is set up yet);
 *  - THE SWITCH, a sequence of its own and not Clock::init(), whose
 *    step 2 stops PLL2 and PLL3 under the peripherals that run on them.
 *    In this order, each step's reason from RM0481:
 *     0. the flash latency raised to its maximum, five wait states, enough
 *        for every rate at every scale (7.3.4: the latency rises before
 *        the rate);
 *     1. the HSI on and SYSCLK switched to it, SWS read back: PLL1 cannot
 *        be turned off while it is SYSCLK (11.4.5: "the hardware prevents
 *        writing PLL1ON to 0 if the PLL1 is currently used to deliver the
 *        system clock"), and a scale falls only after the rate has fallen
 *        (10.11.5) - parked at the pack's HSI rate, 64 MHz at most, both
 *        scales and every latency allow the machine;
 *     2. PLL1 off and its ready flag low: 11.4.5's "the following PLL
 *        parameters cannot be changed once the PLL is enabled: DIVNx,
 *        PLLxRGE, PLLxVCOSEL, PLLxP, PLLxQ, PLLxR" - so even P alone moves
 *        only with the VCO stopped;
 *     3. the voltage scale of the rate (Pwr::set_scale(), a no-op when it
 *        is the scale in force; the one masked part of the switch, from
 *        SRAM, stm32h5/pwr.hpp);
 *     4. the roots the rate needs, the HSE (its pins' mode) or the CSI,
 *        each waited for;
 *     5. PLL1 configured for the rate (or cleared to M = 0 where the rate
 *        does not run it), any kernel PLL of the pack found stopped
 *        configured again, then started with one store and waited for
 *        together (11.4.5's initialization flow);
 *     6. SYSCLK switched to the rate's source, SWS read back (11.4.8: the
 *        switch takes effect when the target is ready);
 *     7. the flash latency of the rate (7.3.4: lowered after the rate),
 *        never under the HSI's floor (Clock::wait_states);
 *     8. last, the oscillators the rate does not run turned off - never
 *        the CSI a driver started for itself (Rcc::csi_asked()), nor the
 *        HSE where a kernel PLL of the pack runs on it.
 *    PLL2, PLL3, HSIDIV, the prescalers and the instruction cache are
 *    never written while PLL2 and PLL3 run: the peripherals on them keep
 *    their kernel clock through every switch;
 *  - restore() after a Stop (11.4.9: a Stop stops every PLL): the rate in
 *    force put back by the switch's own sequence, telling nobody; nothing
 *    written when nothing was lost (a Sleep), and lenient while a kernel
 *    PLL is known lost to a dead crystal (kernel_lost()).
 *
 * THE PACK'S RULES, each a compile error with its remedy:
 *  a. every rate has the same HSIDIV: the HSI after its divider is the
 *     default kernel clock of the SPIs and the I2Cs, so it may not move
 *     under them - an `hsi` rate runs at 32 MHz beside any other root
 *     (every other root leaves HSIDIV at /2), and a pack of `hsi` rates
 *     alone runs one of them;
 *  b. every rate runs the same PLL2 and PLL3 - root as resolved (a root
 *     left at `system` is the HSI on an `hsi` rate and the HSE on a
 *     `pll_hse` one), ratio and outputs - because the switch never stops
 *     them;
 *  c. no rate runs PLL1's Q or R: PLL1 stops in every switch;
 *  d. where PLL2 or PLL3 runs, every rate that runs PLL1 runs it from one
 *     root: PLL1SRC "can be written only when all PLLs are disabled"
 *     (11.8.7), and PLL2 and PLL3 never are. Each PLL has its own SRC
 *     field (11.8.7 .. 11.8.9), so PLL1's root need not be theirs, only
 *     never change: the switch writes it with the code it already holds,
 *     and a rate that does not run PLL1 keeps that code with M = 0;
 *  e. one HSE across the pack: one rate, one mode of its pins.
 * What a and b buy: the pack states `hsidiv`, `pll2_p_hz` .. `pll3_r_hz`,
 * `pll_root(i)`, `hse_runs` and `csi_runs` (true where EVERY rate runs the
 * root) and `hse_clock_hz` as constants, so pll_output_hz<C>() and the
 * drivers' kernel-clock helpers answer for the kernels that do not move,
 * as they do for a static Clock. PLL1's outputs are 0 here.
 *
 * The discrete-rate surface (docs/design/clock.md) is the pack's:
 * rate_count, rate_hz(i), rate_index() - what cortexm/delay.hpp dispatches
 * on so that no division runs at wait time. Two rates may share a figure;
 * the crystal's is the default (util/clock.hpp's rate_named_by_hz), and
 * index_of<Rate>() names either exactly.
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset
 * value, where the clock starts at init() or init(hz) and no program code
 * switches it (the unkeyed switch is private); `running`, from
 * run_begins() on - the call the kernel makes as run() begins where the
 * program declares this clock in its platform type - where the keyed
 * set(RateKey, hz), the power manager's clock round (util/power.hpp), is
 * the one switch; `failed`, after the HSE's clock security system moved
 * SYSCLK off the crystal (failure_isr()), until follow_failure() has told
 * every user. Main context only, but failure_isr() and restore().
 *
 * A KERNEL PLL FOUND STOPPED is started again by the next switch: after a
 * crystal's failure (11.4.10: the silicon disables "the PLLs" the HSE fed)
 * or a program's own Rcc::pll_enable(i, false). A switch with the HSE to
 * wait for waits for it and answers `failed` when it does not come or a
 * PLL does not lock; the way back to the rate left, follow_failure() and
 * the landing wait for no root that may be dead - a kernel PLL whose root
 * is not running stays stopped there, and follow_failure() says so.
 */
template <typename... Rs, ClockUser... Users>
struct DynamicClock<Rates<Rs...>, Users...> {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Rs);
    static_assert(rate_count >= 1, "brio DynamicClock: at least the boot rate");
    static_assert(rate_count <= 16, "brio DynamicClock: sixteen rates is more than any program needs");
    static_assert((Rs::is_static && ...), "brio DynamicClock: every rate is a static Clock task");
#if defined(F_CPU)
    static_assert(false, "brio DynamicClock: F_CPU must not be defined with a runtime clock");
#endif

private:
    using R0 = typename detail::PackHead<Rs...>::First;

public:
    // ---- the pack's rules -------------------------------------------------------------
    static_assert(((Rs::hsidiv == R0::hsidiv) && ...),
                  "brio DynamicClock: every rate of the pack runs the HSI through the same HSIDIV - the HSI "
                  "after its divider is the default kernel clock of the SPIs and the I2Cs and may not move "
                  "under them: an `hsi` rate runs at 32 MHz beside any other root, and a pack holds one "
                  "`hsi` rate at another figure only where every rate is that one");
    static_assert((detail::same_kernel_plls<R0, Rs>() && ...),
                  "brio DynamicClock: every rate of the pack runs PLL2 and PLL3 alike - the same outputs at "
                  "the same rates from the same root, which a switch never stops. A root left at `system` "
                  "resolves to each rate's own (the HSI on an `hsi` rate, the HSE on a `pll_hse` one): name "
                  "it in every rate's PllOutputs (.pll2_root = brio::PllRoot::hse, .pll3_root = ...)");
    static_assert((!Rs::pll1_kernel && ...),
                  "brio DynamicClock: no rate of the pack runs PLL1's Q or R - PLL1 stops in every switch, "
                  "and a peripheral on its Q or R would lose its kernel clock; run that rate on PLL2 or "
                  "PLL3, which a switch never stops");
    static constexpr bool kernel_plls = R0::pll2_runs || R0::pll3_runs;
    static constexpr uint8_t pll1_idle_src = [] {
        uint8_t s = 0u;
        if constexpr (kernel_plls) {
            ((s = (s == 0u && Rs::uses_pll) ? static_cast<uint8_t>(Rs::pll1_root) : s), ...);
        }
        return s;
    }();
    static_assert(((!kernel_plls || !Rs::uses_pll || static_cast<uint8_t>(Rs::pll1_root) == pll1_idle_src) && ...),
                  "brio DynamicClock: where PLL2 or PLL3 runs, every rate of the pack runs PLL1 from one "
                  "root - PLL1SRC takes a write only while every PLL is off (RM0481 11.8.7), and a switch "
                  "never stops PLL2 and PLL3: take the pack's PLL1 rates from one oscillator");
    static constexpr uint32_t hse_hz = [] {
        uint32_t h = 0u;
        ((h = (h == 0u && Rs::hse_runs) ? Rs::hse_clock_hz : h), ...);
        return h;
    }();
    static constexpr HseMode hse_pins = [] {
        HseMode m = HseMode::crystal;
        bool seen = false;
        ((m = (!seen && Rs::hse_runs) ? (seen = true, Rs::hse_pins) : m), ...);
        return m;
    }();
    static_assert(((!Rs::hse_runs || (Rs::hse_clock_hz == hse_hz && Rs::hse_pins == hse_pins)) && ...),
                  "brio DynamicClock: one HSE across the pack - every rate that runs it names the same rate "
                  "and the same HseMode (one board, one crystal or one external clock)");
    static_assert((users_serve<Users...>(Rs::hz) && ...),
                  "brio DynamicClock: a listed user cannot serve one of the pack's rates (its serves() says "
                  "no)");

    // ---- the constants the pack shares (rules a and b) ---------------------------------
    static constexpr uint8_t hsidiv = R0::hsidiv;
    static constexpr bool hse_runs = (Rs::hse_runs && ...);
    static constexpr bool csi_runs = (Rs::csi_runs && ...);
    static constexpr uint32_t hse_clock_hz = hse_runs ? hse_hz : 0u;
    static constexpr bool pll2_runs = R0::pll2_runs;
    static constexpr bool pll3_runs = R0::pll3_runs;
    /// PLL1's outputs move with the rate (P) or do not run (Q, R: rule c).
    static constexpr uint32_t pll1_p_hz = 0u;
    static constexpr uint32_t pll1_q_hz = 0u;
    static constexpr uint32_t pll1_r_hz = 0u;
    static constexpr uint32_t pll2_p_hz = R0::pll2_p_hz;
    static constexpr uint32_t pll2_q_hz = R0::pll2_q_hz;
    static constexpr uint32_t pll2_r_hz = R0::pll2_r_hz;
    static constexpr uint32_t pll3_p_hz = R0::pll3_p_hz;
    static constexpr uint32_t pll3_q_hz = R0::pll3_q_hz;
    static constexpr uint32_t pll3_r_hz = R0::pll3_r_hz;
    static constexpr PllConfig pll2_config = R0::pll2_config;
    static constexpr PllConfig pll3_config = R0::pll3_config;
    static constexpr PllRoot pll1_root = pll1_idle_src == 0u ? PllRoot::hsi : static_cast<PllRoot>(pll1_idle_src);
    static constexpr PllRoot pll2_root = R0::pll2_root;
    static constexpr PllRoot pll3_root = R0::pll3_root;
    /// PLL i's root (1..3): PLL2's and PLL3's as the pack runs them; PLL1's
    /// the one its rates share where a kernel PLL runs, the HSI otherwise.
    static constexpr PllRoot pll_root(uint8_t i) { return i == 1u ? pll1_root : (i == 2u ? pll2_root : pll3_root); }
    /// The ready flags of the pack's kernel PLLs (PLL2, PLL3).
    static constexpr uint32_t kernel_pll_ready_bits =
        (pll2_runs ? Rcc::pll_ready_bit(2) : 0u) | (pll3_runs ? Rcc::pll_ready_bit(3) : 0u);
    /// Whether every kernel PLL of the pack is locked now: one load of
    /// RCC_CR, none for a pack that runs none.
    static bool kernel_plls_running() {
        if constexpr (kernel_pll_ready_bits == 0u) {
            return true;
        } else {
            return (RCC->CR & kernel_pll_ready_bits) == kernel_pll_ready_bits;
        }
    }

    /// Whether `f.template operator()<R>()` holds for every rate of the
    /// pack (clock_every_rate()).
    template <typename F>
    static constexpr bool every_rate(F f) {
        return (f.template operator()<Rs>() && ...);
    }

    // ---- the rate in force and the discrete-rate surface --------------------------------
    /// SYSCLK = HCLK = every PCLK now (every prescaler at 1, the header comment).
    static uint32_t hz() { return hz_; }
    static uint32_t hclk_hz() { return hz_; }
    static uint32_t pclk1_hz() { return hz_; }
    static uint32_t pclk2_hz() { return hz_; }
    static uint32_t pclk3_hz() { return hz_; }

    static constexpr uint32_t rate_hz(uint8_t i) { return rate_hz_[i]; }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32: by every switch's entry, the
    /// boot, the park and the crystal's failure body. A busy-wait in progress
    /// (cortexm/delay.hpp) compares it at each poll, because the failure
    /// body moves the rate from the non-maskable interrupt, under any wait;
    /// when it moved, the wait starts again at the rate then in force. Any
    /// context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs: false from
    /// a switch's first store to its return (init(), commit(), and the
    /// entries of restore() and follow_failure()), and while a Stop the sleep site
    /// armed (stop_armed()) stands, whenever SWS does not report the
    /// record's root - a Stop's wake leaves SYSCLK on the HSI at its HSIDIV
    /// rate (the CSI under STOPWUCK) with the record unchanged, every wake
    /// of an armed Stop, the second under one arm as much as the first. A
    /// busy-wait (cortexm/delay.hpp) refuses to begin while it is false,
    /// because the record would count its cycles at a rate the core is not
    /// running. Any context; two loads, and RCC's CFGR1 while a Stop's mark
    /// stands.
    [[gnu::always_inline]] static bool rate_settled() {
        return !switching_ && (!stopped_ || Rcc::sysclk_status() == rate_source_[idx_]);
    }
    /// The sleep site's call as it arms a Stop (its arm() for the deep
    /// rungs): from here to the site's disarm() the rate reads unsettled
    /// whenever SYSCLK is off the record's root. Main context.
    static void stop_armed() { stopped_ = true; }
    static constexpr SysclkSource rate_source(uint8_t i) { return rate_source_[i]; }
    static constexpr RateRegime rate_regime(uint8_t i) { return rate_regime_[i]; }
    /// The wait states written for rate i: table 48's, the HSI's floor kept
    /// (Clock::wait_states).
    static constexpr uint8_t rate_wait_states(uint8_t i) { return rate_ws_[i]; }
    /// The regulator's scale and table 48's wait states of the rate in
    /// force, by the mirror (the silicon's readbacks are
    /// Pwr::active_scale() and FlashLatency::wait_states(), which reads
    /// rate_wait_states(rate_index()): the HSI's floor kept).
    static RateRegime regime() { return rate_regime_[idx_]; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows): a clocked driver forgotten in the list
    /// would keep running at the old rate in silence - a compile error
    /// instead.
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Whether rate i is fed by the HSE - the board's crystal or external
    /// clock, bare or through PLL1 - rather than by the HSI or the CSI.
    static constexpr bool rate_from_crystal(uint8_t i) { return rate_crystal_[i]; }
    /// The position of the rate `hz` names, or rate_count when it names
    /// none (util/clock.hpp's rate_named_by_hz, docs/design/clock.md "A
    /// rate named by its frequency").
    static constexpr uint8_t index_of(uint32_t hz) {
        if constexpr (!rate_figures_twin(rate_hz_)) {
            for (uint8_t i = 0; i < rate_count; ++i) {
                if (rate_hz_[i] == hz) {
                    return i;
                }
            }
            return rate_count;
        } else {
            return rate_named_by_hz(rate_hz_, rate_crystal_, hz);
        }
    }
    static constexpr bool can_run_at(uint32_t hz) { return index_of(hz) < rate_count; }
    /// Whether every figure of the pack names a rate by that rule: where
    /// one does not, the power manager takes a clock round by index alone.
    static constexpr bool rates_named_by_hz() { return rate_figures_name_rates(rate_hz_, rate_crystal_); }
    /// The index of rate R in the pack, from its type; a rate the pack has
    /// not got does not compile.
    template <class R>
    static constexpr uint8_t index_of() {
        constexpr uint8_t i = [] {
            uint8_t k = 0;
            uint8_t found = rate_count;
            ((found == rate_count && std::same_as<R, Rs> ? void(found = k) : void(), ++k), ...);
            return found;
        }();
        static_assert(i < rate_count, "brio DynamicClock: this rate is not in the Rates pack");
        return i;
    }

    // ---- the boot ---------------------------------------------------------------------

    /// The boot rate (the pack's first), by its own Clock init() - the
    /// whole tree from any state, every PLL, the instruction cache on
    /// unless `cache` says off - telling nobody: nothing is set up yet.
    /// The answer is Clock::init()'s, and false too when the crystal fails
    /// inside the call with the security system armed, or when a failure
    /// before it has not been followed: SYSCLK is then the HSI, the HSE and
    /// every PLL it fed stopped, the record and the tick at that rate,
    /// state() `failed` and follow_failure() owed. Main context, first
    /// thing in main().
    static bool init(IcacheMode cache = IcacheMode::on) { return boot(0, cache); }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` names no rate of the set (index_of(hz)), or as init()'s
    /// false - a crystal's failure inside the call among them - and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a failure that landed before it. The template form
    /// refuses a rate the set has not got at compile time. After this, a
    /// rate changes only through the power manager's clock round
    /// (util/power.hpp's RateRequested): this clock has no other public
    /// switch.
    static bool init(uint32_t hz, IcacheMode cache = IcacheMode::on) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t i = index_of(hz);
        return i < rate_count && boot(i, cache);
    }
    template <uint32_t hz>
    static bool init(IcacheMode cache = IcacheMode::on) {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source "
                                      "(two on the HSE, or two on an internal oscillator), which only an "
                                      "index tells apart; start at the pack's first rate with init()");
        return init(hz, cache);
    }

    // ---- the three situations ----------------------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() {
        if (failed_) {
            return ClockState::failed;
        }
        return running_ ? ClockState::running : ClockState::boot;
    }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context, called once as
    /// run() begins.
    static void run_begins() { running_ = true; }

    // ---- the switch: ask, then tell -----------------------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to the rate `hz` names
    /// now, waiting for nothing: `ready` (the switch is prepared: commit()
    /// makes it), `busy` (a user has work in flight: nothing prepared, ask
    /// again), `cannot` (the pack has no such rate, a user cannot follow
    /// it, or the clock is not in `boot`). Main context.
    static ClockReady prepare(uint32_t hz) { return prepare_index(index_of(hz)); }
    static ClockReady prepare_index(uint8_t i) {
        if (running_ || failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }
    /// The keyed forms, the power manager's (util/clock.hpp's RateKey): the
    /// same question in `boot` or `running`; `cannot` only after a failure
    /// that follow_failure() has not followed yet.
    static ClockReady prepare(RateKey key, uint32_t hz) { return prepare_index(key, index_of(hz)); }
    static ClockReady prepare_index(RateKey, uint8_t i) {
        if (failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }

    /// Make the prepared switch: the clock-tick users' count held, the
    /// switch's sequence (the class comment), then every user told the
    /// rate reached, in list order. `done`; `failed` (a bounded wait ran
    /// out: the clock went back to the rate it left, waiting for no root
    /// that may be dead, and told nobody but the tick, restarted there -
    /// or, if even that did not take, it landed on the pack's HSI rate
    /// (land()), and told every user that; or the crystal failed inside the
    /// switch with the security system armed: the clock is then on the HSI
    /// (end_on_hsi()), the tick and the record at that rate, and the other
    /// users are follow_failure()'s); `refused` when nothing is prepared. Call it
    /// right after the prepare() that answered ready, in the same handler:
    /// the users' readiness is a fact of that moment. Main context.
    static RateChange commit() {
        static_assert(fallback_index() < rate_count,
                      "brio DynamicClock: a switch whose rate and whose way back both fail lands on "
                      "the HSI, and the Rates pack must name the HSI's rate (Clock<ClockSource::hsi, "
                      "...> at the pack's HSIDIV) so that the record, delay_us() and restore() name "
                      "the rate the silicon runs and every user's serves() is checked for it");
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        const uint8_t from = idx_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        const bool ok = enter(i, false);
        if (failed_) {
            // The failure landed inside the switch, before or after the
            // root it was bringing up: the HSI, the record read from it, and
            // the tick the switch held running again at it.
            end_fallen_switch();
            return RateChange::failed;
        }
        if (ok) {
            users_commit<false, Users...>(hz_);
            if constexpr (crystal_in_pack) {
                if (failed_) {
                    // It landed while the users were told: the tick may have
                    // been told the root's rate after the body told it the
                    // fall's.
                    end_on_hsi();
                    return RateChange::failed;
                }
            }
            return RateChange::done;
        }
        const bool back = enter(from, true);
        if (failed_) {
            end_fallen_switch();
            return RateChange::failed;
        }
        if (back) {
            users_commit_tick<Users...>(hz_);   // the held count restarted at the rate left
            if constexpr (crystal_in_pack) {
                if (failed_) {
                    end_on_hsi();   // it landed while the tick was told, as above
                }
            }
            return RateChange::failed;
        }
        land();
        users_commit<false, Users...>(hz_);
        return RateChange::failed;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// The unkeyed switches, the library's own (refused from `running` on).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source: "
                                      "set_index<i>()");
        return finish(prepare_index(index_of(hz)));
    }
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
    template <uint8_t i>
    static RateChange set_index() {
        static_assert(i < rate_count, "brio DynamicClock: no such rate");
        return finish(prepare_index(i));
    }
    static RateChange set_index(uint8_t i) { return finish(prepare_index(i)); }

public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i` of the pack, named exactly
    /// (util/power.hpp's RateIndexRequested).
    static RateChange set_index(RateKey key, uint8_t i) { return finish(prepare_index(key, i)); }

    /// Put the CURRENT rate back after a Stop - every PLL stopped, SYSCLK
    /// on the HSI or the CSI the wake chose, the scale at VOS3 (11.4.9,
    /// 10.5.2) - telling nobody (the users hold the figures of exactly this
    /// rate). The sleep site calls it at every disarm(), a Sleep's too.
    /// Nothing happened, and nothing is written but the CSI a driver had on
    /// and a Stop cleared, when SWS reads the rate's source, the regulator
    /// sits at its scale and every kernel PLL of the pack is locked - or is
    /// known lost (kernel_lost_: the last entry was a lenient one that left
    /// a kernel PLL stopped, its root dead, so nothing would bring it back
    /// now). Otherwise the switch's own sequence for the rate in force,
    /// lenient while kernel_lost_ stands: a kernel PLL that runs is never
    /// stopped, one a Stop stopped is started again, and a dead crystal is
    /// waited for by nobody but a rate that runs on it. True at once,
    /// nothing done, while a switch is in progress in thread mode: this verb
    /// is legal from the wake's own interrupt handler, and a switch parks
    /// SYSCLK on the HSI for a moment on its way.
    ///
    /// A CRYSTAL'S FAILURE ENDS IT ON THE HSI, AND TRUE: the program goes on
    /// at the rate on record until follow_failure().
    ///  - A failure the body recorded and follow_failure() has not followed
    ///    yet (the manager's sleep round disarms its site BEFORE its
    ///    dispatch follows the failure: util/power.hpp, d_armed) counts as
    ///    known lost too, and where there is anything to put back the rate
    ///    entered is the HSI's, never the index of the record: under
    ///    STOPWUCK the failure leaves SYSCLK on the CSI at 4 MHz (11.4.10),
    ///    and the pack's smallest rate at or above it may be the dead
    ///    crystal's.
    ///  - One that lands inside: the entry ends on the HSI (end_on_hsi()).
    /// False is left to a bounded wait that ran out with no failure raised -
    /// a crystal that never reports ready: the security system watches from
    /// HSERDY on (11.4.10) - and the sleep site then calls its OnClockFault
    /// (stm32h5/sleep.hpp).
    static bool restore() {
        if (switching_) {
            return true;
        }
        const bool lost = kernel_lost_ || failed_;
        if (Rcc::sysclk_status() == rate_source_[idx_] && Pwr::active_scale() == rate_regime_[idx_].scale &&
            (lost || kernel_plls_running())) {
            drop_stop_mark();
            return Rcc::csi_restore();
        }
        if constexpr (crystal_in_pack) {
            const SwitchWindow window;   // unsettled to the return (rate_settled())
            const bool ok = enter(failed_ ? fallback_index() : idx_, lost);
            if (failed_) {
                end_on_hsi();
            } else if (!ok) {
                return false;
            }
        } else if (!enter(idx_, lost)) {
            return false;
        }
        drop_stop_mark();
        return Rcc::csi_restore();
    }
    /// Whether the last entry was a lenient one (follow_failure(), the way
    /// back, the landing) that left a kernel PLL of the pack stopped: what
    /// restore() reads so as not to wait on a dead root. The next entry
    /// that locks every kernel PLL clears it.
    static bool kernel_lost() { return kernel_lost_; }
    /// A switch is in progress: commit() from its first store to its
    /// return, or an entry's sequence (init(), restore(),
    /// follow_failure(), the park).
    static bool switching() { return switching_; }

    // ---- the failure of the crystal -------------------------------------------------------

    /// The position of the rate the clock security system falls to - the
    /// HSI at the pack's HSIDIV, its `hsi` rate - in the pack, or
    /// rate_count when the pack does not name it.
    static constexpr uint8_t fallback_index() {
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_source_[i] == SysclkSource::hsi) {
                return i;
            }
        }
        return rate_count;
    }

    /**
     * The clock security system's interrupt body: the program's NMI handler
     * calls it (through the power manager's failure_isr(), util/power.hpp),
     * for a program that armed the system (Rcc::css_arm()) over a pack that
     * runs the HSE. True when the security system was the reason - its flag
     * stood and is cleared (11.4.10: "the NMI routine is executed
     * indefinitely until the HSECSSF bit is cleared") - and false
     * otherwise, the caller's to handle.
     *
     * By the time it runs the silicon has moved SYSCLK to the HSI, or to
     * the CSI where STOPWUCK says so, disabled the HSE and every PLL it fed
     * - PLL2 and PLL3 among them (11.4.10) - the prescalers and the flash
     * latency as they were. The body reads the silicon (record_fall()) and
     * records the fall - the state `failed`, HCLK as the tree holds it,
     * the index of the pack's smallest rate at or above it - and reloads
     * the kernel tick where it rides the core clock (the users marked
     * `clock_tick`), so kernel time neither races nor crawls. The record
     * moves rate_changes(), so a delay_us() the handler interrupted starts
     * its wait again at the rate fallen to (cortexm/delay.hpp). Everything
     * else is follow_failure()'s, in main context: a non-maskable handler
     * can cut a register sequence inside a masked section.
     *
     * `Css` is where the security system's flag is read and cleared: Rcc,
     * the silicon's HSECSSF and HSECSSC, in every program. A suite that
     * stages a fall by hand - SYSCLK moved to the HSI and the crystal and
     * the PLLs it fed stopped, as 11.4.10 does, with no failure to raise
     * the flag - names a type whose css_failed() answers true and whose
     * clear_css() clears nothing, and so runs this body whole
     * (test_stm32h5_clock's letter i).
     */
    template <typename Css = Rcc>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert((Rs::hse_runs || ...),
                      "brio DynamicClock: the failure body watches the HSE, and no rate of the pack runs it");
        static_assert(fallback_index() < rate_count,
                      "brio DynamicClock: the clock security system falls to the HSI, and the Rates pack must "
                      "name that rate (Clock<ClockSource::hsi, 32'000'000>, the pack's HSIDIV) for the clock "
                      "to know where it is after a failure");
        if (!Css::css_failed()) {
            return false;
        }
        Css::clear_css();
        failed_ = true;
        record_fall();
        users_commit_tick<Users...>(hz_);
        return true;
    }

    /// The forced commit after a failure, in main context: the pack's HSI
    /// rate entered WITHOUT waiting for the dead HSE (a kernel PLL whose
    /// root is not running stays stopped; one on the HSI or the CSI is
    /// started again), then every user moved to that rate with no
    /// prepare() (util/clock.hpp's users_fail_over(): a user's fail_over()
    /// where it has one, ending what it had in flight, its commit()
    /// otherwise), the state back to what it was before the fall. `done`
    /// when every user follows and every kernel PLL of the pack runs again;
    /// `failed` when a user cannot, or when a kernel PLL of the pack is
    /// stopped - it ran on the HSE, its peripherals have no kernel clock,
    /// and nothing but a switch to a rate whose HSE starts brings it back;
    /// `refused`, nothing done, when there was no failure to follow. A
    /// declaring program's power manager calls it from its next dispatch
    /// (util/power.hpp).
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        pending_ = no_rate;
        (void)enter(fallback_index(), true);
        const bool all = users_fail_over<false, Users...>(hz_);
        failed_ = false;
        return all && kernel_plls_running() ? RateChange::done : RateChange::failed;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;
    static constexpr uint32_t rate_hz_[rate_count] = {Rs::hz...};
    static constexpr bool rate_crystal_[rate_count] = {Rs::uses_hse...};
    /// Whether a rate of the pack keeps the HSE running, as its own root or
    /// a kernel PLL's. Without one no entry starts it, so no failure can
    /// land inside an entry, and the code that answers one is not compiled.
    static constexpr bool crystal_in_pack = (Rs::hse_runs || ...);
    static constexpr SysclkSource rate_source_[rate_count] = {Rs::sysclk_source...};
    static constexpr RateRegime rate_regime_[rate_count] = {Rs::regime...};
    static constexpr uint8_t rate_ws_[rate_count] = {Rs::wait_states...};
    static constexpr uint32_t hsi_hz = hsi_undivided_hz >> hsidiv;

    /// Where a switch lands when neither the rate asked nor the rate left
    /// would take: the pack's HSI rate (fallback_index(); commit() refuses
    /// to compile without one), entered without waiting for any root that
    /// may be dead; failing that, the HSI parked (park()) under the same
    /// index, so the index the clock keeps - what restore() puts back, what
    /// the way back of the next commit() enters and what delay_us()
    /// dispatches on - names the rate the silicon runs.
    static void land() {
        if (enter(fallback_index(), true)) {
            return;
        }
        park();
    }
    /// The HSI as SYSCLK with PLL1 off, the latency at its maximum and the
    /// scale left where it is: the state every switch passes through,
    /// waiting for nothing but the HSI.
    static void park() {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        (void)FlashLatency::set(FlashLatency::max_wait_states);
        Rcc::hsi_enable(true);
        (void)Rcc::hsi_wait_ready();
        Rcc::sysclk_select(SysclkSource::hsi);
        (void)Rcc::sysclk_wait(SysclkSource::hsi);
        Rcc::pll1_enable(false);
        hz_ = hsi_hz;
        idx_ = fallback_index();
        changes_ = changes_ + 1u;
        kernel_lost_ = !kernel_plls_running();   // the landing's last resort is lenient too
        switching_ = outer;
    }

    /// The position whose rate is the smallest at or above `hz`, or the
    /// fastest when none is: what delay_us() dispatches on after a fall,
    /// so a delay waits as long as asked or longer, never shorter.
    static constexpr uint8_t index_at_or_above(uint32_t hz) {
        uint8_t best = rate_count;
        uint8_t fastest = 0;
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_hz_[i] >= hz && (best == rate_count || rate_hz_[i] < rate_hz_[best])) {
                best = i;
            }
            if (rate_hz_[i] > rate_hz_[fastest]) {
                fastest = i;
            }
        }
        return best < rate_count ? best : fastest;
    }

    /// The fall's record, read from the silicon: SWS decoded whole (11.8.5)
    /// - the HSI after the HSIDIV it holds, the CSI's 4 MHz, the HSE at the
    /// pack's rate, PLL1's P from PLL1SRC's root over M, times N, over P
    /// (11.8.7, 11.8.10) - then HPRE: HCLK as the tree holds it, whether
    /// the security system's switch, a switch interrupted by it, or an
    /// entry that found the HSE recovered left it there. The index is
    /// index_at_or_above()'s. Legal in the NMI: reads and two stores of the
    /// clock's own.
    static void record_fall() {
        uint32_t sysclk = hsi_hz;
        switch (Rcc::sysclk_status()) {
            case SysclkSource::hsi: sysclk = Rcc::hsi_hz(); break;
            case SysclkSource::csi: sysclk = csi_hz; break;
            case SysclkSource::hse: sysclk = hse_hz != 0u ? hse_hz : Rcc::hsi_hz(); break;
            case SysclkSource::pll1: {
                const uint8_t s = Rcc::pll1_source();
                const uint32_t in = s == 3u ? hse_hz : (s == 2u ? csi_hz : (s == 1u ? Rcc::hsi_hz() : 0u));
                const Pll1Config c = Rcc::pll1_config();
                if (in != 0u && c.m != 0u && c.p != 0u) {
                    sysclk = static_cast<uint32_t>(static_cast<uint64_t>(in / c.m) * c.n / c.p);
                }
                break;
            }
        }
        static constexpr uint16_t hpre_div[8] = {2u, 4u, 8u, 16u, 64u, 128u, 256u, 512u};
        const uint32_t hpre = (RCC->CFGR2 & RCC_CFGR2_HPRE_Msk) >> RCC_CFGR2_HPRE_Pos;
        const uint32_t hclk = (hpre & 0x8u) != 0u ? sysclk / hpre_div[hpre & 0x7u] : sysclk;
        hz_ = hclk;
        idx_ = index_at_or_above(hclk);
        changes_ = changes_ + 1u;
    }

    /// Whether the crystal has failed since a sequence began: what ends its
    /// waits (Clock::bring_up()). One made over a failure already on record -
    /// follow_failure()'s entry of the HSI's rate, restore()'s - starts no
    /// crystal, and its waits are for what still runs, so it asks nothing.
    struct FailureWatch {
        const bool known = failed_;
        bool fell() const { return !known && failed_; }
    };
    /// The boot's, which enters no root over a failure on record.
    struct BootFailureWatch {
        static bool fell() { return failed_; }
    };
    /// A pack no rate of which runs the HSE asks nothing (Unwatched).
    using SequenceWatch = std::conditional_t<crystal_in_pack, FailureWatch, Unwatched>;
    using BootWatch = std::conditional_t<crystal_in_pack, BootFailureWatch, Unwatched>;

    /// The last act of init(), init(hz), commit() and restore() when the
    /// failure body ran inside them: the HSI as SYSCLK, the crystal and the
    /// PLLs it feeds stopped, then the record read again from the silicon,
    /// and the tick told. Needed because a sequence goes on after the
    /// failure. The security system switches to the HSI, or to the CSI where
    /// STOPWUCK says so, whatever fed SYSCLK, and stops the HSE and every PLL
    /// on it (11.4.10); but one that lands ahead of the sequence's HSEON is
    /// answered by a crystal started again and its root entered behind the
    /// failure, and one that lands while PLL1 locks leaves SW naming a PLL
    /// the silicon has stopped.
    ///
    /// The HSI is started and awaited first: a failure under STOPWUCK
    /// leaves SYSCLK on the CSI, and the Stop before it stopped the
    /// HSI. PLL2 and PLL3, which a switch never stops, are stopped only
    /// where the pack puts them on the HSE: their input is gone. The
    /// HSE is stopped last, once nothing uses it (11.8.1: HSEON "cannot
    /// be cleared if the HSE is used directly (via SW mux) as system
    /// clock, or if the HSE is selected as reference clock for PLL1
    /// with PLL1 enabled"); with it stopped the detector has nothing
    /// left to fail, so the record read after it stands. The voltage
    /// scale and the flash latency stay as the sequence had them until
    /// follow_failure() enters the HSI's rate: the latency is at its
    /// maximum from a switch's first step to its last, and every rate
    /// keeps the HSI's floor (Clock::wait_states); neither is computed
    /// from the record, which the body may have written in between.
    /// Main context, or the handler that called restore(), with failed_
    /// set; the waits are bounded.
    static void end_on_hsi() {
        Rcc::hsi_enable(true);
        (void)Rcc::hsi_wait_ready();
        Rcc::sysclk_select(SysclkSource::hsi);
        (void)Rcc::sysclk_wait(SysclkSource::hsi);
        Rcc::pll1_enable(false);
        if constexpr (pll2_runs && pll2_root == PllRoot::hse) {
            Rcc::pll_enable(2, false);
        }
        if constexpr (pll3_runs && pll3_root == PllRoot::hse) {
            Rcc::pll_enable(3, false);
        }
        Rcc::hse_disable();
        kernel_lost_ = !kernel_plls_running();
        record_fall();
        users_commit_tick<Users...>(hz_);
    }
    /// commit()'s end over a failure: end_on_hsi(). A pack no rate of which
    /// runs the HSE never comes here - failure_isr(), which alone records
    /// one, refuses to compile - and its branch keeps end_on_hsi() out of
    /// its image.
    [[gnu::always_inline]] static void end_fallen_switch() {
        if constexpr (crystal_in_pack) {
            end_on_hsi();
        } else {
            record_fall();
            users_commit_tick<Users...>(hz_);
        }
    }

    static ClockReady prepare_rate(uint8_t i) {
        pending_ = no_rate;
        if (i >= rate_count || !users_serve<Users...>(rate_hz_[i])) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(rate_hz_[i]);
        if (r == ClockReady::ready) {
            pending_ = i;
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    /// The boot's entry, init()'s and init(hz)'s: no root entered over a
    /// failure nobody has followed, and the failure asked after the entry,
    /// whose record the body may have written before or after the entry's.
    static bool boot(uint8_t i, IcacheMode cache) {
        if constexpr (crystal_in_pack) {
            const SwitchWindow window;   // unsettled to the return (rate_settled())
            const bool ok = !failed_ && boot_rate(i, cache);
            if (failed_) {
                end_on_hsi();
                return false;
            }
            return ok;
        } else {
            return boot_rate(i, cache);
        }
    }

    /// The boot at rate i: the mirror first, then the rate's own init.
    static bool boot_rate(uint8_t i, IcacheMode cache) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (hz_ = Rs::hz, idx_ = k, changes_ = changes_ + 1u,
                    ok = Rs::template init_in_pack<pll1_idle_src, BootWatch>(cache), true)
                 : (++k, false)) ||
         ...);
        kernel_lost_ = false;   // a boot waits for every root: nothing is known lost
        return ok;
    }

    /// Dispatch by position: a fold over the pack that stops at the i-th
    /// member (no table, no RAM). `lenient`: the way back, the landing and
    /// follow_failure() - no wait for a root only a kernel PLL needs.
    static bool enter(uint8_t i, bool lenient) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (ok = enter_rate<Rs>(k, lenient), true) : (++k, false)) || ...);
        return ok;
    }

    /// The switch for one rate of the pack. The mirror is written FIRST, so
    /// that a delay_us dispatching on the index agrees from the first
    /// instruction after the switch; a failed sequence returns false and
    /// the mirror then names what was ASKED, which the caller corrects by
    /// the next entry. Every entry ends by writing kernel_lost_: set by a
    /// lenient one that left a kernel PLL stopped, cleared by any other.
    template <typename R>
    static bool enter_rate(uint8_t i, bool lenient) {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        hz_ = R::hz;
        idx_ = i;
        changes_ = changes_ + 1u;
        const bool ok = sequence<R>(lenient);
        kernel_lost_ = lenient && !kernel_plls_running();
        switching_ = outer;
        return ok;
    }

    /// One kernel PLL of the pack found stopped, configured again where its
    /// root runs: false where it cannot be (`skip` set when it is left
    /// stopped by choice, the lenient way). PLLxSRC is written with the
    /// pack's code where every PLL is off; otherwise the field must hold it
    /// already, and is written with what it holds (11.8.8, 11.8.9).
    template <uint8_t k>
    static bool revive(bool lenient, uint32_t& on, uint32_t& ready) {
        constexpr PllRoot root = k == 2u ? pll2_root : pll3_root;
        constexpr PllConfig cfg = k == 2u ? pll2_config : pll3_config;
        if (Rcc::pll_ready(k)) {
            return true;   // running: never touched
        }
        const bool root_up = root == PllRoot::hse ? Rcc::hse_ready()
                                                  : (root == PllRoot::csi ? Rcc::csi_ready() : Rcc::hsi_ready());
        if (!root_up) {
            return lenient;
        }
        Rcc::pll_enable(k, false);   // a PLLxON left set with no lock takes no configuration
        if (!Rcc::pll_wait(k, false)) {
            return lenient;
        }
        constexpr uint32_t every_pll = Rcc::pll_on_bit(1) | Rcc::pll_on_bit(2) | Rcc::pll_on_bit(3) |
                                       Rcc::pll_ready_bit(1) | Rcc::pll_ready_bit(2) | Rcc::pll_ready_bit(3);
        const bool all_off = (RCC->CR & every_pll) == 0u;
        if (!all_off && Rcc::pll_source(k) != static_cast<uint8_t>(root)) {
            return lenient;   // the root field cannot be written now, and holds another root
        }
        if (!Rcc::pll_configure(k, cfg, static_cast<uint8_t>(root))) {
            return lenient;
        }
        on |= Rcc::pll_on_bit(k);
        ready |= Rcc::pll_ready_bit(k);
        return true;
    }

    /// The waits that ask for a failure of the crystal are bring_up()'s, and
    /// the same three: SWS, HSERDY, the PLLs' ready flags (revive()'s own is
    /// a stopped PLL's, falling).
    template <typename R>
    static bool sequence(bool lenient) {
        const SequenceWatch watch{};
        // 0. the flash slow enough for anything below.
        if (!FlashLatency::set(FlashLatency::max_wait_states)) {
            return false;
        }
        // 1. park on the HSI.
        Rcc::hsi_enable(true);
        if (!Rcc::hsi_wait_ready()) {
            return false;
        }
        Rcc::sysclk_select(SysclkSource::hsi);
        if (!Rcc::sysclk_wait(SysclkSource::hsi, watch)) {
            return false;
        }
        // 2. PLL1 off (PLL2 and PLL3 run on).
        Rcc::pll1_enable(false);
        if (!Rcc::pll1_wait(false)) {
            return false;
        }
        // 3. the voltage scale.
        if (!Pwr::set_scale<R::regime.scale>()) {
            return false;
        }
        // 4. the roots: the system's and PLL1's always; the HSE a stopped
        // kernel PLL needs alone, not on the lenient way.
        if constexpr (R::hse_runs) {
            if (R::uses_hse || !lenient) {
                if (!Rcc::hse_enable(hse_pins) || !Rcc::hse_wait_ready(watch)) {
                    return false;
                }
            }
        }
        if constexpr (R::csi_runs) {
            Rcc::csi_start();
            if (!Rcc::csi_wait_ready()) {
                return false;
            }
        }
        // 5. PLL1 and any kernel PLL found stopped, started together.
        uint32_t on = 0u;
        uint32_t ready = 0u;
        if constexpr (R::uses_pll) {
            if (!Rcc::pll_configure(1, R::pll1_written, static_cast<uint8_t>(R::pll1_root))) {
                return false;
            }
            on |= Rcc::pll_on_bit(1);
            ready |= Rcc::pll_ready_bit(1);
        } else if constexpr (pll1_idle_src == 0u) {
            Rcc::pll_unconfigure(1);
        } else {
            Rcc::pll_unconfigure(1, pll1_idle_src);
        }
        if constexpr (pll2_runs) {
            if (!revive<2>(lenient, on, ready)) {
                return false;
            }
        }
        if constexpr (pll3_runs) {
            if (!revive<3>(lenient, on, ready)) {
                return false;
            }
        }
        if (on != 0u) {
            Rcc::plls_start(on);
            if (!Rcc::plls_wait(ready, watch)) {
                // A kernel PLL that does not lock fails the switch the way
                // PLL1 does; on the lenient way only PLL1's lock decides,
                // and follow_failure() reads the kernel PLLs afterwards.
                const bool pll1_locked = !R::uses_pll || Rcc::pll1_ready();
                if (!lenient || !pll1_locked) {
                    return false;
                }
            }
        }
        // 6. the switch.
        Rcc::sysclk_select(R::sysclk_source);
        if (!Rcc::sysclk_wait(R::sysclk_source, watch)) {
            return false;
        }
        // 7. the flash at the rate's band, the HSI's floor kept (Clock::wait_states).
        if (!FlashLatency::set(R::wait_states)) {
            return false;
        }
        // 8. what the rate does not run, off - never a driver's CSI.
        if constexpr (!R::hse_runs) {
            Rcc::hse_disable();
        }
        if constexpr (!R::csi_runs) {
            if (!Rcc::csi_asked()) {
                Rcc::csi_stop();
            }
        }
        return true;
    }

    /// The rate record, hz() and rate_index(): written by every switch's
    /// entry and by the crystal's failure body, which runs from the
    /// non-maskable interrupt and so lands between any two instructions
    /// of main context or of a handler. Volatile, so that every read is
    /// a load of the word as it stands: a plain word lets the compiler
    /// keep a load made before the body wrote it. Each is one aligned
    /// access, so a load sees one side of a store; a reader that needs
    /// the two of one moment reads them between two reads of
    /// rate_changes(), as cortexm/delay.hpp's wait does.
    static inline volatile uint32_t hz_ = rate_hz_[0];
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved with every write of hz_ and idx_. Volatile, so
    /// that a wait's poll loads it each turn; one word, so a load sees
    /// either side of a store. The failure body's increment can cut a
    /// switch's in main context and be lost in it, which no reader minds:
    /// a wait compares the count with the value it read itself, and every
    /// context that moves the rate under a wait finishes its increment
    /// before the wait polls again.
    static inline volatile uint32_t changes_ = 0;
    static inline uint8_t pending_ = no_rate;
    /// The state, one byte per fact: the failure body runs as the NMI
    /// handler, which no critical section keeps out, so neither side
    /// read-modify-writes a byte the other writes. running_ is main
    /// context's alone; failed_ is set by the body and cleared by
    /// follow_failure(), with the HSE stopped by then - by the security
    /// system (11.4.10), or by end_on_hsi() where an entry had started it
    /// again - so the detector has nothing to fail.
    static inline volatile bool running_ = false;
    static inline volatile bool failed_ = false;
    /// Main context's and restore()'s, which the switch's own flag keeps
    /// apart (switching_).
    static inline volatile bool kernel_lost_ = false;
    static inline volatile bool switching_ = false;
    /// A Stop armed and not yet disarmed: set by stop_armed() in main
    /// context (the site's arm()), dropped by a restore() made with no Stop
    /// armed (drop_stop_mark()) - plain stores on both sides, no
    /// read-modify-write.
    static inline volatile bool stopped_ = false;
    /// The rate is back; the Stop's mark goes with the Stop alone. While
    /// SLEEPDEEP still stands - a handler's restore() under an armed Stop,
    /// the site not yet disarmed - the kernel may idle into that Stop
    /// again, and its wake leaves SYSCLK off the record once more: the
    /// mark stays, and rate_settled() keeps judging the rate by SWS. The
    /// site's disarm() drops SLEEPDEEP before it restores, so its
    /// restore() ends the mark.
    static void drop_stop_mark() {
        if (!Pwr::deep_sleep()) {
            stopped_ = false;
        }
    }
    /// A commit()'s, a boot's or a restore()'s window: switching_ from its first store to whichever
    /// return it takes, so the record is never read as settled between a
    /// failed entry and the way back, or before the landing.
    struct SwitchWindow {
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = false; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

// ---- the LSE as a ruler -----------------------------------------------------------------

/**
 * LseRuler: the core clock counted against the LSE crystal, for a suite
 * that measures a rate against a reference the rate does not come from.
 *
 *   brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // then wait lse_ready()
 *   const uint32_t c = brio::LseRuler::cycles_over(8192);   // 250 ms of LSE
 *   // HCLK = c * 32768 / 8192, within the crystals' tolerances
 *
 * It BORROWS SysTick: for the length of the count SysTick runs on its
 * external clock, the LSE (RCC_CCIPR4.SYSTICKSEL = LSE, CLKSOURCE = 0;
 * RM0481 11.4, PM0264 4.4), and the DWT cycle counter
 * (stm32h5/dwt.hpp, which must be running) counts HCLK between the LSE
 * edge that starts the count and the one `periods` later. Interrupts are
 * MASKED throughout - the kernel tick with them, so the kernel's time
 * stands still for the span and the caller repairs it (Ticker::advance())
 * - and SysTick's LOAD and CTRL are put back after, VAL restarted from
 * zero and the external clock's select written back to HCLK / 8, its
 * reset value (not read first: nothing else in brio selects another). Each end of the count is found by a polling loop,
 * so each end is late by up to one turn of that loop (a few cycles, the
 * suite's bound states its figure). Returns 0 when the LSE does not tick
 * (not started, not ready, or stopped): each edge is awaited for at most
 * 2^31 cycles. Returns 0 at once, nothing touched, when the cycle counter
 * is not running (CycleCounter::running()): its count is every bound here,
 * and a counter that stands still would hold the mask for ever.
 */
struct LseRuler {
    LseRuler() = delete;

    /// `source` names the external clock counted: the LSE (the default,
    /// and the ruler's purpose) or the LSI, which a watchdog suite weighs
    /// the same way - the LSI is an RC, so a count against it measures the
    /// LSI, not the core.
    static uint32_t cycles_over(uint32_t periods, SysTickClock source = SysTickClock::lse) {
        if (periods == 0u || periods > 0x00FFFFFFu || !CycleCounter::running()) {
            return 0u;
        }
        InterruptGuard guard;
        const uint32_t ctrl = SysTick->CTRL;
        const uint32_t load = SysTick->LOAD;
        SysTick->CTRL = 0u;
        Rcc::systick_clock(source);
        SysTick->LOAD = 0x00FFFFFFu;
        SysTick->VAL = 0u;
        SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;        // CLKSOURCE = 0: the external clock

        constexpr uint32_t give_up = 0x80000000u;
        uint32_t result = 0u;
        const uint32_t armed = DWT->CYCCNT;
        // The first edge: VAL leaves the value it was found at.
        const uint32_t v0 = SysTick->VAL;
        uint32_t start_val = v0;
        bool ok = false;
        while (DWT->CYCCNT - armed < give_up) {
            start_val = SysTick->VAL;
            if (start_val != v0) {
                ok = true;
                break;
            }
        }
        if (ok) {
            const uint32_t t0 = DWT->CYCCNT;
            ok = false;
            while (DWT->CYCCNT - t0 < give_up) {
                const uint32_t v = SysTick->VAL;
                if (((start_val - v) & 0x00FFFFFFu) >= periods) {
                    result = DWT->CYCCNT - t0;
                    ok = true;
                    break;
                }
            }
        }
        SysTick->CTRL = 0u;
        Rcc::systick_clock(SysTickClock::hclk_div8);
        SysTick->LOAD = load;
        SysTick->VAL = 0u;
        SysTick->CTRL = ctrl;
        return ok ? result : 0u;
    }
};

} // namespace brio

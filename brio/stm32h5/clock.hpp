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
 * business, which this stratum does not have yet (docs/stm32h5/clock.md,
 * "Not covered yet"). The Rcc verbs are register accessors with no guard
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
 *      never VOS1 or VOS2 (ES0565 2.2.18, stm32h5/pwr.hpp says why) - in
 *      SRAM with interrupts masked;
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
 *      rate) with the prefetch on wherever there is a wait state;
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
 * H563's data sheet's, enforced on every RM0481 class: the other classes'
 * data sheets were not read (docs/stm32h5/clock.md, "Not covered yet").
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
 * Facts that shape the code (RM0481 11.4, 11.8; ES0565 Rev 9):
 *  - out of reset the system runs on the HSI with HSIDIV = /2, 32 MHz, at
 *    VOS3 with FLASH_ACR.LATENCY 3 (RCC_CR 0x0000002B and FLASH_ACR 0x13
 *    read on both bench chips; 11.4 says "configured at 32 MHz". 7.3.4's
 *    prose says the flash is clocked "by the 64 MHz HSI" after power-on:
 *    the register and the measured rate say 32, docs/stm32h5/clock.md);
 *  - the HSE takes a crystal or an external clock of 4..50 MHz (DS14258
 *    table 42 and the external clock's table); HSEBYP and HSEEXT are
 *    written only while the HSE is off (11.8.1);
 *  - ES0565 2.2.3 (revision A only): the HSE does not oscillate with a
 *    crystal. Not the bench chips' revision (X); a revision-A part would
 *    answer init() with false at the HSE's ready wait, which is the
 *    answer;
 *  - ES0565 2.2.27 (every revision): PLL1PEN is unprotected while PLL1P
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
 *  - ES0565 2.2.17 (every revision): the LSE's lowest drive (LSEDRV = 00,
 *    the reset value) is not functional; LseDrive has no such member and
 *    Rcc::lse_enable() writes the drive before LSEON;
 *  - ES0565 2.2.1: on the LQFP packages the LSE may be disturbed when PC13
 *    toggles - the user key of both bench boards sits on PC13, so a
 *    measurement against the LSE is taken with the key untouched;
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
/// at VOS0, 88 MHz at VOS3 - the two scales the clock task uses, VOS3 for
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

/// The exact integer ratio for `out_hz` from an `in_hz` root on PLL1's P
/// output alone, or a config with m == 0 when none exists: pll_config_for()
/// with the scale `out_hz` itself runs at (VOS3 up to 100 MHz, VOS0 above).
constexpr Pll1Config pll1_config_for(uint32_t in_hz, uint32_t out_hz) {
    const PllConfig c = pll_config_for(in_hz, out_hz, 0u, 0u,
                                       out_hz <= pll_vos3_max_hz ? VoltageScale::vos3 : VoltageScale::vos0, true);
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

/// The two-scale policy (VOS3 to 100 MHz, VOS0 above; stm32h5/pwr.hpp)
/// over table 48's bands. On a class whose manual was not read, the reset
/// rate alone, at the reset scale and latency.
constexpr RateRegime regime_for(uint32_t hz) {
    constexpr SysclkLadder l = sysclk_ladder();
    if (!l.known) {
        return hz == hsi_reset_hz ? RateRegime{true, VoltageScale::vos3, 3} : RateRegime{};
    }
    const bool low = hz <= l.vos3_hz;
    if (!low && hz > l.vos0_hz) {
        return RateRegime{};
    }
    const uint32_t* bands = low ? l.vos3_band_hz : l.vos0_band_hz;
    for (uint8_t ws = 0; ws < 6; ++ws) {
        if (bands[ws] != 0u && hz <= bands[ws]) {
            return RateRegime{true, low ? VoltageScale::vos3 : VoltageScale::vos0, ws};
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
/// VOS0, 100 MHz at VOS3, the two scales the task uses. 0 (not run) fits.
constexpr bool pll_out_in_window(uint32_t out, VoltageScale s) {
    return out == 0u || (out >= pll_out_min_hz && out <= pll_out_max_hz(s));
}

// ---- the clock TASK -------------------------------------------------------------------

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
 * checks it against that rate (pll_output_hz()).
 */
template <ClockSource src, uint32_t sys_hz, uint32_t hse_hz = 0, HseMode hse_mode = HseMode::crystal,
          PllOutputs outs = PllOutputs{}>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = sys_hz;
    static constexpr bool is_static = true;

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

    static constexpr RateRegime regime = regime_for(sys_hz);
    static_assert(!rm0481_class || regime.known,
                  "brio Clock: this rate is above the part's ceiling (250 MHz at VOS0, RM0481 "
                  "table 48)");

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
                                : pll1_config_for(root_hz, sys_hz))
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
    /// The steps init() and restore() share, 0 to 8.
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
        if (!Rcc::sysclk_wait(SysclkSource::hsi)) {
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
        if constexpr (!pll1_runs) {
            Rcc::pll_unconfigure(1);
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
        if (!Pwr::set_scale(regime.scale)) {
            return false;
        }
        // 5. the roots.
        if constexpr (hse_runs) {
            if (!Rcc::hse_enable(hse_mode) || !Rcc::hse_wait_ready()) {
                return false;
            }
        }
        if constexpr (csi_runs) {
            Rcc::csi_enable(true);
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
            if (!Rcc::plls_wait(ready)) {
                return false;
            }
        }
        // 7. the buses, then the switch.
        Rcc::prescalers_undivided();
        Rcc::sysclk_select(sysclk_source);
        if (!Rcc::sysclk_wait(sysclk_source)) {
            return false;
        }
        // 8. the flash at the target's band.
        return FlashLatency::set(regime.wait_states);
    }
};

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

/*
 * lptim.hpp (stm32g0)
 *
 * The STM32G0's low-power timers (RM0444 ch. 26). The block is version 1b of
 * ST's design and its driver is brio/st/lptim_v1b.hpp, which the STM32G4
 * shares: read its opening comment for the types, the smallest use and every
 * rule of calling. This file states what the STM32G0 decides around the block
 * and gives the driver's types the names a program uses:
 *
 *   Lptim<n>        the resource, instance n (1, 2)
 *   LptimPad<sel>   a pad handed to one of its signals (the alternate function
 *                   numbers are DS13560 tables 13 to 24 on the STM32G0B1)
 *   LptimConfig, LptimFlag, LptimClock, LptimTrigger, LptimInput1, LptimInput2
 *   LptimPwm, LptimPeriodicTick, LptimCounter, LptimPulseCounter,
 *   LptimTimeout, LptimEncoder
 *
 * The kernel timebase built on one is stm32g0/lptim_ticker.hpp, a sleep site
 * stm32g0/sleep.hpp's Stm32g0LptimTimedSleepSite.
 *
 * The family's facts (docs/stm32g0/lptim.md):
 *
 *  - LPTIM1 and LPTIM2 on every STM32G0x1, none on the x0 value line, where
 *    the words of this file compile and Lptim<n> refuses. LPTIM1 alone has the
 *    encoder (table 135) and a second input (figure 271's footnote): the
 *    device header declares their bits for both, so the table says which.
 *
 *  - The kernel clock decides what survives a Stop. RCC_CCIPR's LPTIMnSEL
 *    (5.4.21) offers PCLK, the LSI, the HSI16 and the LSE; with the LSE or the
 *    LSI the counter runs through Stop 0 and 1 (26.5, table 145). On the HSI16
 *    it was measured to stop: a counter that merely counts does not request
 *    that clock.
 *
 *  - The wake from Stop is EXTI line 29 for LPTIM1 and 30 for LPTIM2, direct
 *    lines (table 65).
 *
 *  - The vectors are shared where the part has TIM6 and TIM7 (LPTIM1 with
 *    TIM6 and the DAC, LPTIM2 with TIM7, table 61): a program for more than one
 *    board binds BRIO_STM32G0_LPTIM1_HANDLER and BRIO_STM32G0_LPTIM2_HANDLER
 *    (stm32g0/device_tables.hpp).
 *
 *  - The output reaches the DMAMUX's request generator (table 56, inputs 20 and
 *    21): dmamux_generator_input.
 *
 * The errata of the block itself - ES0548 2.8.1 and 2.8.2 on the STM32G0B1,
 * ES0418 2.9.1 and 2.9.2 on the STM32G071, ES0487 2.7.1 and 2.7.2 on the
 * STM32G031 - are met by the driver and named there.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/lptim_v1b.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "util/clock.hpp"

namespace brio {

/// RCC_CCIPR.LPTIMnSEL (5.4.21): which clock the kernel logic counts. The codes
/// are the register's.
enum class LptimClock : uint8_t {
    pclk = 0,    ///< the APB clock - stops in Stop
    lsi = 1,     ///< runs in Stop 0 and 1
    hsi16 = 2,   ///< stops in Stop under a counter that only counts
    lse = 3,     ///< runs in Stop 0 and 1
};

/// Does this kernel clock run through a Stop with no further condition?
/// (26.5, table 145: "No effect when LPTIM is clocked by LSE or LSI".)
constexpr bool lptim_clock_runs_in_stop(LptimClock c) { return c == LptimClock::lsi || c == LptimClock::lse; }

/**
 * CFGR.TRIGSEL (tables 138 and 139). Row 5 is COMP3_OUT on LPTIM1 and
 * TAMP_TRG3 on LPTIM2: the second spelling carries a marker bit that
 * lptim_trigger_code() strips and lptim_trigger_valid() reads, so each is
 * named for its signal and refused on the wrong instance.
 */
enum class LptimTrigger : uint8_t {
    etr_pad = 0,            ///< lptim_ext_trig0: the LPTIMx_ETR alternate function
    rtc_alarm_a = 1,
    rtc_alarm_b = 2,
    tamp1 = 3,              ///< TAMP1 input detection
    tamp2 = 4,              ///< TAMP2 input detection
    comp3_out = 5,          ///< LPTIM1 only
    tamp_trg3 = 5 | 0x80,   ///< LPTIM2 only
    comp1_out = 6,
    comp2_out = 7,
};

constexpr uint8_t lptim_trigger_code(LptimTrigger t) {
    return static_cast<uint8_t>(static_cast<uint8_t>(t) & 0x07u);
}
/// Whether instance n has that row, and this part the comparator it names.
constexpr bool lptim_trigger_valid(uint8_t n, LptimTrigger t) {
    switch (t) {
        case LptimTrigger::comp3_out: return n == 1u && comp_present(3);
        case LptimTrigger::tamp_trg3: return n == 2u;
        case LptimTrigger::comp1_out: return comp_present(1);
        case LptimTrigger::comp2_out: return comp_present(2);
        default: break;
    }
    return static_cast<uint8_t>(t) <= 4u;
}

/// CFGR2.IN1SEL (tables 140 and 142): LPTIM1 reaches the pad and COMP1, LPTIM2
/// COMP2 as well, and the two together.
enum class LptimInput1 : uint8_t {
    pad = 0,
    comp1_out = 1,
    comp2_out = 2,        ///< LPTIM2 only
    comp1_or_comp2 = 3,   ///< LPTIM2 only
};
constexpr bool lptim_input1_valid(uint8_t n, LptimInput1 s) {
    switch (s) {
        case LptimInput1::pad: return true;
        case LptimInput1::comp1_out: return comp_present(1);
        case LptimInput1::comp2_out: return n == 2u && comp_present(2);
        case LptimInput1::comp1_or_comp2: return n == 2u && comp_present(1) && comp_present(2);
    }
    return false;
}

/// CFGR2.IN2SEL (table 141), of the instance that has a second input.
enum class LptimInput2 : uint8_t {
    pad = 0,
    comp2_out = 1,
};
constexpr bool lptim_input2_valid(uint8_t n, LptimInput2 s) {
    if (s == LptimInput2::pad) {
        return true;
    }
    return s == LptimInput2::comp2_out && lptim_has_input2(n) && comp_present(2);
}

/// The STM32G0's instances of the block (LptimV1bChip).
struct Stm32g0Lptim : Stm32g0Chip {
    using Regs = LptimV1bRegs;
    using Clock = LptimClock;
    using Trigger = LptimTrigger;
    using Input1 = LptimInput1;
    using Input2 = LptimInput2;
    using PinPull = brio::PinPull;

    static constexpr bool present(uint8_t n) { return lptim_present(n); }
    static constexpr bool has_encoder(uint8_t n) { return lptim_has_encoder(n); }
    static constexpr bool has_input2(uint8_t n) { return lptim_has_input2(n); }
    static constexpr uint8_t exti_line(uint8_t n) { return lptim_exti_line(n); }
    static constexpr bool trigger_valid(uint8_t n, LptimTrigger t) { return lptim_trigger_valid(n, t); }
    static constexpr uint32_t trigger_bits(LptimTrigger t) { return Regs::Cfgr::trigsel.of(lptim_trigger_code(t)); }
    static constexpr bool input1_valid(uint8_t n, LptimInput1 s) { return lptim_input1_valid(n, s); }
    static constexpr bool input2_valid(uint8_t n, LptimInput2 s) { return lptim_input2_valid(n, s); }
    static constexpr uint32_t input_bits(LptimInput1 a, LptimInput2 b) {
        return Regs::Cfgr2::in1sel.of(static_cast<uint32_t>(a)) | Regs::Cfgr2::in2sel.of(static_cast<uint32_t>(b));
    }

    /// The handshake waits' bound, in polls of a peripheral load, a test, the
    /// count and a branch: seven cycles at least on this core, so at least 21 ms
    /// at 64 MHz. The slowest handshake measured is 2.8 ms, a compare crossing
    /// at the crystal over 32; over 128 it is four times that.
    static constexpr uint32_t write_spins = 200'000;

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(lptim_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() {
        return lptim_irq(n);
    }
    [[gnu::always_inline]] static bool in_handler() { return brio::in_handler(); }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        Rcc::apb1_clock(lptim_bus_clock_mask(n), on);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return Rcc::apb1_clock(lptim_bus_clock_mask(n));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        Rcc::apb1_reset(lptim_reset_mask(n));
    }

    /// RCC_CCIPR.LPTIMnSEL. Setup's: the field's register is shared.
    template <uint8_t n>
    [[gnu::always_inline]] static void kernel_clock(LptimClock c) {
        Rcc::kernel_clock(lptim_clock_select_pos(n), static_cast<uint32_t>(c));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static LptimClock kernel_clock() {
        return static_cast<LptimClock>(Rcc::kernel_clock(lptim_clock_select_pos(n)));
    }
    template <uint8_t n>
    static bool kernel_clock_running() {
        switch (kernel_clock<n>()) {
            case LptimClock::pclk: return true;
            case LptimClock::lsi: return Rcc::lsi_ready();
            case LptimClock::hsi16: return Rcc::hsi_ready();
            case LptimClock::lse: return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u;
        }
        return false;
    }

    template <uint8_t n>
    static bool wake_line(bool on) {
        return Exti::interrupt(lptim_exti_line(n), on);
    }
    template <uint8_t n>
    static bool wake_line() {
        return Exti::interrupt(lptim_exti_line(n));
    }

    /// DBG_APB_FZ1's bit (40.10.3). The register answers a store only with
    /// RCC_APBENR1.DBGEN set, clear at reset, so the gate is opened first; and
    /// a system reset does not clear it, so whatever a debugger left stays.
    template <uint8_t n>
    static void debug_freeze(bool on) {
        Rcc::apb1_clock(RCC_APBENR1_DBGEN, true);
        constexpr uint32_t bit = lptim_debug_stop_mask(n);
        DBG->APBFZ1 = on ? (DBG->APBFZ1 | bit) : (DBG->APBFZ1 & ~bit);
    }
    template <uint8_t n>
    static bool debug_freeze() {
        return (DBG->APBFZ1 & lptim_debug_stop_mask(n)) != 0u;
    }
};

static_assert(!lptim_present(1) || LptimV1bChip<Stm32g0Lptim>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
struct Lptim : LptimV1b<Stm32g0Lptim, n> {
    /// The row of the DMAMUX's request-generator inputs this timer's output is
    /// (table 56).
    static constexpr uint8_t dmamux_generator_input = lptim_dmamux_trigger(n);
};

template <PinSel sel>
using LptimPad = StLptimPad<Stm32g0Lptim, sel>;

using LptimFlag = LptimV1bFlag;
using LptimConfig = LptimV1bConfig<Stm32g0Lptim>;

constexpr bool lptim_config_valid(uint8_t n, const LptimConfig& c) {
    return lptim_v1b_config_valid<Stm32g0Lptim>(n, c);
}

template <class L, uint16_t top = 0xFFFF>
using LptimPwm = LptimV1bPwm<L, top>;
template <class L>
using LptimPeriodicTick = LptimV1bPeriodicTick<L>;
template <class L>
using LptimCounter = LptimV1bCounter<L>;
template <class L>
using LptimPulseCounter = LptimV1bPulseCounter<L>;
template <class L>
using LptimTimeout = LptimV1bTimeout<L>;
template <class L>
using LptimEncoder = LptimV1bEncoder<L>;

} // namespace brio

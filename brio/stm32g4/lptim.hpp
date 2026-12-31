/*
 * lptim.hpp (stm32g4)
 *
 * The STM32G4's low-power timer (RM0440 ch. 33). The block is version 1b of
 * ST's design and its driver is brio/st/lptim_v1b.hpp, which the STM32G0
 * shares: read its opening comment for the types, the smallest use and every
 * rule of calling (its section numbers are RM0444's: 26.4.n is this manual's
 * 33.4.(n - 1), 26.7.n is 33.7.n). This file states what the STM32G4 decides
 * around the block and gives the driver's types the names a program uses:
 *
 *   Lptim<1>        the resource, the family's one instance
 *   LptimPad<sel>   a pad handed to one of its signals (the alternate function
 *                   numbers are DS12288 table 13 on the STM32G474)
 *   LptimConfig, LptimFlag, LptimClock, LptimTrigger, LptimInput1, LptimInput2
 *   LptimPwm, LptimPeriodicTick, LptimCounter, LptimPulseCounter,
 *   LptimTimeout, LptimEncoder
 *
 *     using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;
 *     brio::Lptim<1>::init();
 *     brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);   // the LSE already running
 *     if (!Beat::setup(brio::LptimPrescaler::div32, 1023)) { ... }   // 1 Hz
 *     brio::Nvic::enable(brio::Lptim<1>::irq());
 *     extern "C" void LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
 *
 * The family's facts (docs/stm32g4/lptim.md):
 *
 *  - LPTIM1 on every part, with the encoder (table 326) and both inputs.
 *  - RCC_CCIPR's LPTIM1SEL (7.4.26) offers PCLK, the LSI, the HSI16 and the LSE.
 *  - Thirteen triggers, a fourth bit of TRIGSEL among them (table 327), and an
 *    input's source chosen in the option register OR (33.7.9): the pad, or one
 *    of the comparators of tables 328 and 329. A part has three, four or seven
 *    comparators, and a row whose comparator is absent is refused.
 *  - The wake from Stop is EXTI line 37, a direct line unmasked out of reset
 *    (table 101, 15.5.7). This family has no Stop site and no EXTI driver yet:
 *    the table writes the line's mask bit itself.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/lptim_v1b.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"

namespace brio {

/// RCC_CCIPR.LPTIM1SEL (7.4.26): which clock the kernel logic counts. The codes
/// are the register's.
enum class LptimClock : uint8_t {
    pclk = 0,    ///< PCLK1 - stops in Stop
    lsi = 1,
    hsi16 = 2,
    lse = 3,
};

/// Does this kernel clock run through a Stop with no further condition?
/// (33.5: no effect of Stop 0 and Stop 1 with the LSE or the LSI.)
constexpr bool lptim_clock_runs_in_stop(LptimClock c) { return c == LptimClock::lsi || c == LptimClock::lse; }

/// CFGR.TRIGSEL[3:0] (table 327).
enum class LptimTrigger : uint8_t {
    etr_pad = 0,        ///< lptim_ext_trig0: the LPTIM1_ETR alternate function
    rtc_alarm_a = 1,
    rtc_alarm_b = 2,
    tamp1 = 3,
    tamp2 = 4,
    tamp3 = 5,
    comp1_out = 6,
    comp2_out = 7,
    comp3_out = 8,
    comp4_out = 9,
    comp5_out = 10,
    comp6_out = 11,
    comp7_out = 12,
};
constexpr bool lptim_trigger_valid(uint8_t n, LptimTrigger t) {
    const uint8_t row = static_cast<uint8_t>(t);
    return n == 1u && (row <= 5u || (row <= 12u && comp_present(static_cast<uint8_t>(row - 5u))));
}

/// What Input1 and Input2 are connected to (tables 328 and 329): the pad, or a
/// comparator, the odd ones on the first and the even ones on the second. The
/// values are the tables' rows.
enum class LptimInput1 : uint8_t { pad = 0, comp1_out = 1, comp3_out = 2, comp5_out = 3, comp7_out = 4 };
enum class LptimInput2 : uint8_t { pad = 0, comp2_out = 1, comp4_out = 2, comp6_out = 3 };
constexpr bool lptim_input1_valid(uint8_t n, LptimInput1 s) {
    const uint8_t row = static_cast<uint8_t>(s);
    return row == 0u || (n == 1u && row <= 4u && comp_present(static_cast<uint8_t>(2u * row - 1u)));
}
constexpr bool lptim_input2_valid(uint8_t n, LptimInput2 s) {
    const uint8_t row = static_cast<uint8_t>(s);
    return row == 0u || (n == 1u && row <= 3u && comp_present(static_cast<uint8_t>(2u * row)));
}

/// The STM32G4's instance of the block (LptimV1bChip).
struct Stm32g4Lptim : Stm32g4Chip {
    using Regs = LptimV1bG4Regs;
    using Clock = LptimClock;
    using Trigger = LptimTrigger;
    using Input1 = LptimInput1;
    using Input2 = LptimInput2;
    using PinPull = brio::PinPull;

    static constexpr bool present(uint8_t n) { return lptim_present(n); }
    static constexpr bool has_encoder(uint8_t n) { return lptim_present(n); }
    static constexpr bool has_input2(uint8_t n) { return lptim_present(n); }
    static constexpr uint8_t exti_line(uint8_t n) { return lptim_exti_line(n); }
    static constexpr bool trigger_valid(uint8_t n, LptimTrigger t) { return lptim_trigger_valid(n, t); }
    static constexpr uint32_t trigger_bits(LptimTrigger t) {
        const uint32_t row = static_cast<uint32_t>(t);
        return Regs::Cfgr::trigsel.of(row & 7u) | Regs::Cfgr::trigsel_3.of(row >> 3);
    }
    static constexpr bool input1_valid(uint8_t n, LptimInput1 s) { return lptim_input1_valid(n, s); }
    static constexpr bool input2_valid(uint8_t n, LptimInput2 s) { return lptim_input2_valid(n, s); }
    /// OR's word: bit 0 of an input chooses the comparators, the two above say
    /// which.
    static constexpr uint32_t input_bits(LptimInput1 a, LptimInput2 b) {
        const uint32_t row1 = static_cast<uint32_t>(a);
        const uint32_t row2 = static_cast<uint32_t>(b);
        return (row1 != 0u ? Regs::Or::in1_0.of(1) | Regs::Or::in1_2_1.of(row1 - 1u) : 0u) |
               (row2 != 0u ? Regs::Or::in2_0.of(1) | Regs::Or::in2_2_1.of(row2 - 1u) : 0u);
    }

    /// The handshake waits' bound, in polls of seven cycles at least
    /// (Stm32g4Chip::poll_turn_cycles), so at least 41 ms at 170 MHz: over three
    /// counts of the crystal divided by 128, 11.7 ms.
    static constexpr uint32_t write_spins = 1'000'000;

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
        Rcc::apb1r1_clock(lptim_bus_clock_mask(n), on);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return Rcc::apb1r1_clock(lptim_bus_clock_mask(n));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        Rcc::apb1r1_reset(lptim_bus_clock_mask(n));
    }

    /// RCC_CCIPR.LPTIM1SEL. Setup's: the field's register is shared.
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
            case LptimClock::lse: return Rcc::lse_ready();
        }
        return false;
    }

    /// The line's bit of EXTI_IMR2 (15.5.7), changed under a guard: the
    /// register is shared by a dozen lines.
    template <uint8_t n>
    static bool wake_line(bool on) {
        constexpr uint32_t bit = 1UL << (lptim_exti_line(n) - 32u);
        InterruptGuard guard;
        EXTI->IMR2 = on ? (EXTI->IMR2 | bit) : (EXTI->IMR2 & ~bit);
        return true;
    }
    template <uint8_t n>
    static bool wake_line() {
        return (EXTI->IMR2 & (1UL << (lptim_exti_line(n) - 32u))) != 0u;
    }
};

static_assert(LptimV1bChip<Stm32g4Lptim>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Lptim = LptimV1b<Stm32g4Lptim, n>;

template <PinSel sel>
using LptimPad = StLptimPad<Stm32g4Lptim, sel>;

using LptimFlag = LptimV1bFlag;
using LptimConfig = LptimV1bConfig<Stm32g4Lptim>;

constexpr bool lptim_config_valid(uint8_t n, const LptimConfig& c) {
    return lptim_v1b_config_valid<Stm32g4Lptim>(n, c);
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

/*
 * tim.hpp
 *
 * The STM32H5's timers (RM0481 ch. 43 to 47): the chip's table under the
 * driver of the block, brio/st/timer_v1.hpp, whose opening comment says
 * what a program does with them; its page is docs/st/timer_v1.md. The STM32H5
 * carries version 2 of the timer (brio/st/regs/timer_v2.hpp).
 *
 * What is the chip's own is here: where the timers sit, their clocks,
 * resets and vectors, what each instance has, which timer or oscillator is
 * behind an internal trigger or an input code, and the clock they count.
 *
 *  - WHAT EACH INSTANCE HAS is Stm32h5Timer::features(), a row composed of
 *    the facts of stm32h5/device_tables.hpp, which are the reference
 *    manual's, one chapter per kind, keyed by instance and reached only for
 *    an instance the device header declares. They are RM0481's: on the H503
 *    and the H5Ex/H5Fx, whose manuals were not read, no Tim<n> compiles.
 *
 *  - THE COUNTER'S CLOCK is HCLK under this stratum's clock task. RM0481
 *    11.8.5 (RCC_CFGR1.TIMPRE): with TIMPRE clear a timer counts rcc_hclk1
 *    while its APB prescaler divides by 1 or 2, twice the APB clock beyond;
 *    stm32h5/clock.hpp's Clock keeps every prescaler at 1 and TIMPRE at
 *    its reset value, so clock_hz(clock) is the core's rate, and
 *    clock_ok() asks the silicon whether that still holds.
 *
 *  - THE PADS' ALTERNATE FUNCTIONS are the data sheet's and nothing checks
 *    them: which AF carries TIM2_CH1 on PA0 is DS14258 table 15 and DS14540
 *    table 14 (AF1). A timer pad is a PinSel the caller writes, TimPad<sel>
 *    the claim.
 *
 *  - WHAT IS BEHIND THE INTERNAL INPUTS. The triggers ITR0 to ITR15 are
 *    tables 456, 480, 502 and 514 (tim_internal_trigger() names the
 *    links); the inputs TISEL selects, tables 452 to 455, 476 to 479, 500,
 *    501, 512 and 513 (TimInput): TIM16's TI1 reaches the LSI, the LSE and
 *    the RTC wake-up, TIM15's the LSE, the CSI/128, MCO2 and the CHANNEL-1
 *    PADS of TIM2/3/4, TIM12's the HSI/1024 and the CSI/128; the external
 *    trigger's sources, tables 457 and 481 (TimEtrSource): TIM2's ETR code
 *    3 is the LSE, codes 8 to 11 the other general timers' ETR pads.
 *
 * Errata, ES0565 Rev 9, revision X - both TIM items apply:
 *  - 2.10.1 bidirectional break with short pulses: a break pulse shorter
 *    than two kernel clock periods, a software break among them, is not
 *    reflected on the bidirectional pad. No workaround; the sheet's
 *    mitigation is the break interrupt, the CPU forcing the pad. The
 *    driver offers BKBID; a program that uses it takes that measure.
 *  - 2.10.2 the USB start of frame on TIM2's and TIM5's ITR12 "might not
 *    be properly synchronized": slave() refuses ITR12 on those two
 *    timers. The workaround is a wire from PA8 (USB SOF) to the ETR pad,
 *    and ETR is offered.
 * ES0621 Rev 3, the STM32H523's (revision A): 2.9.1 and 2.9.3 are the two
 * items above, word for word (2.9.3 lists the SOF item although RM0481
 * table 480's footnote gives ITR12 the SOF on the H562/H563/H573 alone;
 * slave() refuses ITR12 on TIM2/5 everywhere, so either reading is met).
 * 2.9.2 is new: in the combined PWM mode 1 and the asymmetric PWM modes,
 * ocref_clr may re-enable or disable the output unexpectedly, no
 * workaround - output_channel() refuses clear_on_ocref_clr with those
 * three modes on that class, and output_mode() refuses the three modes
 * while the channel's OCyCE is set (device_tables.hpp's
 * tim_ocref_clr_in_combined_modes).
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/timer_v1.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/pin.hpp"
#include "util/clock.hpp"

namespace brio {

/// The STM32H5's timers (TimerV1Chip).
struct Stm32h5Timer : Stm32h5Chip {
    using Regs = TimerV2Regs;
    using PinPull = brio::PinPull;

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        const bool four = tim_has_direction(n);
        return {
            .counter_bits = tim_counter_bits(n),
            .channels = tim_channels(n),
            .capture_channels = tim_capture_channels(n),
            .complementary_channels = tim_complementary_channels(n),
            .repetition_bits = tim_repetition_bits(n),
            // TIM15's second channel has no request (47.7.4).
            .dma_channels = !tim_has_dma_burst(n) ? uint8_t{0} : four ? uint8_t{4} : uint8_t{1},
            // Table 458 (TIM1, TIM8) has three, table 515 (TIM15) two.
            .break_comparators = !tim_has_break(n) || n == 16u || n == 17u ? uint8_t{0}
                                 : (n == 15u && tim_break_comparator_inputs > 2u) ? uint8_t{2}
                                                                                 : tim_break_comparator_inputs,
            .slave = tim_has_slave_mode(n),
            .master = tim_has_master_mode(n),
            .trgo2 = tim_has_trgo2(n),
            .break_unit = tim_has_break(n),
            .break2 = tim_has_break2(n),
            .falling_dead_time = tim_has_dtr2(n),
            .direction = four,
            .encoder = tim_has_encoder(n),
            .external_trigger = tim_has_external_trigger(n),
            .input_select = tim_has_tisel(n),
            .input_xor = tim_has_slave_mode(n),
            .clock_division = tim_channels(n) != 0u,
            .dma = tim_has_dma(n),
            .dma_burst = tim_has_dma_burst(n),
            .burst_source = true,
            .index_blanking = true,
            .ocref_clear = tim_has_dma_burst(n),
            .ocref_select = tim_has_dma_burst(n),
        };
    }

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(tim_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq(TimerV1Line line) {
        return tim_vector_irq(n, line == TimerV1Line::update    ? TimVector::up
                                 : line == TimerV1Line::compare ? TimVector::cc
                                 : line == TimerV1Line::trigger ? TimVector::trg_com
                                                                : TimVector::brk);
    }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.enable_mask, on);
        } else {
            Rcc::apb1l_clock(bc.enable_mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            return Rcc::apb2_clock(bc.enable_mask);
        } else {
            return Rcc::apb1l_clock(bc.enable_mask);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.reset_mask);
        } else {
            Rcc::apb1l_reset(bc.reset_mask);
        }
    }

    /// An ITR with a timer behind it on this part. The USB start of frame
    /// (ITR12 of TIM2 and TIM5) is not offered: ES0565 2.10.2.
    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) {
        const uint8_t source = tim_internal_trigger(n, itr);
        return source != 0u && source != tim_usb_sof_source;
    }
    static constexpr bool ocref_clear_in_combined_modes = tim_ocref_clr_in_combined_modes;
};

static_assert(TimerV1Chip<Stm32h5Timer>);

// ---- what is behind the internal inputs ---------------------------------------------

/// The ITR by which slave `n` reaches master `m`, as a trigger code; the
/// direction a caller thinks in. 0xFF (no code) when there is no link.
constexpr uint8_t tim_trigger_index_for(uint8_t n, uint8_t master) {
    for (uint8_t k = 0; k < 16u; ++k) {
        if (tim_internal_trigger(n, k) == master) {
            return static_cast<uint8_t>(tim_itr(k));
        }
    }
    return 0xFFu;
}
/// Whether the link is the master's OC1 rather than its TRGO: TIM13, 14,
/// 16 and 17 have no master mode, and what reaches a slave is their
/// channel-1 waveform (tables 456, 480: "tim13_oc1" and friends).
constexpr bool tim_internal_trigger_is_oc1(uint8_t n, uint8_t itr) {
    const uint8_t s = tim_internal_trigger(n, itr);
    return s == 13u || s == 14u || s == 16u || s == 17u;
}

/// Named TISEL codes, each the row of its table and valid on its own timer
/// and channel only. The other codes of a table are written as numbers.
struct TimInput {
    static constexpr uint8_t pad = 0;
    /// TIM15 TI1 (table 512).
    static constexpr uint8_t tim15_tim2_ch1 = 1, tim15_tim3_ch1 = 2, tim15_tim4_ch1 = 3,
                             tim15_lse = 4, tim15_csi_div128 = 5, tim15_mco2 = 6;
    /// TIM15 TI2 (table 513).
    static constexpr uint8_t tim15_tim2_ch2 = 1, tim15_tim3_ch2 = 2, tim15_tim4_ch2 = 3;
    /// TIM16 TI1 (table 512).
    static constexpr uint8_t tim16_lsi = 1, tim16_lse = 2, tim16_rtc_wakeup = 3;
    /// TIM17 TI1 (table 512): the HSE divided to 1 MHz - present only
    /// with TIM17_OR1's RTCPRE set (the table's footnote; OR1 is not
    /// written by this driver) - and MCO1.
    static constexpr uint8_t tim17_hse_1mhz = 2, tim17_mco1 = 3;
    /// TIM12 TI1 (table 500): the two internal clocks behind TIMICSEL.
    static constexpr uint8_t tim12_hsi_div1024 = 4, tim12_csi_div128 = 5;
};

/// Named ETRSEL codes (tables 457, 481).
struct TimEtrSource {
    static constexpr uint8_t pad = 0;
    static constexpr uint8_t tim2_lse = 3;
    static constexpr uint8_t tim2_tim5_etr = 11;   ///< the TIM5_ETR pad (PA4 AF2 on the H562), read by TIM2
};

/// RCC_CCIPR1.TIMICSEL (11.8.40): hsi_ker_ck/1024, hsi_ker_ck/8 and
/// csi_ker_ck/128 offered to the captures of TIM12, TIM15 and LPTIM2 -
/// off at reset, and the TISEL codes behind them read nothing until it is
/// set. One bit for all three consumers: setup's.
inline void tim_internal_capture_clocks(bool on) {
    (void)Rcc::kernel_clock(1, RCC_CCIPR1_TIMICSEL_Pos, 1, on ? 1u : 0u);
}

/// The timer clock: HCLK under this stratum's Clock (the opening comment).
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock) {
    static_assert(Clock::is_static,
                  "brio Tim: every period, prescaler and capture of a timer is in timer-clock "
                  "cycles, and a clock that moves would move all of them; the timers take a "
                  "static clock");
    return Clock::hz;
}

// ---- the names a program uses ------------------------------------------------------

template <PinSel sel>
using TimPad = TimerV1Pad<Stm32h5Timer, sel>;

/// Tim<n>: one TIMx of the STM32H5, TimerV1 with what is this family's.
template <uint8_t n>
class Tim : public TimerV1<Stm32h5Timer, n> {
    using Block = TimerV1<Stm32h5Timer, n>;

    static_assert(tim_known,
                  "brio Tim: the timer chapters of this part's reference manual were not read "
                  "(the H503's RM0492, the H5Ex/H5Fx's) - what each instance is comes from "
                  "RM0481, which covers the H523/533, H543/553, H562 and H563/573");

public:
    using Block::irq;
    /// Each of the four vectors of TIM1 and TIM8 - one and the same line on
    /// every other timer.
    static constexpr IRQn_Type irq(TimVector v) { return tim_vector_irq(n, v); }

    /// The counting rate under a static clock.
    template <typename Clock>
    static constexpr uint32_t clock_hz(Clock c) {
        return tim_clock_hz(c);
    }
    /// Is every bus prescaler at 1 and TIMPRE clear, as clock_hz() takes
    /// for granted?
    static bool clock_ok() {
        return Rcc::prescalers_are_undivided() && (RCC->CFGR1 & RCC_CFGR1_TIMPRE) == 0u;
    }
};

} // namespace brio

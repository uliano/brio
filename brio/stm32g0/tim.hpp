/*
 * tim.hpp
 *
 * The STM32G0's timers (RM0444 ch. 21 to 25): the chip's table under the
 * driver of the block, brio/st/timer_v1.hpp, whose opening comment says
 * what a program does with them; its page is docs/st/timer_v1.md. The STM32G0
 * carries version 3 of the timer (brio/st/regs/timer_v3.hpp). The kernel's
 * own time runs on stm32g0/ticker.hpp or stm32g0/lptim_ticker.hpp, and the
 * low-power timers are stm32g0/lptim.hpp's.
 *
 * What is the chip's own is here: where the timers sit, their clocks,
 * resets and vectors, what each instance has, which timer is behind an
 * internal trigger, the DMA request numbers, and the clock they count.
 *
 *  - WHAT EACH INSTANCE HAS is Stm32g0Timer::features(), a row composed of
 *    the facts of stm32g0/device_tables.hpp, which are the documents'
 *    (DS13560 table 7 and each chapter's ".2 main features"), keyed by
 *    instance and reached only for an instance the device header declares.
 *
 *  - THE COUNTER'S CLOCK, TIMPCLK, is PCLK when the APB prescaler is 1 and
 *    twice PCLK otherwise (5.2.13); stm32g0/clock.hpp's Clock keeps that
 *    prescaler at 1, so clock_hz(clock) is pclk_hz, and clock_ok() asks the
 *    silicon whether that still holds. TIM1 and TIM15 can be fed from
 *    PLLQCLK too (RCC_CCIPR.TIM1SEL and TIM15SEL): not offered, since this
 *    stratum's PLL drives the R output alone.
 *
 *  - THE PADS' ALTERNATE FUNCTIONS are the data sheet's and nothing checks
 *    them: which AF carries TIM2_CH1 on PA5 is DS13560 table 13 (AF2). A
 *    timer pad is a PinSel the caller writes, TimPad<sel> the claim.
 *
 * Errata, ES0548 Rev 3, revision Z - all three TIM items apply:
 *  - 2.7.1 the one-pulse trigger is not detected in the combined reset and
 *    trigger mode with MSM set. No workaround; the sheet advises keeping
 *    MSM clear unless cycle-level synchronization is mandatory, so
 *    TimSlaveConfig::master_slave defaults to false.
 *  - 2.7.2 a compare event is missed when CCR changes between two adjacent
 *    counter cycles. No workaround.
 *  - 2.7.3 the output-compare clear with an external counter reset. The
 *    driver offers OCyCE and the slave controller's reset, so the
 *    combination is the program's to avoid.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/timer_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "util/clock.hpp"

namespace brio {

// ---- what is behind the internal inputs ---------------------------------------------

/// Which timer feeds ITR0..ITR3 of instance `n` (tables 119, 123, 130),
/// as an instance number, the same on every part of the family; 0 where
/// there is no such link. TIM14, TIM16 and TIM17 send their channel 1 and
/// not a TRGO: tim_internal_trigger_is_oc1().
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    if (itr > 3u) {
        return 0u;
    }
    // Table 119 (TIM1), table 123 (TIM2/3/4), table 130 (TIM15).
    constexpr uint8_t none = 0u;
    switch (n) {
        case 1:
            return itr == 0u ? 15u : itr == 1u ? 2u : itr == 2u ? 3u : 17u;
        case 2:
            return itr == 0u ? 1u : itr == 1u ? 15u : itr == 2u ? 3u : 14u;
        case 3:
        case 4:
            return itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 15u : 14u;
        case 15:
            return itr == 0u ? 2u : itr == 1u ? 3u : itr == 2u ? 16u : 17u;
        default:
            return none;
    }
}

/// Whether that link is the master's OC1 output rather than its TRGO -
/// the one-channel timers have no master mode at all (25.4.24), so what
/// reaches a slave is their waveform, and its pulse must be at least two
/// of the slave's clock cycles wide for the slave to see it.
constexpr bool tim_internal_trigger_is_oc1(uint8_t n, uint8_t itr) {
    const uint8_t src = tim_internal_trigger(n, itr);
    return src == 14u || src == 16u || src == 17u;
}

/// The ITRx index by which slave `n` reaches master `m`, or 0xFF when
/// there is no such link - the direction a caller actually thinks in.
constexpr uint8_t tim_trigger_index_for(uint8_t n, uint8_t master) {
    for (uint8_t i = 0; i < 4u; ++i) {
        if (tim_internal_trigger(n, i) == master) {
            return i;
        }
    }
    return 0xFFu;
}

/// TIMPCLK: the clock every timer of this family counts. PCLK when the
/// APB prescaler is 1, twice PCLK otherwise (5.2.13); Clock<> pins the
/// prescaler at 1, and Tim<n>::clock_ok() checks that at run time.
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock) {
    static_assert(Clock::is_static,
                  "brio Tim: a timer counts PCLK and every period, prescaler and "
                  "capture it holds is in those cycles - a DynamicClock would move all "
                  "of them at once and no commit() can promise the same periods (the "
                  "prescaler's granularity), so the timers take a static clock only. "
                  "A rescaling program keeps its timers on what does not move: the "
                  "LPTIM on LSE, the RTC - docs/design/clock.md, the STM32G0 inventory");
    return Clock::pclk_hz;
}

/// The STM32G0's timers (TimerV1Chip).
struct Stm32g0Timer : Stm32g0Chip {
    using Regs = TimerV3Regs;
    using PinPull = brio::PinPull;

    /// The inputs of each break a comparator can drive: COMP1 and COMP2,
    /// and COMP3 on TIM1 and TIM15 (21.4.29, 25.5.21, 25.6.18), where the
    /// part has them.
    static constexpr uint8_t break_comparators(uint8_t n) {
        if (!tim_has_break(n)) {
            return 0;
        }
        const uint8_t most = n == 1u || n == 15u ? 3u : 2u;
        return comp_count() < most ? comp_count() : most;
    }

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        const bool four = tim_has_direction(n);
        const uint8_t captures = tim_channels(n);
        return {
            .counter_bits = tim_counter_bits(n),
            // TIM1's channels 5 and 6 have no pad and no capture (21.3.3).
            .channels = n == 1u ? uint8_t{6} : captures,
            .capture_channels = captures,
            .complementary_channels = tim_complementary_channels(n),
            .repetition_bits = !tim_has_repetition(n) ? uint8_t{0} : n == 1u ? uint8_t{16} : uint8_t{8},
            // TIM15's second channel has no request (25.5.4).
            .dma_channels = !tim_has_dma_burst(n) || captures == 0u ? uint8_t{0} : four ? uint8_t{4} : uint8_t{1},
            .break_comparators = break_comparators(n),
            .slave = tim_has_slave_mode(n),
            .master = tim_has_master_mode(n),
            .trgo2 = n == 1u,
            .break_unit = tim_has_break(n),
            .break2 = n == 1u,
            .falling_dead_time = false,
            .direction = four,
            .encoder = four,
            .external_trigger = tim_has_external_trigger(n),
            .input_select = tim_has_tisel(n),
            .input_xor = tim_has_slave_mode(n),
            .clock_division = captures != 0u,
            .dma = tim_has_dma_burst(n),
            // The basic timers have the update's request and no burst (23.4).
            .dma_burst = tim_has_dma_burst(n) && captures != 0u,
            .ocref_clear = four,
            .ocref_select = four,
        };
    }

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(tim_base(n));
    }
    /// TIM1 has two vectors: its compares, and everything else (table 61).
    template <uint8_t n>
    static constexpr IRQn_Type irq(TimerV1Line line) {
        return line == TimerV1Line::compare ? tim_cc_irq(n) : tim_irq(n);
    }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.enable_mask, on);
        } else {
            Rcc::apb1_clock(bc.enable_mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            return Rcc::apb2_clock(bc.enable_mask);
        } else {
            return Rcc::apb1_clock(bc.enable_mask);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.reset_mask);
        } else {
            Rcc::apb1_reset(bc.reset_mask);
        }
    }

    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) {
        return tim_present(tim_internal_trigger(n, itr));
    }
    static constexpr bool ocref_clear_in_combined_modes = true;
};

static_assert(TimerV1Chip<Stm32g0Timer>);

// ---- the names a program uses ------------------------------------------------------

template <PinSel sel>
using TimPad = TimerV1Pad<Stm32g0Timer, sel>;

/// Tim<n>: one TIMx of the STM32G0, TimerV1 with what is this family's.
template <uint8_t n>
class Tim : public TimerV1<Stm32g0Timer, n> {
    using Block = TimerV1<Stm32g0Timer, n>;

public:
    static constexpr bool has_split_vector = tim_has_split_vector(n);

    /// The one assumption tim_clock_hz() makes about the clock tree.
    static bool clock_ok() { return Rcc::bus_prescalers_are_unity(); }

    // The DMAMUX inputs of this timer (RM0444 table 55); 0 for a request it
    // has not got, TIM14 having none.
    static constexpr uint8_t dma_update_request() {
        switch (n) {
            case 1: return 25;
            case 2: return 31;
            case 3: return 37;
            case 4: return 73;
            case 6: return 38;
            case 7: return 39;
            case 15: return 43;
            case 16: return 46;
            case 17: return 49;
            default: return 0;   // TIM14: no request line of any kind
        }
    }

    /// The capture/compare request of channel `ch`, counted from 0.
    static constexpr uint8_t dma_compare_request(uint8_t ch) {
        if (ch >= Block::capture_channels) {
            return 0;
        }
        switch (n) {
            case 1: return static_cast<uint8_t>(20u + ch);
            case 2: return static_cast<uint8_t>(26u + ch);
            case 3: return static_cast<uint8_t>(32u + ch);
            case 4: return static_cast<uint8_t>(68u + ch);
            case 15: return static_cast<uint8_t>(40u + ch);
            case 16: return 44;
            case 17: return 47;
            default: return 0;   // the basic timers have no channel, TIM14 no request
        }
    }

    /// The trigger request - and on the three one-channel timers table 55
    /// calls the same row COM (commutation) instead, which is why this is
    /// one verb and not two: it is one request line either way.
    static constexpr uint8_t dma_trigger_request() {
        switch (n) {
            case 1: return 24;
            case 2: return 30;
            case 3: return 36;
            case 4: return 72;
            case 15: return 42;
            case 16: return 45;
            case 17: return 48;
            default: return 0;
        }
    }
};

} // namespace brio

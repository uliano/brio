/*
 * tim.hpp (stm32g4)
 *
 * The STM32G4's timers (RM0440 ch. 29 to 32): the chip's table under the
 * driver of the block, brio/st/timer_v1.hpp, whose opening comment says
 * what a program does with them; its page is docs/st/timer_v1.md. The
 * STM32G4 carries version 2 of the timer (brio/st/regs/timer_v2.hpp). The
 * high-resolution timer (ch. 28) is another block and has no driver here.
 *
 * What is the chip's own is here: what each instance has, which timer or
 * oscillator is behind an internal trigger or an input code, the clock they
 * count, and the DMAMUX's request numbers. Where they sit, their gates and
 * their vectors are stm32g4/device_tables.hpp's.
 *
 *  - WHAT EACH INSTANCE HAS (Stm32g4Timer::features()), one row a kind:
 *    TIM1, TIM8 and TIM20 are advanced (ch. 29), TIM2 to TIM5 general with
 *    four channels (ch. 30; TIM2 and TIM5 count 32 bits), TIM15 has two
 *    channels and a break, TIM16 and TIM17 one (ch. 31), TIM6 and TIM7 are
 *    basic (ch. 32). TIM5 and TIM20 are not on every part.
 *
 *  - VECTORS. TIM1, TIM8 and TIM20 have four each, and TIM1 shares three of
 *    its own: TIM15 raises the break's, TIM16 the update's, TIM17 the
 *    trigger and commutation's. A handler of one of the three serves both
 *    timers.
 *
 *  - THE COUNTER'S CLOCK is the APB's while its prescaler is 1, twice that
 *    otherwise (7.2.13). stm32g4/clock.hpp keeps both prescalers at 1, so
 *    clock_hz(clock) is the core's rate; clock_ok() asks the silicon.
 *
 *  - WHAT IS BEHIND THE INTERNAL INPUTS. The triggers are tables 267, 291
 *    and 307 (tim_internal_trigger()): one list for every slave, whose own
 *    entry is reserved. The inputs TISEL selects are tables 263 to 266, 287
 *    to 290, 305 and 306 (TimInput), the external trigger's tables 268 and
 *    292 (TimEtrSource).
 *
 *  - THE PADS' ALTERNATE FUNCTIONS are the data sheet's and nothing checks
 *    them (DS12288 table 13 on the G474: TIM2_CH1 on PA0 is AF1). A timer
 *    pad is a PinSel the caller writes, TimPad<sel> the claim.
 *
 * The clock task borrows TIM15 or TIM16 when a program measures an
 * oscillator (stm32g4/clock.hpp, LseCounter and LseRuler): not while that
 * program uses the timer. The errata's timer items are named on
 * docs/stm32g4/tim.md; the driver takes no measure of its own against them.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/timer_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/pin.hpp"
#include "util/clock.hpp"

namespace brio {

/// The sources of an internal trigger that are no timer: the
/// high-resolution timer's second synchronisation output, and the USB
/// device's start of frame.
inline constexpr uint8_t tim_hrtim_source = 0xFD;
inline constexpr uint8_t tim_usb_sof_source = 0xFE;

/// Which timer feeds ITR`itr` of instance `n`, as an instance number, or
/// one of the two sources above; 0 where the entry is reserved or the part
/// has no such source (tables 267, 291 and 307).
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    const bool slave = tim_present(n) && ((n >= 1u && n <= 5u) || n == 8u || n == 15u || n == 20u);
    if (!slave) {
        return 0;
    }
    constexpr uint8_t sources[] = {1, 2, 3, 4, 5, 8, 15, 16, 17, 20};
    if (itr < sizeof sources) {
        const uint8_t s = sources[itr];
        return s == n || !tim_present(s) ? uint8_t{0} : s;
    }
    if (itr == 10u) {
        return tim_hrtim_link ? tim_hrtim_source : uint8_t{0};
    }
    return itr == 11u && n == 2u && tim_usb_sof_link ? tim_usb_sof_source : uint8_t{0};
}

/// Whether the link is the master's OC1 rather than its TRGO: TIM16 and
/// TIM17 have no master mode, and their channel 1 is what a slave sees.
constexpr bool tim_internal_trigger_is_oc1(uint8_t n, uint8_t itr) {
    const uint8_t s = tim_internal_trigger(n, itr);
    return s == 16u || s == 17u;
}

/// The trigger code by which slave `n` reaches master `master`; 0xFF (no
/// code) when there is no link.
constexpr uint8_t tim_trigger_index_for(uint8_t n, uint8_t master) {
    for (uint8_t k = 0; k < 12u; ++k) {
        if (master != 0u && tim_internal_trigger(n, k) == master) {
            return static_cast<uint8_t>(tim_itr(k));
        }
    }
    return 0xFFu;
}

/// The timer clock: the core's under this stratum's Clock (the opening
/// comment).
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock) {
    static_assert(Clock::is_static,
                  "brio Tim: every period, prescaler and capture of a timer is in timer-clock "
                  "cycles, and a clock that moves would move all of them; the timers take a "
                  "static clock");
    return Clock::hz;
}

/// The STM32G4's timers (TimerV1Chip).
struct Stm32g4Timer : Stm32g4Chip {
    using Regs = TimerV2Regs;
    using PinPull = brio::PinPull;

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        switch (n) {
            case 1:
            case 8:
            case 20:
                return {.channels = 6, .capture_channels = 4, .complementary_channels = 4, .repetition_bits = 16,
                        .dma_channels = 4, .break_comparators = tim_break_comparator_inputs, .slave = true,
                        .master = true, .trgo2 = true, .break_unit = true, .break2 = true,
                        .falling_dead_time = true, .direction = true, .encoder = true, .external_trigger = true,
                        .input_select = true, .input_xor = true, .clock_division = true, .dma = true,
                        .dma_burst = true, .ocref_clear = true, .ocref_select = true};
            case 2:
            case 3:
            case 4:
            case 5:
                return {.counter_bits = n == 2u || n == 5u ? uint8_t{32} : uint8_t{16}, .channels = 4,
                        .capture_channels = 4, .dma_channels = 4, .slave = true, .master = true,
                        .direction = true, .encoder = true, .external_trigger = true, .input_select = true,
                        .input_xor = true, .clock_division = true, .dma = true, .dma_burst = true,
                        .ocref_clear = true, .ocref_select = true};
            case 15:
                // Its second channel has no request (31.7.4).
                return {.channels = 2, .capture_channels = 2, .complementary_channels = 1, .repetition_bits = 8,
                        .dma_channels = 1, .break_comparators = tim_break_comparator_inputs, .slave = true,
                        .master = true, .break_unit = true, .falling_dead_time = true, .input_select = true,
                        .input_xor = true, .clock_division = true, .dma = true, .dma_burst = true,
                        .ocref_clear = true, .ocref_select = true};
            case 16:
            case 17:
                return {.channels = 1, .capture_channels = 1, .complementary_channels = 1, .repetition_bits = 8,
                        .dma_channels = 1, .break_comparators = tim_break_comparator_inputs, .break_unit = true,
                        .falling_dead_time = true, .input_select = true, .clock_division = true, .dma = true,
                        .dma_burst = true, .ocref_clear = true, .ocref_select = true};
            default:   // TIM6 and TIM7
                return {.master = true, .dma = true};
        }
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
            Rcc::apb2_clock(bc.mask, on);
        } else {
            Rcc::apb1r1_clock(bc.mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            return Rcc::apb2_clock(bc.mask);
        } else {
            return Rcc::apb1r1_clock(bc.mask);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.mask);
        } else {
            Rcc::apb1r1_reset(bc.mask);
        }
    }

    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) { return tim_internal_trigger(n, itr) != 0u; }
    static constexpr bool ocref_clear_in_combined_modes = true;
};

static_assert(TimerV1Chip<Stm32g4Timer>);

/// Named TISEL codes, each valid on its own timer and channel only: the
/// oscillators a timer can measure (tables 287 and 305). The other codes are
/// the comparators' outputs.
struct TimInput {
    static constexpr uint8_t pad = 0;
    /// TIM5 TI1.
    static constexpr uint8_t tim5_lsi = 1, tim5_lse = 2, tim5_rtc_wakeup = 3;
    /// TIM15 TI1.
    static constexpr uint8_t tim15_lse = 1;
    /// TIM16 and TIM17 TI1, the two alike. HSE / 32 is there while
    /// Tim<n>::hse_div32(true) holds.
    static constexpr uint8_t tim16_mco = 2, tim16_hse_div32 = 3, tim16_rtc_clock = 4, tim16_lse = 5, tim16_lsi = 6;
};

/// Named ETRSEL codes (table 292).
struct TimEtrSource {
    static constexpr uint8_t pad = 0;
    static constexpr uint8_t tim2_lse = 11;
};

// ---- the names a program uses ------------------------------------------------------

template <PinSel sel>
using TimPad = TimerV1Pad<Stm32g4Timer, sel>;

/// Tim<n>: one TIMx of the STM32G4, TimerV1 with what is this family's.
template <uint8_t n>
class Tim : public TimerV1<Stm32g4Timer, n> {
    using Block = TimerV1<Stm32g4Timer, n>;

public:
    using Block::irq;
    /// Each of the four vectors of TIM1, TIM8 and TIM20 - one and the same
    /// line on every other timer.
    static constexpr IRQn_Type irq(TimVector v) { return tim_vector_irq(n, v); }

    /// The counting rate under a static clock.
    template <typename Clock>
    static constexpr uint32_t clock_hz(Clock c) {
        return tim_clock_hz(c);
    }
    /// Are both APB prescalers at 1, as clock_hz() takes for granted?
    static bool clock_ok() { return (RCC->CFGR & (RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) == 0u; }

    /// The HSE divided by 32 offered to TI1's code 3 (TIMx_OR1.HSE32EN,
    /// 31.8.19). Setup's.
    static void hse_div32(bool on)
        requires(n == 16 || n == 17)
    {
        reinterpret_cast<TIM_TypeDef*>(tim_base(n))->OR = on ? TIM_OR_HSE32EN : 0u;
    }

    // The DMAMUX inputs of this timer (table 93); 0 for a request it has not
    // got. This stratum has no DMA driver: they are for a program's own.
    static constexpr uint8_t dma_update_request() {
        switch (n) {
            case 1: return 46;
            case 2: return 60;
            case 3: return 65;
            case 4: return 71;
            case 5: return 76;
            case 6: return 8;
            case 7: return 9;
            case 8: return 53;
            case 15: return 79;
            case 16: return 83;
            case 17: return 85;
            case 20: return 90;
            default: return 0;
        }
    }
    /// The capture/compare request of channel `ch`, counted from 0.
    static constexpr uint8_t dma_compare_request(uint8_t ch) {
        if (ch >= Block::features.dma_channels) {
            return 0;
        }
        switch (n) {
            case 1: return static_cast<uint8_t>(42u + ch);
            case 2: return static_cast<uint8_t>(56u + ch);
            case 3: return static_cast<uint8_t>(61u + ch);
            case 4: return static_cast<uint8_t>(67u + ch);
            case 5: return static_cast<uint8_t>(72u + ch);
            case 8: return static_cast<uint8_t>(49u + ch);
            case 15: return 78;
            case 16: return 82;
            case 17: return 84;
            case 20: return static_cast<uint8_t>(86u + ch);
            default: return 0;
        }
    }
    static constexpr uint8_t dma_trigger_request() {
        switch (n) {
            case 1: return 47;
            case 3: return 66;
            case 5: return 77;
            case 8: return 54;
            case 15: return 80;
            case 20: return 93;
            default: return 0;
        }
    }
    static constexpr uint8_t dma_commutation_request() {
        switch (n) {
            case 1: return 48;
            case 8: return 55;
            case 15: return 81;
            case 20: return 94;
            default: return 0;
        }
    }
};

} // namespace brio

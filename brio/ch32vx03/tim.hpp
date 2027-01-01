/*
 * tim.hpp
 *
 * The timers of the CH32V203 and the CH32V303 for a program: a PWM output,
 * or a channel and its complement with a dead band between them; a period,
 * a high time or an interval measured by capture; one timer counting or
 * gating another with no pad; a periodic tick; one pulse; a quadrature
 * encoder. They are the general timer whose driver is brio/st/timer_v1.hpp
 * (version 1, with 16-bit counters but for the CH32V203RB's TIM5), and that
 * header's opening comment says what each verb does, who calls it and from
 * where. This file is the chip's table: which timers a part has, where they
 * are, their lines, triggers and pads. The names a program uses are:
 *
 *  Tim<n>          the resource, n = 1..10 where the part has the timer:
 *                  TimerV1 over this table, with the remap, the counter's
 *                  clock and the dual-edge capture beside it.
 *  TimPad<pad>     a pad handed to a timer signal, its Pad taken from
 *                  afio.hpp's remap column.
 *  the tasks       TimPwm, TimPairPwm, TimPeriodMeter, TimIntervalMeter,
 *                  TimEventCounter, TimGatedCounter, TimPeriodicTick,
 *                  TimOnePulse, TimEncoder (brio/st/timer_v1.hpp).
 *
 * The smallest use, a PWM on TIM3's channel 1 (0 here: the driver counts
 * channels from 0) at about 1 kHz:
 *
 *   using Lamp = brio::TimPwm<brio::Tim<3>, 0, 1000>;
 *   constexpr brio::Pad pad = brio::tim_channel_pad(3, 0, 0);   // PA6 in column 0
 *   brio::Tim<3>::init();
 *   (void)brio::Tim<3>::remap(0);
 *   brio::TimPad<pad>::claim();
 *   (void)Lamp::setup(143);          // 144 MHz / 144 / 1001 = about 1 kHz
 *   Lamp::duty(250);
 *
 * The sections cited are those of the CH32F/V20x_V30x_V31x reference manual:
 * ch. 14 the advanced-control timers, ch. 15 the general-purpose ones,
 * ch. 16 the basic ones. A handler is bound with BRIO_CH32_VECTOR (pfic.hpp)
 * under the crt's name for the vector, and no verb here enables a PFIC line:
 * the program does.
 *
 * WHAT A PART HAS. Every CH32V203 and the two 128 KB CH32V303 have TIM1
 * (advanced) and TIM2..TIM4 (general-purpose), the CH32V203RB a TIM5 of 32
 * bits besides, and the CH32V303RC and VC the whole set: TIM1, TIM8, TIM9,
 * TIM10, then TIM2..TIM5 (TIM5 sixteen bits there) and the two basic timers
 * TIM6 and TIM7. Those facts are the part table's masks (parts/), read by
 * tim_present() and its siblings. A basic timer is a time base and nothing
 * else (16.2.2), and its TRGO goes to the DAC and to TIM9's internal
 * triggers.
 *
 * WHAT THIS SILICON DOES that ST's does not (measured, docs/ch32vx03/tim.md
 * says on which part and how):
 *
 * 1. An output moves only while its counter runs. A stopped counter holds
 *    the level the output had, one that never ran holds it low, and a forced
 *    mode written meanwhile waits. So a program that forces a level starts
 *    the counter first.
 *
 * 2. In an encoder mode a channel's output stage does not reach its pad, so
 *    a timer cannot make its own quadrature here.
 *
 * 3. A pad in plain output mode reaches a timer's input: the input is the
 *    pad's own buffer (10.2.4), and the port can stimulate a capture, an
 *    external clock or a break.
 *
 * THERE IS NO CAPTURE AT BOTH EDGES: CCER.CCyNP is a complementary output's
 * polarity alone (14.4.9) and Reserved on a general-purpose timer (15.4.9),
 * so TimCapturePolarity::both is refused. A program that wants both edges
 * uses two channels on one input, or, on a CH32V303 whose lot has it, the
 * dual-edge capture of TIMx_AUX (Tim<n>::dual_edge_capture() below).
 *
 * THE COUNTER'S CLOCK is TIMxCLK, the bus clock when the bus's prescaler is
 * 1 and twice it otherwise (RM 3.3.1): HCLK on both buses at every rate this
 * stratum makes. Tim<n>::clock_hz(clock) gives it at compile time, and a
 * dynamic clock is refused there.
 *
 * THE PADS ARE COLUMNS. A timer's signals move together, as one column of
 * the AFIO's tables: Tim<n>::remap(code) writes it and tim_channel_pad(n,
 * code, ch) names the pad a signal has in it.
 */

#pragma once

#include <stdint.h>

#include "ch32vx03/afio.hpp"
#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "st/timer_v1.hpp"
#include "util/clock.hpp"
#include "util/register.hpp"

namespace brio {

/// The instances this family addresses (tables 14-3..14-6, 15-3..15-6,
/// 16-1, 16-2). The four advanced-control timers are PB2's; the rest are
/// PB1's. WHICH of them a PART offers is `tim_present()`; TIM6..TIM10's
/// addresses are device.hpp's, where the CH32V303's blocks are named.
inline constexpr uint32_t tim1_base = pb2_base + 0x2c00;
inline constexpr uint32_t tim2_base = pb1_base + 0x0000;
inline constexpr uint32_t tim3_base = pb1_base + 0x0400;
inline constexpr uint32_t tim4_base = pb1_base + 0x0800;
inline constexpr uint32_t tim5_base = pb1_base + 0x0c00;

constexpr uint32_t tim_base_for(uint8_t n) {
    return n == 1    ? tim1_base
           : n == 2  ? tim2_base
           : n == 3  ? tim3_base
           : n == 4  ? tim4_base
           : n == 5  ? tim5_base
           : n == 6  ? tim6_base
           : n == 7  ? tim7_base
           : n == 8  ? tim8_base
           : n == 9  ? tim9_base
           : n == 10 ? tim10_base
                     : 0;
}

// ---- TIMx_AUX (14.4.21, 15.4.25): CAP_ED_CH2..CAP_ED_CH4 at bits 0..2 --------
inline constexpr uint32_t tim_cap_ed_ch2 = 1u << 0;

// =============================================================================
// What a timer IS on this part
// =============================================================================

/// The three KINDS of timer, each a mask of the part table's (the
/// datasheets' tables 2-1 and 2-1-1): the advanced-control ones (TIM1,
/// and TIM8..TIM10 on the CH32V303RC and VC), the general-purpose ones
/// (TIM2..TIM4, and TIM5 on three parts) and the basic ones (TIM6 and
/// TIM7, the CH32V303RC's and VC's alone).
constexpr bool tim_advanced(uint8_t n) {
    return n < 16u && (device::advanced_timer_instances & static_cast<uint16_t>(1U << n)) != 0u;
}
constexpr bool tim_general(uint8_t n) {
    return n < 16u && (device::general_timer_instances & static_cast<uint16_t>(1U << n)) != 0u;
}
constexpr bool tim_basic(uint8_t n) {
    return n < 16u && (device::basic_timer_instances & static_cast<uint16_t>(1U << n)) != 0u;
}

/// The instances this PART offers.
constexpr bool tim_present(uint8_t n) { return tim_advanced(n) || tim_general(n) || tim_basic(n); }

/// Four capture/compare channels on every timer of this family but the
/// basic ones, which have none (16.2.2).
constexpr uint8_t tim_channels(uint8_t n) { return tim_present(n) && !tim_basic(n) ? 4u : 0u; }

/// The complementary outputs: channels 1..3 of the advanced timers, and
/// nowhere else (14.3.6).
constexpr uint8_t tim_complementary_channels(uint8_t n) { return tim_advanced(n) ? 3u : 0u; }

/// The break and dead-time unit, and the repetition counter: the
/// advanced timers' alone (14.4.13, 14.4.18).
constexpr bool tim_has_break(uint8_t n) { return tim_advanced(n); }
constexpr bool tim_has_repetition(uint8_t n) { return tim_advanced(n); }

/// The counter's width. Sixteen bits everywhere but the CH32V203RB's
/// TIM5: chapter 15's opening note gives thirty-two to the TIM5 of the
/// CH32V20x_D8 (and of two classes this stratum does not serve) and
/// sixteen to every other's - the CH32V303's included.
constexpr uint8_t tim_counter_bits(uint8_t n) {
    return (n == 5u && device::has_tim5 && device::device_class == DeviceClass::v20x_d8) ? 32u
                                                                                        : 16u;
}
constexpr uint32_t tim_max_period(uint8_t n) {
    return tim_counter_bits(n) == 32u ? 0xFFFFFFFFUL : 0xFFFFUL;
}

/// Every advanced and general-purpose timer of this family has the whole
/// slave controller, the encoder modes, the master output, the external
/// trigger, the TI1 XOR and the DMA burst engine: chapters 14 and 15
/// differ only in the break unit, the repetition counter and the
/// complementary outputs. A basic timer has none of them but the master
/// output - three of its codes, the ones that need no channel - and one
/// DMA request, the update's.
constexpr bool tim_has_slave_mode(uint8_t n) { return tim_present(n) && !tim_basic(n); }
constexpr bool tim_has_encoder(uint8_t n) { return tim_present(n) && !tim_basic(n); }
constexpr bool tim_has_master_mode(uint8_t n) { return tim_present(n); }
constexpr bool tim_has_external_trigger(uint8_t n) { return tim_present(n) && !tim_basic(n); }
constexpr bool tim_has_ti1_xor(uint8_t n) { return tim_present(n) && !tim_basic(n); }
constexpr bool tim_has_dma(uint8_t n) { return tim_present(n); }
constexpr bool tim_has_dma_burst(uint8_t n) { return tim_present(n) && !tim_basic(n); }
/// Down-counting, the centre-aligned modes and CKD: not a basic timer's
/// (16.4.1's CTLR1 has none of the three fields).
constexpr bool tim_has_up_down(uint8_t n) { return tim_present(n) && !tim_basic(n); }
/// The dual-edge capture register TIMx_AUX: the CH32V30x_D8's, on every
/// timer with channels (14.4.21, 15.4.25).
constexpr bool tim_has_dual_edge_capture(uint8_t n) {
    return tim_channels(n) != 0u && device::device_class == DeviceClass::v30x_d8;
}

/// Which bus the instance sits on, and the gate bit RCC holds for it.
constexpr Bus tim_bus(uint8_t n) { return tim_advanced(n) ? Bus::pb2 : Bus::pb1; }
constexpr uint32_t tim_gate(uint8_t n) {
    return n == 1u    ? rcc_pb2_tim1
           : n == 2u  ? rcc_pb1_tim2
           : n == 3u  ? rcc_pb1_tim3
           : n == 4u  ? rcc_pb1_tim4
           : n == 5u  ? rcc_pb1_tim5
           : n == 6u  ? rcc_pb1_tim6
           : n == 7u  ? rcc_pb1_tim7
           : n == 8u  ? rcc_pb2_tim8
           : n == 9u  ? rcc_pb2_tim9
           : n == 10u ? rcc_pb2_tim10
                      : 0u;
}

/**
 * Which timer feeds ITR0..ITR3 of instance `n`, as an instance NUMBER;
 * 0 where the link's master is a timer THIS PART has not got, and for a
 * basic timer, which has no slave controller.
 *
 * Tables 14-2 and 15-2, whole: TIM1 listens to TIM5/2/3/4, TIM8 to
 * TIM1/2/4/5, TIM9 to TIM10/5/6/7 - the one timer the two BASIC timers'
 * TRGO reaches - TIM10 to TIM9/2/4/5, TIM2 to TIM1/8/3/4, TIM3 to
 * TIM1/2/5/4, TIM4 to TIM1/2/3/8 and TIM5 to TIM2/3/4/8. Where the master
 * is a timer the part has not got - TIM5 and TIM8 on most of the
 * CH32V203, TIM8 on the CH32V203RB and the two 128 KB CH32V303 - the
 * presence fold removes the link, and no part is named here.
 *
 * TIM2's ITR1 is also the one link an AFIO field could move (PCFR1's
 * TIM2ITR1_RM, to the Ethernet's time stamp or the USB frame marker, and
 * table 15-2 writes "TIM8/USB/ETH" in its cell); that field is READ-ONLY
 * AT ZERO on the CH32V20x_D6, measured, and afio.hpp refuses it there -
 * so on that class this table describes the only connection there is.
 * On the CH32V303VCT6 the field takes a write, and TIM2's ITR1 counts
 * TIM8's TRGO at either value (measured, TIM8 as the master): this table
 * holds there too, and what else the field's second value connects no
 * measurement here has seen.
 */
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    if (itr > 3u || tim_basic(n)) {
        return 0u;
    }
    uint8_t src = 0;
    switch (n) {
        case 1: src = itr == 0u ? 5u : itr == 1u ? 2u : itr == 2u ? 3u : 4u; break;
        case 2: src = itr == 0u ? 1u : itr == 1u ? 8u : itr == 2u ? 3u : 4u; break;
        case 3: src = itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 5u : 4u; break;
        case 4: src = itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 3u : 8u; break;
        case 5: src = itr == 0u ? 2u : itr == 1u ? 3u : itr == 2u ? 4u : 8u; break;
        case 8: src = itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 4u : 5u; break;
        case 9: src = itr == 0u ? 10u : itr == 1u ? 5u : itr == 2u ? 6u : 7u; break;
        case 10: src = itr == 0u ? 9u : itr == 1u ? 2u : itr == 2u ? 4u : 5u; break;
        default: return 0u;
    }
    return tim_present(src) ? src : 0u;
}

/// The ITRx index by which slave `n` reaches master `m`, or 0xFF when
/// there is no such link - the direction a caller actually thinks in.
constexpr uint8_t tim_trigger_index_for(uint8_t n, uint8_t master) {
    if (master == 0u) {
        return 0xFFu;
    }
    for (uint8_t i = 0; i < 4u; ++i) {
        if (tim_internal_trigger(n, i) == master) {
            return i;
        }
    }
    return 0xFFu;
}

/**
 * TIMxCLK, the rate a timer's prescaler divides, from a Clock task's own
 * constexpr dividers: the bus clock when that bus's prescaler is 1,
 * twice it otherwise (RM 3.3.1).
 */
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock, bool on_pb2) {
    static_assert(Clock::is_static,
                  "brio Tim: a timer counts TIMxCLK and every period, prescaler and "
                  "capture it holds is in those cycles - a DynamicClock would move all "
                  "of them at once and no commit() can promise the same periods (the "
                  "prescaler's granularity), so the timers take a static clock only. "
                  "A rescaling program keeps its timers on what does not move: the RTC "
                  "on the crystal - docs/design/clock.md");
    return on_pb2 ? Clock::timclk2_hz : Clock::timclk1_hz;
}

// =============================================================================
// The pads
// =============================================================================

/// An advanced timer's column (TIM1, TIM8, TIM9, TIM10), from afio.hpp.
constexpr AdvancedTimPads tim_advanced_pads(uint8_t n, uint8_t code) {
    return !tim_advanced(n) ? AdvancedTimPads{}
           : n == 1u        ? afio_tim1_pads(code)
           : n == 8u        ? afio_tim8_pads(code)
           : n == 9u        ? afio_tim9_pads(code)
           : n == 10u       ? afio_tim10_pads(code)
                            : AdvancedTimPads{};
}

/// A general-purpose timer's column. TIM5 has none - its four channels
/// are PA0..PA3 under code 0 and nothing else (afio.hpp).
constexpr TimPads tim_general_pads(uint8_t n, uint8_t code) {
    return !tim_general(n) ? TimPads{}
           : n == 2u       ? afio_tim2_pads(code)
           : n == 3u       ? afio_tim3_pads(code)
           : n == 4u       ? afio_tim4_pads(code)
           : n == 5u       ? (code == 0u ? afio_tim5_pad_set : TimPads{})
                           : TimPads{};
}

/// Which pad carries channel `ch` (0-based) of timer `n` under remap
/// column `code`, from afio.hpp's own tables. An invalid Pad where the
/// column does not exist, the signal has no pad in it, or the timer has
/// no channel at all.
constexpr Pad tim_channel_pad(uint8_t n, uint8_t code, uint8_t ch) {
    if (ch >= 4u || tim_channels(n) == 0u) {
        return Pad{};
    }
    if (tim_advanced(n)) {
        const AdvancedTimPads p = tim_advanced_pads(n, code);
        return ch == 0u ? p.ch1 : ch == 1u ? p.ch2 : ch == 2u ? p.ch3 : p.ch4;
    }
    const TimPads p = tim_general_pads(n, code);
    return ch == 0u ? p.ch1 : ch == 1u ? p.ch2 : ch == 2u ? p.ch3 : p.ch4;
}

/// The complementary output of channel `ch` of timer `n` - an advanced
/// timer's channels 1..3 alone.
constexpr Pad tim_complementary_pad(uint8_t n, uint8_t code, uint8_t ch) {
    if (ch >= 3u || !tim_advanced(n)) {
        return Pad{};
    }
    const AdvancedTimPads p = tim_advanced_pads(n, code);
    return ch == 0u ? p.ch1n : ch == 1u ? p.ch2n : p.ch3n;
}

/// The external trigger's pad. TIM3's is PD2 in every column (table
/// 10-17's note 1), TIM4's is PE0 in both (the CH32V303 datasheet's
/// table 3-4), and TIM5 and the basic timers have none.
constexpr Pad tim_etr_pad(uint8_t n, uint8_t code) {
    if (!tim_present(n)) {
        return Pad{};
    }
    return tim_advanced(n) ? tim_advanced_pads(n, code).etr : tim_general_pads(n, code).etr;
}

/// The break input's pad - the advanced timers' alone.
constexpr Pad tim_break_pad(uint8_t n, uint8_t code) {
    return tim_advanced(n) ? tim_advanced_pads(n, code).bkin : Pad{};
}

/**
 * A pad handed to a timer signal.
 *
 *   constexpr brio::Pad wave = brio::tim_channel_pad(3, 0, 0);  // TIM3_CH1
 *   using Wave = brio::TimPad<wave>;
 *   Wave::claim();                     // alternate function, push-pull
 *
 * An OUTPUT channel wants the alternate-function nibble, which is what
 * `claim()` writes; a CAPTURE channel wants a plain input, which is
 * what `claim_input()` writes - on this family the peripheral's input
 * is the pad's own input buffer and there is no AF nibble for it
 * (10.2.4).
 */
template <Pad pad>
struct TimPad {
    TimPad() = delete;

    static_assert(pad.valid(), "brio TimPad: a pad must be named");
    static_assert(pad_bonded(pad),
                  "brio TimPad: this package does not bring that pad out - the remap "
                  "column carries no such signal here (afio.hpp's tables and "
                  "device::port_pins)");

    using pin = Pin<pad.port, pad.pin>;
    static constexpr Pad selection = pad;

    /// The pad as the timer's output: alternate function, push-pull by
    /// default. A setup verb, main context: a read-modify-write of the
    /// port's configuration register (the port's clock opened first)
    /// with no guard of its own.
    static void claim(PinDrive drive = PinDrive::push_pull, PinSpeed speed = PinSpeed::fast) {
        pin::function(drive, speed);
    }
    /// The pad as a channel's INPUT, pulled as asked.
    static void claim_input(PinPull pull = PinPull::none) { pin::input(pull); }
    static bool read() { return pin::read(); }
    static void release() { pin::release(); }
};

// =============================================================================
// The table (TimerV1Chip)
// =============================================================================

struct Ch32vx03Timer : Ch32vx03Chip {
    using Regs = TimerV1Regs;
    using PinPull = brio::PinPull;

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        const bool whole = !tim_basic(n);
        return {
            .counter_bits = tim_counter_bits(n),
            .channels = tim_channels(n),
            .capture_channels = tim_channels(n),
            .complementary_channels = tim_complementary_channels(n),
            .repetition_bits = tim_advanced(n) ? uint8_t{8} : uint8_t{0},
            .dma_channels = tim_channels(n),
            .slave = whole,
            .master = true,
            .break_unit = tim_advanced(n),
            .direction = whole,
            .encoder = whole,
            .external_trigger = whole,
            .input_xor = whole,
            .clock_division = whole,
            .dma = true,
            .dma_burst = whole,
            .ocref_clear = whole,
            .one_edge_captures = true,
        };
    }

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(tim_base_for(n));
    }
    /// Table 9-2: four lines for an advanced timer, one for the others.
    template <uint8_t n>
    static constexpr Irq irq(TimerV1Line line) {
        const uint8_t k = static_cast<uint8_t>(line);   // update, compare, trigger, break
        constexpr Irq t1[]{Irq::tim1_up, Irq::tim1_cc, Irq::tim1_trg_com, Irq::tim1_brk};
        constexpr Irq t8[]{Irq::tim8_up, Irq::tim8_cc, Irq::tim8_trg_com, Irq::tim8_brk};
        constexpr Irq t9[]{Irq::tim9_up, Irq::tim9_cc, Irq::tim9_trg_com, Irq::tim9_brk};
        constexpr Irq t10[]{Irq::tim10_up, Irq::tim10_cc, Irq::tim10_trg_com, Irq::tim10_brk};
        switch (n) {
            case 1: return t1[k];
            case 2: return Irq::tim2;
            case 3: return Irq::tim3;
            case 4: return Irq::tim4;
            case 5: return Irq::tim5;
            case 6: return Irq::tim6;
            case 7: return Irq::tim7;
            case 8: return t8[k];
            case 9: return t9[k];
            default: return t10[k];
        }
    }
    template <uint8_t n>
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(tim_bus(n), tim_gate(n));
        } else {
            Rcc::disable(tim_bus(n), tim_gate(n));
        }
    }
    template <uint8_t n>
    static bool bus_clock() { return Rcc::enabled(tim_bus(n), tim_gate(n)); }
    template <uint8_t n>
    static void reset() { Rcc::reset(tim_bus(n), tim_gate(n)); }

    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) { return tim_internal_trigger(n, itr) != 0u; }
    static constexpr bool ocref_clear_in_combined_modes = true;
};

static_assert(TimerV1Chip<Ch32vx03Timer>);

// =============================================================================
// The names a program uses
// =============================================================================

/// Tim<n>: one TIMx, the driver's verbs over the table above, with the
/// remap, the clock and the dual-edge capture. A timer the part has not got
/// does not compile.
template <uint8_t n>
class Tim : public TimerV1<Ch32vx03Timer, n> {
    using Block = TimerV1<Ch32vx03Timer, n>;

public:
    using Block::regs;
    using Block::channels;

    static constexpr bool is_basic = tim_basic(n);
    static constexpr bool on_pb2 = tim_bus(n) == Bus::pb2;
    static constexpr bool has_up_down = tim_has_up_down(n);
    static constexpr bool has_dual_edge_capture = tim_has_dual_edge_capture(n);
    /// Whether this timer's outputs and inputs move as a REMAP COLUMN at
    /// all: TIM5 has no column (its one field moves channel 4 to the LSI)
    /// and the basic timers have no pad.
    static constexpr bool has_remap = n <= 4u || n >= 8u;
    /// The column's field, for the timers that have one (afio.hpp answers
    /// for the device class and the package).
    static constexpr Remap remap_field = n == 1u   ? Remap::tim1
                                         : n == 2u ? Remap::tim2
                                         : n == 3u ? Remap::tim3
                                         : n == 8u ? Remap::tim8
                                         : n == 9u ? Remap::tim9
                                         : n == 10u ? Remap::tim10
                                                    : Remap::tim4;

    // ---- the pads ----------------------------------------------------------

    /// Select this timer's remap COLUMN (afio.hpp). False - and nothing
    /// written - for a code this device class or this package has not
    /// got. TIM5 has no column of its own: its channel 4 can be fed the
    /// LSI instead of a pad, which is Remap::tim5_ch4's business; and a
    /// basic timer has no pad at all. A setup verb, main context: a
    /// read-modify-write of AFIO_PCFR1 or PCFR2, which every remap
    /// shares, with no guard of its own.
    static bool remap(uint8_t code) {
        if constexpr (!has_remap) {
            (void)code;
            return false;
        } else {
            return Afio::remap(remap_field, code);
        }
    }
    static uint8_t remap() {
        if constexpr (!has_remap) {
            return 0u;
        } else {
            return Afio::remap_code(remap_field);
        }
    }

    /// The pads of a column, for a program that wants the table rather
    /// than the register.
    static constexpr Pad channel_pad(uint8_t code, uint8_t ch) {
        return tim_channel_pad(n, code, ch);
    }
    static constexpr Pad complementary_pad(uint8_t code, uint8_t ch) {
        return tim_complementary_pad(n, code, ch);
    }
    static constexpr Pad etr_pad(uint8_t code) { return tim_etr_pad(n, code); }
    static constexpr Pad break_pad(uint8_t code) { return tim_break_pad(n, code); }

    // ---- the counter's clock ----------------------------------------------

    /// TIMxCLK for this instance, from the clock task's own dividers.
    template <typename Clock>
    static constexpr uint32_t clock_hz(Clock c) {
        return tim_clock_hz(c, on_pb2);
    }

    /// The same number read back out of the SILICON - RCC's own
    /// prescaler field - given the HCLK the program believes it runs
    /// at. The witness clock_hz() has not got.
    static uint32_t clock_hz_now(uint32_t hclk) {
        const uint8_t code = on_pb2 ? Rcc::ppre2_code() : Rcc::ppre1_code();
        return timclk_hz_at(hclk / ppre_divider(code), code);
    }
    // ---- the dual-edge capture (14.3.11, 14.4.21, 15.3.9, 15.4.25) ---------
    //
    // THE CH32V30x_D8's, channels 2..4 (0-based 1..3). The chapter's own
    // recipe: CCyS = 11 - the code that on every other channel means TRC -
    // and TIMx_AUX's CAP_ED_CHy set; the channel's register then holds
    // "the captured dual-edge pulse width value". And "only available for
    // lot numbers where the penultimate sixth bit is not zero": a LOT
    // rule, which no register states and the part number does not carry.
    // What a die without the register does is measured - on a CH32V303VC
    // TIMx_AUX reads zero whatever is written into it, on TIM1 and TIM2
    // alike - so the verb ASKS the die: it sets the bit, reads it back,
    // and answers false having written nothing else when the bit is not
    // there. What the width then means - which input, which pulse, which
    // unit - wants a die that has the register.

    /// Channel `ch` (1..3) as a DUAL-EDGE capture: CAP_ED_CHy set and read
    /// back, then the channel disabled in CCER, CCyS = 11 with the
    /// prescaler and filter, and CCyE and CCyP as asked. False on a timer
    /// or a channel that has not got the register - and on a DIE that has
    /// not, which is what the read-back says.
    static bool dual_edge_capture(uint8_t ch,
                                  TimCapturePolarity polarity = TimCapturePolarity::rising,
                                  uint8_t filter = 0,
                                  TimCapturePrescaler prescaler = TimCapturePrescaler::every) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if constexpr (!has_dual_edge_capture) {
            (void)ch;
            (void)polarity;
            (void)filter;
            (void)prescaler;
            return false;
        } else {
            if (ch < 1u || ch >= channels || filter > 15u || polarity == TimCapturePolarity::both) {
                return false;
            }
            auto& t = regs();
            const uint32_t bit = tim_cap_ed_ch2 << (ch - 1u);
            t.OR = t.OR | bit;   // TIMx_AUX, where version 1 has its option register
            if ((t.OR & bit) == 0u) {
                return false;   // this die's lot has no TIMx_AUX (the note above)
            }
            return Block::capture_channel(ch, {.select = TimChannelSelect::trc, .polarity = polarity,
                                               .prescaler = prescaler, .filter = filter});
        }
    }

    /// CAP_ED_CHy cleared: the channel is an ordinary one again (its
    /// CCyS is the caller's to rewrite).
    static bool dual_edge_capture_off(uint8_t ch) {
        if constexpr (!has_dual_edge_capture) {
            (void)ch;
            return false;
        } else {
            if (ch < 1u || ch >= channels) {
                return false;
            }
            auto& t = regs();
            t.OR = t.OR & ~(tim_cap_ed_ch2 << (ch - 1u));
            return true;
        }
    }

    /// Whether channel `ch` is in the dual-edge capture, read back.
    static bool dual_edge(uint8_t ch) {
        if constexpr (!has_dual_edge_capture) {
            (void)ch;
            return false;
        } else {
            return ch >= 1u && ch < channels &&
                   (regs().OR & (tim_cap_ed_ch2 << (ch - 1u))) != 0u;
        }
    }

    // ---- where a DMA channel is pointed (dma.hpp) ----------------------------

    /// The burst's one address, a channel's compare register, the counter.
    static volatile void* dmaadr_address() { return Block::dmar_address(); }
    static volatile void* chcvr_address(uint8_t ch) { return Block::ccr_address(ch); }
    static volatile void* cnt_address() { return &regs().CNT; }
};

} // namespace brio

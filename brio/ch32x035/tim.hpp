/*
 * tim.hpp
 *
 * TIM1 and TIM2 of the CH32X035 for a program (RM ch. 12): a PWM, one alone
 * or a channel and its complement with a dead band between them, a single
 * pulse of a stated width, a waveform drawn as a list of edges, a period or
 * an interval measured by capture, one timer counting the other. The two
 * are the general timer whose driver is brio/st/timer_v1.hpp (version 1,
 * 16-bit counters), and that header's opening comment says what each verb
 * does, who calls it and from where. This file is the chip's table. TIM3 is
 * chapter 13's general-purpose block, a different one, and has no driver.
 *
 *  Tim<n>      the resource, n = 1 or 2: TimerV1 over this table, with the
 *              remap and the DMA channels its requests are wired to.
 *  TimPad<pad> a pad handed to a timer signal, the pad named from the
 *              column afio.hpp states (afio_tim1_pads / afio_tim2_pads),
 *              the same source Tim<n>::remap(code) programs.
 *  the tasks   brio/st/timer_v1.hpp's.
 *
 * The smallest use, a toggle on TIM1's second complementary output - on the
 * QFN20 the only timer outputs that reach PB0 and PB1 are TIM1's C2N and
 * C3N under its code 001:
 *
 *   using T1 = brio::Tim<1>;
 *   T1::init();                                          // gate on, reset
 *   (void)T1::remap(1);                                  // C2N on PB0
 *   (void)T1::configure({.prescaler = 47, .period = 999});
 *   (void)T1::output_channel(1, {.mode = brio::TimOutputMode::toggle, .compare = 500,
 *                                .enable = false, .complementary_enable = true});
 *   (void)T1::main_output(true);
 *   T1::enable(true);                                    // running: the outputs follow
 *   (void)brio::TimPad<brio::afio_tim1_pads(1).ch2n>::claim();
 *
 * The pad is claimed after enable(true), on purpose: a timer that has never
 * run holds its outputs low whatever mode is written (1 below), so a pad
 * claimed first is driven low until the counter runs.
 *
 * WHAT THIS SILICON DOES that ST's does not (measured on the CH32X035F8U6,
 * docs/ch32x035/tim.md):
 *
 * 1. An output moves only while its counter runs. A stopped counter holds
 *    every output - a channel's and a complementary one - at the level it
 *    had, one that never ran holds them low, and a mode written meanwhile,
 *    a forced level included, waits.
 *
 * 2. CTLR1's bit 13, "Reserved" with a reset value of zero in 12.4.1, reads
 *    one out of reset and is writable. It decides what an output does that
 *    MOE disables: set, it floats; clear, it is driven at its idle level.
 *    The driver's configure() keeps every bit of the register it does not
 *    describe, and no verb here moves this one.
 *
 * 3. A software compare event does nothing to an output channel: 12.4.6
 *    says CCxG raises CCxIF, its interrupt and its DMA request, and it
 *    raised none of them, counter stopped or running. A compare's request
 *    comes from a match.
 *
 * WHAT THE BLOCK HAS that no verb reaches, each named in the page's gap
 * list: CMP_BK, a comparator as TIM1's break input (CTLR1's bit 12); CAPLVL
 * and CAPOV, the captured level and the overflow's mark (bits 15 and 14);
 * SPEC (0x50), an "alternate enable" of channel pairs that two sentences of
 * the manual name and do not describe.
 *
 * THE COUNTER'S CLOCK is HCLK: the series has no prescaler on its
 * peripheral buses (3.3). tim_clock_hz(clock) gives it, for a static clock.
 *
 * THE VECTORS (table 7-1): four a timer, TIM1's at 34..37 and TIM2's at 38
 * and 51..53, bound with BRIO_CH32_VECTOR (pfic.hpp). No verb enables a
 * PFIC line: the program does.
 */

#pragma once

#include <stdint.h>

#include "ch32x035/afio.hpp"
#include "ch32x035/chip.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/pin.hpp"
#include "st/timer_v1.hpp"
#include "util/clock.hpp"
#include "util/register.hpp"

namespace brio {

inline constexpr uint32_t tim1_base = pb2_base + 0x2C00;
inline constexpr uint32_t tim2_base = pb1_base + 0x0000;

constexpr uint32_t tim_base_for(uint8_t n) {
    return n == 1 ? tim1_base : n == 2 ? tim2_base : 0;
}

/// CTLR1's bit 13, which reads one out of reset (the file header, 2).
inline constexpr uint32_t tim_ctlr1_reserved13 = 1u << 13;

// =============================================================================
// The facts, keyed by instance (12.1)
// =============================================================================

constexpr bool tim_present(uint8_t n) { return n == 1 || n == 2; }
constexpr uint8_t tim_channels(uint8_t n) { return tim_present(n) ? 4u : 0u; }
/// Channels 1..3 carry a complementary output; channel 4 has one pin
/// (12.3.7).
constexpr uint8_t tim_complementary_channels(uint8_t n) { return tim_present(n) ? 3u : 0u; }

/// Table 12-2: which timer each ITRx of an instance is wired to (0 =
/// nothing). TIM1's ITR1 is TIM2's TRGO, TIM2's ITR0 is TIM1's.
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    return n == 1 && itr == 1u ? 2u : n == 2 && itr == 0u ? 1u : 0u;
}
/// The ITR index of `slave` that carries `master`'s TRGO, 0xFF if none.
constexpr uint8_t tim_trigger_index_for(uint8_t slave, uint8_t master) {
    for (uint8_t i = 0; i < 4u; ++i) {
        if (master != 0u && tim_internal_trigger(slave, i) == master) {
            return i;
        }
    }
    return 0xFFu;
}

/// The column a remap code puts an instance's signals on.
constexpr TimPadSet tim_pads_for(uint8_t n, uint8_t code) {
    return n == 1 ? afio_tim1_pads(code) : n == 2 ? afio_tim2_pads(code) : TimPadSet{};
}

/// Is that pad one of the two-wire debug port's (PC18 SWDIO, PC19 SWCLK)?
constexpr bool tim_pad_on_debug_port(Pad p) {
    return p.port == 'C' && (p.pin == 18u || p.pin == 19u);
}

/// CK_INT is HCLK: no peripheral-bus prescaler on this series.
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock) {
    static_assert(Clock::is_static,
                  "brio Tim: a timer counts HCLK and every period, prescaler and compare it "
                  "holds is in those cycles - a DynamicClock would move all of them at once "
                  "and no commit() can promise the same periods, so the timers take a static "
                  "clock only");
    return Clock::hz;
}

/**
 * A pad handed to a timer signal. The pad is named from its column -
 * `TimPad<afio_tim1_pads(1).ch2n>` - so the program states the code it
 * remaps to and the pad that code gives in one place. A pad this package
 * does not bond does not compile; a pad of the debug port is refused at
 * run time while the port is the probe's (false, nothing touched), the
 * USART transport's rule for its columns. Setup verbs, main context.
 */
template <Pad pad>
struct TimPad {
    TimPad() = delete;
    static_assert(pad.valid(), "brio TimPad: that column carries no such signal");
    static_assert(pad_bonded(pad), "brio TimPad: this package does not bond that pad (parts/<part>.hpp)");

    using pin = Pin<pad.port, pad.pin>;
    static constexpr Pad selection = pad;

    /// The pad as the timer's output (alternate push-pull, 8.2.10's table
    /// 8-1 for a compare channel and a complementary one alike).
    static bool claim() {
        if (reserved()) {
            return false;
        }
        pin::function();
        return true;
    }
    /// The pad as a capture channel's input, the trigger's or the break's: a
    /// plain input, pulled as asked. False as well for a pull this pad has
    /// not got.
    static bool claim_input(PinPull pull = PinPull::none) { return !reserved() && pin::input(pull); }
    static void release() { pin::release(); }

private:
    static bool reserved() { return tim_pad_on_debug_port(pad) && Afio::debug_port_enabled(); }
};

// =============================================================================
// The table (TimerV1Chip)
// =============================================================================

struct Ch32x035Timer : Ch32x035Chip {
    using Regs = TimerV1Regs;
    using PinPull = brio::PinPull;

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        return {
            .channels = 4,
            .capture_channels = 4,
            .complementary_channels = 3,
            .repetition_bits = 8,
            .dma_channels = 4,
            .slave = true,
            .master = true,
            .break_unit = true,
            .direction = true,
            .encoder = true,
            .external_trigger = true,
            .input_xor = true,
            .clock_division = true,
            .dma = true,
            .dma_burst = true,
            .ocref_clear = true,
            .one_edge_captures = true,
        };
    }

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(tim_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq irq(TimerV1Line line) {
        switch (line) {
            case TimerV1Line::compare: return n == 1 ? Irq::tim1_cc : Irq::tim2_cc;
            case TimerV1Line::trigger: return n == 1 ? Irq::tim1_trg_com : Irq::tim2_trg_com;
            case TimerV1Line::break_: return n == 1 ? Irq::tim1_brk : Irq::tim2_brk;
            default: return n == 1 ? Irq::tim1_up : Irq::tim2_up;
        }
    }

    template <uint8_t n>
    static constexpr Bus bus = n == 1 ? Bus::pb2 : Bus::pb1;
    template <uint8_t n>
    static constexpr uint32_t gate = n == 1 ? rcc_pb2_tim1 : rcc_pb1_tim2;

    template <uint8_t n>
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(bus<n>, gate<n>);
        } else {
            Rcc::disable(bus<n>, gate<n>);
        }
    }
    template <uint8_t n>
    static bool bus_clock() { return Rcc::enabled(bus<n>, gate<n>); }
    template <uint8_t n>
    static void reset() { (void)Rcc::reset(bus<n>, gate<n>); }

    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) { return tim_internal_trigger(n, itr) != 0u; }
    static constexpr bool ocref_clear_in_combined_modes = true;
};

static_assert(TimerV1Chip<Ch32x035Timer>);

// =============================================================================
// Tim<n>
// =============================================================================

/// Tim<n>: TIM1 or TIM2, the driver's verbs over the table above, with the
/// remap and the DMA channels.
template <uint8_t n>
class Tim : public TimerV1<Ch32x035Timer, n> {
    using Block = TimerV1<Ch32x035Timer, n>;

public:
    static constexpr Bus bus = Ch32x035Timer::bus<n>;
    static constexpr uint32_t gate = Ch32x035Timer::gate<n>;
    static constexpr Remap remap_field = n == 1 ? Remap::tim1 : Remap::tim2;

    static constexpr Irq update_irq() { return Block::irq(); }

    /// The DMA channel a compare's request lands on (figure 9-1, from
    /// dma_engine.hpp's table), 0 for a channel the block has not got.
    static constexpr uint8_t compare_dma_channel(uint8_t ch) {
        constexpr DmaRequest first = n == 1 ? DmaRequest::tim1_ch1 : DmaRequest::tim2_ch1;
        constexpr DmaRequest second = n == 1 ? DmaRequest::tim1_ch2 : DmaRequest::tim2_ch2;
        constexpr DmaRequest third = n == 1 ? DmaRequest::tim1_ch3 : DmaRequest::tim2_ch3;
        constexpr DmaRequest fourth = n == 1 ? DmaRequest::tim1_ch4 : DmaRequest::tim2_ch4;
        return ch == 0   ? dma_request_channel(first)
               : ch == 1 ? dma_request_channel(second)
               : ch == 2 ? dma_request_channel(third)
               : ch == 3 ? dma_request_channel(fourth)
                         : uint8_t{0};
    }
    static constexpr uint8_t update_dma_channel =
        dma_request_channel(n == 1 ? DmaRequest::tim1_up : DmaRequest::tim2_up);

    /// The instance's nine signals moved to a column of afio.hpp's table
    /// (TIM1_RM or TIM2_RM, 8.3.2.1): the pads tim_pads_for(n, code) names
    /// are then the ones a TimPad claims. Refused for a code the field has
    /// not got or whose column this package bonds no pad of.
    static bool remap(uint8_t code) { return Afio::remap(remap_field, code); }
    static uint8_t remap() { return Afio::remap_code(remap_field); }
    static constexpr TimPadSet column(uint8_t code) { return tim_pads_for(n, code); }

    /// CTLR1.OPM as it stands.
    static bool one_pulse() { return (Block::regs().CR1 & TimerV1Regs::Cr1::opm) != 0u; }
};

} // namespace brio

/*
 * tim.hpp
 *
 * The timers of the CH32V003 and the CH32V006 (RM ch. 11, 12, 13) for a
 * program: a PWM output, a pair of complementary outputs with a dead band,
 * a frequency or an interval measured on a pad, one timer counting or gated
 * by another, a one-shot pulse, a timer that paces a DMA channel. TIM1 and
 * TIM2 are the general timer whose driver is brio/st/timer_v1.hpp (version
 * 1, 16-bit counters), and that header's opening comment says what each
 * verb does, who calls it and from where. This file is the chip's table and
 * what the version has not. The kernel's own time needs none of them: it
 * runs on the STK (ch32v00x/ticker.hpp). The smallest use, a 1 kHz PWM on
 * TIM1's channel 1 (docs/ch32v00x/tim.md, "How to use it"):
 *
 *     using Pwm = brio::TimPwm<brio::Tim<1>, 0, 999>;      // TIM1 CH1 on PD2
 *     using Pad = brio::TimPad<brio::tim_default_pads::tim1_ch1>;
 *
 *     brio::Tim<1>::init();
 *     Pad::claim();
 *     (void)Pwm::setup(47);    // 48 MHz / 48 / 1000 = 1 kHz
 *     Pwm::duty(250);          // a quarter, glitch-free (the compare is preloaded)
 *
 * The names:
 *
 *  Tim<n>          the resource, n = 1 or 2: TimerV1 over this table, with
 *                  the remap, TIM2's pairs and WCH's three bits of CTLR1.
 *  Tim3            the streamlined timer of the CH32V006 (ch. 13), a
 *                  different block, which the CH32V003 has not: a counter
 *                  with four compare registers and no pad, whose matches
 *                  are the ADC's triggers and DMA requests.
 *  TimPad<pad>     a pad handed to a timer channel: the datasheet's default
 *                  one, or a remap column's (afio.hpp's afio_tim1_pads and
 *                  afio_tim2_pads, with Tim<n>::remap(code) writing it).
 *  the tasks       brio/st/timer_v1.hpp's, and TimPairPwm once more over
 *                  TIM2, below.
 *
 * Handlers: `tim1_up_handler`, `tim1_cc_handler`, `tim1_trg_com_handler`,
 * `tim1_brk_handler`, `tim2_handler`; TIM3 has no vector at all.
 *
 * WHAT THIS SILICON HAS and the version has not:
 *
 * 1. DEAD TIME WITH NO BREAK UNIT, on the CH32V006's TIM2: TIM2_DTCR, at
 *    the offset of TIM1's BDTR, makes channel 3's pad the complement of
 *    channel 1 and channel 4's that of channel 2, each pair with its own
 *    dead time of 1..16 clocks (12.3.9, 12.4.17). So a TIM2 pair costs two
 *    channels. Tim<2>'s output_channel(), complementary_enable() and
 *    pair_dead_time() write it; the CH32V003's TIM2 has no such register
 *    and a TimPairPwm over it does not compile.
 *
 * 2. THREE BITS AT THE TOP OF CTLR1 (11.4.1): CAPLVL, the captured level in
 *    bit 16 of CHxCVR under a dual-edge capture, and CAPOV, a capture after
 *    an overflow reads 0xFFFF - capture_extras(), captured_level() - and,
 *    on the CH32V006, OE_MODE, the output pads left floating when the
 *    counter is stopped - outputs_float_when_stopped(). configure() keeps
 *    the three as they are.
 *
 * WHAT IT DOES that ST's does not (measured, docs/ch32v00x/tim.md): an
 * output moves only while its counter runs. A stopped counter holds the
 * level (11.4.1's note under OE_MODE), and a forced mode written meanwhile
 * waits, so a program that forces a level starts the counter first.
 *
 * THE COUNTER'S CLOCK is HCLK: this family has no prescaler on its
 * peripheral buses. tim_clock_hz(clock) gives it, for a static clock.
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/afio.hpp"
#include "ch32v00x/chip.hpp"
#include "ch32v00x/device.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "st/timer_v1.hpp"
#include "util/clock.hpp"
#include "util/register.hpp"

namespace brio {

inline constexpr uint32_t tim1_base = pb2_base + 0x2C00;
inline constexpr uint32_t tim2_base = pb1_base + 0x0000;
inline constexpr uint32_t tim3_base = pb1_base + 0x0800;

constexpr uint32_t tim_base_for(uint8_t n) {
    return n == 1 ? tim1_base : n == 2 ? tim2_base : 0;
}

// CTLR1's bits that are WCH's own (11.4.1), those TIM3's CTLR1 shares with
// it (13.4.1), and TIM2_DTCR's (12.4.17).
inline constexpr uint16_t tim_cen     = 1u << 0;
inline constexpr uint16_t tim_udis    = 1u << 1;
inline constexpr uint16_t tim_dir     = 1u << 4;
inline constexpr uint16_t tim_arpe    = 1u << 7;
inline constexpr uint16_t tim_oe_mode = 1u << 13;
inline constexpr uint16_t tim_capov   = 1u << 14;
inline constexpr uint16_t tim_caplvl  = 1u << 15;
inline constexpr uint16_t tim2_oc1n_en = 1u << 0;
inline constexpr uint16_t tim2_oc2n_en = 1u << 1;
inline constexpr uint16_t tim2_dt1_p   = 1u << 2;
inline constexpr uint16_t tim2_dt1n_p  = 1u << 3;
inline constexpr uint16_t tim2_dt2_p   = 1u << 4;
inline constexpr uint16_t tim2_dt2n_p  = 1u << 5;

// =============================================================================
// The facts, keyed by instance (11.1, 12.2.2)
// =============================================================================

constexpr bool tim_present(uint8_t n) { return n == 1 || n == 2; }
constexpr uint8_t tim_channels(uint8_t n) { return tim_present(n) ? 4u : 0u; }
/// TIM1's three complementary outputs on both parts; TIM2's two pairs
/// under DTCR on the CH32V006 alone (the CH32V003's TIM2 has no
/// dead-time generator - device::tim2_has_dead_time).
constexpr uint8_t tim_complementary_channels(uint8_t n) {
    return n == 1 ? 3u : (n == 2 && device::tim2_has_dead_time) ? 2u : 0u;
}
constexpr bool tim_has_break(uint8_t n) { return n == 1; }
constexpr bool tim_has_repetition(uint8_t n) { return n == 1; }
constexpr bool tim_has_dead_time_pairs(uint8_t n) { return n == 2 && device::tim2_has_dead_time; }
constexpr bool tim_has_slave_mode(uint8_t n) { return tim_present(n); }
constexpr bool tim_has_external_trigger(uint8_t n) { return tim_present(n); }

/// Table 11-2: which timer each ITRx of an instance is wired to (0 =
/// nothing). TIM1's ITR1 is TIM2's TRGO; TIM2's ITR0 is TIM1's.
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    if (n == 1 && itr == 1u) { return 2u; }
    if (n == 2 && itr == 0u) { return 1u; }
    return 0u;
}
/// The ITR index of `slave` that carries `master`'s TRGO, 0xFF if none.
constexpr uint8_t tim_trigger_index_for(uint8_t slave, uint8_t master) {
    for (uint8_t i = 0; i < 4u; ++i) {
        if (tim_internal_trigger(slave, i) == master) {
            return i;
        }
    }
    return 0xFFu;
}

/// TIM2_DTCR: one pair's dead time, 1..16 ticks of the module clock
/// (DTx = ticks - 1), and the two polarities.
struct TimPairDeadTime {
    uint8_t ticks = 1;                   ///< 1..16
    bool active_low = false;             ///< DTx_P
    bool complementary_active_low = false;   ///< DTxN_P
};

constexpr bool tim_pair_dead_time_valid(const TimPairDeadTime& d) {
    return d.ticks >= 1u && d.ticks <= 16u;
}

/// CK_INT is HCLK: no APB prescaler on this family.
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock) {
    static_assert(Clock::is_static,
                  "brio Tim: a timer counts HCLK and every period, prescaler and capture "
                  "it holds is in those cycles - a DynamicClock would move all of them at "
                  "once and no commit() can promise the same periods, so the timers take "
                  "a static clock only");
    return Clock::hz;
}

/// A pad handed to a timer channel: the datasheet's default one.
template <Pad pad>
struct TimPad {
    TimPad() = delete;
    static_assert(pad.valid(), "brio TimPad: a pad must be named");
    static_assert(pad_bonded(pad), "brio TimPad: this part's package does not bond that pad "
                                   "(parts/<part>.hpp's port_pins)");

    using pin = Pin<pad.port, pad.pin>;
    static constexpr Pad selection = pad;

    static void claim(PinDrive drive = PinDrive::push_pull) { pin::function(drive); }
    /// An input channel's pad: a plain input (the alternate function of
    /// an input is the pad's input buffer), pulled as asked.
    static void claim_input(PinPull pull = PinPull::none) { pin::input(pull); }
    static void release() { pin::release(); }
};

/// The CH32V006's default timer pads (DS table 2-1-1), for a program
/// that wants the datasheet's own placement without restating it.
namespace tim_default_pads {
inline constexpr Pad tim1_ch1{'D', 2};
inline constexpr Pad tim1_ch2{'A', 1};
inline constexpr Pad tim1_ch3{'C', 3};
inline constexpr Pad tim1_ch4{'C', 4};
inline constexpr Pad tim1_ch1n{'D', 0};
inline constexpr Pad tim1_ch2n{'A', 2};
inline constexpr Pad tim1_ch3n{'D', 1};   ///< SWDIO's pad: a program that claims it loses the probe
inline constexpr Pad tim1_bkin{'C', 2};
inline constexpr Pad tim1_etr{'C', 5};
inline constexpr Pad tim2_ch1_etr{'D', 4};
inline constexpr Pad tim2_ch2{'D', 3};
inline constexpr Pad tim2_ch3{'C', 0};
inline constexpr Pad tim2_ch4{'D', 7};   ///< the reset pin on parts other than the K8
}  // namespace tim_default_pads

// =============================================================================
// The table (TimerV1Chip)
// =============================================================================

struct Ch32v00xTimer : Ch32v00xChip {
    using Regs = TimerV1Regs;
    using PinPull = brio::PinPull;

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        return {
            .channels = 4,
            .capture_channels = 4,
            .complementary_channels = n == 1u ? uint8_t{3} : uint8_t{0},
            .repetition_bits = n == 1u ? uint8_t{8} : uint8_t{0},
            .dma_channels = 4,
            .slave = true,
            .master = true,
            .break_unit = n == 1u,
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
        if (n != 1u) {
            return Irq::tim2;
        }
        switch (line) {
            case TimerV1Line::compare: return Irq::tim1_cc;
            case TimerV1Line::trigger: return Irq::tim1_trg_com;
            case TimerV1Line::break_: return Irq::tim1_brk;
            default: return Irq::tim1_up;
        }
    }
    template <uint8_t n>
    static void bus_clock(bool on) {
        if constexpr (n == 1) {
            if (on) { rcc()->PB2PCENR |= rcc_pb2_tim1; } else { rcc()->PB2PCENR &= ~rcc_pb2_tim1; }
        } else {
            if (on) { rcc()->PB1PCENR |= rcc_pb1_tim2; } else { rcc()->PB1PCENR &= ~rcc_pb1_tim2; }
        }
    }
    template <uint8_t n>
    static bool bus_clock() {
        return n == 1 ? (rcc()->PB2PCENR & rcc_pb2_tim1) != 0u : (rcc()->PB1PCENR & rcc_pb1_tim2) != 0u;
    }
    template <uint8_t n>
    static void reset() {
        if constexpr (n == 1) {
            rcc()->PB2PRSTR |= rcc_pb2_tim1;
            rcc()->PB2PRSTR &= ~rcc_pb2_tim1;
        } else {
            rcc()->PB1PRSTR |= rcc_pb1_tim2;
            rcc()->PB1PRSTR &= ~rcc_pb1_tim2;
        }
    }
    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) { return tim_internal_trigger(n, itr) != 0u; }
    static constexpr bool ocref_clear_in_combined_modes = true;
};

static_assert(TimerV1Chip<Ch32v00xTimer>);

// =============================================================================
// The names a program uses
// =============================================================================

/// Tim<n>: TIM1 or TIM2, the driver's verbs over the table above, with the
/// remap, TIM2's pairs and WCH's bits of CTLR1.
template <uint8_t n>
class Tim : public TimerV1<Ch32v00xTimer, n> {
    using Block = TimerV1<Ch32v00xTimer, n>;

public:
    using Block::channels;
    using Block::regs;

    static constexpr bool has_dead_time_pairs = tim_has_dead_time_pairs(n);
    static constexpr uint8_t complementary_channels = tim_complementary_channels(n);
    static constexpr Irq update_irq() { return Block::irq(); }

    // ---- WCH's three bits of CTLR1 (11.4.1, 12.4.1) --------------------------
    // Read-modify-writes of the register configure() and enable() write: one
    // context at a time per instance.

    /// CAPLVL and CAPOV: a capture's level in bit 16 of its register
    /// (captured_level()), and 0xFFFF captured after an overflow.
    static void capture_extras(bool level, bool overflow) {
        auto& t = regs();
        t.CR1 = (t.CR1 & ~uint32_t{tim_caplvl | tim_capov}) | (level ? tim_caplvl : 0u) | (overflow ? tim_capov : 0u);
    }
    /// OE_MODE (the CH32V006's; a Reserved bit on the CH32V003, its RM
    /// 10.4.1): what the output pads do while the counter is
    /// stopped - float, or hold the level they had, the reset state.
    static void outputs_float_when_stopped(bool on) {
        auto& t = regs();
        t.CR1 = on ? (t.CR1 | tim_oe_mode) : (t.CR1 & ~uint32_t{tim_oe_mode});
    }
    /// CHxCVR whole, bit 16 included; and that bit alone. Reading a capture's
    /// register clears its flag, as compare() does.
    static uint32_t capture_raw(uint8_t ch) { return ch < channels ? uint32_t{regs().CCR[ch]} : 0u; }
    static bool captured_level(uint8_t ch) { return (capture_raw(ch) & (1UL << 16)) != 0u; }

    // ---- the pads -------------------------------------------------------------

    /// The whole instance's pads moved to a column of afio.hpp's table
    /// 7-8 (TIM1, ten codes) or 7-9-1 (TIM2, eight): the pads
    /// afio_tim1_pads(code) / afio_tim2_pads(code) name are then the
    /// ones a TimPad claims. Refused for a code the table has not.
    static bool remap(uint8_t code) {
        if constexpr (n == 1) {
            if (code >= afio_tim1_codes) {
                return false;
            }
            Afio::remap_tim1(code);
        } else {
            if (code >= afio_tim2_codes) {
                return false;
            }
            Afio::remap_tim2(code);
        }
        return true;
    }
    static uint8_t remap() { return n == 1 ? Afio::tim1_remap() : Afio::tim2_remap(); }

    // ---- TIM2's pairs (12.3.9): DTCR sits where the version has BDTR ----------

    /// The driver's output_channel(); on the CH32V006's TIM2 the complementary
    /// output is DTCR's OCxN_EN, on channel ch + 2's pad.
    static bool output_channel(uint8_t ch, const TimChannelConfig& c) {
        if constexpr (!has_dead_time_pairs) {
            return Block::output_channel(ch, c);
        } else {
            if (c.complementary_enable && ch >= complementary_channels) {
                return false;
            }
            TimChannelConfig own = c;
            own.complementary_enable = false;
            own.complementary_active_low = false;
            if (!Block::output_channel(ch, own)) {
                return false;
            }
            if (ch < complementary_channels) {
                auto& t = regs();
                const uint32_t en = uint32_t{tim2_oc1n_en} << ch;
                const uint32_t np = uint32_t{tim2_dt1n_p} << (2u * ch);
                t.BDTR = (t.BDTR & ~(en | np)) | (c.complementary_enable ? en : 0u) |
                         (c.complementary_active_low ? np : 0u);
            }
            return true;
        }
    }
    static bool complementary_enable(uint8_t ch, bool on) {
        if constexpr (!has_dead_time_pairs) {
            return Block::complementary_enable(ch, on);
        } else {
            if (ch >= complementary_channels) {
                return false;
            }
            auto& t = regs();
            const uint32_t en = uint32_t{tim2_oc1n_en} << ch;
            t.BDTR = on ? (t.BDTR | en) : (t.BDTR & ~en);
            return true;
        }
    }
    /// TIM2's DTCR for one pair (pair 0 = channels 1 and 3, pair 1 =
    /// channels 2 and 4): the dead time in module clocks and the two
    /// polarities. Refused on TIM1, whose dead time is BDTR's.
    static bool pair_dead_time(uint8_t pair, const TimPairDeadTime& d) {
        if constexpr (!has_dead_time_pairs) {
            (void)pair; (void)d;
            return false;
        } else {
            if (pair >= complementary_channels || !tim_pair_dead_time_valid(d)) {
                return false;
            }
            auto& t = regs();
            const uint8_t dt_shift = pair == 0u ? 8u : 12u;
            const uint16_t p_bit = pair == 0u ? tim2_dt1_p : tim2_dt2_p;
            const uint16_t np_bit = pair == 0u ? tim2_dt1n_p : tim2_dt2n_p;
            uint16_t v = static_cast<uint16_t>(t.BDTR & ~((0xFu << dt_shift) | p_bit | np_bit));
            v |= static_cast<uint16_t>((d.ticks - 1u) << dt_shift);
            if (d.active_low) { v |= p_bit; }
            if (d.complementary_active_low) { v |= np_bit; }
            t.BDTR = v;
            return true;
        }
    }
    static uint8_t pair_dead_time_ticks(uint8_t pair) {
        if constexpr (!has_dead_time_pairs) {
            (void)pair;
            return 0;
        } else {
            return pair >= complementary_channels
                       ? uint8_t{0}
                       : static_cast<uint8_t>(((regs().BDTR >> (pair == 0u ? 8u : 12u)) & 0xFu) + 1u);
        }
    }
};

/**
 * TimPairPwm over the CH32V006's TIM2: channel `ch` (0 or 1) and its
 * complement on channel ch + 2's pad, `dead_time` in module clocks, 1..16
 * (0 is taken as 1: DTCR has no zero; past 16 is refused, nothing written).
 */
template <uint8_t ch, uint16_t top>
    requires(tim_has_dead_time_pairs(2))
struct TimPairPwm<Tim<2>, ch, top> {
    using T = Tim<2>;
    TimPairPwm() = delete;
    static_assert(ch < T::complementary_channels, "brio TimPairPwm: TIM2's channels 1 and 2 have a complement");
    static_assert(top > 0, "a PWM period of zero has no duty to set");
    static constexpr uint16_t max = top;
    static bool setup(uint16_t prescaler = 0, uint16_t dead_time = 0,
                      TimClockDivision division = TimClockDivision::div1) {
        if (dead_time > 16u) {
            return false;
        }
        if (!T::configure({.prescaler = prescaler, .period = top, .clock_division = division,
                           .auto_reload_preload = true}) ||
            !T::output_channel(ch, {.mode = TimOutputMode::pwm1, .compare = 0, .complementary_enable = true}) ||
            !T::pair_dead_time(ch, {.ticks = static_cast<uint8_t>(dead_time == 0u ? 1u : dead_time)})) {
            return false;
        }
        T::enable(true);
        return true;
    }
    static void duty(uint16_t v) { (void)T::set_compare(ch, v > max ? max : v); }
    static uint16_t duty() { return static_cast<uint16_t>(T::compare(ch)); }
    static uint16_t dead_time_ticks() { return T::pair_dead_time_ticks(ch); }
};

#if BRIO_CH32_HAS_TIM3
// =============================================================================
// Tim3: the streamlined timer (ch. 13), CH32V006/007
// =============================================================================

struct Tim3Regs {
    volatile uint16_t CTLR1;      ///< 0x00
    uint16_t RESERVED0;
    volatile uint16_t DMAINTENR;  ///< 0x04 OCxPE and CC3DE/CC4DE
    uint16_t RESERVED1;
    volatile uint16_t CNT;        ///< 0x08
    uint16_t RESERVED2;
    volatile uint16_t ATRLR;      ///< 0x0c
    uint16_t RESERVED3;
    volatile uint16_t CH1CVR;     ///< 0x10
    uint16_t RESERVED4;
    volatile uint16_t CH2CVR;     ///< 0x14
    uint16_t RESERVED5;
    volatile uint16_t CH3CVR;     ///< 0x18
    uint16_t RESERVED6;
    volatile uint16_t CH4CVR;     ///< 0x1c
    uint16_t RESERVED7;
};

/**
 * Tim3: a 16-bit counter with four compare registers and no pad, no
 * prescaler, no capture, no interrupt (13.1, 13.2.3): its matches are
 * internal pulses on channels 1 and 2 (the ADC's triggers) and DMA
 * requests on channels 3 and 4, and its clock is CK_INT or TIM1's
 * trigger (external clock mode 1, SMS = 111). The CTLR1 shape is
 * TIM2's but for the SMS field living in bits 10:8.
 */
struct Tim3 {
    Tim3() = delete;

    static constexpr uint8_t channels = 4;
    static constexpr uint16_t max_period = 0xFFFF;

    static Tim3Regs& regs() { return *reinterpret_cast<Tim3Regs*>(tim3_base); }

    static void bus_clock(bool on) {
        if (on) { rcc()->PB1PCENR |= rcc_pb1_tim3; } else { rcc()->PB1PCENR &= ~rcc_pb1_tim3; }
    }
    static void reset() {
        rcc()->PB1PRSTR |= rcc_pb1_tim3;
        rcc()->PB1PRSTR &= ~rcc_pb1_tim3;
    }
    static void init() {
        bus_clock(true);
        reset();
    }

    struct Config {
        uint16_t period = 0xFFFF;
        TimDirection direction = TimDirection::up;
        TimAlignment alignment = TimAlignment::edge;
        bool auto_reload_preload = false;
        bool update_disable = false;
        /// External clock mode 1: TIM1's trigger is the count clock
        /// (13.2.2.2, table 13-1).
        bool clocked_by_tim1 = false;
    };

    static bool configure(const Config& c) {
        if (c.period == 0u) {
            return false;
        }
        Tim3Regs& t = regs();
        t.CTLR1 = static_cast<uint16_t>(t.CTLR1 & ~tim_cen);
        t.ATRLR = c.period;
        uint16_t v = 0;
        if (c.direction == TimDirection::down) { v |= tim_dir; }
        v |= static_cast<uint16_t>(static_cast<uint16_t>(c.alignment) << 5);
        if (c.auto_reload_preload) { v |= tim_arpe; }
        if (c.update_disable) { v |= tim_udis; }
        if (c.clocked_by_tim1) { v |= static_cast<uint16_t>(7u << 8); }
        t.CTLR1 = v;
        t.CNT = 0;
        return true;
    }

    static void enable(bool on) {
        Tim3Regs& t = regs();
        t.CTLR1 = static_cast<uint16_t>(on ? (t.CTLR1 | tim_cen) : (t.CTLR1 & ~tim_cen));
    }
    static bool enabled() { return (regs().CTLR1 & tim_cen) != 0u; }
    static uint16_t count() { return regs().CNT; }
    static void set_count(uint16_t v) { regs().CNT = v; }
    static uint16_t period() { return regs().ATRLR; }

    static uint16_t compare(uint8_t ch) { return ch < channels ? chcvr(ch) : uint16_t{0}; }
    static bool set_compare(uint8_t ch, uint16_t v) {
        if (ch >= channels) {
            return false;
        }
        chcvr(ch) = v;
        return true;
    }
    /// OCxPE: the compare register's preload (13.4.2).
    static bool compare_preload(uint8_t ch, bool on) {
        if (ch >= channels) {
            return false;
        }
        Tim3Regs& t = regs();
        const uint16_t bit = static_cast<uint16_t>(1u << ch);
        t.DMAINTENR = static_cast<uint16_t>(on ? (t.DMAINTENR | bit) : (t.DMAINTENR & ~bit));
        return true;
    }
    /// CC3DE / CC4DE: a DMA request at the match of channel 3 or 4 -
    /// the two channels that reach the DMA (table 8-2: channels 1 and
    /// 4 of the controller on the CH32V006/007).
    static bool dma_request(uint8_t ch, bool on) {
        if (ch != 2u && ch != 3u) {
            return false;
        }
        Tim3Regs& t = regs();
        const uint16_t bit = static_cast<uint16_t>(1u << (9u + ch));
        t.DMAINTENR = static_cast<uint16_t>(on ? (t.DMAINTENR | bit) : (t.DMAINTENR & ~bit));
        return true;
    }

private:
    static volatile uint16_t& chcvr(uint8_t ch) {
        Tim3Regs& t = regs();
        switch (ch) {
            case 0: return t.CH1CVR;
            case 1: return t.CH2CVR;
            case 2: return t.CH3CVR;
            default: return t.CH4CVR;
        }
    }
};
#endif   // BRIO_CH32_HAS_TIM3

static_assert(tim_internal_trigger(2, 0) == 1u && tim_internal_trigger(1, 1) == 2u &&
              tim_internal_trigger(1, 0) == 0u);
static_assert(tim_trigger_index_for(2, 1) == 0u && tim_trigger_index_for(1, 2) == 1u &&
              tim_trigger_index_for(1, 1) == 0xFFu);
static_assert(tim_complementary_channels(1) == 3u && tim_complementary_channels(2) == (device::tim2_has_dead_time ? 2u : 0u));
static_assert(!tim_pair_dead_time_valid({.ticks = 0}) && tim_pair_dead_time_valid({.ticks = 16}) &&
              !tim_pair_dead_time_valid({.ticks = 17}));

} // namespace brio

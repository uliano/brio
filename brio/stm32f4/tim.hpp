/*
 * tim.hpp
 *
 * The STM32F4's timers (RM0090 ch. 17 to 20, RM0390 ch. 15 to 18, RM0383
 * ch. 12 to 14): the chip's table under the driver of the block,
 * brio/st/timer_v1.hpp, whose opening comment says what a program does with
 * them; its page is docs/st/timer_v1.md. The STM32F4 carries version 1 of
 * the timer (brio/st/regs/timer_v1.hpp).
 *
 * What is the chip's own is here: where the timers sit, their clocks,
 * resets and vectors, what each instance has, which timer is behind an
 * internal trigger, the option registers, and the clock they count.
 *
 *  - WHAT EACH INSTANCE HAS is Stm32f4Timer::features(), a row composed of
 *    the facts of stm32f4/device_tables.hpp, which are the manuals', keyed
 *    by instance and reached only for an instance the device header
 *    declares: TIM10, 11, 13 and 14 have no slave controller and no CR2
 *    (RM0383 14.5), TIM9 and TIM12 a slave controller but no encoder and no
 *    ETR (14.4.2), TIM6 and TIM7 no channel (RM0090 20.4).
 *
 *  - THE COUNTER'S CLOCK is not the bus's. With the APB prescaler at 1 a
 *    timer counts HCLK, with it divided twice its APB clock (RM0383 6.2,
 *    RM0090 7.2), and on every part but the F405 class a bit of
 *    RCC_DCKCFGR, TIMPRE, moves that to HCLK at a prescaler of 1 or 2 and
 *    four times the APB clock otherwise. clock_hz(clock) derives the rate
 *    from the clock task's own dividers; clock_hz_now(hclk) reads it back
 *    out of the silicon. TIMPRE itself is Rcc::timpre()'s.
 *
 *  - THE PADS' ALTERNATE FUNCTIONS are the data sheet's and nothing checks
 *    them: which AF carries TIM3_CH1 on PA6 is DS10314 table 9 (AF2). A
 *    timer pad is a PinSel the caller writes, TimPad<sel> the claim.
 *
 *  - THE OPTION REGISTERS put an oscillator on a capture channel with no
 *    pad: TIM5_OR the LSI, the LSE or the RTC wake-up on TIM5's channel 4,
 *    TIM11_OR the HSE's RTC division on TIM11's channel 1 (RM0383 6.2.11).
 *
 * A GPIO in output mode does not reach a timer's input: the alternate
 * function's input path is opened by MODER and not by the AF code alone. A
 * timer's own forced output does (TimPad::drive()'s comment).
 *
 * Errata - ES0287 2.6, ES0206 2.7 and ES0298 2.6 carry the same four items,
 * ES0321 2.9.1 to 2.9.4 for the F469/F479:
 *  - the PWM re-enabled in automatic output enable mode despite a system
 *    break: with BDTR.AOE set a system break does not latch. The sheets'
 *    workaround is to leave AOE clear, so
 *    TimBreakDeadTime::automatic_output_enable defaults to false.
 *  - TRGO trigger output failure: the slave's clock must run before the
 *    master sends, and not change while it does. The tasks that cascade
 *    configure and enable the slave first.
 *  - a consecutive compare event missed: two matches in adjacent counter
 *    cycles lose the second. No workaround.
 *  - the output-compare clear with an external counter reset: OCxCE
 *    together with a slave reset. The driver offers both, so the
 *    combination is the program's to avoid.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/timer_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "util/clock.hpp"

namespace brio {

// ---- the option registers' words -----------------------------------------------------

/// TIM2_OR.ITR1_RMP (18.4.19) - what TIM2's ITR1 listens to instead of
/// TIM8's TRGO. The Ethernet and USB entries exist where those
/// controllers do; the driver stores the code and does not judge that,
/// the peripherals being other chapters' business.
enum class Tim2Trigger1 : uint8_t {
    tim8_trgo = 0,      ///< the reset value, and Reserved on a part with no TIM8
    eth_ptp = 1,        ///< the Ethernet precision-time-protocol trigger output
    otg_fs_sof = 2,     ///< the USB OTG FS start-of-frame
    otg_hs_sof = 3,     ///< the USB OTG HS start-of-frame
};

/// TIM5_OR.TI4_RMP (18.4.20) - what TIM5's channel 4 captures. Three of
/// the four are INTERNAL, which is what makes an oscillator weighable
/// with no pad (RM0383 6.2.11).
enum class Tim5Input4 : uint8_t {
    pad = 0,            ///< the datasheet's TIM5_CH4 pin
    lsi = 1,            ///< the low-speed internal oscillator
    lse = 2,            ///< the 32768 Hz crystal of the backup domain
    rtc_wakeup = 3,     ///< the RTC wake-up interrupt (which must be enabled)
};

/// TIM11_OR.TI1_RMP (19.5.11) - what TIM11's channel 1 captures. Only
/// code 2 is a source of its own; 0, 1 and 3 all mean the pad.
enum class Tim11Input1 : uint8_t {
    pad = 0,
    hse_rtc = 2,        ///< the HSE divided by RCC_CFGR's RTCPRE
};

// ---- what is behind the internal inputs, and the clock ------------------------------

/**
 * Which timer feeds ITR0..ITR3 of instance `n`, as an instance NUMBER; 0
 * where there is no such link or where the master is a timer this device
 * has not got.
 *
 * RM0090 tables 94, 98 and 101, RM0390 tables 108, 112 and 115, RM0383
 * tables 49, 53 and 56 - the SAME table, and the only entries the three
 * disagree on are the three that name TIM8, which the F401/F410/F411
 * manuals print as Reserved because those parts have no TIM8. So the
 * table is one table and the presence probe is what removes the TIM8
 * rows: no device name is spelled here.
 *
 * TIM2's ITR1 is the one entry an OPTION REGISTER can move: TIM2_OR's
 * ITR1_RMP points it at the Ethernet or a USB start-of-frame instead
 * (`Tim2Trigger1`), and this table describes its reset value.
 */
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    if (itr > 3u) {
        return 0u;
    }
    uint8_t src = 0;
    switch (n) {
        case 1:  src = itr == 0u ? 5u : itr == 1u ? 2u : itr == 2u ? 3u : 4u; break;
        case 2:  src = itr == 0u ? 1u : itr == 1u ? 8u : itr == 2u ? 3u : 4u; break;
        case 3:  src = itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 5u : 4u; break;
        case 4:  src = itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 3u : 8u; break;
        case 5:  src = itr == 0u ? 2u : itr == 1u ? 3u : itr == 2u ? 4u : 8u; break;
        case 8:  src = itr == 0u ? 1u : itr == 1u ? 2u : itr == 2u ? 4u : 5u; break;
        case 9:  src = itr == 0u ? 2u : itr == 1u ? 3u : itr == 2u ? 10u : 11u; break;
        case 12: src = itr == 0u ? 4u : itr == 1u ? 5u : itr == 2u ? 13u : 14u; break;
        default: return 0u;
    }
    return tim_present(src) ? src : 0u;
}

/// Whether that link is the master's OC1 OUTPUT rather than its TRGO -
/// the one-channel timers have no CR2 and so no master mode at all, so
/// what reaches TIM9 and TIM12 is their WAVEFORM, and its pulse must be
/// at least two of the slave's clock cycles wide to be seen.
constexpr bool tim_internal_trigger_is_oc(uint8_t n, uint8_t itr) {
    const uint8_t src = tim_internal_trigger(n, itr);
    return src != 0u && !tim_has_master_mode(src);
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
 * constexpr dividers:
 *  - TIMPRE clear (the reset state): HCLK when the timer's APB prescaler
 *    is 1, twice PCLK otherwise;
 *  - TIMPRE set: HCLK when that prescaler is 1 or 2, four times PCLK
 *    otherwise.
 * `on_apb2` picks the bus - `Tim<n>::clock_hz(clock)` knows which its
 * instance is on and asks for it.
 */
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock, bool on_apb2, bool timpre = false) {
    static_assert(Clock::is_static,
                  "brio Tim: a timer counts TIMxCLK and every period, prescaler and "
                  "capture it holds is in those cycles - a DynamicClock would move all "
                  "of them at once and no commit() can promise the same periods (the "
                  "prescaler's granularity), so the timers take a static clock only. "
                  "A rescaling program keeps its timers on what does not move: the RTC, "
                  "an LPTIM on LSE - docs/design/clock.md");
    const uint8_t div = on_apb2 ? Clock::apb2_div : Clock::apb1_div;
    if (timpre) {
        return div <= 2u ? Clock::hz : (Clock::hz / div) * 4u;
    }
    return div == 1u ? Clock::hz : (Clock::hz / div) * 2u;
}


/// The STM32F4's timers (TimerV1Chip).
struct Stm32f4Timer : Stm32f4Chip {
    using Regs = TimerV1Regs;
    using PinPull = brio::PinPull;

    static constexpr TimerV1Features features(uint8_t n) {
        if (!tim_present(n)) {
            return timer_v1_absent;
        }
        return {
            .counter_bits = tim_counter_bits(n),
            .channels = tim_channels(n),
            .capture_channels = tim_channels(n),
            .complementary_channels = tim_complementary_channels(n),
            .repetition_bits = tim_has_repetition(n) ? uint8_t{8} : uint8_t{0},
            .dma_channels = tim_has_dma_burst(n) ? tim_channels(n) : uint8_t{0},
            .break_comparators = 0,
            .slave = tim_has_slave_mode(n),
            .master = tim_has_master_mode(n),
            .break_unit = tim_has_break(n),
            .direction = tim_has_direction(n),
            .encoder = tim_has_encoder(n),
            .external_trigger = tim_has_external_trigger(n),
            .input_xor = tim_has_ti1_xor(n),
            .clock_division = tim_has_clock_division(n),
            .dma = tim_has_dma_request(n),
            .dma_burst = tim_has_dma_burst(n),
            .ocref_clear = tim_has_external_trigger(n),
        };
    }

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(tim_base(n));
    }
    /// The advanced timers have four vectors (RM0090 table 62).
    template <uint8_t n>
    static constexpr IRQn_Type irq(TimerV1Line line) {
        switch (line) {
            case TimerV1Line::compare: return tim_cc_irq(n);
            case TimerV1Line::trigger: return tim_trigger_irq(n);
            case TimerV1Line::break_: return tim_break_irq(n);
            default: return tim_irq(n);
        }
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

    /// An ITR with a timer behind it on this part, or one an option register
    /// points elsewhere: TIM2's ITR1 (Tim2Trigger1).
    static constexpr bool internal_trigger(uint8_t n, uint8_t itr) {
        return tim_internal_trigger(n, itr) != 0u || (n == 2u && itr == 1u && tim_has_option_register(2));
    }
    static constexpr bool ocref_clear_in_combined_modes = true;
};

static_assert(TimerV1Chip<Stm32f4Timer>);

// ---- the names a program uses ------------------------------------------------------

/// A pad handed to a timer channel, and the pad driven by the program.
template <PinSel sel>
struct TimPad : TimerV1Pad<Stm32f4Timer, sel> {
    using pin = Pin<sel.port, sel.pin>;

    /**
     * The pad as a GPIO OUTPUT with the timer's AF nibble already
     * selected: the program drives the level, and MODER decides who else
     * sees it. The EXTI does (it taps the input data path, which is live
     * in every mode but analog) - THE TIMER DOES NOT: the
     * alternate-function input multiplexer is opened by MODER, and a
     * capture channel behind a pad in output mode sees nothing at all
     * (measured). A capture's stimulus on a board with no wire is the
     * timer's OWN output stage instead: `Tim<n>::output_mode()`'s forced
     * modes.
     *
     * The order matters: pin::function() writes AFRL/AFRH, and
     * pin::output() writes MODER without touching the nibble.
     */
    static void drive(bool level = false) {
        pin::function(sel.function);
        pin::output(level);
    }
    static void set() { pin::set(); }
    static void clear() { pin::clear(); }
    static bool read() { return pin::read(); }
};

/// Tim<n>: one TIMx of the STM32F4, TimerV1 with what is this family's.
template <uint8_t n>
class Tim : public TimerV1<Stm32f4Timer, n> {
    using Block = TimerV1<Stm32f4Timer, n>;

public:
    using Block::regs;

    static constexpr bool has_option_register = tim_has_option_register(n);
    static constexpr bool on_apb2 = tim_bus_clock(n).apb2;
    static constexpr uint8_t option_pos = tim_option_pos(n);

    /// TIMxCLK for this instance, from the clock task's own dividers.
    /// `timpre` is RCC_DCKCFGR's bit, which is clear out of reset.
    template <typename Clock>
    static constexpr uint32_t clock_hz(Clock c, bool timpre = false) {
        return tim_clock_hz(c, on_apb2, timpre);
    }

    /// The same number read back out of the SILICON - RCC_CFGR's own
    /// prescaler field and RCC_DCKCFGR's TIMPRE - given the HCLK the
    /// program believes it runs at. The witness clock_hz() has not got.
    static uint32_t clock_hz_now(uint32_t hclk) {
        const uint8_t div = on_apb2 ? Rcc::apb2_divider() : Rcc::apb1_divider();
        if (rcc_has_timpre() && Rcc::timpre()) {
            return div <= 2u ? hclk : (hclk / div) * 4u;
        }
        return div == 1u ? hclk : (hclk / div) * 2u;
    }

    // ---- the option register (18.4.19, 18.4.20, 19.5.11) --------------------
    //
    // Only three instances have one, and each has ONE field in a
    // different place - so the raw verbs below take the field's value and
    // the three typed ones name the sources. This is where a capture
    // channel is pointed at something that is not a pad at all, which is
    // what makes an oscillator weighable with nothing attached.

    /// TIMx_OR's field, raw. Refused on an instance with no option
    /// register, and for a code past the two bits every one of them has.
    static bool option(uint8_t code) {
        if constexpr (!has_option_register) {
            (void)code;
            return false;
        } else {
            if (code > 3u) {
                return false;
            }
            auto& t = regs();
            t.OR = (t.OR & ~(0x3UL << option_pos)) |
                   (static_cast<uint32_t>(code) << option_pos);
            return true;
        }
    }
    static uint8_t option() {
        if constexpr (!has_option_register) {
            return 0;
        } else {
            return static_cast<uint8_t>((regs().OR >> option_pos) & 0x3u);
        }
    }

    /// TIM2_OR.ITR1_RMP - what this timer's ITR1 listens to.
    static bool trigger1_source(Tim2Trigger1 s) {
        static_assert(n == 2, "brio Tim: ITR1_RMP is TIM2's option register alone");
        return option(static_cast<uint8_t>(s));
    }
    static Tim2Trigger1 trigger1_source() {
        static_assert(n == 2, "brio Tim: ITR1_RMP is TIM2's option register alone");
        return static_cast<Tim2Trigger1>(option());
    }

    /// TIM5_OR.TI4_RMP - what this timer's channel 4 captures.
    static bool input4_source(Tim5Input4 s) {
        static_assert(n == 5, "brio Tim: TI4_RMP is TIM5's option register alone");
        return option(static_cast<uint8_t>(s));
    }
    static Tim5Input4 input4_source() {
        static_assert(n == 5, "brio Tim: TI4_RMP is TIM5's option register alone");
        return static_cast<Tim5Input4>(option());
    }

    /// TIM11_OR.TI1_RMP - what this timer's channel 1 captures. Codes 0,
    /// 1 and 3 all mean the pad, so the reader answers `pad` for each.
    static bool input1_source(Tim11Input1 s) {
        static_assert(n == 11, "brio Tim: TI1_RMP is TIM11's option register alone");
        return option(static_cast<uint8_t>(s));
    }
    static Tim11Input1 input1_source() {
        static_assert(n == 11, "brio Tim: TI1_RMP is TIM11's option register alone");
        const uint8_t code = option();
        return code == 2u ? Tim11Input1::hse_rtc : Tim11Input1::pad;
    }
};

} // namespace brio

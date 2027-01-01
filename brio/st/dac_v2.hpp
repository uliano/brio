/*
 * dac_v2.hpp
 *
 * ST's digital-to-analog converter, versions 2, 4, 6 and 7, written once
 * for every family that carries one. A program uses it for an analog
 * output: a voltage, a waveform played from a table by the DMA, a triangle
 * or a noise the block makes itself, a threshold for a comparator.
 *
 *  DacV2<Chip>   one converter, up to two channels. A class with static
 *                members and no instances.
 *
 * The versions differ by what was added, and the driver reads each addition
 * off the version's register description (Chip::Regs):
 *
 *   version 2 (regs/dac_v2.hpp)   two channels of twelve bits, a trigger, a
 *                                 DMA request, noise and triangle, an output
 *                                 buffer that can be switched off
 *   version 4 (regs/dac_v4.hpp)   and modes: the output kept off the pad and
 *                                 led to the blocks inside, sample-and-hold;
 *                                 a trimming of the buffer's offset
 *   version 6 (regs/dac_v6.hpp)   and a ready flag, an interface set for the
 *                                 bus's rate, signed samples, two samples in
 *                                 one DMA request
 *   version 7 (regs/dac_v7.hpp)   and a sawtooth with a trigger of its own
 *
 * A program never writes this name. It includes its family's dac.hpp, which
 * binds the driver to the chip's table as `Dac` (`Dac<n>` where a part has
 * several); what a version lacks is not there, so asking for it does not
 * compile. The smallest use, a voltage on PA4:
 *
 *     if (!brio::Dac::init(clock)) { ... }          // the clock gate, a reset
 *     brio::Dac::claim_pad(0);                      // the pad to analog
 *     (void)brio::Dac::write(0, 0);                 // a code before the mode
 *     if (!brio::Dac::configure(0, {})) { ... }     // left disabled
 *     if (!brio::Dac::enable(0, true)) { ... }
 *     (void)brio::Dac::write(0, 2048);              // half of VREF+
 *
 * CHANNELS COUNT FROM 0 here and from 1 in the manuals: `ch = 0` is channel
 * 1 and DAC1_OUT1.
 *
 * FROM WRITE TO OUTPUT. A write lands in a HOLDING register (DHR); what is
 * converted is the OUTPUT register (DOR). Without a trigger the first
 * reaches the second one bus cycle later. With one it waits for the
 * trigger, and lands three cycles after a hardware trigger, one after the
 * software's. code() reads the first and output() the second. The digital
 * half works with the channel disabled, so a value may be in place before
 * the output is on. On the STM32G071 and STM32G081 a value MUST be: a mode
 * other than 0 written before the first data write leaves the output invalid
 * (ES0418 2.7.1), so a program writes a code, then calls configure(). The
 * order is right on every version. The voltage is VREF+ x DOR / 4096.
 *
 * WHICH CONTEXT CALLS WHAT. init(), release(), configure(), enable(),
 * wave(), interrupts(), stop_dma(), sample_hold(), the trimming's verbs, the
 * pads' and claim_stream() are setup's: main(), or one active object's
 * handler. They read and write back registers the two channels share, and
 * nothing here guards that, so two contexts must not call them at once. Two
 * of them wait, bounded: enable() for the ready flag of the versions that
 * have one, calibrate() for the time each trimming code needs. The data
 * verbs (write() and its siblings, trigger()) are one store each, the
 * readbacks one load: any context. isr() is the body of the converter's
 * interrupt.
 *
 * A TRIGGER THE DMA FEEDS. Each hardware trigger moves the holding register
 * to the output and THEN asks the DMA for the next sample, so the first
 * sample must be written before the first trigger (claim_stream() does it).
 * The request is not queued: a trigger that finds the last one unanswered
 * raises the UNDERRUN flag, no further request is made, and the channel
 * goes on converting the old sample.
 *
 * THE WAY BACK FROM AN UNDERRUN. The last request may be standing still, and
 * an engine armed anew would answer it before the first trigger.
 *  - Version 2, the errata's sequence (ES0206 2.6.1, ES0298 2.7.1, ES0321
 *    2.7.1), for clearing DMAEN does not take the request back: stop_dma(ch),
 *    the engine stopped, release(), which closes the clock gate, init(), then
 *    the converter, the DMA and the trigger set up as the first time. The
 *    other channel stops with it.
 *  - Versions 4, 6 and 7: stop_dma(ch), the engine stopped, then the channel
 *    and the stream set up as the first time. Their manuals do not say
 *    whether clearing DMAEN withdraws the request. If it does not, the stream
 *    is ONE SAMPLE EARLY: the first sample takes the place of the last one
 *    that claim_stream() wrote, and all follow in order. A program that
 *    cannot have that goes through release() and init() here too.
 *
 * FASTER THAN THE BLOCK. Versions 6 and 7 bound how often the output
 * register may change: every 3 bus cycles, 5 from 80 MHz, 7 from 160 MHz
 * (update_cycles()). init() tells the block the bus's rate; a trigger or a
 * write inside that time has a result the manuals call unpredictable, and
 * nothing here can see it.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/chip.hpp"
#include "st/regs/dac_v2.hpp"
#include "st/regs/dac_v4.hpp"
#include "st/regs/dac_v6.hpp"
#include "st/regs/dac_v7.hpp"
#include "util/analog.hpp"
#include "util/dma_owner.hpp"

namespace brio {

// ---- the words of a setting ---------------------------------------------------------

/// What the block adds to the holding register at every trigger: nothing,
/// the bits of a shift register (a noise), a counter that goes up and down
/// (a triangle).
enum class DacV2Wave : uint8_t { none = 0, noise = 1, triangle = 2 };

/// Version 7: or, in place of the holding register, a ramp (DacV7Sawtooth).
enum class DacV7Wave : uint8_t { none = 0, noise = 1, triangle = 2, sawtooth = 3 };

/// The largest value of a wave: 2^(code + 1) - 1. For the noise it is the
/// mask of the shift register, for the triangle its peak. Codes 11 to 15
/// all mean 4095.
/// Keep the level plus this at or under 4095: past it the sum was measured
/// to wrap, though the manuals say that it is made "without overflow"
/// (docs/st/dac_v2.md).
constexpr uint16_t dac_wave_amplitude(uint8_t code) {
    return static_cast<uint16_t>((1u << ((code > 11u ? 11u : code) + 1u)) - 1u);
}

/// What the noise's shift register holds before the first trigger, and so
/// what that trigger adds.
inline constexpr uint16_t dac_lfsr_preload = 0x0AAAu;

/// Versions 4 and 7: where the output goes (the pad, the blocks inside the
/// chip, both), whether the buffer drives it, and sample-and-hold. A
/// buffered output drives a load and reaches neither rail; an unbuffered
/// one reaches both and drives next to nothing.
enum class DacV4Mode : uint8_t {
    pin_buffered = 0,
    pin_and_internal_buffered = 1,
    pin_unbuffered = 2,
    internal_unbuffered = 3,
    sample_hold_pin_buffered = 4,
    sample_hold_pin_and_internal_buffered = 5,
    sample_hold_pin_and_internal_unbuffered = 6,
    sample_hold_internal_unbuffered = 7,
};

/// Version 6: the four codes it has. The others are reserved: the pad is
/// the one way out.
enum class DacV6Mode : uint8_t {
    pad_buffered = 0,
    pad_unbuffered = 2,
    sample_hold_buffered = 4,
    sample_hold_unbuffered = 6,
};

constexpr bool dac_mode_buffered(DacV4Mode m) { return (static_cast<uint8_t>(m) & 2u) == 0u; }
constexpr bool dac_mode_buffered(DacV6Mode m) { return (static_cast<uint8_t>(m) & 2u) == 0u; }
constexpr bool dac_mode_sample_hold(DacV4Mode m) { return (static_cast<uint8_t>(m) & 4u) != 0u; }
constexpr bool dac_mode_sample_hold(DacV6Mode m) { return (static_cast<uint8_t>(m) & 4u) != 0u; }
/// Whether the output reaches the pad: every mode but the two that lead it
/// inside alone.
constexpr bool dac_mode_drives_pin(DacV4Mode m) { return (static_cast<uint8_t>(m) & 3u) != 3u; }
constexpr bool dac_mode_drives_pin(DacV6Mode) { return true; }
constexpr bool dac_mode_valid(DacV4Mode m) { return static_cast<uint8_t>(m) <= 7u; }
constexpr bool dac_mode_valid(DacV6Mode m) {
    return static_cast<uint8_t>(m) <= 6u && (static_cast<uint8_t>(m) & 1u) == 0u;
}

/// One channel of version 2. The default is a buffered level that follows
/// write().
template <typename Trigger>
struct DacV2Config {
    bool buffered = true;
    bool triggered = false;                ///< a write waits for `trigger`; false ignores it
    Trigger trigger = Trigger::software;
    DacV2Wave wave = DacV2Wave::none;      ///< a wave needs `triggered`
    uint8_t amplitude = 0;                 ///< 0..15, dac_wave_amplitude() says how much
    bool dma = false;                      ///< a request at every hardware trigger
    bool underrun_interrupt = false;
};

/// One channel of version 4.
template <typename Trigger>
struct DacV4Config {
    DacV4Mode mode = DacV4Mode::pin_and_internal_buffered;
    bool triggered = false;                ///< a write waits for `trigger`; false ignores it
    Trigger trigger = Trigger::software;
    DacV2Wave wave = DacV2Wave::none;      ///< a wave needs `triggered`
    uint8_t amplitude = 0;                 ///< 0..15, dac_wave_amplitude() says how much
    bool dma = false;                      ///< a request at every hardware trigger
    bool underrun_interrupt = false;
};

/// One channel of version 6.
template <typename Trigger>
struct DacV6Config {
    DacV6Mode mode = DacV6Mode::pad_buffered;
    bool trigger_enable = false;           ///< a write waits for `trigger`; false ignores it
    Trigger trigger = Trigger::software;
    DacV2Wave wave = DacV2Wave::none;      ///< a wave needs `trigger_enable`
    uint8_t amplitude = 0;                 ///< 0..15, dac_wave_amplitude() says how much
    bool dma = false;                      ///< a request at every hardware trigger
    bool dma_double = false;               ///< two samples a request, so one every second trigger
    bool signed_format = false;            ///< samples in two's complement: 0 is mid scale
    bool underrun_interrupt = false;
};

/// One channel of version 7. `first_mode` is the instance's default: an
/// instance with no pad has the inside alone.
template <typename Trigger, DacV4Mode first_mode = DacV4Mode::pin_and_internal_buffered>
struct DacV7Config {
    DacV4Mode mode = first_mode;
    bool triggered = false;                ///< a write waits for `trigger`; false ignores it
    Trigger trigger = Trigger::software;
    DacV7Wave wave = DacV7Wave::none;      ///< a wave needs `triggered`
    uint8_t amplitude = 0;                 ///< 0..15, dac_wave_amplitude() says how much
    bool dma = false;                      ///< a request at every hardware trigger
    bool dma_double = false;               ///< two samples a request, so one every second trigger
    bool signed_format = false;            ///< samples in two's complement: 0 is mid scale
    bool underrun_interrupt = false;
};

/// Version 7's ramp. `restart` puts the output at `start`; every `step`
/// trigger then moves it by `slope` sixteenths of a code, up or down, until
/// it stops at an end of the scale. A trigger that is both restarts.
template <typename Trigger, typename StepTrigger>
struct DacV7Sawtooth {
    uint16_t start = 0;                    ///< 0..4095
    uint16_t slope = 16;                   ///< in 1/16 of a code: 16 is one code a step
    bool rising = true;
    Trigger restart = Trigger::software;
    StepTrigger step = StepTrigger::software;
};

// ---- what a version has ----------------------------------------------------------------

namespace detail {

/// Modes, trimming, sample-and-hold: version 4 on.
template <typename Regs>
concept DacHasModes = requires { typename Regs::Mcr; };
/// The ready flag, the interface's rate, signed and paired samples: version
/// 6 on.
template <typename Regs>
concept DacHasRate = DacHasModes<Regs> && requires { Regs::Mcr::hfsel; };
template <typename Regs>
concept DacHasSawtooth = requires { typename Regs::Stmodr; };

/// Stands for a type the version has not, in the signature of a verb it has
/// not. Never defined.
struct DacNotInThisVersion;

/// The setting and the mode of the table's version.
template <typename C>
struct DacWords;
template <typename C>
    requires(!DacHasModes<typename C::Regs>)
struct DacWords<C> {
    using Config = DacV2Config<typename C::Trigger>;
    using Wave = DacV2Wave;
    using Sawtooth = DacNotInThisVersion;
};
template <typename C>
    requires(DacHasModes<typename C::Regs> && !DacHasRate<typename C::Regs>)
struct DacWords<C> {
    using Config = DacV4Config<typename C::Trigger>;
    using Wave = DacV2Wave;
    using Mode = DacV4Mode;
    using Sawtooth = DacNotInThisVersion;
};
template <typename C>
    requires(DacHasRate<typename C::Regs> && !DacHasSawtooth<typename C::Regs>)
struct DacWords<C> {
    using Config = DacV6Config<typename C::Trigger>;
    using Wave = DacV2Wave;
    using Mode = DacV6Mode;
    using Sawtooth = DacNotInThisVersion;
};
template <typename C>
    requires(DacHasSawtooth<typename C::Regs>)
struct DacWords<C> {
    using Config = DacV7Config<typename C::Trigger, C::pads == 0u ? DacV4Mode::internal_unbuffered
                                                                  : DacV4Mode::pin_and_internal_buffered>;
    using Wave = DacV7Wave;
    using Mode = DacV4Mode;
    using Sawtooth = DacV7Sawtooth<typename C::Trigger, typename C::StepTrigger>;
};

/// The table's selector of the slow clock, where the family has one.
template <typename C>
struct DacHoldClockOf {
    using type = DacNotInThisVersion;
};
template <typename C>
    requires requires { typename C::HoldClock; }
struct DacHoldClockOf<C> {
    using type = typename C::HoldClock;
};

/// The one member the versions' settings spell two ways.
template <typename Config>
constexpr bool dac_triggered(const Config& c) {
    if constexpr (requires { c.trigger_enable; }) {
        return c.trigger_enable;
    } else {
        return c.triggered;
    }
}

} // namespace detail

/// What a table names for a channel that reaches no pad. It is never
/// defined, so a program that uses such a channel's Out1 or Out2 is refused
/// with this name in the message.
struct DacChannelHasNoPad;

/**
 * What the driver asks of a chip's table, beside StChip: one instance's
 * facts.
 */
template <typename C>
concept DacV2Chip =
    StChip<C> &&
    requires(uint8_t ch, typename C::Trigger t, uint32_t code) {
        /// The version's register description.
        typename C::Regs;
        /// The pads of the two channels as the family's Pin types, or
        /// DacChannelHasNoPad; `pads` counts them.
        typename C::Out1;
        typename C::Out2;
        { C::pads } -> std::convertible_to<uint8_t>;
        /// Whether the part has this instance, and whether its manual was
        /// read. Each is asked only where a program uses the converter.
        { C::present() } -> std::same_as<bool>;
        { C::known() } -> std::same_as<bool>;
        /// The instance's number, from 1, and its channels, 1 or 2.
        { C::instance } -> std::convertible_to<uint8_t>;
        { C::channels } -> std::convertible_to<uint8_t>;
        { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
        { C::irq() } -> std::same_as<typename C::Irq>;
        /// The clock gate and the block's reset.
        C::bus_clock(true);
        { C::bus_clock() } -> std::same_as<bool>;
        C::reset();
        /// The family's trigger names, and the code each is in CR.
        { C::Trigger::software } -> std::convertible_to<typename C::Trigger>;
        { C::trigger_valid(t) } -> std::same_as<bool>;
        { C::trigger_code(t) } -> std::same_as<uint32_t>;
        { C::trigger_from(code) } -> std::same_as<typename C::Trigger>;
    } &&
    // The time a trimming code needs before the comparison is read, in
    // microseconds, and whether the instance has the buffer it trims.
    (!detail::DacHasModes<typename C::Regs> || requires {
        { C::trim_settle_us } -> std::convertible_to<uint32_t>;
        { C::buffer } -> std::convertible_to<bool>;
    }) &&
    // Whether the converter's kernel clock is one the interface can follow:
    // what the RCC selects, read when init() is called.
    (!detail::DacHasRate<typename C::Regs> || requires {
        { C::kernel_clock_ok() } -> std::same_as<bool>;
    }) &&
    // The ramp's second trigger, from a list of its own.
    (!detail::DacHasSawtooth<typename C::Regs> || requires(typename C::StepTrigger s, uint32_t code) {
        { C::step_trigger_valid(s) } -> std::same_as<bool>;
        { C::step_trigger_code(s) } -> std::same_as<uint32_t>;
        { C::step_trigger_from(code) } -> std::same_as<typename C::StepTrigger>;
    });

/// The status register's flags by channel (0 or 1), for flags(),
/// clear_flags() and what isr() returns.
template <typename R>
struct DacV2Flag {
    static constexpr uint32_t underrun(uint8_t ch) { return R::Sr::dmaudr1 << at(ch); }
    /// The comparison of a trimming: the buffer has crossed mid scale.
    static constexpr uint32_t calibration(uint8_t ch)
        requires detail::DacHasModes<R>
    {
        return R::Sr::cal_flag1 << at(ch);
    }
    /// A sample time is still crossing to the slow clock.
    static constexpr uint32_t busy(uint8_t ch)
        requires detail::DacHasModes<R>
    {
        return R::Sr::bwst1 << at(ch);
    }
    static constexpr uint32_t ready(uint8_t ch)
        requires detail::DacHasRate<R>
    {
        return R::Sr::dac1rdy << at(ch);
    }
    /// Which sample of a pair is converted: set, the second.
    static constexpr uint32_t double_b(uint8_t ch)
        requires detail::DacHasRate<R>
    {
        return R::Sr::dorstat1 << at(ch);
    }

private:
    static constexpr uint32_t at(uint8_t ch) { return ch == 0u ? 0u : 16u; }
};

/// The rules a setting obeys, as arithmetic, so that a program can
/// static_assert its own. A trigger the part has; a wave only with a
/// trigger, for without one the block ignores it; a DMA request only with a
/// hardware trigger, for nothing else raises one; pairs only with the DMA; a
/// mode the version and the instance have; no ramp in sample-and-hold.
template <DacV2Chip C>
constexpr bool dac_v2_config_valid(const typename detail::DacWords<C>::Config& c) {
    using R = typename C::Regs;
    if (!C::trigger_valid(c.trigger) || c.amplitude > 15u) {
        return false;
    }
    if (c.wave != decltype(c.wave){} && !detail::dac_triggered(c)) {
        return false;
    }
    if (c.dma && (!detail::dac_triggered(c) || c.trigger == C::Trigger::software)) {
        return false;
    }
    if constexpr (detail::DacHasModes<R>) {
        if (!dac_mode_valid(c.mode) || (!C::buffer && dac_mode_buffered(c.mode)) ||
            (C::pads == 0u && dac_mode_drives_pin(c.mode))) {
            return false;
        }
    }
    if constexpr (detail::DacHasRate<R>) {
        if (c.dma_double && !c.dma) {
            return false;
        }
    }
    if constexpr (detail::DacHasSawtooth<R>) {
        if (c.wave == DacV7Wave::sawtooth && dac_mode_sample_hold(c.mode)) {
            return false;
        }
    }
    return static_cast<uint32_t>(c.wave) <= (detail::DacHasSawtooth<R> ? 3u : 2u);
}

/// The interface's code for a bus rate (HFSEL): 2 from 160 MHz, 1 from 80,
/// else 0. The manuals write the two limits once with "from" and once with
/// "above"; at exactly 80 or 160 MHz this takes the higher code, which asks
/// for more time between two updates.
constexpr uint32_t dac_hfsel(uint32_t bus_hz) {
    return bus_hz >= 160'000'000u ? 2u : (bus_hz >= 80'000'000u ? 1u : 0u);
}

/// The least bus cycles between two changes of an output register at that
/// rate: 3, 5 or 7.
constexpr uint8_t dac_update_cycles(uint32_t bus_hz) {
    return static_cast<uint8_t>(3u + 2u * dac_hfsel(bus_hz));
}

// ---- the converter ------------------------------------------------------------------------

template <DacV2Chip C>
class DacV2 {
    static_assert(C::present(), "brio Dac: this part has no such converter");
    static_assert(C::known(), "brio Dac: this part's manual was not read, so its converter is refused");

    using R = typename C::Regs;
    using Cr = typename R::Cr;
    using Block = typename R::template Block<typename C::Word>;
    static constexpr bool has_modes = detail::DacHasModes<R>;
    static constexpr bool has_rate = detail::DacHasRate<R>;
    static constexpr bool has_sawtooth = detail::DacHasSawtooth<R>;

public:
    DacV2() = delete;

    using Config = typename detail::DacWords<C>::Config;
    using Trigger = typename C::Trigger;
    using Wave = typename detail::DacWords<C>::Wave;
    using Flag = DacV2Flag<R>;
    /// The channels' pads: the family's Pin types.
    using Out1 = typename C::Out1;
    using Out2 = typename C::Out2;

    static constexpr uint8_t channels = C::channels;
    /// Codes on the scale, for util/analog.hpp's dac_code() and dac_mv().
    /// Twelve bits always: the eight-bit format is a placement.
    static constexpr uint32_t steps = 4096;

    static constexpr typename C::Irq irq() { return C::irq(); }
    [[gnu::always_inline]] static Block& regs() { return C::regs(); }

    // ---- the block ------------------------------------------------------------------

    static void bus_clock(bool on) { C::bus_clock(on); }
    static bool bus_clock() { return C::bus_clock(); }
    static void reset() { C::reset(); }

    /**
     * Clock gate open, the block reset: both channels off, every setting at
     * its reset value, the factory's trim loaded. The pads are not touched.
     *
     * Versions 6 and 7 take the clock object and are set for its bus rate.
     * There false, nothing touched, when the RCC feeds the converter a
     * kernel clock the part does not allow.
     */
    template <typename Clock>
    static bool init(Clock) {
        if constexpr (has_rate) {
            static_assert(Clock::is_static,
                          "brio Dac: a DynamicClock is refused - the converter's interface is set for one bus "
                          "rate, at init(), and nothing sets it again when the clock changes");
            if (!C::kernel_clock_ok()) {
                return false;
            }
        }
        start_block();
        if constexpr (has_rate) {
            regs().MCR = R::Mcr::hfsel.of(dac_hfsel(bus_hz<Clock>()));
        }
        return true;
    }
    static void init()
        requires(!has_rate)
    {
        start_block();
    }

    /// Both channels off and the clock gate closed; init() starts from a
    /// reset. The pads stay as they are (release_pad() is theirs).
    static void release() {
        Block& r = regs();
        // The trigger codes and the amplitudes stay: they are locked while a
        // channel is enabled.
        r.CR = r.CR & (Cr::tsel1 | Cr::tsel2 | Cr::mamp1 | Cr::mamp2);
        C::bus_clock(false);
    }

    /// The least bus cycles between two changes of an output register: the
    /// fastest a trigger or a write may come.
    template <typename Clock>
    static constexpr uint8_t update_cycles(Clock)
        requires has_rate
    {
        return dac_update_cycles(bus_hz<Clock>());
    }

    // ---- the pads -------------------------------------------------------------------

    /// Channel ch's pad in analog mode, which the output needs. False for a
    /// channel with no pad.
    static bool claim_pad(uint8_t ch) {
        static_assert(C::pads != 0u, "brio Dac: this converter reaches no pad, only the blocks inside the chip");
        if (ch == 0u) {
            Out1::analog();
            return true;
        }
        if constexpr (C::pads > 1u) {
            if (ch == 1u) {
                Out2::analog();
                return true;
            }
        }
        return false;
    }
    /// The same by the pad's type, checked when it compiles.
    template <typename P>
    static void claim_pad() {
        static_assert(std::same_as<P, Out1> || std::same_as<P, Out2>,
                      "brio Dac: this pad carries no channel of this converter");
        P::analog();
    }
    /// The pad left in analog mode, connected to nothing once the channel is
    /// off.
    static bool release_pad(uint8_t ch) { return claim_pad(ch); }
    template <typename P>
    static void release_pad() {
        claim_pad<P>();
    }

    // ---- a channel's setting ----------------------------------------------------------

    static constexpr bool channel_valid(uint8_t ch) { return ch < channels; }
    static constexpr bool config_valid(const Config& c) { return dac_v2_config_valid<C>(c); }

    /**
     * Set channel ch and leave it DISABLED; enable() turns it on. False,
     * nothing written, for a channel the part has not or a setting
     * config_valid() refuses.
     *
     * The channel is stopped first, because the block ignores a mode, a
     * trigger or an amplitude written to a running one; the same store ends
     * a trimming and puts the wave generator back at its start. The holding
     * register keeps its value.
     */
    static bool configure(uint8_t ch, const Config& c) {
        if (!channel_valid(ch) || !config_valid(c)) {
            return false;
        }
        Block& r = regs();
        const uint32_t sh = shift(ch);
        uint32_t cr = r.CR & ~(stopped_bits << sh);
        r.CR = cr;
        if constexpr (has_modes) {
            uint32_t mcr = R::Mcr::mode1.of(static_cast<uint32_t>(c.mode));
            uint32_t mask = R::Mcr::mode1;
            if constexpr (has_rate) {
                mcr |= (c.dma_double ? uint32_t{R::Mcr::dmadouble1} : 0u) |
                       (c.signed_format ? uint32_t{R::Mcr::sinformat1} : 0u);
                mask |= R::Mcr::dmadouble1 | R::Mcr::sinformat1;
            }
            r.MCR = (r.MCR & ~(mask << sh)) | (mcr << sh);
        }
        cr &= ~(config_bits << sh);
        cr |= (Cr::tsel1.of(C::trigger_code(c.trigger)) | Cr::wave1.of(static_cast<uint32_t>(c.wave)) |
               Cr::mamp1.of(c.amplitude) | (detail::dac_triggered(c) ? uint32_t{Cr::ten1} : 0u) |
               (c.dma ? uint32_t{Cr::dmaen1} : 0u) | (c.underrun_interrupt ? uint32_t{Cr::dmaudrie1} : 0u))
              << sh;
        if constexpr (!has_modes) {
            cr |= (c.buffered ? 0u : uint32_t{Cr::boff1}) << sh;   // a one switches the buffer OFF
        }
        r.CR = cr;
        return true;
    }

    /// Channel ch's setting as the registers hold it; the default for a
    /// channel the part has not.
    static Config config(uint8_t ch) {
        Config c{};
        if (!channel_valid(ch)) {
            return c;
        }
        const uint32_t cr = regs().CR >> shift(ch);
        const bool triggered = (cr & Cr::ten1) != 0u;
        if constexpr (requires { c.trigger_enable; }) {
            c.trigger_enable = triggered;
        } else {
            c.triggered = triggered;
        }
        c.trigger = C::trigger_from(Cr::tsel1.in(cr));
        c.wave = wave_of(cr);
        c.amplitude = static_cast<uint8_t>(Cr::mamp1.in(cr));
        c.dma = (cr & Cr::dmaen1) != 0u;
        c.underrun_interrupt = (cr & Cr::dmaudrie1) != 0u;
        if constexpr (has_modes) {
            const uint32_t mcr = regs().MCR >> shift(ch);
            c.mode = static_cast<decltype(c.mode)>(R::Mcr::mode1.in(mcr));
            if constexpr (has_rate) {
                c.dma_double = (mcr & R::Mcr::dmadouble1) != 0u;
                c.signed_format = (mcr & R::Mcr::sinformat1) != 0u;
            }
        } else {
            c.buffered = (cr & Cr::boff1) == 0u;
        }
        return c;
    }

    /**
     * Channel ch on or off. False for a channel the part has not and for one
     * being trimmed.
     *
     * An output that is turned on takes a wake-up time (the data sheet's
     * tWAKEUP, some microseconds). Versions 6 and 7 have a flag for it and
     * this waits for the flag, `spins` reads of it at most, because a write
     * or a trigger before it is not allowed; false when it never comes, the
     * channel left on. Versions 2 and 4 have none: the time is the caller's
     * to spend, and this returns at once.
     *
     * The flag of a channel just stopped falls late, and the manuals give the
     * fall no time. So a channel that is off while its flag still stands is
     * turned on only after the flag has fallen, `spins` reads more at most: a
     * channel stopped and started again is not taken for ready on the word of
     * the life before. One read where the channel has been off for a while.
     */
    static bool enable(uint8_t ch, bool on, uint32_t spins = 0x40000u) {
        if (!channel_valid(ch) || calibrating(ch)) {
            return false;
        }
        Block& r = regs();
        const uint32_t en = Cr::en1 << shift(ch);
        if constexpr (has_rate) {
            if (on && (r.CR & en) == 0u) {
                for (uint32_t left = spins; left != 0u && (r.SR & Flag::ready(ch)) != 0u; --left) {
                }
            }
        }
        r.CR = on ? (r.CR | en) : (r.CR & ~en);
        if constexpr (has_rate) {
            if (on) {
                for (; spins != 0u; --spins) {
                    if ((r.SR & Flag::ready(ch)) != 0u) {
                        return true;
                    }
                }
                return false;
            }
        } else {
            (void)spins;
        }
        return true;
    }
    static bool enabled(uint8_t ch) { return channel_valid(ch) && (regs().CR & (Cr::en1 << shift(ch))) != 0u; }
    static bool ready(uint8_t ch)
        requires has_rate
    {
        return channel_valid(ch) && (regs().SR & Flag::ready(ch)) != 0u;
    }

    /// The wave alone, on a running channel: `none` leaves the level, and a
    /// wave chosen after it begins from its start. False without a trigger,
    /// and for a ramp in sample-and-hold.
    static bool wave(uint8_t ch, Wave w) {
        if (!channel_valid(ch)) {
            return false;
        }
        Config c = config(ch);
        c.wave = w;
        if (!config_valid(c)) {
            return false;
        }
        Block& r = regs();
        const uint32_t sh = shift(ch);
        r.CR = (r.CR & ~(Cr::wave1 << sh)) | (Cr::wave1.of(static_cast<uint32_t>(w)) << sh);
        return true;
    }
    static Wave wave(uint8_t ch) { return channel_valid(ch) ? wave_of(regs().CR >> shift(ch)) : Wave::none; }

    /**
     * The ramp of a channel whose wave is `sawtooth`: where it starts, its
     * slope, and the two triggers that restart it and move it (trigger() and
     * step() when they are the software's; the setting's own `trigger` plays
     * no part). The first restart puts it in force. Legal on a running
     * channel. False, nothing written, for a start past 4095 or a trigger
     * the part has not.
     */
    static bool sawtooth(uint8_t ch, const typename detail::DacWords<C>::Sawtooth& s)
        requires has_sawtooth
    {
        if (!channel_valid(ch) || s.start > 0xFFFu || !C::trigger_valid(s.restart) || !C::step_trigger_valid(s.step)) {
            return false;
        }
        Block& r = regs();
        (ch == 0u ? r.STR1 : r.STR2) = R::Str1::strstdata.of(s.start) | R::Str1::stincdata.of(s.slope) |
                                       (s.rising ? uint32_t{R::Str1::stdir} : 0u);
        const uint32_t sh = shift(ch);
        r.STMODR = (r.STMODR & ~((R::Stmodr::strsttrigsel1 | R::Stmodr::stinctrigsel1) << sh)) |
                   ((R::Stmodr::strsttrigsel1.of(C::trigger_code(s.restart)) |
                     R::Stmodr::stinctrigsel1.of(C::step_trigger_code(s.step)))
                    << sh);
        return true;
    }

    // ---- data -------------------------------------------------------------------------

    /// A code, 0..4095. False for a larger one and for a channel the part
    /// has not, here and in the verbs below.
    static bool write(uint8_t ch, uint16_t code) {
        if (!channel_valid(ch) || code > 0xFFFu) {
            return false;
        }
        (ch == 0u ? regs().DHR12R1 : regs().DHR12R2) = code;
        return true;
    }
    /// A sixteen-bit sample: its upper twelve bits are the code.
    static bool write_left(uint8_t ch, uint16_t value) {
        if (!channel_valid(ch)) {
            return false;
        }
        (ch == 0u ? regs().DHR12L1 : regs().DHR12L2) = value & uint32_t{R::Dhr12l1::data};
        return true;
    }
    /// An eight-bit code: the upper eight of the twelve, the rest zero.
    static bool write8(uint8_t ch, uint8_t code) {
        if (!channel_valid(ch)) {
            return false;
        }
        (ch == 0u ? regs().DHR8R1 : regs().DHR8R2) = code;
        return true;
    }

    /// Both channels in one store, in the three formats. False on a
    /// converter of one channel.
    static bool write_dual(uint16_t code0, uint16_t code1) {
        if (channels < 2u || code0 > 0xFFFu || code1 > 0xFFFu) {
            return false;
        }
        regs().DHR12RD = R::Dhr12rd::data1.of(code0) | R::Dhr12rd::data2.of(code1);
        return true;
    }
    static bool write_dual_left(uint16_t value0, uint16_t value1) {
        if (channels < 2u) {
            return false;
        }
        regs().DHR12LD = (value0 & uint32_t{R::Dhr12ld::data1}) |
                         ((static_cast<uint32_t>(value1) << 16) & uint32_t{R::Dhr12ld::data2});
        return true;
    }
    static bool write_dual8(uint8_t code0, uint8_t code1) {
        if (channels < 2u) {
            return false;
        }
        regs().DHR8RD = R::Dhr8rd::data1.of(code0) | R::Dhr8rd::data2.of(code1);
        return true;
    }
    /// A pair for a channel set with `dma_double`: `first` is converted at
    /// the next trigger, `second` at the one after.
    static bool write_double(uint8_t ch, uint16_t first, uint16_t second)
        requires has_rate
    {
        if (!channel_valid(ch) || first > 0xFFFu || second > 0xFFFu) {
            return false;
        }
        (ch == 0u ? regs().DHR12R1 : regs().DHR12R2) = R::Dhr12r1::data.of(first) | R::Dhr12r1::second.of(second);
        return true;
    }

    /// What was asked: the holding register, whichever format wrote it.
    static uint16_t code(uint8_t ch) {
        if (!channel_valid(ch)) {
            return 0;
        }
        return static_cast<uint16_t>(R::Dhr12r1::data.in(ch == 0u ? regs().DHR12R1 : regs().DHR12R2));
    }
    /// What is converted: the output register, wave included.
    static uint16_t output(uint8_t ch) {
        if (!channel_valid(ch)) {
            return 0;
        }
        return static_cast<uint16_t>(R::Dor1::data.in(ch == 0u ? regs().DOR1 : regs().DOR2));
    }
    /// Whether the second sample of a pair is the one converted.
    static bool output_is_b(uint8_t ch)
        requires has_rate
    {
        return channel_valid(ch) && (regs().SR & Flag::double_b(ch)) != 0u;
    }

    /// The software trigger, for a channel whose trigger is `software`: the
    /// block takes it back by itself.
    static bool trigger(uint8_t ch) {
        if (!channel_valid(ch)) {
            return false;
        }
        regs().SWTRIGR = R::Swtrigr::swtrig1 << ch;
        return true;
    }
    /// Both channels at one instant.
    static void trigger_both() {
        regs().SWTRIGR = channels > 1u ? R::Swtrigr::swtrig1 | R::Swtrigr::swtrig2 : uint32_t{R::Swtrigr::swtrig1};
    }
    /// The ramp's step, when its step trigger is the software's.
    static bool step(uint8_t ch)
        requires has_sawtooth
    {
        if (!channel_valid(ch)) {
            return false;
        }
        regs().SWTRIGR = R::Swtrigr::swtrigb1 << ch;
        return true;
    }

    // ---- sample and hold ----------------------------------------------------------------

    /**
     * The three times of a sample-and-hold mode, in periods of the slow clock
     * the RCC gives the converter: sample + 1, `hold` and `refresh`. That
     * clock must run for as long as the mode is in use, and the program
     * starts it. False, nothing written, for a time past its field
     * (sample 0..1023, hold 1..1023, refresh 1..255), on a channel that is
     * enabled or being trimmed, and while the last sample time is still
     * crossing to the slow clock (busy()).
     *
     * That flag also comes up by itself "just after sample and hold mode
     * enable" (30.7.14 of RM0481), and stands for about three periods of the
     * slow clock, some 100 us. The manuals do not say whether that is at
     * enable() or already at the configure() that writes the mode. So after a
     * configure() with a sample-and-hold mode wait for busy() to fall, with a
     * bound, then call this.
     */
    static bool sample_hold(uint8_t ch, uint16_t sample, uint16_t hold, uint8_t refresh)
        requires has_modes
    {
        if (!channel_valid(ch) || sample > 0x3FFu || hold == 0u || hold > 0x3FFu || refresh == 0u) {
            return false;
        }
        Block& r = regs();
        const uint32_t sh = shift(ch);
        if ((r.CR & ((Cr::en1 | Cr::cen1) << sh)) != 0u || (r.SR & Flag::busy(ch)) != 0u) {
            return false;
        }
        (ch == 0u ? r.SHSR1 : r.SHSR2) = sample;
        r.SHHR = (r.SHHR & ~(R::Shhr::thold1 << sh)) | (R::Shhr::thold1.of(hold) << sh);
        r.SHRR = (r.SHRR & ~(R::Shrr::trefresh1 << sh)) | (R::Shrr::trefresh1.of(refresh) << sh);
        return true;
    }
    /// The slow clock, on a family whose RCC has a selector for it. One
    /// selector for both channels.
    static void hold_clock(typename detail::DacHoldClockOf<C>::type c)
        requires requires { typename C::HoldClock; }
    {
        C::hold_clock(c);
    }
    static bool busy(uint8_t ch)
        requires has_modes
    {
        return channel_valid(ch) && (regs().SR & Flag::busy(ch)) != 0u;
    }

    // ---- the buffer's offset ----------------------------------------------------------------

    /// The trim in force: the factory's from init() on, until one of the two
    /// verbs below.
    static uint8_t trim(uint8_t ch)
        requires has_modes
    {
        return channel_valid(ch) ? static_cast<uint8_t>(R::Ccr::otrim1.in(regs().CCR >> shift(ch))) : uint8_t{0};
    }
    /// A trim found before, 0..31. Taken at any time, on a running channel
    /// too: only the calibration MODE is locked while the channel is enabled.
    /// The trim is the buffer's offset, so there a buffered output moves with
    /// it, by a millivolt or so a code (Voffset in the data sheets).
    static bool set_trim(uint8_t ch, uint8_t value)
        requires has_modes
    {
        if (!channel_valid(ch) || value > 31u) {
            return false;
        }
        Block& r = regs();
        const uint32_t sh = shift(ch);
        r.CCR = (r.CCR & ~(R::Ccr::otrim1 << sh)) | (R::Ccr::otrim1.of(value) << sh);
        return true;
    }

    /// The trimming by hand: in this mode the buffer leaves the pad and
    /// compares mid scale with half of VREF+, and calibration_flag() is the
    /// answer, `trim_settle_us` after a set_trim(). False on an enabled
    /// channel, on a converter that has no buffer and in a mode without it,
    /// where the block would do nothing.
    static bool calibration_mode(uint8_t ch, bool on)
        requires has_modes
    {
        if (!channel_valid(ch) || enabled(ch) || (on && (!C::buffer || !dac_mode_buffered(config(ch).mode)))) {
            return false;
        }
        Block& r = regs();
        const uint32_t cen = Cr::cen1 << shift(ch);
        r.CR = on ? (r.CR | cen) : (r.CR & ~cen);
        return true;
    }
    static bool calibrating(uint8_t ch) {
        if constexpr (has_modes) {
            return channel_valid(ch) && (regs().CR & (Cr::cen1 << shift(ch))) != 0u;
        } else {
            (void)ch;
            return false;
        }
    }
    static bool calibration_flag(uint8_t ch)
        requires has_modes
    {
        return channel_valid(ch) && (regs().SR & Flag::calibration(ch)) != 0u;
    }

    /**
     * The trimming whole: the codes from 0 up, each given its time, until the
     * comparison turns or the codes end; the last one tried is kept and
     * returned. For a supply or a temperature far from the factory's. Nothing
     * where calibration_mode() refuses, and when the wait cannot run because
     * the program's time base is stopped: then the trim is not touched. Up
     * to 32 waits.
     */
    template <typename Clock>
    static std::optional<uint8_t> calibrate(Clock, uint8_t ch)
        requires has_modes
    {
        constexpr DelayBound wait = C::template delay_bound<Clock>;
        if (!wait(trim_settle_us, false) || !calibration_mode(ch, true)) {
            return std::nullopt;
        }
        uint8_t code = 0;
        for (;; ++code) {
            (void)set_trim(ch, code);
            (void)wait(trim_settle_us, true);
            if (calibration_flag(ch) || code == 31u) {
                break;
            }
        }
        (void)calibration_mode(ch, false);
        return code;
    }
    static constexpr uint32_t trim_settle_us = [] {
        if constexpr (has_modes) {
            return static_cast<uint32_t>(C::trim_settle_us);
        } else {
            return 0u;
        }
    }();

    // ---- flags and the interrupt ----------------------------------------------------------------

    static uint32_t flags() { return regs().SR; }
    /// Take back the underrun flags in `mask` (Flag::underrun).
    static void clear_flags(uint32_t mask) { regs().SR = mask & underrun_flags; }

    /// A trigger found the DMA's last request unanswered. The stream has
    /// stopped by itself; the opening comment has the way back.
    static bool underrun(uint8_t ch) { return channel_valid(ch) && (regs().SR & Flag::underrun(ch)) != 0u; }
    static bool clear_underrun(uint8_t ch) {
        if (!channel_valid(ch)) {
            return false;
        }
        regs().SR = Flag::underrun(ch);
        return true;
    }

    /// The underrun interrupt alone, on a configured channel.
    static bool interrupts(uint8_t ch, bool on) {
        if (!channel_valid(ch)) {
            return false;
        }
        Block& r = regs();
        const uint32_t bit = Cr::dmaudrie1 << shift(ch);
        r.CR = on ? (r.CR | bit) : (r.CR & ~bit);
        return true;
    }

    /// The body of the converter's interrupt: the underruns whose interrupt
    /// is on, taken back and returned (Flag::underrun). Zero when it was not
    /// the converter's, for its line is shared on most parts.
    [[gnu::always_inline]] static uint32_t isr() {
        Block& r = regs();
        // The enable in CR sits where the flag sits in SR, so one AND asks
        // both channels.
        const uint32_t hit = r.CR & r.SR & underrun_flags;
        if (hit != 0u) {
            r.SR = hit;
        }
        return hit;
    }

    // ---- the DMA -----------------------------------------------------------------------------------

    /// Where a DMA channel puts a sample, one register a format. The
    /// registers take whole words, so a table is of uint32_t.
    static volatile void* data_address_12r(uint8_t ch) {
        return ch == 0u ? static_cast<volatile void*>(&regs().DHR12R1) : &regs().DHR12R2;
    }
    static volatile void* data_address_12l(uint8_t ch) {
        return ch == 0u ? static_cast<volatile void*>(&regs().DHR12L1) : &regs().DHR12L2;
    }
    static volatile void* data_address_8r(uint8_t ch) {
        return ch == 0u ? static_cast<volatile void*>(&regs().DHR8R1) : &regs().DHR8R2;
    }
    /// Both channels in one word, for a stream paced by one channel's
    /// request.
    static volatile void* data_address_dual_12r() { return &regs().DHR12RD; }

    /// The channel's request number at the DMA, where the family's
    /// controller is told one.
    static constexpr uint8_t dma_request(uint8_t ch)
        requires requires { C::dma_request(ch); }
    {
        return C::dma_request(ch);
    }

    /// Where the request is wired to a place of the controller: whether an
    /// engine sits on one that carries channel ch, and which places do.
    template <typename Engine>
    static constexpr bool engine_placed(uint8_t ch)
        requires requires { C::template engine_placed<Engine>(ch); }
    {
        return C::template engine_placed<Engine>(ch);
    }
    static constexpr auto dma_placements(uint8_t ch)
        requires requires { C::dma_placements(ch); }
    {
        return C::dma_placements(ch);
    }

    /**
     * Give channel ch to a LOOP engine, which plays one table for ever: the
     * engine bound to the channel's request, and the table's last sample in
     * the holding register, for the first trigger converts what is there
     * before the DMA has moved anything. So the output runs last, first,
     * second, and on: no sample is lost and none repeated. After an underrun
     * it may begin at the first: the opening comment says when.
     *
     * The channel must be set with `.dma` and still be off. After this:
     * enable(), the engine's start(table), then the trigger's timer. The
     * table is the caller's and stays in place while it plays. A word is one
     * sample, or two with `dma_double`. False, nothing armed, otherwise.
     */
    template <uint8_t ch, typename Engine, size_t N>
    static bool claim_stream(const uint32_t (&table)[N],
                             typename C::DmaPriority priority = C::stream_level)
        requires requires { C::stream_level; }
    {
        static_assert(ch < channels, "brio Dac: this converter has no such channel");
        static_assert(Engine::present, "brio Dac: an empty engine slot cannot carry a stream");
        static_assert(requires { Engine::laps(); },
                      "brio Dac: a stream plays its table for ever, so it wants a loop engine");
        static_assert(sizeof(typename Engine::element) == 4u,
                      "brio Dac: the holding registers take whole words: a uint32_t engine");
        static_assert(C::template engine_claimed<
                      Engine, DmaOwner<DmaPeriph::dac, (C::instance - 1u) * 2u + ch + 1u, DmaSignal::tx>>());
        if (enabled(ch) || !config(ch).dma) {
            return false;
        }
        C::template arm_stream<Engine>(data_address_12r(ch), dma_request(ch), priority);
        (ch == 0u ? regs().DHR12R1 : regs().DHR12R2) = table[N - 1u];
        return true;
    }

    /**
     * Channel ch off, its requests off, its underrun flag taken back: the
     * converter's half of ending a stream or of recovering one. The flag
     * goes last, for a trigger that came before the requests were off would
     * raise it again. The engine is the program's to stop. A request already
     * raised may outlive this: "The way back from an underrun", above.
     */
    static bool stop_dma(uint8_t ch) {
        if (!channel_valid(ch)) {
            return false;
        }
        Block& r = regs();
        r.CR = r.CR & ~((Cr::en1 | Cr::dmaen1) << shift(ch));
        r.SR = Flag::underrun(ch);
        return true;
    }

private:
    static constexpr uint32_t shift(uint8_t ch) { return ch == 0u ? 0u : 16u; }

    /// What the first store of configure() takes away, and what its last
    /// one writes.
    static constexpr uint32_t stopped_bits = [] {
        uint32_t bits = Cr::en1 | Cr::dmaen1 | Cr::wave1;
        if constexpr (has_modes) {
            bits |= Cr::cen1;
        }
        return bits;
    }();
    static constexpr uint32_t config_bits = [] {
        uint32_t bits = Cr::ten1 | Cr::tsel1 | Cr::mamp1 | Cr::dmaudrie1;
        if constexpr (!has_modes) {
            bits |= Cr::boff1;
        }
        return bits;
    }();
    static constexpr uint32_t underrun_flags =
        channels > 1u ? R::Sr::dmaudr1 | R::Sr::dmaudr2 : uint32_t{R::Sr::dmaudr1};
    static_assert(Cr::dmaudrie1 == uint32_t{R::Sr::dmaudr1} && Cr::dmaudrie2 == uint32_t{R::Sr::dmaudr2},
                  "isr() reads an enable and its flag with one mask");

    static constexpr Wave wave_of(uint32_t cr) {
        const uint32_t w = Cr::wave1.in(cr);
        return !has_sawtooth && w == 3u ? Wave::triangle : static_cast<Wave>(w);
    }

    /// The rate of the bus the block sits on.
    template <typename Clock>
    static constexpr uint32_t bus_hz() {
        if constexpr (requires { Clock::hclk_hz; }) {
            return Clock::hclk_hz;
        } else {
            return Clock::hz;
        }
    }

    static void start_block() {
        C::bus_clock(true);
        C::reset();
    }
};

} // namespace brio

/*
 * lptim_common.hpp
 *
 * What ST's low-power timers, versions 1b and 2a, have word for word in
 * common. The two drivers (brio/st/lptim_v1b.hpp, brio/st/lptim_v2a.hpp) are
 * written over it, and a program reaches it through its family's lptim.hpp.
 *
 *  - The words of a configuration: the clock source, the prescaler, the
 *    edges, the filters, the trigger's edges, the waveform.
 *  - StLptimChip: the part of a chip's table both drivers read.
 *  - StLptimPad: a pad handed to a timer's signal.
 *  - StLptim: the half of the resource whose registers are the same bits
 *    in both versions - the bus clock, the kernel clock, the reset, ENABLE
 *    and the start bits, the autoreload, the counter with its two resets,
 *    the wake line.
 *
 * What differs is each driver's own: where the compare values are, when
 * the interrupt enables may be written, which flags there are, how a flag is
 * cleared.
 *
 * Section numbers are RM0444's (STM32G0) and RM0481's (STM32H5); RM0440
 * (STM32G4) numbers the sections 26.4.n of RM0444 as 33.4.(n - 1) and the
 * registers 26.7.n as 33.7.n.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/chip.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CFGR.CKSEL: where the counter's clock comes from.
enum class LptimClockSource : uint8_t {
    internal = 0,          ///< the kernel clock the RCC selects
    external_input1 = 1,   ///< IN1 is the clock: no oscillator needed (26.4.12, 48.4.12)
};

/// CFGR.PRESC: the power-of-two prescaler.
enum class LptimPrescaler : uint8_t {
    div1 = 0, div2 = 1, div4 = 2, div8 = 3,
    div16 = 4, div32 = 5, div64 = 6, div128 = 7,
};

constexpr uint32_t lptim_prescaler_divider(LptimPrescaler p) { return 1UL << static_cast<uint8_t>(p); }

/// The rate the 16-bit counter advances at.
constexpr uint32_t lptim_counter_hz(uint32_t kernel_hz, LptimPrescaler p) {
    return kernel_hz / lptim_prescaler_divider(p);
}

/// CFGR.CKPOL. Of an external clock or a sampled input these are the
/// counting edges; in encoder mode they select the sub-mode (rising = 1,
/// falling = 2, both = 3). Code 11 is "not allowed" and is not spelled.
enum class LptimClockPolarity : uint8_t { rising = 0, falling = 1, both = 2 };

/// How many consecutive equal samples make a transition. CKFLT is one
/// sensitivity for every external input, TRGFLT one for every trigger
/// (26.4.5, 48.4.5).
enum class LptimFilter : uint8_t {
    none = 0,       ///< any level change is a transition
    samples2 = 1,
    samples4 = 2,
    samples8 = 3,
};

/// CFGR.TRIGEN: whether an external trigger starts the counter, and on
/// which edge. With `software` the start verbs start it and the trigger
/// selected means nothing.
enum class LptimTriggerEdge : uint8_t { software = 0, rising = 1, falling = 2, both = 3 };

/// CFGR.WAVE. With `pwm_or_pulse` the start verb decides: continuous gives a
/// PWM, single one pulse. `set_once` is one pulse whose last level stays.
/// Measured on an STM32G0: under set_once a trigger after the pulse still
/// restarts the counter, EXTTRIG and ARRM both raised, against 26.4.8's
/// "the counter is only started once".
enum class LptimWaveform : uint8_t { pwm_or_pulse = 0, set_once = 1 };

/// The rules both chapters give a configuration, whatever the instance's
/// trigger and inputs: CKPOL 11 does not exist; an external clock counts one
/// edge, never both; COUNTMODE = 1 needs PRESC = /1 (26.4.12, 48.4.12);
/// encoder mode needs an instance that has it, the internal clock and
/// PRESC = /1 (26.4.15, 48.4.15).
template <typename Config>
constexpr bool st_lptim_rules_hold(const Config& c, bool has_encoder) {
    if (static_cast<uint8_t>(c.clock_polarity) > 2u) {
        return false;
    }
    const bool external = c.clock == LptimClockSource::external_input1;
    if (external && c.clock_polarity == LptimClockPolarity::both) {
        return false;
    }
    if (c.count_external && c.prescaler != LptimPrescaler::div1) {
        return false;
    }
    return !c.encoder || (has_encoder && !external && c.prescaler == LptimPrescaler::div1);
}

/// CFGR's word for a configuration, the trigger's selection already
/// placed.
template <typename Cfgr, typename Config>
[[gnu::always_inline]] constexpr uint32_t st_lptim_cfgr(const Config& c, uint32_t trigger_bits) {
    return trigger_bits | (c.clock == LptimClockSource::external_input1 ? uint32_t{Cfgr::cksel} : 0u) |
           Cfgr::ckpol.of(static_cast<uint32_t>(c.clock_polarity)) |
           Cfgr::ckflt.of(static_cast<uint32_t>(c.clock_filter)) |
           Cfgr::trgflt.of(static_cast<uint32_t>(c.trigger_filter)) |
           Cfgr::presc.of(static_cast<uint32_t>(c.prescaler)) |
           Cfgr::trigen.of(static_cast<uint32_t>(c.trigger_edge)) | (c.timeout ? uint32_t{Cfgr::timout} : 0u) |
           Cfgr::wave.of(static_cast<uint32_t>(c.waveform)) | (c.output_inverted ? uint32_t{Cfgr::wavpol} : 0u) |
           (c.preload ? uint32_t{Cfgr::preload} : 0u) | (c.count_external ? uint32_t{Cfgr::countmode} : 0u) |
           (c.encoder ? uint32_t{Cfgr::enc} : 0u);
}

// =============================================================================
// The chip's table
// =============================================================================

/**
 * What both drivers ask of a chip's table beside StChip. The facts of an
 * instance take its number as an argument, because a configuration is judged
 * for a number; the verbs that touch a register take it as a template
 * parameter, `template <uint8_t n>`:
 *
 *   regs<n>()                  the instance's registers, Regs::Block<Word>&
 *   irq<n>()                   its interrupt line
 *   bus_clock<n>(on), bus_clock<n>()    its gate in the RCC
 *   reset<n>()                 its reset pulse in the RCC
 *   kernel_clock<n>(c), kernel_clock<n>()    its kernel clock's selector
 *   kernel_clock_running<n>()  whether the clock selected is running now
 *   wake_line<n>(on), wake_line<n>()    the EXTI line that lets its interrupt
 *                              bring the chip out of Stop
 */
template <typename C>
concept StLptimChip = StChip<C> && requires(uint8_t n, typename C::Trigger t, typename C::Clock k) {
    /// The description of the registers (brio/st/regs/).
    typename C::Regs;
    typename C::PinPull;
    { C::present(n) } -> std::same_as<bool>;
    { C::has_encoder(n) } -> std::same_as<bool>;
    { C::exti_line(n) } -> std::same_as<uint8_t>;
    /// Whether instance n has the trigger, and TRIGSEL's bits for it.
    { C::trigger_valid(n, t) } -> std::same_as<bool>;
    { C::trigger_bits(t) } -> std::same_as<uint32_t>;
    /// How many polls a write's handshake is waited for: longer than the
    /// slowest one, a write that crosses into a 32 kHz domain.
    { C::write_spins } -> std::convertible_to<uint32_t>;

    { C::template regs<1>() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    { C::template irq<1>() } -> std::same_as<typename C::Irq>;
    C::template bus_clock<1>(true);
    { C::template bus_clock<1>() } -> std::same_as<bool>;
    C::template reset<1>();
    C::template kernel_clock<1>(k);
    { C::template kernel_clock<1>() } -> std::same_as<typename C::Clock>;
    { C::template kernel_clock_running<1>() } -> std::same_as<bool>;
    { C::template wake_line<1>(true) } -> std::same_as<bool>;
    { C::template wake_line<1>() } -> std::same_as<bool>;
};

/// A pad handed to one of a timer's signals. The alternate function number
/// is the data sheet's and nothing here can check it. The pad's input stays
/// live, so an output can be read back on it, and an input follows the pad's
/// own pull.
template <typename C, typename C::PinSel sel>
struct StLptimPad {
    StLptimPad() = delete;

    static_assert(sel.valid(), "brio LptimPad: this device or its package has no such pad");

    using pin = typename C::template Pad<sel>;
    static constexpr typename C::PinSel selection = sel;

    /// For an output: OUT, CH1, CH2.
    static void claim(typename C::PinSpeed speed = C::PinSpeed::low, bool open_drain = false) {
        pin::function(sel.function, {.open_drain = open_drain, .speed = speed});
    }
    /// For an input: IN1, IN2, ETR, a capture.
    static void claim_input(typename C::PinPull pull = C::PinPull::none) {
        pin::function(sel.function, {.pull = pull});
    }
    static void release() { pin::release(); }
};

// =============================================================================
// The resource's common half
// =============================================================================

/**
 * StLptim<C, n>: the verbs of instance n that are the same registers and the
 * same rules in both versions. LptimV1b and LptimV2a derive from it.
 *
 * A verb that would store into a register the block ignores at that moment
 * stores nothing and returns false. All are setup's or an active object's,
 * but for the reads, which any context may use.
 */
template <typename C, uint8_t n>
class StLptim {
public:
    StLptim() = delete;

    static_assert(StLptimChip<C>);
    static_assert(C::present(n), "brio Lptim: this device has no such low-power timer, or its manual was not read");

    using Chip = C;
    using Regs = typename C::Regs;
    using Clock = typename C::Clock;

    static constexpr uint8_t instance = n;
    static constexpr bool has_encoder = C::has_encoder(n);
    /// The EXTI line of the wake: a direct one, whose pending state is the
    /// timer's own flag.
    static constexpr uint8_t exti_line = C::exti_line(n);

    static constexpr typename C::Irq irq() { return C::template irq<n>(); }
    [[gnu::always_inline]] static typename Regs::template Block<typename C::Word>& regs() {
        return C::template regs<n>();
    }

    // ---- clocks and reset ------------------------------------------------------

    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }

    /// Which clock the kernel logic counts. The selector is in the RCC, so it
    /// survives this block's reset: set once, before configure().
    static void kernel_clock(Clock c) { C::template kernel_clock<n>(c); }
    static Clock kernel_clock() { return C::template kernel_clock<n>(); }
    /// Whether the selected kernel clock is running now. The glitch filters
    /// need one (26.4.5, 48.4.5).
    static bool kernel_clock_running() { return C::template kernel_clock_running<n>(); }

    /// The block's reset pulse from the RCC: every register back at its reset
    /// value, the configuration forgotten. The bus clock and the kernel
    /// clock's selection stay.
    static void reset() { C::template reset<n>(); }

    /// The same pulse, and the only way these drivers turn a timer off. ST's
    /// errata sheets forbid clearing ENABLE near an interrupt - the wake-up
    /// signal can freeze active and the chip no longer enters Stop - and give
    /// this as the workaround: "reset the whole LPTIMx peripheral via the
    /// RCC" (ES0548 2.8.1 on the STM32G0, ES0565 2.11.1 on the STM32H5).
    static void disable() { reset(); }

    static void init() {
        bus_clock(true);
        reset();
    }
    /// The block reset and its clock closed. A pad is given back by its own
    /// StLptimPad.
    static void release() {
        reset();
        bus_clock(false);
    }

    // ---- enable and start --------------------------------------------------------

    /// Set ENABLE. The kernel logic is ready two counter clocks later
    /// (26.4.13, 48.4.13); the handshake of the first ARR write covers them.
    static void enable() { regs().CR = regs().CR | Cr::enable; }
    static bool enabled() { return (regs().CR & Cr::enable) != 0u; }

    /// CNTSTRT: count until the block is reset. The counter starts three
    /// kernel clocks later; with an external trigger selected this arms it and
    /// the trigger starts it. Written during a one-shot count, the counter goes
    /// on at the next ARR match instead of stopping. Refused while disabled,
    /// when the hardware would discard it (26.4.7, 48.4.7).
    static bool start_continuous() {
        if (!enabled()) {
            return false;
        }
        regs().CR = regs().CR | Cr::cntstrt;
        return true;
    }
    /// SNGSTRT: count once and stop at ARR. Written during a continuous count,
    /// it stops the counter at the next ARR match.
    static bool start_single() {
        if (!enabled()) {
            return false;
        }
        regs().CR = regs().CR | Cr::sngstrt;
        return true;
    }

    // ---- the autoreload ------------------------------------------------------------

    /// Store ARR. The store is not the end: the value crosses into the kernel
    /// clock's domain and ARROK says it landed; a second store before that
    /// "leads to unpredictable results" (26.4.11, 48.4.11). This neither clears
    /// ARROK nor waits for it, and an ARROK left standing by the write before
    /// says nothing of this one. ARR must stay above every compare value.
    /// Refused while disabled (26.7.7, 48.7.13).
    static bool set_arr(uint16_t v) {
        if (!enabled()) {
            return false;
        }
        regs().ARR = v;
        return true;
    }
    static uint16_t arr() { return static_cast<uint16_t>(regs().ARR); }
    static bool arr_ok() { return (regs().ISR & Regs::Isr::arrok) != 0u; }
    /// Poll for ARROK, bounded; it is not cleared here.
    static bool wait_arr_ok(uint32_t spins = write_spins) { return wait(Regs::Isr::arrok, spins); }

    // ---- the counter ---------------------------------------------------------------

    /// Two consecutive reads that agree, since a single one may be
    /// unreliable when the kernel clock is asynchronous (26.7.8, 48.7.14).
    /// Nothing when none did within `spins`.
    static std::optional<uint16_t> count(uint32_t spins = read_spins) {
        uint16_t a = static_cast<uint16_t>(regs().CNT);
        for (uint32_t i = 0; i < spins; ++i) {
            const uint16_t b = static_cast<uint16_t>(regs().CNT);
            if (a == b) {
                return a;
            }
            a = b;
        }
        return std::nullopt;
    }
    /// One read: for a counter on the bus clock, and the only one possible
    /// under reset_on_read(), where the first read resets the counter.
    static uint16_t count_raw() { return static_cast<uint16_t>(regs().CNT); }

    /// COUNTRST: a synchronous reset of the counter, three kernel clocks
    /// later, so it counts a few more pulses first. Refused while disabled,
    /// while the previous one is pending (26.7.5, 48.7.11), and under
    /// reset_on_read(): "there is no mechanism inside the LPTIM that prevents
    /// the two reset mechanisms from being used simultaneously" (26.4.14,
    /// 48.4.14), so this verb keeps them apart.
    static bool reset_count() {
        const uint32_t cr = regs().CR;
        if ((cr & Cr::enable) == 0u || (cr & (Cr::countrst | Cr::rstare)) != 0u) {
            return false;
        }
        regs().CR = cr | Cr::countrst;
        return true;
    }
    static bool count_reset_pending() { return (regs().CR & Cr::countrst) != 0u; }

    /// RSTARE: every read of CNT resets the counter. Refused while disabled,
    /// and refused to set while a reset_count() is pending.
    static bool reset_on_read(bool on) {
        const uint32_t cr = regs().CR;
        if ((cr & Cr::enable) == 0u || (on && (cr & Cr::countrst) != 0u)) {
            return false;
        }
        regs().CR = on ? (cr | Cr::rstare) : (cr & ~Cr::rstare);
        return true;
    }
    static bool reset_on_read() { return (regs().CR & Cr::rstare) != 0u; }

    // ---- flags and the wake ----------------------------------------------------------

    static uint32_t status() { return regs().ISR; }

    /// Let this instance's interrupt bring the chip out of Stop.
    static bool wake_line(bool on) { return C::template wake_line<n>(on); }
    static bool wake_line() { return C::template wake_line<n>(); }

    static constexpr uint32_t write_spins = C::write_spins;
    static constexpr uint32_t read_spins = 64;

protected:
    using Cr = typename Regs::Cr;

    /// Whether `flag` stood in ISR within `spins` polls.
    static bool wait(uint32_t flag, uint32_t spins) {
        for (uint32_t i = 0; i < spins; ++i) {
            if ((regs().ISR & flag) != 0u) {
                return true;
            }
        }
        return (regs().ISR & flag) != 0u;
    }
};

/**
 * The high word of a 16-bit counter carried by its ARRM interrupt, and the
 * two read as one count. `L` is the resource, `arrm` its ARRM flag; the
 * drivers' LptimCounter tasks are made of it.
 */
template <class L, uint32_t arrm>
struct StLptimLaps {
    StLptimLaps() = delete;

    /// The high word and CNT as one count: laps, ARRM, CNT, ARRM, laps, taken
    /// again unless both pairs agree, and a wrap whose interrupt has not run
    /// yet - ARRM standing with CNT in its low half - counted into the high
    /// word. So the count is right where the vector cannot run between the
    /// reads, in another handler or under a mask shorter than half a lap, as
    /// well as in the program. Nothing when CNT did not read alike twice, or
    /// three attempts disagreed.
    static std::optional<uint32_t> count32() {
        for (uint8_t attempt = 0; attempt < 3u; ++attempt) {
            const uint32_t hi0 = high_;
            const bool wrapped0 = (L::status() & arrm) != 0u;
            const std::optional<uint16_t> lo = L::count();
            const bool wrapped1 = (L::status() & arrm) != 0u;
            const uint32_t hi1 = high_;
            if (!lo) {
                return std::nullopt;
            }
            if (hi0 == hi1 && wrapped0 == wrapped1) {
                const uint32_t hi = (wrapped0 && *lo < 0x8000u) ? hi0 + 1u : hi0;
                return (hi << 16) | *lo;
            }
        }
        return std::nullopt;
    }
    static uint32_t laps() { return high_; }
    static void reset_laps() { high_ = 0; }
    /// What the vector's body adds: `served` is what the resource's isr()
    /// returned.
    [[gnu::always_inline]] static void carry(uint32_t served) {
        if ((served & arrm) != 0u) {
            high_ = high_ + 1u;
        }
    }

private:
    static inline volatile uint32_t high_ = 0;
};

} // namespace brio

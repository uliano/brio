/*
 * dac_v2_suite.hpp
 *
 * The suite of ST's digital-to-analog converter, versions 2, 4, 6 and 7: one
 * source for every chip that carries one and for its model on a PC. Its
 * verdicts hold the driver (brio/st/dac_v2.hpp) and the peripheral against
 * the description of the version and the rules of the manual; no verdict
 * depends on the core that runs it. No wire is needed: what the converter
 * does is read in its output register, and on a desk that has an ADC on the
 * same pads, on the pads too.
 *
 *     using Suite = brio::DacV2Suite<Desk>;
 *     extern "C" void DAC1_IRQHandler() { Suite::isr(); }
 *     Desk::begin(...);
 *     Suite::letters();
 *     Desk::serve();
 *
 * TIME. An output register follows a write by one cycle of the bus, a
 * software trigger by one and a hardware trigger by three, and on versions 6
 * and 7 it may change once in seven at the fastest bus. A letter gives each
 * step a round sixteen (gap()), which is more than all of them, and a step
 * the DMA answers two microseconds beside (served()).
 *
 * EVERY LETTER starts from init(), a reset of the block, and ends with
 * release(), so none depends on the one before.
 *
 * The DESK, beside what SuiteTools asks:
 *
 *   Chip            the chip's table of the converter (DacV2Chip)
 *   clock           an object of its Clock
 *   bus_hz          the rate of the bus the converter sits on, Clock::hz over
 *                   a whole number
 *   absent          a trigger the part has not
 *   edges           an array of DacEdge, two at least: the hardware triggers
 *                   this desk can make, one at a time. The first paces the
 *                   streams. A desk that can make none names two triggers
 *                   with a null `fire`, and the letters that want an edge
 *                   skip
 *   pace(cycles)    the first of them again and again, every so many cycles
 *                   of the desk's counter; 0 stops it
 *   Engine<ch>      the DMA engine of a channel, armed by claim_stream() where
 *                   the family has a loop engine; an empty slot where the
 *                   desk has none
 *   start<ch>(table, n)   the engine's start
 *   arm<ch>(data)   only without a loop engine: the engine bound to `data`
 *   slow_period()   starts the slow clock of sample-and-hold: its longest
 *                   period in cycles of the desk's counter, 0 without one
 *   enable(line), disable(line)   an interrupt line
 *   step_edge, absent_step   version 7, where the desk has it: a trigger of
 *                   the ramp's own list, and one that is not in it
 *   level(ch)       what an ADC reads on the channel's pad, as a code of 4096
 *                   on the same reference; asked only where `reads_pads`
 *   level_buffered, level_unbuffered   how far from the code that may be, in
 *                   codes, with the desk's arithmetic beside them
 *   load(ch)        optional: what the board has on that pad, where the level
 *                   is then not judged; nullptr for a free one
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <iterator>
#include <optional>
#include <type_traits>

#include "st/dac_v2.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

/// One hardware trigger a desk can make: `arm` prepares its source, `fire`
/// gives one edge, `drop` puts the source away.
template <typename Trigger>
struct DacEdge {
    const char* name;
    Trigger trigger;
    bool (*arm)();
    void (*fire)();
    void (*drop)();
};

template <typename Desk>
class DacV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::wait, Tools::pause, Tools::us;

    using Chip = typename Desk::Chip;
    using Dac = DacV2<Chip>;
    using Regs = typename Chip::Regs;
    using Cr = typename Regs::Cr;
    using Config = typename Dac::Config;
    using Trigger = typename Dac::Trigger;
    using Wave = typename Dac::Wave;
    using Flag = typename Dac::Flag;

    static constexpr bool has_modes = detail::DacHasModes<Regs>;
    static constexpr bool has_rate = detail::DacHasRate<Regs>;
    static constexpr bool has_sawtooth = detail::DacHasSawtooth<Regs>;
    static constexpr uint8_t channels = Dac::channels;
    template <uint8_t ch>
    static constexpr bool has_engine = Desk::template Engine<ch>::present;

    static_assert(Desk::Clock::hz % Desk::bus_hz == 0u, "the bus clock is the core's over a whole number");
    static constexpr uint32_t bus(uint32_t cycles) { return cycles * (Desk::Clock::hz / Desk::bus_hz); }

    static auto& bench() { return Desk::bench; }
    static constexpr bool fires = Desk::edges[0].fire != nullptr;
    static_assert(std::size(Desk::edges) >= 2u, "two hardware triggers to name, even on a desk that fires none");
    static void no_edges() { bench().skip("no hardware trigger on this desk"); }

public:
    static void letters() {
        bench().letter('a', "the clock gate, and the registers as init() leaves them", &registers);
        bench().letter('b', "settings: written, read back, refused", &settings);
        bench().letter('c', "data: every format, into the output with no trigger", &formats);
        bench().letter('d', "the software trigger: held, then converted", &software);
        bench().letter('e', "the noise, against the manual's shift register", &noise);
        bench().letter('f', "the triangle, step by step", &triangle);
        bench().letter('g', "every hardware trigger the desk can make, one edge each", &hardware);
        bench().letter('h', "a table played by the DMA, an edge a sample", &stream);
        bench().letter('i', "the underrun: raised, interrupted, recovered from", &underrun);
        bench().letter('j', "a table played at speed", &paced);
        bench().letter('k', "two samples in one request", &paired);
        bench().letter('l', "signed samples", &signed_samples);
        bench().letter('m', "the trimming of the buffer's offset", &trimming);
        bench().letter('n', "sample-and-hold: its times, and the slow clock", &sample_hold);
        bench().letter('o', "on and off: the ready flag, and what stays", &on_off);
        bench().letter('p', "the sawtooth", &sawtooth);
        bench().letter('v', "the voltage on the pads, read by an ADC", &levels);
    }
    /// For a program that tests a second converter of the chip beside the
    /// first: what its own table decides - the gate, the settings, the
    /// registers' addresses, the triggers, the DMA requests, the ramp's.
    static void second_letters() {
        bench().letter('A', "the second converter: its gate and registers", &registers);
        bench().letter('B', "the second converter: settings", &settings);
        bench().letter('C', "the second converter: data", &formats);
        bench().letter('D', "the second converter: the software trigger", &software);
        bench().letter('G', "the second converter: every hardware trigger the desk can make", &hardware);
        bench().letter('H', "the second converter: a table played by the DMA", &stream);
        bench().letter('P', "the second converter: the sawtooth", &sawtooth);
    }

    /// The converter's vector.
    static void isr() {
        const uint32_t hit = Dac::isr();
        if (hit != 0u) {
            calls_ = calls_ + 1u;
            seen_ = seen_ | hit;
        } else {
            strangers_ = strangers_ + 1u;
        }
    }

private:
    static inline volatile uint32_t calls_ = 0;
    static inline volatile uint32_t seen_ = 0;
    static inline volatile uint32_t strangers_ = 0;

    // ---- steps shared by the letters ----------------------------------------------------

    /// Long enough for any write or trigger to reach the output, and for the
    /// next one to be allowed.
    static void gap() { pause(bus(16)); }
    /// The same with a DMA beat in it: a beat is some ten cycles of a bus no
    /// slower than 16 MHz here, and nothing else asks the controller.
    static void served() { pause(bus(16) + us(2)); }

    static bool up() {
        const bool ok = Dac::init(Desk::clock);
        if constexpr (Chip::pads > 0u) {
            for (uint8_t ch = 0; ch < Chip::pads; ++ch) {
                (void)Dac::claim_pad(ch);
            }
        }
        return ok;
    }
    static void down() { Dac::release(); }
    /// The block as new, the gate closed and opened again: the one way a
    /// version 2 has of losing a request its DMA has not answered (ES0206
    /// 2.6.1).
    static bool fresh() {
        down();
        return up();
    }

    static Config on(Trigger t) {
        Config c{};
        if constexpr (requires { c.trigger_enable; }) {
            c.trigger_enable = true;
        } else {
            c.triggered = true;
        }
        c.trigger = t;
        return c;
    }
    static Config waving(Wave w, uint8_t amplitude) {
        Config c = on(Trigger::software);
        c.wave = w;
        c.amplitude = amplitude;
        return c;
    }
    static bool same(const Config& a, const Config& b) {
        bool ok = detail::dac_triggered(a) == detail::dac_triggered(b) && a.trigger == b.trigger && a.wave == b.wave &&
                  a.amplitude == b.amplitude && a.dma == b.dma && a.underrun_interrupt == b.underrun_interrupt;
        if constexpr (has_modes) {
            ok = ok && a.mode == b.mode;
        } else {
            ok = ok && a.buffered == b.buffered;
        }
        if constexpr (has_rate) {
            ok = ok && a.dma_double == b.dma_double && a.signed_format == b.signed_format;
        }
        return ok;
    }
    /// Set, turned on, and awake where the version has no flag for it: 10 us
    /// is past every family's tWAKEUP into a pad with nothing on it.
    static bool start(uint8_t ch, const Config& c) {
        const bool ok = Dac::configure(ch, c) && Dac::enable(ch, true);
        pause(us(10));
        return ok;
    }
    static uint16_t converted(uint8_t ch, uint16_t code) {
        (void)Dac::write(ch, code);
        gap();
        return Dac::output(ch);
    }
    static uint16_t fired(uint8_t ch) {
        (void)Dac::trigger(ch);
        gap();
        return Dac::output(ch);
    }
    static const char* number(uint8_t ch) { return ch == 0u ? " (channel 1)" : " (channel 2)"; }

    // =========================================================================
    // a, b: the registers
    // =========================================================================

    static void registers() {
        bench().verdict("init() succeeds", up());
        bench().verdict("the gate is open", Dac::bus_clock());
        auto& r = Dac::regs();
        bench().equals("CR", static_cast<uint32_t>(r.CR), Regs::Cr::reg.reset);
        bench().equals("SR's underrun flags", Dac::flags() & (Flag::underrun(0) | Flag::underrun(1)), 0u);
        bench().equals("DOR1", static_cast<uint32_t>(r.DOR1), Regs::Dor1::reg.reset);
        if constexpr (has_modes) {
            // init() gives the interface its rate: HFSEL is 2 from 160 MHz, 1
            // from 80, else 0; versions before 6 have no such field.
            uint32_t mcr = 0;
            if constexpr (has_rate) {
                mcr = (Desk::bus_hz >= 160'000'000u ? 2u : Desk::bus_hz >= 80'000'000u ? 1u : 0u) << 14;
            }
            bench().equals("MCR", static_cast<uint32_t>(r.MCR), mcr);
            bench().equals("SHHR", static_cast<uint32_t>(r.SHHR), Regs::Shhr::reg.reset);
            bench().equals("SHRR", static_cast<uint32_t>(r.SHRR), Regs::Shrr::reg.reset);
            say("the factory's trims: ", Dac::trim(0), " and ", Dac::trim(1));
        }

        // init() is a reset: what a program left goes, the trim included.
        (void)start(0, on(Trigger::software));
        (void)Dac::write(0, 0x5A5);
        gap();
        uint8_t factory = 0;
        if constexpr (has_modes) {
            factory = Dac::trim(0);
            (void)Dac::set_trim(0, static_cast<uint8_t>(factory ^ 0x1Fu));
            bench().equals("a trim written", Dac::trim(0), static_cast<uint8_t>(factory ^ 0x1Fu));
        }
        (void)Dac::init(Desk::clock);
        bool clean = !Dac::enabled(0) && Dac::code(0) == 0u && static_cast<uint32_t>(r.CR) == 0u;
        if constexpr (has_modes) {
            clean = clean && Dac::trim(0) == factory;
        }
        bench().verdict("a second init() is a reset, the factory's trim back", clean);
        Dac::release();
        bench().verdict("release() closes the gate", !Dac::bus_clock());
    }

    static void settings() {
        (void)up();
        // A setting with every field away from its default, for each channel
        // in turn, the other's half untouched by it.
        for (uint8_t ch = 0; ch < channels; ++ch) {
            Config c = on(Desk::edges[0].trigger);
            c.wave = Wave::triangle;
            c.amplitude = 10;
            c.dma = true;
            c.underrun_interrupt = true;
            if constexpr (has_modes) {
                c.mode = static_cast<decltype(c.mode)>(static_cast<uint32_t>(c.mode) | 6u);
            } else {
                c.buffered = false;
            }
            if constexpr (has_rate) {
                c.dma_double = true;
                c.signed_format = true;
            }
            const uint8_t other = static_cast<uint8_t>(1u - ch);
            const Config before = Dac::config(other);
            bench().verdict("a full setting is taken", number(ch), Dac::configure(ch, c));
            bench().verdict("  and read back whole", number(ch), same(Dac::config(ch), c));
            bench().verdict("  it leaves the channel off", number(ch), !Dac::enabled(ch));
            bench().verdict("  and the other channel's setting alone", number(ch), same(Dac::config(other), before));
            const Config d = on(Desk::edges[1].trigger);
            bench().verdict("  a second one replaces it", number(ch),
                            Dac::configure(ch, d) && same(Dac::config(ch), d));
            // On a running channel a mode, a trigger or an amplitude would be
            // ignored: configure() stops it first.
            (void)Dac::configure(ch, Config{});
            (void)Dac::enable(ch, true);
            bench().verdict("  a running channel is stopped and set", number(ch),
                            Dac::configure(ch, c) && !Dac::enabled(ch) && same(Dac::config(ch), c));
            (void)Dac::configure(ch, Config{});
            bench().verdict("  back to the default", number(ch), same(Dac::config(ch), Config{}));
        }

        // What the rules refuse, nothing written.
        const Config held = on(Desk::edges[0].trigger);
        (void)Dac::configure(0, held);
        const auto refused = [&](const Config& c) {
            return !Dac::config_valid(c) && !Dac::configure(0, c) && same(Dac::config(0), held);
        };
        Config c{};
        c.wave = Wave::noise;
        bench().verdict("refused: a wave with no trigger", refused(c));
        c = on(Trigger::software);
        c.dma = true;
        bench().verdict("refused: the DMA on the software trigger", refused(c));
        c = Config{};
        c.dma = true;
        c.trigger = Desk::edges[0].trigger;
        bench().verdict("refused: the DMA with no trigger", refused(c));
        c = waving(Wave::triangle, 16);
        bench().verdict("refused: an amplitude past the field", refused(c));
        c = on(Desk::absent);
        bench().verdict("refused: a trigger the part has not", refused(c));
        c = waving(static_cast<Wave>(3), 0);
        if constexpr (has_sawtooth) {
            c.mode = static_cast<decltype(c.mode)>(static_cast<uint32_t>(c.mode) | Regs::Mcr::sample_hold);
            bench().verdict("refused: the sawtooth in sample-and-hold", refused(c));
        } else {
            bench().verdict("refused: the sawtooth, which this version has not", refused(c));
        }
        if constexpr (has_modes) {
            c = Config{};
            c.mode = static_cast<decltype(c.mode)>(8);
            bench().verdict("refused: a mode past the field", refused(c));
            if constexpr (std::is_same_v<decltype(c.mode), DacV6Mode>) {
                c.mode = static_cast<decltype(c.mode)>(1);
                bench().verdict("refused: a mode this version reserves", refused(c));
            }
            if constexpr (!Chip::buffer) {
                c.mode = static_cast<decltype(c.mode)>(1);
                bench().verdict("refused: a buffer the converter has not", refused(c));
            }
        }
        if constexpr (has_rate) {
            c = held;
            c.dma_double = true;
            bench().verdict("refused: paired samples without the DMA", refused(c));
        }
        bench().verdict("refused: a channel the part has not",
                        !Dac::configure(channels, held) && !Dac::enable(channels, true) && !Dac::write(channels, 1) &&
                            !Dac::write_left(channels, 16) && !Dac::write8(channels, 1) && !Dac::trigger(channels) &&
                            !Dac::enabled(channels) && !Dac::wave(channels, Wave::none) && !Dac::stop_dma(channels) &&
                            !Dac::interrupts(channels, true) && !Dac::clear_underrun(channels) &&
                            !Dac::underrun(channels) && Dac::code(channels) == 0u && Dac::output(channels) == 0u &&
                            same(Dac::config(channels), Config{}));
        bench().verdict("  and the first channel's setting stands", same(Dac::config(0), held));
        (void)Dac::interrupts(0, true);
        bench().verdict("interrupts() arms the underrun's alone", Dac::config(0).underrun_interrupt);
        (void)Dac::interrupts(0, false);
        bench().verdict("  and disarms it", same(Dac::config(0), held));
        if constexpr (channels > 1u) {
            (void)Dac::configure(0, waving(Wave::noise, 5));
            (void)Dac::configure(1, waving(Wave::noise, 6));
            const bool one = Dac::wave(0, Wave::triangle) && same(Dac::config(0), waving(Wave::triangle, 5)) &&
                             same(Dac::config(1), waving(Wave::noise, 6));
            const bool two = Dac::wave(1, Wave::none) && same(Dac::config(0), waving(Wave::triangle, 5)) &&
                             same(Dac::config(1), waving(Wave::none, 6));
            bench().verdict("wave() changes its channel's wave and nothing else", one && two);
        }
        down();
    }

    // =========================================================================
    // c, d: the two registers of a channel
    // =========================================================================

    static void formats() {
        (void)up();
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const uint8_t other = static_cast<uint8_t>(1u - ch);
            bench().verdict("a plain channel runs", number(ch), start(ch, Config{}));
            const uint16_t still = Dac::output(other);
            bool right = true, left = true, eight = true;
            for (uint32_t i = 0; i < 8u; ++i) {
                const uint16_t v = static_cast<uint16_t>(Tools::word(i));
                right = right && converted(ch, v & 0xFFFu) == (v & 0xFFFu) && Dac::code(ch) == (v & 0xFFFu);
                (void)Dac::write_left(ch, v);   // the low four bits are no part of the code
                gap();
                left = left && Dac::output(ch) == v >> 4 && Dac::code(ch) == v >> 4;
                (void)Dac::write8(ch, static_cast<uint8_t>(v));
                gap();
                eight = eight && Dac::output(ch) == (v & 0xFFu) << 4 && Dac::code(ch) == (v & 0xFFu) << 4;
            }
            bench().verdict("twelve bits to the right", number(ch), right);
            bench().verdict("twelve bits to the left, the low four dropped", number(ch), left);
            bench().verdict("eight bits, the upper eight of the code", number(ch), eight);
            bench().verdict("the ends of the scale", number(ch),
                            converted(ch, 0) == 0u && converted(ch, 4095) == 4095u);
            bench().verdict("a code past 4095 is refused, the output still", number(ch),
                            !Dac::write(ch, 4096) && Dac::code(ch) == 4095u && Dac::output(ch) == 4095u);
            bench().verdict("the other channel never moved", number(ch), Dac::output(other) == still);
        }
        if constexpr (channels > 1u) {
            bool right = true, left = true, eight = true;
            for (uint32_t i = 0; i < 8u; ++i) {
                const uint16_t a = static_cast<uint16_t>(Tools::word(20u + i));
                const uint16_t b = static_cast<uint16_t>(Tools::word(40u + i));
                (void)Dac::write_dual(a & 0xFFFu, b & 0xFFFu);
                gap();
                right = right && Dac::output(0) == (a & 0xFFFu) && Dac::output(1) == (b & 0xFFFu);
                (void)Dac::write_dual_left(a, b);
                gap();
                left = left && Dac::output(0) == a >> 4 && Dac::output(1) == b >> 4;
                (void)Dac::write_dual8(static_cast<uint8_t>(a), static_cast<uint8_t>(b));
                gap();
                eight = eight && Dac::output(0) == (a & 0xFFu) << 4 && Dac::output(1) == (b & 0xFFu) << 4;
            }
            bench().verdict("both channels in one store, to the right", right);
            bench().verdict("both channels in one store, to the left", left);
            bench().verdict("both channels in one store, eight bits each", eight);
            const uint16_t a = Dac::output(0), b = Dac::output(1);
            bench().verdict("a pair with a code past 4095 is refused, either one",
                            !Dac::write_dual(4096, 0) && !Dac::write_dual(0, 4096) && Dac::output(0) == a &&
                                Dac::output(1) == b);
        } else {
            bench().verdict("one channel: a store for two is refused",
                            !Dac::write_dual(1, 1) && !Dac::write_dual_left(16, 16) && !Dac::write_dual8(1, 1));
        }
        down();
    }

    static void software() {
        (void)up();
        for (uint8_t ch = 0; ch < channels; ++ch) {
            bench().verdict("a channel on the software trigger runs", number(ch), start(ch, on(Trigger::software)));
            const uint16_t first = Dac::output(ch);
            bool held = true, taken = true;
            uint16_t last = first;
            for (uint32_t i = 0; i < 6u; ++i) {
                const uint16_t v = static_cast<uint16_t>(Tools::word(60u + i) & 0xFFFu);
                held = held && converted(ch, v) == last && Dac::code(ch) == v;
                taken = taken && fired(ch) == v;
                last = v;
            }
            bench().verdict("a write waits in the holding register", number(ch), held);
            bench().verdict("  and the trigger converts it", number(ch), taken);
            // "SWTRIG is reset by hardware once the DAC_DORx register has been
            // loaded": the bit reads 0 again.
            bench().equals("  the trigger register reads", static_cast<uint32_t>(Dac::regs().SWTRIGR), 0u);
            (void)Dac::stop_dma(ch);
        }
        if constexpr (channels > 1u) {
            (void)start(0, on(Trigger::software));
            (void)start(1, on(Trigger::software));
            (void)Dac::write_dual(0x111, 0x222);
            gap();
            const uint16_t was = Dac::output(1);
            const bool one = fired(0) == 0x111u && Dac::output(1) == was;
            bench().verdict("channel 1's trigger moves channel 1 alone", one);
            const bool two = fired(1) == 0x222u;
            bench().verdict("  and channel 2's then channel 2", two);
            (void)Dac::write_dual(0x333, 0x444);
            gap();
            Dac::trigger_both();
            gap();
            bench().verdict("trigger_both() moves both", Dac::output(0) == 0x333u && Dac::output(1) == 0x444u);
        }
        // The software's trigger does nothing on a channel that listens to
        // another source.
        (void)start(0, on(Desk::edges[0].trigger));
        const uint16_t before = Dac::output(0);
        (void)converted(0, static_cast<uint16_t>(before ^ 0x0FFu));
        bench().verdict("a channel on a hardware trigger ignores the software's", fired(0) == before);
        down();
    }

    // =========================================================================
    // e, f: what the block adds by itself
    // =========================================================================

    /// The manual's register, by its figure ("DAC LFSR register calculation
    /// algorithm"): twelve bits shifted to the right, the bit that enters at
    /// the top the sum of X0, X, X4 and X6, preloaded with 0xAAA. The figure
    /// that follows it shows 0xAAA and then 0xD55.
    static constexpr uint16_t lfsr(uint16_t v) {
        const uint16_t in = static_cast<uint16_t>((v ^ v >> 1 ^ v >> 4 ^ v >> 6) & 1u);
        return static_cast<uint16_t>(v >> 1 | in << 11);
    }
    static_assert(lfsr(0xAAA) == 0xD55);

    static void noise() {
        (void)up();
        for (uint8_t ch = 0; ch < channels; ++ch) {
            bench().verdict("a channel with the noise runs", number(ch), start(ch, waving(Wave::noise, 11)));
            (void)converted(ch, 0);
            uint16_t v = dac_lfsr_preload;
            uint32_t wrong = 0;
            for (uint32_t i = 0; i < 200u; ++i, v = lfsr(v)) {
                wrong += fired(ch) == v ? 0u : 1u;
            }
            bench().equals("steps off the shift register, of 200, from its preload", wrong, 0u);

            // The generator starts again when the wave is taken away, the
            // channel running all the while.
            (void)Dac::wave(ch, Wave::none);
            const bool plain = Dac::wave(ch) == Wave::none && fired(ch) == 0u;
            const bool again = Dac::wave(ch, Wave::noise) && Dac::wave(ch) == Wave::noise;
            bench().verdict("wave(none) leaves the level", number(ch), plain && Dac::enabled(ch));
            bench().verdict("  and the noise after it begins from the preload", number(ch),
                            again && fired(ch) == dac_lfsr_preload && fired(ch) == lfsr(dac_lfsr_preload));

            // The amplitude is a mask on the register, added to the level.
            for (const uint8_t code : {uint8_t{0}, uint8_t{3}, uint8_t{8}}) {
                (void)start(ch, waving(Wave::noise, code));
                (void)converted(ch, 1000);
                v = dac_lfsr_preload;
                wrong = 0;
                for (uint32_t i = 0; i < 40u; ++i, v = lfsr(v)) {
                    wrong += fired(ch) == 1000u + (v & dac_wave_amplitude(code)) ? 0u : 1u;
                }
                bench().equals("steps off 1000 plus the masked register, of 40", wrong, 0u);
            }

            // Over the top. The manual's "without overflow" is not so on an
            // STM32H562RG: the sum keeps its twelve low bits. On 4000 every
            // one of the 40 first values of the register is past 4095.
            (void)start(ch, waving(Wave::noise, 11));
            (void)converted(ch, 4000);
            v = dac_lfsr_preload;
            wrong = 0;
            uint16_t least = 0xFFFF, most = 0;
            for (uint32_t i = 0; i < 40u; ++i, v = lfsr(v)) {
                const uint16_t got = fired(ch);
                wrong += got == ((4000u + v) & 0xFFFu) ? 0u : 1u;
                least = got < least ? got : least;
                most = got > most ? got : most;
            }
            bench().equals("steps off 4000 plus the register, modulo 4096, of 40", wrong, 0u);
            say("  the least ", least, ", the greatest ", most);

            // The triangle's sum has the same words in the manual and no
            // measure: it is printed. Counter 95 is the top, 96 is past it.
            (void)start(ch, waving(Wave::triangle, 7));
            (void)converted(ch, 4000);
            for (uint32_t i = 0; i < 95u; ++i) {
                (void)fired(ch);
            }
            const uint16_t top = fired(ch);
            say("  a triangle on 4000, not judged: after ", top, " comes ", fired(ch));
            (void)Dac::stop_dma(ch);
        }
        down();
    }

    static void triangle() {
        (void)up();
        for (uint8_t ch = 0; ch < channels; ++ch) {
            for (const uint8_t code : {uint8_t{0}, uint8_t{4}, uint8_t{7}}) {
                const uint32_t peak = dac_wave_amplitude(code);
                (void)start(ch, waving(Wave::triangle, code));
                (void)converted(ch, 1000);
                // From 0 to the peak and back by single steps, neither end
                // twice: 2 x peak triggers a period. Two of them and a bit.
                uint32_t wrong = 0;
                for (uint32_t i = 0; i < 4u * peak + 3u; ++i) {
                    const uint32_t at = i % (2u * peak);
                    wrong += fired(ch) == 1000u + (at <= peak ? at : 2u * peak - at) ? 0u : 1u;
                }
                say("peak ", peak, number(ch));
                bench().equals("  steps off the triangle", wrong, 0u);
            }
            // The level moves under a running wave, and the wave starts again
            // from its foot when it is taken away.
            (void)converted(ch, 2000);
            (void)Dac::wave(ch, Wave::none);
            const bool level = fired(ch) == 2000u;
            (void)Dac::wave(ch, Wave::triangle);
            bench().verdict("a new level under it, and the foot again after wave(none)", number(ch),
                            level && fired(ch) == 2000u && fired(ch) == 2001u);
            (void)Dac::configure(ch, Config{});
            bench().verdict("a wave asked of a channel with no trigger is refused", number(ch),
                            !Dac::wave(ch, Wave::triangle) && Dac::wave(ch) == Wave::none);
        }
        down();
    }

    // =========================================================================
    // g to k: hardware triggers and the DMA
    // =========================================================================

    static void hardware() {
        if constexpr (!fires) {
            no_edges();
        } else {
            (void)up();
            uint16_t code = 100;
            for (const auto& e : Desk::edges) {
                for (uint8_t ch = 0; ch < channels; ++ch) {
                    const uint8_t other = static_cast<uint8_t>(1u - ch);
                    const bool armed = e.arm() && start(ch, on(e.trigger));
                    // The other channel on another trigger, so a wrong code shows.
                    if (channels > 1u) {
                        (void)start(other, on(Trigger::software));
                        (void)converted(other, 77);
                    }
                    code = static_cast<uint16_t>(code + 111u);
                    const uint16_t before = Dac::output(ch);
                    const uint16_t aside = Dac::output(other);
                    const uint16_t held = converted(ch, code);
                    e.fire();
                    served();
                    const uint16_t after = Dac::output(ch);
                    bench().verdict(e.name, number(ch), armed && held == before && after == code &&
                                                            Dac::output(other) == aside);
                }
                e.drop();
            }
            down();
        }
    }

    static constexpr uint32_t samples = 8;
    /// Codes a glance tells apart, inside the buffered output's range.
    static inline uint32_t table_[samples] = {500, 940, 1380, 1820, 2260, 2700, 3140, 3580};
    static constexpr bool loops = requires { Chip::stream_level; };

    /// Channel ch playing the table, not yet triggered: the last sample is in
    /// the holding register.
    template <uint8_t ch>
    static bool play(Config c) {
        using Engine = typename Desk::template Engine<ch>;
        c.dma = true;
        bool ok = Dac::configure(ch, c);
        if constexpr (loops) {
            ok = ok && Dac::template claim_stream<ch, Engine>(table_);
        } else {
            Desk::template arm<ch>(Dac::data_address_12r(ch));
            (void)Dac::write(ch, static_cast<uint16_t>(table_[samples - 1u]));
        }
        ok = ok && Dac::enable(ch, true);
        pause(us(10));
        return ok && Desk::template start<ch>(table_, samples);
    }
    /// How many edges in a row convert the table in order, the last sample
    /// first, over two laps and one more where the engine goes round, and
    /// over the one lap it plays where it does not.
    /// `early`: the engine has moved the first sample already, so that one
    /// comes first and the rest after it.
    static constexpr uint32_t edges_judged = loops ? 2u * samples + 3u : samples + 1u;
    static uint32_t follow(uint8_t ch, bool early = false) {
        uint32_t right = 0;
        for (uint32_t i = 0; i < edges_judged; ++i) {
            Desk::edges[0].fire();
            served();
            right += Dac::output(ch) == table_[(i + (early ? 0u : samples - 1u)) % samples] ? 1u : 0u;
        }
        return right;
    }

    template <uint8_t ch>
    static void stream_of() {
        if constexpr (!has_engine<ch>) {
            bench().skip("no DMA engine on this desk");
        } else {
            bench().verdict("a channel set for the DMA, its engine armed and started", number(ch),
                            play<ch>(on(Desk::edges[0].trigger)));
            served();
            bench().equals("nothing converted before the first edge: the holding register",
                           Dac::code(ch), table_[samples - 1u]);
            bench().equals("edges that converted the next sample", follow(ch), edges_judged);
            // The holding register is refilled after each: the sample to come.
            bench().verdict("no underrun", number(ch), !Dac::underrun(ch));
            Desk::template Engine<ch>::stop();
            if constexpr (loops) {
                (void)Dac::configure(ch, on(Desk::edges[0].trigger));
                bench().verdict("refused: a stream for a channel not set for the DMA", number(ch),
                                !Dac::template claim_stream<ch, typename Desk::template Engine<ch>>(table_));
                Config c = on(Desk::edges[0].trigger);
                c.dma = true;
                (void)start(ch, c);
                bench().verdict("refused: a stream for a channel that runs", number(ch),
                                !Dac::template claim_stream<ch, typename Desk::template Engine<ch>>(table_));
            }
            (void)Dac::stop_dma(ch);
        }
    }

    static void stream() {
        if constexpr (!fires) {
            no_edges();
        } else {
            (void)up();
            const bool armed = Desk::edges[0].arm();
            bench().verdict("the edge's source is ready", armed);
            stream_of<0>();
            if constexpr (channels > 1u) {
                stream_of<1>();
            }
            Desk::edges[0].drop();
            down();
        }
    }

    template <uint8_t ch>
    static void underrun_of() {
        const uint8_t other = static_cast<uint8_t>(1u - ch);
        Config c = on(Desk::edges[0].trigger);
        c.dma = true;
        // Nobody answers: the first edge converts and asks, the second finds
        // the request standing. "The DAC channelx continues to convert old
        // data."
        (void)start(ch, c);
        (void)Dac::write(ch, 1234);
        gap();
        Desk::edges[0].fire();
        served();
        const bool one = !Dac::underrun(ch) && Dac::output(ch) == 1234u;
        Desk::edges[0].fire();
        served();
        bench().verdict("one edge unanswered is no underrun", number(ch), one);
        bench().verdict("  the second is, on this channel alone", number(ch),
                        Dac::underrun(ch) && (channels < 2u || !Dac::underrun(other)));
        bench().equals("  the old sample is still converted", Dac::output(ch), 1234u);
        bench().verdict("  the flag is taken back by a write of it", number(ch),
                        Dac::clear_underrun(ch) && !Dac::underrun(ch));

        // With the interrupt on, each edge from the second is one.
        (void)fresh();
        calls_ = 0;
        seen_ = 0;
        strangers_ = 0;
        c.underrun_interrupt = true;
        (void)start(ch, c);
        Desk::enable(Dac::irq());
        for (uint32_t i = 0; i < 6u; ++i) {
            Desk::edges[0].fire();
            served();
        }
        bench().equals("interrupts of six unanswered edges", calls_, 5u);
        bench().equals("  what isr() returned", seen_, Flag::underrun(ch));
        bench().equals("  entries that were not the converter's", strangers_, 0u);
        bench().verdict("  the flag is down behind it", number(ch), !Dac::underrun(ch));
        // Disarmed, the flag stands and nobody comes.
        (void)Dac::interrupts(ch, false);
        Desk::edges[0].fire();
        served();
        bench().verdict("  disarmed: the flag stands, no interrupt", number(ch), Dac::underrun(ch) && calls_ == 5u);
        bench().verdict("stop_dma(): off, no requests, the flag taken back", number(ch),
                        Dac::stop_dma(ch) && !Dac::enabled(ch) && !Dac::config(ch).dma && !Dac::underrun(ch));
        Desk::disable(Dac::irq());

        // The way back, on a channel that was playing.
        if constexpr (has_engine<ch>) {
            using Engine = typename Desk::template Engine<ch>;
            (void)fresh();
            const bool played = play<ch>(on(Desk::edges[0].trigger));
            Desk::edges[0].fire();
            served();
            Engine::stop();
            Desk::edges[0].fire();
            served();
            Desk::edges[0].fire();
            served();
            bench().verdict("a stream whose engine is taken away underruns", number(ch), played && Dac::underrun(ch));
            (void)Dac::stop_dma(ch);
            if constexpr (!has_modes) {
                // Version 2 keeps the request through that, and the engine
                // would answer it before the first edge. The errata's way
                // out: the gate closed, then everything set up again.
                Dac::release();
                (void)up();
            }
            const bool back = play<ch>(on(Desk::edges[0].trigger));
            served();
            // The manuals of the later versions do not say whether clearing
            // DMAEN withdraws the request. Where it stood, the engine has
            // answered it by now and the first sample waits in the holding
            // register in the place of the last.
            const bool stood = loops && has_modes && Dac::code(ch) == table_[0];
            const uint32_t right = follow(ch, stood);
            bench().verdict("  and starts again, every sample in its turn", number(ch),
                            back && right == edges_judged && !Dac::underrun(ch));
            if constexpr (has_modes) {
                say(stood ? "the request stood: the first sample was taken before the first edge"
                          : "the request was withdrawn: the first sample was taken at the first edge");
            }
            Engine::stop();
            (void)Dac::stop_dma(ch);
        }
    }

    static void underrun() {
        if constexpr (!fires) {
            no_edges();
        } else {
            (void)up();
            bench().verdict("the edge's source is ready", Desk::edges[0].arm());
            underrun_of<0>();
            if constexpr (channels > 1u) {
                (void)fresh();
                underrun_of<1>();
                // Both at once, and one flag taken back at a time.
                (void)fresh();
                Config c = on(Desk::edges[0].trigger);
                c.dma = true;
                (void)start(0, c);
                (void)start(1, c);
                const auto both = [] {
                    for (uint32_t i = 0; i < 2u; ++i) {
                        Desk::edges[0].fire();
                        served();
                    }
                    return Dac::underrun(0) && Dac::underrun(1);
                };
                const bool first = both() && Dac::clear_underrun(0) && !Dac::underrun(0) && Dac::underrun(1);
                const bool second = both() && Dac::clear_underrun(1) && Dac::underrun(0) && !Dac::underrun(1);
                bench().verdict("both channels underrun, and each flag is taken back alone", first && second);
                const bool raised = both();
                Dac::clear_flags(0xFFFF'FFFFu);
                bench().verdict("  clear_flags() takes back the two", raised && !Dac::underrun(0) && !Dac::underrun(1));
            }
            Desk::edges[0].drop();
            down();
        }
    }

    /// A stream with nobody stepping it: 10 us an edge for 20 ms.
    static void paced() {
        if constexpr (!fires) {
            no_edges();
        } else if constexpr (!has_engine<0> || !loops) {
            bench().skip("no loop engine on this desk");
        } else {
            using Engine = typename Desk::template Engine<0>;
            (void)up();
            const bool armed = Desk::edges[0].arm();
            bench().verdict("the stream is ready", armed && play<0>(on(Desk::edges[0].trigger)));
            Desk::edges[0].fire();   // the output is the table's from here on
            served();
            uint32_t seen = 0, strange = 0;
            const uint32_t period = us(10);
            Desk::pace(period);
            const uint32_t t0 = Desk::cycles();
            while (Desk::cycles() - t0 < 2'000u * period) {
                const uint16_t v = Dac::output(0);
                bool known = false;
                for (uint32_t i = 0; i < samples; ++i) {
                    if (v == table_[i]) {
                        seen |= 1u << i;
                        known = true;
                    }
                }
                strange += known ? 0u : 1u;
                Desk::idle();
            }
            const bool under = Dac::underrun(0);
            Desk::pace(0);
            served();
            bench().equals("looks at the output that found no sample of the table", strange, 0u);
            bench().equals("the samples seen, a bit each", seen, (1u << samples) - 1u);
            bench().verdict("no underrun at 100 kHz", !under);
            Engine::stop();
            Desk::edges[0].drop();
            down();
        }
    }

    static void paired() {
        if constexpr (!has_rate) {
            bench().skip("this version has no paired samples");
        } else if constexpr (!fires) {
            no_edges();
        } else {
            (void)up();
            bench().verdict("the edge's source is ready", Desk::edges[0].arm());
            for (uint8_t ch = 0; ch < channels; ++ch) {
                Config c = on(Desk::edges[0].trigger);
                c.dma = true;
                c.dma_double = true;
                (void)start(ch, c);
                (void)Dac::write_double(ch, 0x123, 0xABC);
                gap();
                // The first edge takes both out of the holding registers and
                // converts the first, the second converts the second; one
                // request for the two, so the second edge underruns nothing.
                Desk::edges[0].fire();
                served();
                const uint32_t dor1 = ch == 0u ? Dac::regs().DOR1 : Dac::regs().DOR2;
                const bool first = !Dac::output_is_b(ch) && dor1 == 0x0ABC'0123u && Dac::output(ch) == 0x123u;
                Desk::edges[0].fire();
                served();
                const bool second = Dac::output_is_b(ch);
                bench().verdict("the first of a pair, then the second", number(ch), first && second);
                bench().verdict("  one request for the two: no underrun", number(ch), !Dac::underrun(ch));
                Desk::edges[0].fire();
                served();
                const bool under = Dac::underrun(ch), b_again = Dac::output_is_b(ch);
                bench().verdict("  the third edge finds it unanswered", number(ch), under);
                // "The DAC channelx continues to convert old data": which of
                // the two the manual does not say.
                say("  and converts the ", b_again ? "second" : "first", " of the old pair");
                bench().verdict("  a pair past 4095 is refused", number(ch),
                                !Dac::write_double(ch, 4096, 0) && !Dac::write_double(ch, 0, 4096));
                (void)Dac::stop_dma(ch);
            }
            Desk::edges[0].drop();
            down();
        }
    }

    // =========================================================================
    // l to p: what the later versions add
    // =========================================================================

    static void signed_samples() {
        if constexpr (!has_rate) {
            bench().skip("this version has no signed samples");
        } else {
            (void)up();
            for (uint8_t ch = 0; ch < channels; ++ch) {
                Config c{};
                c.signed_format = true;
                (void)start(ch, c);
                // Two's complement in twelve bits: -2048 is the bottom of the
                // scale, 0 its middle, 2047 its top.
                bench().verdict("-2048, -1, 0 and 2047 on the scale", number(ch),
                                converted(ch, 0x800) == 0u && converted(ch, 0xFFF) == 2047u &&
                                    converted(ch, 0) == 2048u && converted(ch, 0x7FF) == 4095u);
                (void)Dac::write_left(ch, 0x8000);
                gap();
                bench().equals("a sixteen-bit sample, -32768", Dac::output(ch), 0u);
            }
            down();
        }
    }

    static void trimming() {
        if constexpr (!has_modes) {
            bench().skip("this version has no trimming");
        } else if constexpr (!Chip::buffer) {
            (void)up();
            bench().verdict("a converter without the buffer has nothing to trim",
                            !Dac::calibration_mode(0, true) && !Dac::calibrate(Desk::clock, 0) && !Dac::calibrating(0));
            down();
        } else {
            (void)up();
            for (uint8_t ch = 0; ch < channels; ++ch) {
                (void)Dac::configure(ch, Config{});
                const uint8_t factory = Dac::trim(ch);
                const uint32_t t0 = Desk::cycles();
                const std::optional<uint8_t> found = Dac::calibrate(Desk::clock, ch);
                const uint32_t spent = Desk::cycles() - t0;
                bench().verdict("the trimming runs and leaves its mode", number(ch),
                                found.has_value() && !Dac::calibrating(ch) && Dac::trim(ch) == *found);
                if (!found) {
                    continue;
                }
                // At 0 the comparison was up from the first code, at 31 it
                // may never have come up: neither shows it change.
                (void)bench().within("  the trim at which the comparison turned", *found, 1u, 30u);
                say("the factory's trim ", factory, ", found here ", *found);
                // A code's comparison stands tTRIM after the write.
                bench().at_least("  each code was given its time: cycles", spent,
                                 (*found + 1u) * us(Dac::trim_settle_us));

                // The comparison by hand, away from its threshold by two
                // codes, for noise makes the two beside it either.
                const auto flag_at = [&](uint8_t code) {
                    (void)Dac::set_trim(ch, code);
                    pause(us(2u * Dac::trim_settle_us));
                    return Dac::calibration_flag(ch);
                };
                bench().verdict("calibration_mode() is taken", number(ch),
                                Dac::calibration_mode(ch, true) && Dac::calibrating(ch));
                bench().verdict("  a channel being trimmed cannot be enabled", number(ch),
                                !Dac::enable(ch, true) && !Dac::enabled(ch));
                if (*found >= 2u && *found <= 29u) {
                    bench().verdict("  the flag is down two codes below, up two codes above", number(ch),
                                    !flag_at(static_cast<uint8_t>(*found - 2u)) &&
                                        flag_at(static_cast<uint8_t>(*found + 2u)));
                } else {
                    say("  the threshold is too near an end of the trim to look two codes beside it");
                }
                bench().verdict("  and the mode left", number(ch),
                                Dac::calibration_mode(ch, false) && !Dac::calibrating(ch));

                bench().verdict("refused: a trim past the field", number(ch), !Dac::set_trim(ch, 32));
                bench().verdict("the factory's trim put back", number(ch),
                                Dac::set_trim(ch, factory) && Dac::trim(ch) == factory);
                if constexpr (channels > 1u) {
                    const uint8_t other = static_cast<uint8_t>(1u - ch);
                    const uint8_t was = Dac::trim(other);
                    const bool set = Dac::set_trim(other, 21) && Dac::set_trim(ch, 10) && Dac::set_trim(ch, factory);
                    bench().verdict("  the other channel's never moved by it", number(ch),
                                    set && Dac::trim(other) == 21u && Dac::trim(ch) == factory);
                    (void)Dac::set_trim(other, was);
                }
                (void)Dac::enable(ch, true);
                bench().verdict("refused: on an enabled channel", number(ch),
                                !Dac::calibration_mode(ch, true) && !Dac::calibrate(Desk::clock, ch) &&
                                    Dac::enabled(ch));
                Config c{};
                c.mode = static_cast<decltype(c.mode)>(Regs::Mcr::unbuffered);
                (void)Dac::configure(ch, c);
                bench().verdict("refused: in a mode without the buffer", number(ch),
                                !Dac::calibration_mode(ch, true) && !Dac::calibrate(Desk::clock, ch) &&
                                    !Dac::calibrating(ch) && Dac::trim(ch) == factory);
            }
            bench().verdict("refused: a channel the part has not",
                            !Dac::calibration_mode(channels, true) && !Dac::calibrate(Desk::clock, channels) &&
                                !Dac::set_trim(channels, 1) && Dac::trim(channels) == 0u &&
                                !Dac::calibration_flag(channels));
            down();
        }
    }

    static void sample_hold() {
        if constexpr (!has_modes) {
            bench().skip("this version has no sample-and-hold");
        } else {
            const uint32_t slow = Desk::slow_period();
            if (slow == 0u) {
                bench().skip("no slow clock on this desk");
                return;
            }
            (void)up();
            auto& r = Dac::regs();
            for (uint8_t ch = 0; ch < channels; ++ch) {
                Config c{};
                c.mode = static_cast<decltype(c.mode)>(static_cast<uint32_t>(c.mode) | Regs::Mcr::sample_hold);
                const uint8_t sh = ch == 0u ? 0u : 16u;
                const uint32_t others = ~(0xFFFFu << sh);
                const uint32_t hold_other = r.SHHR & others, refresh_other = r.SHRR & others;
                // BWST is "systematically set just after sample and hold mode
                // enable": at the channel's EN or already here, at the write
                // of the mode, which no manual says. While it stands no
                // sample time is taken, so it is waited for: "about 3 LSI/LSE
                // periods", so four, and the loop's own turn.
                const uint32_t crossing = 4u * slow + us(20);
                const bool set = Dac::configure(ch, c);
                pause(us(2));
                const bool stood = Dac::busy(ch);
                const bool let_go = wait([&] { return !Dac::busy(ch); }, crossing);
                const bool taken = Dac::sample_hold(ch, 1000, 777, 201);
                const bool crossed = wait([&] { return !Dac::busy(ch); }, crossing);
                bench().verdict("a sample-and-hold mode is taken", number(ch), set);
                say("  BWST ", stood ? "stood after the write of the mode" : "was down after the write of the mode");
                bench().verdict("  and it is down within four slow periods", number(ch), let_go);
                bench().verdict("  its three times", number(ch), taken);
                bench().verdict("  the sample time crosses within four slow periods", number(ch), crossed);
                bench().equals("  sample", static_cast<uint32_t>(ch == 0u ? r.SHSR1 : r.SHSR2), 1000u);
                bench().equals("  hold", static_cast<uint32_t>(r.SHHR), hold_other | 777u << sh);
                bench().equals("  refresh", static_cast<uint32_t>(r.SHRR), refresh_other | 201u << sh);
                // A second set shares no bit with the first, so one left
                // behind shows.
                const bool replaced = Dac::sample_hold(ch, 23, 246, 54) &&
                                      wait([&] { return !Dac::busy(ch); }, crossing) &&
                                      (ch == 0u ? r.SHSR1 : r.SHSR2) == 23u && r.SHHR == (hold_other | 246u << sh) &&
                                      r.SHRR == (refresh_other | 54u << sh);
                bench().verdict("  a second set replaces the first", number(ch), replaced);
                bench().verdict("  refused: a time past its field, or none", number(ch),
                                !Dac::sample_hold(ch, 1024, 1, 1) && !Dac::sample_hold(ch, 1, 1024, 1) &&
                                    !Dac::sample_hold(ch, 1, 0, 1) && !Dac::sample_hold(ch, 1, 1, 0));
                const bool ran = Dac::enable(ch, true);
                pause(us(10));
                bench().verdict("  the output register follows as in any mode", number(ch),
                                ran && converted(ch, 2500) == 2500u);
                bench().verdict("  refused: on an enabled channel", number(ch),
                                !Dac::sample_hold(ch, 1, 1, 1) && (r.SHHR >> sh & 0xFFFFu) == 246u);
                (void)Dac::enable(ch, false);
            }
            bench().verdict("refused: a channel the part has not",
                            !Dac::sample_hold(channels, 1, 1, 1) && !Dac::busy(channels));
            down();
        }
    }

    static void on_off() {
        (void)up();
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const uint8_t other = static_cast<uint8_t>(1u - ch);
            (void)Dac::configure(ch, Config{});
            // The digital half works with the channel off: a value may be in
            // place before the output is on.
            bench().equals("a value converted with the channel off", converted(ch, 321), 321u);
            const uint32_t t0 = Desk::cycles();
            const bool on = Dac::enable(ch, true);
            const uint32_t took = Desk::cycles() - t0;
            bench().verdict("enable()", number(ch), on && Dac::enabled(ch));
            bench().verdict("  this channel alone", number(ch), channels < 2u || !Dac::enabled(other));
            if constexpr (has_rate) {
                bench().verdict("  it returned with the ready flag up", number(ch), Dac::ready(ch));
                say("the output was ready after ", took, " cycles of this core");
            } else {
                say("enable() returned after ", took, " cycles of this core; the wake-up is the caller's");
            }
            bench().equals("  the value is still there", Dac::output(ch), 321u);
            bench().verdict("  and off again", number(ch), Dac::enable(ch, false) && !Dac::enabled(ch));
            if constexpr (has_rate) {
                // The manuals give its fall no time.
                (void)wait([&] { return !Dac::ready(ch); }, us(100));
                (void)Dac::enable(ch, true);
                (void)wait([&] { return Dac::ready(ch); }, us(100));
                pause(us(10));
                const uint32_t t1 = Desk::cycles();
                (void)Dac::configure(ch, Config{});
                const uint32_t t2 = Desk::cycles();
                const bool fell = wait([&] { return !Dac::ready(ch); }, us(100));
                const uint32_t t3 = Desk::cycles();
                if (fell) {
                    say("a running channel set again: configure() took ", t2 - t1, " cycles of this core, and the flag",
                        " was seen down ", t3 - t2, " after it");
                } else {
                    say("a running channel set again: the ready flag is still up after 100 us");
                }
                // Stopped and started in one breath, the flag of the life before
                // may still be up, and falls later: what enable() returns at is
                // the new one, which stays. The time it is looked at is past
                // both: on an STM32H562RG the fall comes within 30 cycles and
                // the rise 66 after the enable.
                (void)Dac::enable(ch, true);
                (void)wait([&] { return Dac::ready(ch); }, us(100));
                pause(us(10));
                (void)Dac::configure(ch, Config{});
                bool stands = Dac::enable(ch, true);
                const uint32_t t4 = Desk::cycles();
                do {
                    stands = Dac::ready(ch) && stands;
                } while (Desk::cycles() - t4 < us(2) + 1000u);
                bench().verdict("  enabled straight after a stop, it returns at a flag that stays", number(ch), stands);
                (void)Dac::configure(ch, Config{});
            }
            (void)Dac::enable(ch, true, 0);
            bench().verdict("enable() with no patience leaves the channel on", number(ch), Dac::enabled(ch));
            if constexpr (has_rate) {
                (void)wait([&] { return Dac::ready(ch); }, us(100));
            }
            (void)Dac::enable(ch, false);
        }
        if constexpr (channels > 1u) {
            (void)Dac::enable(0, true);
            (void)Dac::enable(1, true);
            const bool first = Dac::enable(0, false) && !Dac::enabled(0) && Dac::enabled(1);
            (void)Dac::enable(0, true);
            const bool second = Dac::enable(1, false) && Dac::enabled(0) && !Dac::enabled(1);
            bench().verdict("both on: each goes off alone", first && second);
        }
        down();
    }

    static void sawtooth() {
        if constexpr (!has_sawtooth) {
            bench().skip("this version has no sawtooth");
        } else {
            (void)up();
            const auto stepped = [](uint8_t ch) {
                (void)Dac::step(ch);
                gap();
                return Dac::output(ch);
            };
            for (uint8_t ch = 0; ch < channels; ++ch) {
                bench().verdict("a channel with the sawtooth runs", number(ch), start(ch, waving(Wave::sawtooth, 0)));
                bench().verdict("  its ramp is taken", number(ch),
                                Dac::sawtooth(ch, {.start = 1000, .slope = 40, .rising = true}));
                // The manual fills the counter's twelve upper bits from
                // `start` in one sentence and the twelve lower ones in
                // another, so where the ramp begins is printed. The slope is
                // 40 sixteenths, 2.5 codes a step, and is judged from there.
                const uint32_t foot = fired(ch);
                say("a start of 1000 is ", foot, " in the output register");
                uint32_t wrong = 0;
                for (uint32_t i = 1; i <= 40u; ++i) {
                    const uint32_t want = foot + i * 40u / 16u;
                    const uint32_t got = stepped(ch);
                    // A foot with a fraction, if that is what it has, rounds
                    // a step either way.
                    wrong += got == want || got == want + 1u ? 0u : 1u;
                }
                bench().equals("steps off the rising ramp, of 40", wrong, 0u);
                bench().equals("  the restart puts it back", fired(ch), foot);
                (void)Dac::sawtooth(ch, {.start = 1000, .slope = 0x4000, .rising = true});
                (void)fired(ch);
                for (uint32_t i = 0; i < 5u; ++i) {
                    (void)stepped(ch);
                }
                bench().equals("  it stops at the top", stepped(ch), 4095u);
                (void)Dac::sawtooth(ch, {.start = 3000, .slope = 0x4000, .rising = false});
                (void)fired(ch);
                const uint32_t high = Dac::output(ch);
                bench().verdict("  a falling one goes down", number(ch), stepped(ch) < high);
                for (uint32_t i = 0; i < 5u; ++i) {
                    (void)stepped(ch);
                }
                bench().equals("  and stops at the bottom", stepped(ch), 0u);
                bench().verdict("  refused: a start past 4095", number(ch), !Dac::sawtooth(ch, {.start = 4096}));
                (void)Dac::stop_dma(ch);
            }
            if constexpr (channels > 1u) {
                // One channel's steps are its own.
                (void)start(0, waving(Wave::sawtooth, 0));
                (void)start(1, waving(Wave::sawtooth, 0));
                (void)Dac::sawtooth(0, {.start = 500, .slope = 16, .rising = true});
                (void)Dac::sawtooth(1, {.start = 900, .slope = 160, .rising = true});
                Dac::trigger_both();
                gap();
                const uint16_t a = Dac::output(0), b = Dac::output(1);
                (void)stepped(0);
                const bool one = Dac::output(0) == a + 1u && Dac::output(1) == b;
                (void)stepped(1);
                bench().verdict("each channel its own ramp and its own step",
                                one && Dac::output(0) == a + 1u && Dac::output(1) == b + 10u);
            }
            // The two triggers from a timer, where the desk makes them.
            if constexpr (fires && requires { Desk::step_edge; }) {
                (void)start(0, waving(Wave::sawtooth, 0));
                const bool set = Desk::edges[0].arm() && Desk::step_edge.arm() &&
                                 Dac::sawtooth(0, {.start = 700, .slope = 32, .rising = true,
                                                   .restart = Desk::edges[0].trigger, .step = Desk::step_edge.trigger});
                Desk::edges[0].fire();
                gap();
                const uint16_t foot = Dac::output(0);
                Desk::step_edge.fire();
                gap();
                Desk::step_edge.fire();
                gap();
                const uint16_t top = Dac::output(0);
                Desk::edges[0].fire();
                gap();
                bench().verdict("a timer steps it and another restarts it",
                                set && top == foot + 4u && Dac::output(0) == foot);
                (void)fired(0);
                (void)stepped(0);
                bench().equals("  and the software's triggers then do nothing", Dac::output(0), foot);
                bench().verdict("  refused: a trigger the part has not",
                                !Dac::sawtooth(0, {.restart = Desk::absent}) &&
                                    !Dac::sawtooth(0, {.step = Desk::absent_step}));
                if constexpr (channels > 1u) {
                    // The two halves of STMODR: one channel's triggers set,
                    // then replaced by the software's, code 0, the other's
                    // standing.
                    const auto& r = Dac::regs();
                    const uint32_t one = r.STMODR;
                    const typename detail::DacWords<Chip>::Sawtooth timed{
                        .start = 1, .slope = 1, .restart = Desk::edges[0].trigger, .step = Desk::step_edge.trigger};
                    const bool both = Dac::sawtooth(1, timed) && r.STMODR == (one | one << 16) && one != 0u;
                    const bool second = Dac::sawtooth(1, {.start = 1}) && r.STMODR == one;
                    const bool first =
                        Dac::sawtooth(1, timed) && Dac::sawtooth(0, {.start = 1}) && r.STMODR == one << 16;
                    bench().verdict("  each channel's triggers are its own, and replaced whole",
                                    both && second && first);
                }
                Desk::step_edge.drop();
                Desk::edges[0].drop();
            } else {
                bench().skip("no timer on this desk for the ramp's triggers");
            }
            down();
        }
    }

    // =========================================================================
    // v: the voltage
    // =========================================================================

    static const char* load(uint8_t ch) {
        if constexpr (requires { Desk::load(ch); }) {
            return Desk::load(ch);
        } else {
            return nullptr;
        }
    }

    static void levels() {
        if constexpr (Chip::pads == 0u) {
            bench().skip("this converter reaches no pad");
        } else if constexpr (!Desk::reads_pads) {
            bench().skip("no ADC on this desk to read the pads");
        } else {
            (void)up();
            const auto distance = [](uint8_t ch, uint32_t code) {
                const uint32_t got = Desk::level(ch);
                return got > code ? got - code : code - got;
            };
            for (uint8_t ch = 0; ch < Chip::pads; ++ch) {
                if (load(ch) != nullptr) {
                    say("the pad carries ", load(ch));
                    bench().skip("a loaded pad's level");
                    continue;
                }
                // Buffered, over the codes that stay 0.2 V from both rails
                // from a VREF+ of 2.8 V up: 293 to 3802. A code goes in before
                // the mode: ES0418 2.7.1.
                Config c{};
                (void)Dac::write(ch, 300);
                (void)start(ch, c);
                uint32_t worst = 0;
                for (uint16_t code = 300; code <= 3800; code = static_cast<uint16_t>(code + 250u)) {
                    (void)Dac::write(ch, code);
                    pause(us(20));
                    const uint32_t d = distance(ch, code);
                    worst = d > worst ? d : worst;
                }
                bench().at_most("buffered: the worst distance from the code", worst, Desk::level_buffered, "codes");

                if constexpr (has_modes) {
                    c.mode = static_cast<decltype(c.mode)>(Regs::Mcr::unbuffered);
                } else {
                    c.buffered = false;
                }
                (void)start(ch, c);
                worst = 0;
                for (uint16_t code = 64; code <= 4032; code = static_cast<uint16_t>(code + 248u)) {
                    (void)Dac::write(ch, code);
                    pause(us(20));
                    const uint32_t d = distance(ch, code);
                    worst = d > worst ? d : worst;
                }
                bench().at_most("unbuffered, nearly rail to rail", worst, Desk::level_unbuffered, "codes");
                (void)Dac::enable(ch, false);
            }
            if (Chip::pads > 1u && load(0) == nullptr && load(1) == nullptr) {
                // Each channel on its own pad: far apart, then exchanged.
                (void)start(0, Config{});
                (void)start(1, Config{});
                (void)Dac::write_dual(800, 3200);
                pause(us(20));
                const bool one = distance(0, 800) <= Desk::level_buffered && distance(1, 3200) <= Desk::level_buffered;
                (void)Dac::write_dual(3200, 800);
                pause(us(20));
                bench().verdict("two channels, each its own pad",
                                one && distance(0, 3200) <= Desk::level_buffered &&
                                    distance(1, 800) <= Desk::level_buffered);
            }
            down();
        }
    }
};

} // namespace brio

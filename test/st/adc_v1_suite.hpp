/*
 * adc_v1_suite.hpp
 *
 * The test suite of ST's ADC, version 1 (brio/st/adc_v1.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's (RM0090
 * chapter 13) and the registers' (brio/st/regs/adc_v1.hpp), and it judges
 * nothing else: not the core that runs it, not its compiler, not the
 * family's other drivers.
 *
 * WHAT IS CONVERTED. The internal reference and the temperature sensor, which
 * every chip has, and two pads, where the desk has a source of known
 * voltages on them. The internal ones are measured once, on their own, and
 * the letters then look for the same counts by other roads: another rank,
 * another group, a ring. The pads are judged against the source.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (AdcV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint32_t ceiling = ...;     // the most ADCCLK may be at this supply
 *         static constexpr AdcV1Limits supply{...}, celsius{...}, battery{...};   // letter d's, in
 *                                            // millivolts and hundredths of a degree
 *
 *         static constexpr bool source = true;                     // known voltages on two pads,
 *         static constexpr Chip::PinSel pad_a{...}, pad_b{...};    // inputs of converters 1 and 2
 *         static constexpr Chip::PinSel pad_third{};               // an input of converter 3 joined to
 *                                                                  // pad_a, or none
 *         static bool source_on();
 *         static void source_set(uint8_t which, uint16_t code);    // 4096ths of VREF+, settled at return
 *         static void source_off();
 *         static constexpr uint32_t source_error = 46;             // counts, the converter's error in it
 *         static constexpr uint32_t repeat = 5;                    // two readings of one voltage
 *
 *         static constexpr bool paced = true;                      // a timer for the hardware triggers,
 *         static constexpr Chip::Trigger trigger = ...;            // the signal pace() makes, as each
 *         static constexpr Chip::InjectedTrigger injected_trigger = ...;   // group names it
 *         static void pace(uint32_t period, uint32_t high);        // core cycles; a rising edge first
 *         static void pace_off();
 *
 *         using Ring = ...;                  // converter 1's circular receive engine, of half-words, or
 *                                            // Chip::NoEngine
 *         static void starve_ring();         // its channel serves no more, until it is armed again
 *         using Block = ...;                 // converter 1's one-shot engine of half-words, or NoEngine
 *         using Wide = ...;                  // the same of words, on Block's channel
 *
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::AdcV1Suite<Desk>;
 *
 * A desk with no source says `source = false` and may leave out the pads and
 * the three functions; one with no timer says `paced = false`, still names
 * two triggers its chip has, and may leave out pace(); one with no DMA names
 * NoEngine three times and may leave out starve_ring(). The letters that
 * need what is missing skip themselves.
 *
 * The program binds Suite::isr() to the converters' vector, Suite::ring_isr()
 * and Suite::block_isr() to the engines', calls Suite::letters() once and
 * drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The converter does not wait
 * for its reader, so every letter but the one on times runs it at its slowest,
 * PCLK2 / 8, with the longest sampling: 492 cycles of ADCCLK, 3936 of the
 * core's at least, from one datum to the next. A time is the difference of
 * two runs that differ in the conversions alone, judged within two turns of
 * the loop that sees the end. A hardware pace is worked out from a
 * conversion's length. What the core costs is printed.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <span>
#include <type_traits>

#include "st/adc_v1.hpp"
#include "util/analog.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/register.hpp"
#include "util/ring.hpp"

#include "suite_tools.hpp"

namespace brio {

/// Where a reading must fall. A `high` of 0 is printed and not judged.
struct AdcV1Limits {
    int32_t low = 0;
    int32_t high = 0;
};

template <typename Desk>
class AdcV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = AdcV1Regs;
    using Ccr = AdcCommonV1Regs::Ccr;
    using Config = AdcV1Config<C>;
    using Input = typename C::Input;
    using Common = AdcCommonV1<C>;

    static constexpr bool pair = C::converters >= 2u;
    static constexpr bool three = C::converters >= 3u;
    static constexpr bool source = Desk::source;
    using A = AdcV1<C, 1>;
    /// The slaves; the master again where there is none, so that the letters
    /// compile, and never touched.
    using B = AdcV1<C, pair ? 2 : 1>;
    using T = AdcV1<C, three ? 3 : 1>;

    using Ring = typename Desk::Ring;
    using Block = typename Desk::Block;
    using Wide = typename Desk::Wide;

public:
    AdcV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, and what a reset leaves", registers);
        b.letter('b', "power, the divider, init() and release(), and what each refuses", power);
        b.letter('c', "every sampling time, resolution and divider, timed", times);
        b.letter('d', "the supply, the sensor, the battery; the pads", voltages);
        b.letter('e', "resolutions, alignment, injected offsets", formats);
        b.letter('f', "the regular sequence: sixteen ranks, continuous, discontinuous", sequences);
        b.letter('g', "results left unread: overrun, none, and a new result that is new", unread);
        b.letter('h', "a sequence written under a conversion: refused, and the way out", rewritten);
        b.letter('i', "the injected group: by itself, over the regular one, after it, one by one", injected);
        b.letter('j', "the watchdog: its groups, its channel, its two sides", watchdogs);
        b.letter('k', "a hardware pace: the edges, a sequence, a stop under it", paced);
        b.letter('l', "the interrupt, flag by flag", interrupts);
        b.letter('m', "two converters together", dual);
        b.letter('n', "three converters together", triple);
        b.letter('o', "a stream into a ring, its overrun and its restart", stream);
        b.letter('p', "blocks of the DMA, one after another", blocks);
        b.letter('q', "blocks of the common data", common_blocks);
    }

    /// The converters' vector.
    static void isr() {
        const uint32_t hit = A::isr();
        if (hit == 0u) {
            return;
        }
        entries_ = entries_ + 1u;
        hits_ = hits_ | hit;
        if ((hit & AdcFlag::converted) != 0u) {
            datum_ = A::result();
        }
    }
    static void ring_isr() {
        if constexpr (Ring::present) {
            Ring::count_marks(Ring::service());
        }
    }
    static void block_isr() {
        if constexpr (Block::present) {
            const uint8_t f = wide_ ? Wide::service() : Block::service();
            block_flags_ = static_cast<uint8_t>(block_flags_ | f);
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    static constexpr AdcSampleTime longest = AdcSampleTime::cycles480;
    static constexpr uint32_t pclk2 = C::template bus_hz<typename Desk::Clock>;
    /// The ceiling that takes the largest divider.
    static constexpr uint32_t slowest = (pclk2 + 7u) / 8u;
    /// The start-up of the internal sources is 10 us at most (DS10693 tables
    /// 80 and 83).
    static constexpr uint32_t awake_us = 20;
    /// Cycles of the slowest ADCCLK in the core's, rounded up.
    static constexpr uint32_t slow(uint32_t cycles) {
        return static_cast<uint32_t>((uint64_t{cycles} * 8u * Desk::Clock::hz + pclk2 - 1u) / pclk2);
    }
    static constexpr uint32_t conversion = slow(492);
    /// More than any single thing here takes.
    static constexpr uint32_t budget = 40u * conversion;

    static constexpr uint32_t away(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }
    static constexpr uint32_t away_signed(int32_t a, int32_t b) { return static_cast<uint32_t>(a > b ? a - b : b - a); }

    // ---- known levels ---------------------------------------------------------------

    /// What the letters convert: channels of the master, the counts each gives
    /// at twelve bits and how far a reading may be from them.
    struct Level {
        uint8_t channel = 0;
        uint32_t code = 0;
        uint32_t error = 0;
    };
    static inline std::array<Level, 4> level_{};
    static inline uint8_t levels_ = 0;

    static constexpr uint16_t code_a = 2300;
    static constexpr uint16_t code_b = 3300;

    static constexpr auto pads() {
        if constexpr (source) {
            return std::array{Desk::pad_a, Desk::pad_b};
        } else {
            return std::array<typename C::PinSel, 2>{};
        }
    }
    static constexpr uint8_t channel_a = C::pad_channel(1, pads()[0].port, pads()[0].pin);
    static constexpr uint8_t channel_b = C::pad_channel(1, pads()[1].port, pads()[1].pin);
    static constexpr Level at_a{channel_a, code_a, source ? Desk::source_error : 0u};
    static constexpr Level at_b{channel_b, code_b, source ? Desk::source_error : 0u};

    static bool near(uint32_t got, const Level& l) { return away(got, l.code) <= l.error; }

    static uint32_t mean(uint8_t channel, uint8_t n) {
        (void)A::select_channel(channel);
        uint32_t sum = 0;
        for (uint8_t i = 0; i < n; ++i) {
            sum += A::read();
        }
        return (sum + n / 2u) / n;
    }
    template <typename N>
    static void slowly() { N::sample_time_all(longest); }

    /// The machine as every letter finds it: the converters reset, the master
    /// up with a configuration on the slowest clock, the internal sources
    /// awake, the source at its two codes, the levels measured with the
    /// plainest configuration there is.
    static bool prepare(const Config& c = {}) {
        hits_ = 0;
        entries_ = 0;
        quiet();
        A::bus_clock(true);
        Common::reset();
        bool ok = A::init(Desk::clock, {}, slowest);
        slowly<A>();
        Common::internal_sources(true);
        if constexpr (source) {
            ok = Desk::source_on() && ok;
            AdcV1In<C, typename C::template Pad<Desk::pad_a>>::claim();
            AdcV1In<C, typename C::template Pad<Desk::pad_b>>::claim();
            Desk::source_set(0, code_a);
            Desk::source_set(1, code_b);
        }
        pause(us(awake_us));
        levels_ = 0;
        for (const Input in : {Input::vrefint, Input::temperature}) {
            const uint8_t ch = C::input_channel(in);
            level_[levels_++] = {ch, mean(ch, 8), Desk::repeat};
        }
        if constexpr (source) {
            level_[levels_++] = at_a;
            level_[levels_++] = at_b;
        }
        if (!ok || !A::configure(c)) {
            say("the converter did not come up: CR2 ", hex(A::regs().CR2), " SR ", hex(A::flags()));
            Desk::bench.verdict("the converter up", false);
            return false;
        }
        return true;
    }
    static void quiet() {
        if constexpr (Desk::paced) {
            Desk::pace_off();
        }
    }
    static void done() {
        quiet();
        Common::release();
        if constexpr (pair) {
            if (B::bus_clock()) {
                B::release();
            }
        }
        if constexpr (three) {
            if (T::bus_clock()) {
                T::release();
            }
        }
        A::release();
        if constexpr (source) {
            Desk::source_off();
        }
    }

    /// Rank `i` of the letters' long sequence: a walk over the levels in which
    /// no short period hides a lost rank.
    static constexpr uint8_t walk(uint32_t i, uint8_t levels) {
        return static_cast<uint8_t>((i + i / levels + i / 7u) % levels);
    }
    static const Level& rank_level(uint32_t i) { return level_[walk(i, levels_)]; }
    static std::array<uint8_t, 16> walk_order() {
        std::array<uint8_t, 16> order{};
        for (uint8_t i = 0; i < 16u; ++i) {
            order[i] = rank_level(i).channel;
        }
        return order;
    }
    static bool set_walk(uint8_t ranks) { return A::regular_sequence(walk_order().data(), ranks); }

    static bool wait_ready() {
        return wait([] { return A::ready(); }, budget);
    }
    /// The next datum, for the level it must be.
    static bool next_is(const Level& l) {
        if (!wait_ready()) {
            say("no datum for ", l.code, "; SR ", hex(A::flags()));
            return false;
        }
        const uint16_t v = A::result();
        if (!near(v, l)) {
            say(v, " for ", l.code);
            return false;
        }
        return true;
    }
    /// Whether nothing comes for longer than a conversion takes.
    static bool silent() {
        pause(3u * conversion);
        return !A::ready();
    }

    // ---- time -----------------------------------------------------------------------

    /// What one turn of the loop that waits for a flag costs this core, at its
    /// longest: the resolution of every time below.
    static uint32_t turn() {
        uint32_t worst = 0;
        for (uint8_t i = 0; i < 32u; ++i) {
            const uint32_t t0 = Desk::cycles();
            (void)A::ready();
            (void)(Desk::cycles() - t0 > budget);
            Desk::idle();
            const uint32_t t = Desk::cycles() - t0;
            worst = t > worst ? t : worst;
        }
        return worst + 2u;
    }
    /// Cycles of ADCCLK in the core's, rounded.
    static uint32_t in_core(uint32_t cycles) {
        const uint32_t hz = Common::adc_hz(pclk2);
        return static_cast<uint32_t>((uint64_t{cycles} * Desk::Clock::hz + hz / 2u) / hz);
    }
    /// Core cycles of a whole sequence of `ranks` conversions of the reference,
    /// start to end. EOC once, at the end.
    static uint32_t span_of(uint8_t ranks) {
        std::array<uint8_t, 16> order{};
        order.fill(level_[0].channel);
        if (!A::regular_sequence(order.data(), ranks)) {
            return 0;
        }
        typename C::Guard guard;
        const uint32_t t0 = Desk::cycles();
        A::start();
        if (!wait_ready()) {
            return 0;
        }
        const uint32_t t = Desk::cycles() - t0;
        (void)A::result();
        return t;
    }
    /// Twelve conversions as sixteen less four, so that the start, its latency
    /// and the end's detection are in both runs and drop out: what is left is
    /// each run's place on ADCCLK's grid (a cycle) and in the polling loop (a
    /// turn), so the difference is right within a cycle and two turns.
    static bool twelve(const char* name, uint32_t cycles, uint32_t loop) {
        const uint32_t due = in_core(12u * cycles);
        const uint32_t slack = in_core(1) + 2u * loop;
        (void)span_of(4);   // once for the caches
        const uint32_t few = span_of(4);
        // On a slow core both spans may lie within the slack of each other, so
        // they are compared and not subtracted.
        const uint32_t many = span_of(16);
        const bool ok = few != 0u && many != 0u && away(many, few + due) <= slack;
        if (!ok) {
            say(name, ": four conversions in ", few, " core cycles and sixteen in ", many, ", ", due, " more +-", slack);
        }
        return ok;
    }

    // =============================================================================
    // a - the registers
    // =============================================================================
    // After the RCC's reset every register holds what the description says;
    // then each field that software writes is set to ones and to its lowest
    // bit alone, the converter off, and read back. Left out: the flags and the
    // data, which software does not write; ADON and the two starts; of the
    // common register, what a chip of one converter does not have, and codes
    // of MULTI that are reserved.

    template <typename N>
    static bool at_reset() {
        auto* base = &N::regs().SR;
        bool ok = true;
        for (const Register& r : Regs::registers) {
            for (uint8_t copy = 0; copy < r.repeat.count; ++copy) {
                const uint32_t got = base[(r.offset + copy * r.repeat.stride) / 4u];
                if (got != r.reset) {
                    say(r.name, " after a reset ", hex(got), " for ", hex(r.reset));
                    ok = false;
                }
            }
        }
        return ok;
    }
    template <typename Word>
    static bool holds(Word& word, const Register& r, const Field& f, uint32_t bits) {
        const uint32_t rest = word;
        word = (rest & ~f.mask) | bits;
        const uint32_t got = word;
        word = rest;
        if (got == ((rest & ~f.mask) | bits)) {
            return true;
        }
        say(r.name, ".", f.name, " written ", hex(bits), " reads ", hex(got));
        return false;
    }
    template <typename N>
    static bool walk_registers() {
        auto* base = &N::regs().SR;
        bool ok = true;
        for (const Register& r : Regs::registers) {
            for (uint8_t copy = 0; copy < r.repeat.count; ++copy) {
                for (uint8_t i = 0; i < r.field_count; ++i) {
                    const Field& f = r.fields[i];
                    if (f.access != Access::rw ||
                        (r.offset == Regs::Cr2::reg.offset &&
                         (f.mask & (Regs::Cr2::adon | Regs::Cr2::swstart | Regs::Cr2::jswstart)) != 0u)) {
                        continue;
                    }
                    auto& word = base[(r.offset + copy * r.repeat.stride) / 4u];
                    for (const uint32_t bits : {f.mask, f.mask & (~f.mask + 1u), uint32_t{0}}) {
                        ok = holds(word, r, f, bits) && ok;
                    }
                }
            }
        }
        return ok;
    }
    static bool walk_common() {
        bool ok = true;
        auto& word = Common::regs().CCR;
        for (const Field& f : {Ccr::adcpre, Ccr::vbate, Ccr::tsvrefe}) {
            ok = holds(word, Ccr::reg, f, f.mask) && holds(word, Ccr::reg, f, f.mask & (~f.mask + 1u)) && ok;
        }
        if constexpr (pair) {
            for (const Field& f : {Ccr::delay, Ccr::dds, Ccr::dma}) {
                ok = holds(word, Ccr::reg, f, f.mask) && holds(word, Ccr::reg, f, f.mask & (~f.mask + 1u)) && ok;
            }
            for (const uint32_t multi : {0x06u, 0x09u, 0x01u}) {
                ok = holds(word, Ccr::reg, Ccr::multi, multi) && ok;
            }
        }
        return ok;
    }
    static void registers() {
        auto& b = Desk::bench;
        quiet();
        A::bus_clock(true);
        if constexpr (pair) {
            B::bus_clock(true);
        }
        if constexpr (three) {
            T::bus_clock(true);
        }
        A::sample_time_all(longest);   // something for the reset to take away
        Common::vbat(true);
        Common::reset();
        b.verdict("every register of the master at its reset value", at_reset<A>());
        b.verdict("the common block at its reset value",
                  uint32_t{Common::regs().CCR} == 0u && Common::status() == 0u && Common::data() == 0u);
        b.verdict("every field of the master holds what is written", walk_registers<A>());
        b.verdict("every field of the common register too", walk_common());
        if constexpr (pair) {
            b.verdict("the second converter: its reset values, its fields", at_reset<B>() && walk_registers<B>());
        }
        if constexpr (three) {
            b.verdict("the third converter: its reset values, its fields", at_reset<T>() && walk_registers<T>());
        }

        // The configuration's words, field by field: two configurations that
        // set each between them, read back through the description.
        using F = Regs::Cr1;
        using G = Regs::Cr2;
        Config c{};
        c.resolution = AdcRes::bits8;
        c.left_aligned = true;
        c.scan = true;
        c.discontinuous = true;
        c.discontinuous_count = 5;
        c.dma = true;
        c.dma_continuous_requests = true;
        c.trigger = Desk::trigger;
        c.trigger_edge = AdcEdge::falling;
        c.injected_trigger = Desk::injected_trigger;
        c.injected_trigger_edge = AdcEdge::rising;
        const bool first = A::configure(c) &&
                           uint32_t{A::regs().CR1} == (F::res.of(2u) | F::scan | F::discen | F::discnum.of(4u)) &&
                           uint32_t{A::regs().CR2} ==
                               (G::align | G::eocs | G::dma | G::dds | G::extsel.of(static_cast<uint32_t>(Desk::trigger)) |
                                G::exten.of(2u) | G::jextsel.of(static_cast<uint32_t>(Desk::injected_trigger)) | G::jexten.of(1u));
        b.verdict("configure(): the shape of the groups, the format, the DMA, both triggers", first);
        c = {};
        c.continuous = true;
        c.eoc_per_conversion = false;
        c.auto_injected = true;
        const uint32_t jextsel = G::jextsel.of(static_cast<uint32_t>(c.injected_trigger)) |
                                 G::extsel.of(static_cast<uint32_t>(c.trigger));
        bool second = A::configure(c) && uint32_t{A::regs().CR1} == F::jauto && uint32_t{A::regs().CR2} == (G::cont | jextsel);
        c = {};
        c.injected_discontinuous = true;
        second = second && A::configure(c) && uint32_t{A::regs().CR1} == F::jdiscen && uint32_t{A::regs().CR2} == (G::eocs | jextsel);
        b.verdict("and what the first one could not hold with the rest", second);

        // What configure() does not own stays.
        const bool watched = A::watchdog(100, 4000, true, false, true, 9);
        A::interrupts(AdcFlag::watchdog | AdcFlag::overrun, true);
        const uint32_t theirs = F::awden | F::awdsgl | F::awdch.of(9u) | F::awdie | F::ovrie;
        b.verdict("a configuration leaves the watchdog and the interrupts",
                  watched && A::configure({}) && uint32_t{A::regs().CR1} == theirs);
        Config wrong{};
        wrong.discontinuous_count = 9;
        b.verdict("one the chapter forbids is refused, and writes nothing",
                  !A::configure(wrong) && uint32_t{A::regs().CR1} == theirs && A::config().discontinuous_count == 1u);

        A::sample_time_all(AdcSampleTime::cycles144);
        bool sampling = uint32_t{A::regs().SMPR2} == 0x36DB'6DB6u && uint32_t{A::regs().SMPR1} == 0x06DB'6DB6u;
        sampling = sampling && A::sample_time(3, AdcSampleTime::cycles3) && A::sample_time(12, AdcSampleTime::cycles28) &&
                   A::sample_time(9, AdcSampleTime::cycles56) && A::sample_time(10, AdcSampleTime::cycles112) &&
                   !A::sample_time(A::channels, AdcSampleTime::cycles3);
        for (uint8_t ch = 0; ch < A::channels; ++ch) {
            const AdcSampleTime due = ch == 3u    ? AdcSampleTime::cycles3
                                      : ch == 12u ? AdcSampleTime::cycles28
                                      : ch == 9u  ? AdcSampleTime::cycles56
                                      : ch == 10u ? AdcSampleTime::cycles112
                                                  : AdcSampleTime::cycles144;
            sampling = sampling && A::sample_time(ch) == due && A::conversion_cycles(ch) == adc_conversion_cycles(AdcRes::bits12, due);
        }
        b.verdict("a sampling time for every channel, then four of them at their own", sampling);
        done();
    }

    // What the chapter forbids is arithmetic, settled by the compiler.
    static constexpr bool legal(const Config& c) { return adc_config_valid(c); }
    static_assert(legal({}));
    static_assert(legal({.discontinuous_count = 8}) && !legal({.discontinuous_count = 9}) && !legal({.discontinuous_count = 0}));
    static_assert(legal({.discontinuous = true}) && legal({.injected_discontinuous = true}) &&
                  !legal({.discontinuous = true, .injected_discontinuous = true}));
    static_assert(legal({.auto_injected = true}) && !legal({.discontinuous = true, .auto_injected = true}) &&
                  !legal({.injected_discontinuous = true, .auto_injected = true}));
    static_assert(!legal({.auto_injected = true, .injected_trigger = Desk::injected_trigger, .injected_trigger_edge = AdcEdge::rising}) &&
                  legal({.injected_trigger = Desk::injected_trigger, .injected_trigger_edge = AdcEdge::rising}));
    static_assert(legal({.dma = true}) && legal({.dma = true, .dma_continuous_requests = true}) &&
                  !legal({.dma_continuous_requests = true}));
    static_assert(!legal({.resolution = static_cast<AdcRes>(4)}) && !legal({.trigger_edge = static_cast<AdcEdge>(4)}) &&
                  !legal({.injected_trigger_edge = static_cast<AdcEdge>(4)}));
    static_assert(adc_result_steps(Config{.resolution = AdcRes::bits10}) == 1024u && adc_sample_steps(AdcRes::bits6) == 64u);

    // =============================================================================
    // b - power
    // =============================================================================

    static constexpr uint32_t with_divider(uint32_t divisor) { return (pclk2 + divisor - 1u) / divisor; }

    static void power() {
        auto& b = Desk::bench;
        quiet();
        A::bus_clock(true);
        Common::reset();
        b.verdict("a reset leaves the converter in power-down", !A::powered());
        A::bus_clock(false);
        const bool shut = !A::bus_clock();
        Config wrong{};
        wrong.discontinuous_count = 0;
        b.verdict("init() refuses a configuration that is not one, the clock gate as it was",
                  shut && !A::init(Desk::clock, wrong) && !A::bus_clock());
        b.verdict("a ceiling no divider reaches, and one below the least clock, are refused before anything",
                  !A::init(Desk::clock, {}, with_divider(8) - 1u) && !A::init(Desk::clock, {}, C::min_hz - 1u) && !A::bus_clock());
        const uint32_t t0 = Desk::cycles();
        const bool up = A::init(Desk::clock, {});
        const uint32_t waited = Desk::cycles() - t0;
        b.verdict("init(): the gate open, the converter on", up && A::bus_clock() && A::powered());
        b.at_least("and tSTAB's three microseconds waited for", waited, us(3), "core cycles");
        b.verdict("the fastest clock the data sheet allows",
                  Common::adc_hz(pclk2) <= C::max_hz &&
                      (Common::prescaler() == AdcPrescaler::div2 ||
                       pclk2 > uint64_t{C::max_hz} * (adc_prescaler_divisor(Common::prescaler()) - 2u)));
        const uint32_t t1 = Desk::cycles();
        const bool still = A::power_on(Desk::clock);
        b.verdict("power_on() of a converter that is on answers at once", still && Desk::cycles() - t1 < waited);
        bool each = true;
        for (const uint32_t d : {2u, 4u, 6u, 8u}) {
            const uint32_t rate = with_divider(d);
            if (rate <= C::max_hz && pclk2 >= C::min_hz * d) {
                each = A::init(Desk::clock, {}, rate) && adc_prescaler_divisor(Common::prescaler()) == d &&
                       Common::adc_hz(pclk2) == pclk2 / d && each;
            }
        }
        b.verdict("each divider, chosen by the ceiling it just meets", each);

        // init() on a converter that runs, with everything a program left on it.
        Common::internal_sources(true);
        const uint8_t order[2] = {C::input_channel(Input::vrefint), C::input_channel(Input::temperature)};
        slowly<A>();
        Config c{};
        c.continuous = true;
        c.scan = true;
        bool dressed = A::configure(c) && A::regular_sequence(order, 2) && A::watchdog(1, 2, true, true, false);
        A::start();
        dressed = dressed && wait_ready() && A::converting();
        const bool again = A::init(Desk::clock, {}, slowest);
        b.verdict("init() of a converter that runs: stopped, its flags, watchdog and interrupts cleared, and up",
                  dressed && again && A::powered() && !A::converting() && A::flags() == 0u && uint32_t{A::regs().CR1} == 0u);
        const bool kept = A::sequence_length() == 2u && A::selected() == order[0] && A::sequence_channel(2) == order[1];
        c.continuous = false;
        bool both = A::init(Desk::clock, c, slowest);
        A::start();
        both = both && wait_ready();
        (void)A::result();
        both = both && A::converting() && wait_ready() && !A::converting();
        (void)A::result();
        b.verdict("the sequence it finds in the registers is the one it goes on with, and counts", kept && both && silent());

        A::interrupts(AdcFlag::interrupting, true);
        A::power_off();
        b.verdict("power_off(): off, and off again; stop() of it has nothing to do",
                  !A::powered() && (A::power_off(), !A::powered()) && (A::stop(), !A::powered()));
        A::release();
        b.verdict("release() closes the gate", !A::bus_clock());
        A::bus_clock(true);
        b.verdict("and leaves no interrupt, no trigger, no flag",
                  uint32_t{A::regs().CR1} == 0u && uint32_t{A::regs().CR2} == 0u && A::flags() == 0u);
        done();
    }

    // =============================================================================
    // c - the times
    // =============================================================================

    static void times() {
        auto& b = Desk::bench;
        Config c{};
        c.scan = true;
        c.eoc_per_conversion = false;
        if (!prepare(c)) {
            return;
        }
        const uint32_t loop = turn();
        say("ADC clock ", Common::adc_hz(pclk2), " Hz; one look at a flag ", loop, " core cycles");
        constexpr std::array<const char*, 8> name{"3", "15", "28", "56", "84", "112", "144", "480"};
        bool all = true;
        for (uint8_t s = 0; s < 8u; ++s) {
            const AdcSampleTime t = static_cast<AdcSampleTime>(s);
            A::sample_time_all(t);
            all = twelve(name[s], adc_sample_cycles(t) + 12u, loop) && all;
        }
        b.verdict("the eight sampling times: each conversion the sampling and twelve cycles of ADCCLK", all);
        A::sample_time_all(AdcSampleTime::cycles28);
        all = true;
        for (const uint32_t bits : {10u, 8u, 6u}) {
            c.resolution = static_cast<AdcRes>((12u - bits) / 2u);
            all = A::configure(c) && twelve("a lower resolution", 28u + bits, loop) && all;
        }
        b.verdict("ten, eight and six bits: a cycle a bit", all);
        c.resolution = AdcRes::bits12;
        all = true;
        for (const uint32_t d : {2u, 4u, 6u, 8u}) {
            const uint32_t rate = with_divider(d);
            if (rate > Desk::ceiling || pclk2 < C::min_hz * d) {
                continue;
            }
            all = A::init(Desk::clock, c, rate) && twelve("another divider", 40u, loop) && all;
            say("PCLK2 / ", d, ": ", Common::adc_hz(pclk2), " Hz");
        }
        b.verdict("PCLK2 over each divider the supply allows", all);
        done();
    }

    // =============================================================================
    // d - voltages
    // =============================================================================

    static void judge(const char* name, int32_t value, const AdcV1Limits& l, const char* unit) {
        if (l.high == 0) {
            say(name, " ", value, " ", unit, ", not judged");
        } else {
            Desk::bench.within(name, value, l.low, l.high, unit);
        }
    }
    static void voltages() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        A::select(Input::vrefint);
        const uint16_t reference = A::read_settled(4);
        const uint16_t supply = A::vdda_mv(reference);
        judge("VDDA from VREFINT", supply, Desk::supply, "mV");
        A::select(Input::temperature);
        const uint16_t sensor = A::read_settled(4);
        const uint16_t sensor_mv = static_cast<uint16_t>(adc_mv(sensor, 4096, supply));
        judge("the die's temperature", A::temperature_centi_c(sensor, supply), Desk::celsius, "hundredths of a degree");
        say("the sensor at ", sensor, " counts, ", sensor_mv, " mV: ", A::temperature_centi_c_typical(sensor_mv),
            " by the typical slope");
        if constexpr (C::input_channel(Input::vbat) == 0xFFu) {
            b.skip("the battery: its channel is not known on this part");
        } else {
            // Alone on its channel: the sensor's switch off (13.13.16).
            Common::internal_sources(false);
            Common::vbat(true);
            pause(us(awake_us));
            const bool alone = Common::vbat() && !Common::internal_sources();
            A::select(Input::vbat);
            const uint16_t battery = A::read_settled(4);
            judge("VBAT, multiplied back", static_cast<int32_t>(Common::vbat_divider() * adc_mv(battery, 4096, supply)), Desk::battery,
                  "mV");
            Common::internal_sources(true);
            pause(us(awake_us));
            say("the same channel with the sensor's switch on too: ", A::read_settled(4), " for the battery's ", battery,
                " and the sensor's ", sensor);
            Common::vbat(false);
            pause(us(awake_us));
            A::select(Input::temperature);
            const uint32_t back = A::read_settled(4);
            b.verdict("two switches, each its own: the battery's off again, the sensor reads as before",
                      alone && !Common::vbat() && Common::internal_sources() && away(back, sensor) <= Desk::repeat);
        }
        if constexpr (pair) {
            const bool slave = B::init(Desk::clock, {}, slowest);
            const uint8_t before = B::sequence_channel(1);
            b.verdict("the internal inputs are the master's: a slave refuses them, its sequence as it was",
                      slave && !B::select_sync(Input::vrefint) && !B::select_sync(Input::temperature) && B::sequence_channel(1) == before);
        }

        if constexpr (!source) {
            b.skip("the pads: this desk has no source of known voltages");
        } else {
            uint32_t worst = 0;
            // From 0.2 V to 0.2 V below the reference at 3.3 V, which is as far
            // as an amplifier's output goes.
            for (uint16_t code = 300; code <= 3800u; code = static_cast<uint16_t>(code + 500u)) {
                Desk::source_set(0, code);
                Desk::source_set(1, static_cast<uint16_t>(4100u - code));
                const uint32_t ea = away(mean(channel_a, 2), code);
                const uint32_t eb = away(mean(channel_b, 2), 4100u - code);
                worst = ea > worst ? ea : worst;
                worst = eb > worst ? eb : worst;
            }
            b.at_most("eight voltages on both pads, the worst reading", worst, Desk::source_error, "counts off");
            using InA = AdcV1In<C, typename C::template Pad<Desk::pad_a>>;
            using InB = AdcV1In<C, typename C::template Pad<Desk::pad_b>>;
            Desk::source_set(0, 1200);
            Desk::source_set(1, 3000);
            InA::claim();
            A::select(InA{});
            const uint16_t v = A::read_settled(2);
            const bool other = A::select_sync(InB{});
            b.verdict("a pad by its type: the data sheet's channel for it",
                      InA::channel == channel_a && other && A::selected() == channel_b && away(v, 1200) <= Desk::source_error &&
                          away(A::read(), 3000) <= Desk::source_error);
            if constexpr (pair) {
                slowly<B>();
                const bool same = B::select_sync(InA{});
                b.verdict("and the second converter reads it as the first", same && away(B::read(), 1200) <= Desk::source_error);
            }
        }
        done();
    }

    // =============================================================================
    // e - formats
    // =============================================================================

    static void formats() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        const Level l = level_[0];
        bool right = true;
        bool left = true;
        for (const AdcRes r : {AdcRes::bits12, AdcRes::bits10, AdcRes::bits8, AdcRes::bits6}) {
            const uint32_t drop = 2u * static_cast<uint32_t>(r);
            const uint32_t due = l.code >> drop;
            // A step either way for the truncation, and the reading's own error.
            const uint32_t error = (l.error >> drop) + 1u;
            Config c{};
            c.resolution = r;
            right = A::configure(c) && A::select_channel(l.channel) && right;
            const uint32_t v = A::read();
            right = right && away(v, due) <= error && A::result_steps() == 4096u >> drop;
            c.left_aligned = true;
            left = A::configure(c) && left;
            const uint32_t up = r == AdcRes::bits6 ? 2u : 4u + drop;   // figure 50: six bits in a byte
            const uint32_t w = A::read();
            left = left && (w & ((1u << up) - 1u)) == 0u && away(w >> up, due) <= error;
            say(12u - drop, " bits: right ", v, ", left ", hex(w));
        }
        b.verdict("right-aligned: the datum loses two bits a step, and result_steps() follows", right);
        b.verdict("left-aligned: the same datum at the top of the half-word, or of the byte, zeros below", left);

        // The injected data are signed, their offsets subtracted (13.4), and
        // the k-th conversion has the k-th offset.
        Config c{};
        c.scan = true;
        const uint8_t twice[3] = {l.channel, l.channel, level_[1].channel};
        bool ok = A::configure(c) && A::injected_sequence(twice, 3) && A::injected_offset(1, 500) && A::injected_offset(2, 4000);
        ok = ok && A::injected_offset(1) == 500u && A::injected_offset(2) == 4000u && A::injected_offset(3) == 0u;
        A::start_injected();
        ok = ok && wait([] { return A::injected_ready(); }, budget);
        const int32_t code = static_cast<int32_t>(l.code);
        b.verdict("an offset subtracted, one that takes the datum below zero, and none",
                  ok && away_signed(A::injected_result(1), code - 500) <= l.error &&
                      away_signed(A::injected_result(2), code - 4000) <= l.error &&
                      near(static_cast<uint32_t>(A::injected_result(3)), level_[1]));
        c.left_aligned = true;
        ok = A::configure(c);
        A::start_injected();
        ok = ok && wait([] { return A::injected_ready(); }, budget);
        const int32_t high = A::injected_result(2);
        b.verdict("signed and left-aligned: the sign on top, three zeros below (figure 49)",
                  ok && (high & 7) == 0 && away_signed(high / 8, code - 4000) <= l.error);
        b.verdict("refused: an offset that does not exist, or of 13 bits, a result that does not",
                  !A::injected_offset(0, 1) && !A::injected_offset(5, 1) && !A::injected_offset(1, 4096) &&
                      A::injected_offset(1) == 500u && A::injected_result(0) == 0 && A::injected_result(5) == 0);
        done();
    }

    // =============================================================================
    // f - sequences
    // =============================================================================

    static void sequences() {
        auto& b = Desk::bench;
        Config c{};
        c.scan = true;
        if (!prepare(c)) {
            return;
        }
        // Sixteen ranks, datum by datum.
        const std::array<uint8_t, 16> order = walk_order();
        bool ok = A::regular_sequence(order.data(), 16) && A::sequence_length() == 16u && A::selected() == order[0];
        for (uint8_t i = 0; i < 16u; ++i) {
            ok = ok && A::sequence_channel(static_cast<uint8_t>(i + 1u)) == order[i];
        }
        ok = ok && A::sequence_channel(0) == 0xFFu && A::sequence_channel(17) == 0xFFu && !A::converting();
        A::start();
        bool runs = true;
        for (uint8_t i = 0; i < 16u && ok; ++i) {
            runs = runs && A::converting() && !A::select_channel(order[0]);
            ok = next_is(rank_level(i));
        }
        b.verdict("sixteen ranks, each its own channel's datum", ok);
        b.verdict("converting() and no new sequence taken until the last is read, and not after",
                  runs && !A::converting() && !A::started() && set_walk(3) && silent());
        ok = true;
        for (const uint8_t length : {uint8_t{1}, uint8_t{6}, uint8_t{7}, uint8_t{12}, uint8_t{13}}) {
            ok = ok && set_walk(length) && A::sequence_length() == length && A::selected() == order[0];
            A::start();
            for (uint8_t i = 0; i < length; ++i) {
                ok = ok && next_is(rank_level(i));
            }
            ok = ok && !A::converting();
        }
        b.verdict("one, six, seven, twelve and thirteen ranks, the registers' borders", ok && silent());

        c.eoc_per_conversion = false;
        ok = A::configure(c) && set_walk(3);
        A::start();
        pause(conversion);
        const bool early = !A::ready() && A::converting();
        ok = ok && wait_ready() && !A::converting();
        b.verdict("EOC at the sequence's end alone: one datum, the last rank's", early && ok && next_is(rank_level(2)));

        c.eoc_per_conversion = true;
        c.continuous = true;
        ok = A::configure(c) && set_walk(3);
        A::start();
        for (uint8_t i = 0; i < 20u; ++i) {
            ok = ok && next_is(rank_level(i % 3u)) && A::converting();
        }
        b.verdict("continuous: twenty data of three ranks, and it converts still", ok && !set_walk(2));
        A::stop();
        const bool ended = !A::converting() && A::flags() == 0u && A::powered();
        b.verdict("stop(): no conversion, no flag, the converter on", ended && silent());
        ok = set_walk(3);
        A::start();
        for (uint8_t i = 0; i < 4u; ++i) {
            ok = ok && next_is(rank_level(i % 3u));
        }
        A::stop();
        b.verdict("and start() goes on from the first rank, continuous as before", ok);

        c = {};
        c.scan = true;
        c.discontinuous = true;
        c.discontinuous_count = 3;
        ok = A::configure(c) && set_walk(8);
        uint8_t rank = 0;
        for (const uint8_t piece : {uint8_t{3}, uint8_t{3}, uint8_t{2}, uint8_t{3}}) {
            A::start();
            for (uint8_t i = 0; i < piece; ++i) {
                ok = ok && next_is(rank_level(rank));
                rank = static_cast<uint8_t>((rank + 1u) % 8u);
            }
            ok = ok && silent() && (piece == 2u || !A::converting());
        }
        b.verdict("discontinuous, three of eight a start: 3, 3, 2, then the first three again", ok);
        A::stop();
        ok = !A::converting() && set_walk(3);
        A::start();
        ok = ok && next_is(rank_level(0)) && next_is(rank_level(1)) && next_is(rank_level(2));
        b.verdict("stop() in the middle of one: the next start is at the first rank", ok);

        const uint8_t none = A::channels;
        const uint8_t before = A::selected();
        ok = !A::regular_sequence(order.data(), 0) && !A::regular_sequence(order.data(), 17) && !A::regular_sequence(nullptr, 1) &&
             !A::select_channel(none) && A::configure({}) && !A::regular_sequence(order.data(), 2) && A::sequence_length() == 3u &&
             A::selected() == before;
        b.verdict("refused: no rank, seventeen, a channel past the last, two ranks without AdcConfig::scan", ok);
        A::start();   // three ranks in the register, SCAN clear: the first alone (13.3.8)
        ok = next_is(rank_level(0)) && !A::converting();
        b.verdict("a sequence left in the registers by a scan, without it: its first rank alone", ok && silent());
        done();
    }

    // =============================================================================
    // g - unread
    // =============================================================================

    static void unread() {
        auto& b = Desk::bench;
        Config c{};
        c.continuous = true;
        if (!prepare(c)) {
            return;
        }
        (void)A::select_channel(level_[0].channel);
        A::start();
        const bool lost = wait([] { return A::overrun(); }, budget);
        b.verdict("continuous, nothing read: overrun, and the group is over (13.8.2)", lost && !A::converting());
        A::stop();
        Config single{};
        bool ok = A::configure(single) && !A::overrun();
        for (uint8_t i = 0; i < 6u; ++i) {
            const Level& l = level_[(i + 1u) % 2u];
            uint16_t v = 0;
            ok = ok && A::select_channel(l.channel) && A::read(v) && near(v, l);
        }
        b.verdict("stop(), then six conversions of two inputs in turn, each its own", ok && !A::overrun());

        // Of one rank start() alone is the recovery; of several, stop() and
        // start(), for where the group goes on from is not said.
        ok = A::configure(c) && A::select_channel(level_[1].channel);
        A::start();
        ok = ok && wait([] { return A::overrun(); }, budget);
        A::start();
        ok = ok && next_is(level_[1]) && next_is(level_[1]) && !A::overrun() && A::converting();
        b.verdict("an overrun, then start() alone: the flag down, new data", ok);
        A::stop();
        c = {};
        c.scan = true;
        ok = A::configure(c) && set_walk(3);
        A::start();
        ok = ok && wait([] { return A::overrun(); }, budget) && !A::converting();
        A::stop();
        A::start();
        ok = ok && next_is(rank_level(0)) && next_is(rank_level(1)) && next_is(rank_level(2)) && !A::overrun() && !A::converting();
        b.verdict("an overrun in a sequence, then stop() and start(): from its first rank", ok);

        // A datum nobody read, and the next start.
        ok = A::configure(single) && A::select_channel(level_[0].channel);
        A::start();
        ok = ok && wait_ready() && !A::converting() && A::select_channel(level_[1].channel);
        uint16_t v = 0;
        ok = ok && A::read(v) && near(v, level_[1]);
        b.verdict("a datum left unread does not stand for the next channel's", ok && !A::overrun());
        ok = A::read(v, 0);
        A::stop();
        b.verdict("read() that gives up says so", !ok && A::read() != 0u);
        const uint16_t settled = A::read_settled(3);
        b.verdict("read_settled(): the last of three", near(settled, level_[1]) && A::read_settled(0) == 0u);

        // 13.8.3: neither the DMA nor EOCS, no detection.
        c = {};
        c.continuous = true;
        c.eoc_per_conversion = false;
        ok = A::configure(c) && A::select_channel(level_[0].channel);
        A::start();
        pause(6u * conversion);
        const bool none = !A::overrun() && A::ready() && A::converting();
        ok = ok && next_is(level_[0]) && next_is(level_[0]);
        A::stop();
        b.verdict("EOC at the sequence's end, no DMA: read or not, no overrun (13.8.3)", ok && none);
        done();
    }

    // =============================================================================
    // h - the errata's item
    // =============================================================================

    static void rewritten() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        const uint8_t other = level_[1].channel;
        (void)A::select_channel(level_[0].channel);
        A::start();
        const bool refused = !A::select_channel(other) && !A::injected_sequence(&other, 1) && A::converting();
        b.verdict("from start() on a sequence is refused", refused);
        b.verdict("and the conversion under way is not disturbed", next_is(level_[0]));

        // The fault itself, staged past the refusal: inside the conversion,
        // which is why nothing is printed until it is over.
        A::start();
        (void)wait([] { return A::started(); }, budget);
        (void)A::regular_sequence_unchecked(&other, 1);
        const bool came = wait([] { return A::ready(); }, 6u * conversion);
        say("written inside a software start's conversion: its end ", came ? "came all the same" : "never came");
        A::stop();
        A::start();
        b.verdict("stop() and start(): the sequence the registers hold", next_is(level_[1]) && !A::converting());

        A::start();
        A::stop();   // before the conversion begins, or in its first cycles
        b.verdict("stop() right after start(): nothing comes", !A::converting() && silent() && A::flags() == 0u);
        bool ok = true;
        for (uint32_t i = 0; i < 8u; ++i) {   // at instants spread over a conversion
            A::start();
            pause(i * conversion / 7u);
            A::stop();
            ok = ok && !A::converting() && A::flags() == 0u && A::select_channel(level_[i % 2u].channel);
            A::start();
            ok = ok && next_is(level_[i % 2u]);
        }
        b.verdict("stop() at eight instants of a conversion: the next start gives its own channel's datum", ok);
        done();
    }

    // =============================================================================
    // i - the injected group
    // =============================================================================

    static bool inject(uint8_t ranks) {
        std::array<uint8_t, 4> order{};
        for (uint8_t i = 0; i < ranks; ++i) {
            order[i] = injected_level(i).channel;
        }
        return A::injected_sequence(order.data(), ranks) && A::injected_length() == ranks;
    }
    /// The sensor first: not what the regular group's first rank is.
    static const Level& injected_level(uint8_t i) { return level_[(i + 1u) % levels_]; }
    static bool injected_right(uint8_t ranks) {
        bool ok = true;
        for (uint8_t i = 0; i < ranks; ++i) {
            const uint32_t v = static_cast<uint32_t>(A::injected_result(static_cast<uint8_t>(i + 1u)));
            if (!near(v, injected_level(i))) {
                say("injected ", i + 1u, ": ", v, " for ", injected_level(i).code);
                ok = false;
            }
        }
        return ok;
    }
    static bool wait_injected() {
        return wait([] { return A::injected_ready(); }, budget);
    }

    static void injected() {
        auto& b = Desk::bench;
        Config c{};
        c.scan = true;
        if (!prepare(c)) {
            return;
        }
        bool ok = true;
        for (uint8_t ranks = 1; ranks <= 4u; ++ranks) {
            ok = ok && inject(ranks) && !A::converting_injected();
            A::start_injected();
            const uint8_t one = level_[0].channel;
            ok = ok && A::converting_injected() && !A::injected_ready() && !A::injected_sequence(&one, 1);
            ok = ok && wait_injected() && !A::converting_injected() && injected_right(ranks);
        }
        ok = ok && A::select_channel(level_[0].channel);
        A::start_injected();
        ok = ok && !A::converting() && !A::select_channel(level_[1].channel) && A::converting_injected();
        ok = ok && wait_injected() && injected_right(4) && A::select_channel(level_[1].channel);
        b.verdict("the regular sequence is refused under an injected group, and the group ends", ok);
        b.verdict("one to four ranks: the k-th result is the k-th channel's, whatever the length", ok);
        const uint8_t four[4] = {1, 2, 3, 5};
        ok = A::injected_sequence(four, 3) && A::injected_slot_channel(2) == 1u && A::injected_slot_channel(4) == 3u &&
             A::injected_slot_channel(0) == 0xFFu && A::injected_slot_channel(5) == 0xFFu;
        b.verdict("a sequence of three sits in the last three fields (13.13.12)", ok);
        b.verdict("refused: no rank, five, and two without AdcConfig::scan",
                  !A::injected_sequence(four, 0) && !A::injected_sequence(four, 5) && A::configure({}) &&
                      !A::injected_sequence(four, 2) && A::injected_length() == 3u);
        int16_t v = 0;
        ok = inject(1) && A::read_injected(v) && near(static_cast<uint32_t>(v), injected_level(0)) && A::flags() == 0u;
        b.verdict("read_injected(): one, polled, its flags cleared", ok && !A::read_injected(v, 0));
        A::stop();

        // Over a regular sequence: the interrupted rank is converted again, and
        // nothing is lost or made twice (13.3.9).
        ok = A::configure(c) && set_walk(5) && inject(2);
        A::start();
        ok = ok && next_is(rank_level(0)) && next_is(rank_level(1));
        A::start_injected();
        ok = ok && next_is(rank_level(2)) && next_is(rank_level(3)) && next_is(rank_level(4));
        ok = ok && wait_injected() && injected_right(2) && !A::converting() && !A::overrun();
        b.verdict("over a regular sequence: both groups whole, each in its order", ok && silent());

        // One start on the heels of the other, both ways: one group each.
        ok = set_walk(2);
        A::start();
        A::start_injected();
        ok = ok && next_is(rank_level(0)) && next_is(rank_level(1)) && wait_injected() && injected_right(2);
        ok = ok && silent() && !A::converting();
        b.verdict("start(), then start_injected() at once: a group of each and no more", ok);
        A::start_injected();
        A::start();
        ok = wait_injected() && injected_right(2) && next_is(rank_level(0)) && next_is(rank_level(1));
        b.verdict("start_injected(), then start() at once: the same", ok && silent() && !A::converting());

        c.eoc_per_conversion = false;
        c.continuous = true;
        ok = A::configure(c) && A::select_channel(level_[0].channel);
        A::start();
        for (uint8_t i = 0; i < 5u; ++i) {
            ok = ok && next_is(level_[0]);
            A::start_injected();
            ok = ok && wait_injected() && injected_right(2);
        }
        A::stop();
        b.verdict("five times over a continuous one", ok && !A::converting_injected());

        // After the regular group, by itself.
        c = {};
        c.scan = true;
        c.auto_injected = true;
        ok = A::configure(c) && set_walk(2) && inject(3);
        A::clear_flags(AdcFlag::all);
        A::start();
        ok = ok && next_is(rank_level(0)) && next_is(rank_level(1)) && wait_injected() && injected_right(3);
        b.verdict("auto-injected: the injected group follows the regular one", ok);
        // Another round over flags nobody cleared, and the injected group alone
        // is a reason to refuse: a write now would lose it (13.3.3).
        const uint8_t other = level_[1].channel;
        A::start();
        ok = !A::injected_ready() && next_is(rank_level(0)) && next_is(rank_level(1));
        ok = ok && !A::converting() && A::converting_injected() && !A::select_channel(other) && !A::injected_ready();
        ok = ok && wait_injected() && injected_right(3) && !A::converting_injected();
        b.verdict("a second round with no flag cleared: its own end, and no new sequence before it", ok && A::select_channel(other));

        c = {};
        c.scan = true;
        c.injected_discontinuous = true;
        ok = A::configure(c) && inject(3);
        for (uint8_t lap = 0; lap < 2u; ++lap) {
            for (uint8_t i = 0; i < 3u; ++i) {
                A::start_injected();
                if (i < 2u) {
                    pause(3u * conversion);
                    ok = ok && !A::injected_ready();
                } else {
                    ok = ok && wait_injected() && injected_right(3);
                }
            }
        }
        b.verdict("discontinuous: a rank a start, the end told with the third", ok);
        done();
    }

    // =============================================================================
    // j - the watchdog
    // =============================================================================

    /// AWD after a regular conversion of `regular` and an injected one of
    /// `other`, each alone; two bits.
    static uint32_t barks(uint8_t regular, uint8_t other) {
        uint32_t seen = 0;
        A::clear_flags(AdcFlag::watchdog);
        bool ok = A::select_channel(regular);
        ok = A::read() != 0u && ok;
        seen |= A::flag(AdcFlag::watchdog) ? 1u : 0u;
        A::clear_flags(AdcFlag::watchdog);
        int16_t v = 0;
        ok = ok && A::injected_sequence(&other, 1) && A::read_injected(v);
        seen |= A::flag(AdcFlag::watchdog) ? 2u : 0u;
        return ok ? seen : 0xFFu;
    }
    /// One conversion of `inside` after new thresholds, not judged: they are
    /// "effective when the next conversion is complete" (13.13.7), so this one
    /// may still be compared with the old. Told when asked, where the old
    /// window would have barked at it.
    static bool window_taken(uint8_t inside, bool tell = false) {
        A::clear_flags(AdcFlag::watchdog);
        const bool ok = A::select_channel(inside) && A::read() != 0u;
        if (tell) {
            say("the first conversion after new thresholds: judged by the ", A::flag(AdcFlag::watchdog) ? "old" : "new", " ones");
        }
        A::clear_flags(AdcFlag::watchdog);
        return ok;
    }
    static void watchdogs() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        const uint8_t in = level_[0].channel;
        const uint8_t out = level_[1].channel;
        const uint32_t code = level_[0].code;
        // Two levels some hundreds of counts apart: a window of a quarter of
        // that round the first holds it and not the second.
        const uint32_t half = away(code, level_[1].code) / 4u;
        const uint16_t low = static_cast<uint16_t>(code - half);
        const uint16_t high = static_cast<uint16_t>(code + half);
        say("a window of ", low, " to ", high, "; the inputs read ", code, " and ", level_[1].code);

        bool ok = A::watchdog(low, high, true, true, false) && window_taken(in);
        b.verdict("both groups, every channel: silent inside the window, up outside", ok && barks(in, in) == 0u && barks(out, out) == 3u);
        ok = A::watchdog(low, high, true, false, false) && window_taken(in);
        b.verdict("the regular group alone", ok && barks(out, out) == 1u && barks(in, out) == 0u);
        ok = A::watchdog(low, high, false, true, false) && window_taken(in);
        b.verdict("the injected group alone", ok && barks(out, out) == 2u && barks(out, in) == 0u);
        ok = A::watchdog(low, high, true, true, true, out) && window_taken(in);
        const bool one = barks(out, in) == 1u && barks(in, out) == 2u;
        const bool not_it = A::watchdog(low, high, true, true, true, in) && window_taken(in) && barks(out, out) == 0u;
        b.verdict("one channel: that one, and no other", ok && one && not_it && A::watchdog_channel() == in);

        ok = A::watchdog(static_cast<uint16_t>(code + half), 0x0FFF, true, false, false) && window_taken(in) && barks(in, in) == 1u;
        b.verdict("below the lower threshold", ok && A::watchdog_low() == code + half && A::watchdog_high() == 0x0FFFu);
        ok = A::watchdog(0, static_cast<uint16_t>(code - half), true, false, false) && window_taken(in) && barks(in, in) == 1u;
        b.verdict("above the higher one", ok && A::watchdog_low() == 0u && A::watchdog_high() == code - half);
        ok = A::watchdog_thresholds(low, high) && window_taken(in, true) && barks(in, in) == 0u && barks(out, out) == 1u;
        b.verdict("the thresholds alone, moved: the groups stay", ok);

        Config c{};
        c.left_aligned = true;
        ok = A::configure(c);
        b.verdict("left-aligned, the same window: compared before the alignment (13.3.7)",
                  ok && barks(in, in) == 0u && barks(out, out) == 1u);
        A::watchdog_off();
        b.verdict("off", A::configure({}) && barks(out, out) == 0u);
        ok = A::watchdog(low, high, true, false, false);
        const uint32_t cr1 = A::regs().CR1;
        b.verdict("refused, nothing written: thresholds of 13 bits, no group, a channel past the last",
                  ok && !A::watchdog(4096, 1, true, false, false) && !A::watchdog(1, 4096, true, false, false) &&
                      !A::watchdog(1, 2, false, false, false) && !A::watchdog(1, 2, false, true, true, A::channels) &&
                      !A::watchdog_thresholds(0, 4096) && uint32_t{A::regs().CR1} == cr1 && A::watchdog_low() == low &&
                      A::watchdog_high() == high);
        done();
    }

    // =============================================================================
    // k - a hardware pace
    // =============================================================================

    /// A period in which `ranks` conversions end and a core that is slow reads
    /// them.
    static uint32_t period_for(uint8_t ranks) { return (ranks + 1u) * conversion + 8u * turn(); }

    static void paced() {
        if constexpr (Desk::paced) {
            by_edges();
        } else {
            Desk::bench.skip("a hardware pace: this desk has no timer");
        }
    }
    /// `n` data under a pace, each the reference's: the time from the first to
    /// the last, 0 where one did not come or was wrong.
    static uint32_t beats(uint8_t n) {
        if (!next_is(level_[0])) {
            return 0;
        }
        const uint32_t t0 = Desk::cycles();
        for (uint8_t i = 0; i < n; ++i) {
            if (!next_is(level_[0])) {
                return 0;
            }
        }
        return Desk::cycles() - t0;
    }
    static void by_edges() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        const uint32_t period = period_for(1);
        constexpr uint8_t n = 10;
        const auto run = [&](AdcEdge edge, uint32_t every) {
            Config c{};
            c.trigger = Desk::trigger;
            c.trigger_edge = edge;
            A::stop();
            bool ok = A::select_channel(level_[0].channel) && A::configure(c) && silent() && !A::converting();
            Desk::pace(every, every / 3u);
            const uint32_t t = beats(n);
            Desk::pace_off();
            return ok ? t : 0u;
        };
        // Two results are apart what their edges are, but for ADCCLK's grid at
        // each end and the looks that see them.
        const uint32_t slack = slow(2) + 4u * turn();
        const uint32_t rising = run(AdcEdge::rising, period);
        const uint32_t falling = run(AdcEdge::falling, period);
        b.verdict("a conversion at every rising edge, and none before the first", away(rising, n * period) <= slack);
        b.verdict("at every falling edge", away(falling, n * period) <= slack);
        const uint32_t both = run(AdcEdge::both, 3u * period);
        b.verdict("at both", away(both, n / 2u * 3u * period) <= slack);
        say("a period of ", period, ": ten in ", rising, " and ", falling, "; at both edges of three periods ", both);

        // Which of the two groups an edge starts is each group's own choice.
        Config c{};
        c.scan = true;
        c.trigger = Desk::trigger;
        c.trigger_edge = AdcEdge::rising;
        A::stop();
        bool ok = set_scan(c) && set_walk(5) && inject(2) && A::configure(c);
        const uint32_t wide = period_for(5);
        Desk::pace(wide, wide / 2u);
        for (uint8_t i = 0; i < 15u; ++i) {
            ok = ok && next_is(rank_level(i % 5u));
        }
        b.verdict("a sequence of five at each edge, three times", ok && !A::overrun() && !A::injected_ready());
        const bool in_hand = wait_ready() && A::converting() && !set_walk(2);   // the first of five waits, four to come
        b.verdict("a triggered sequence read datum by datum counts as converting: no new one is taken", in_hand);

        // stop() with the edges still coming.
        A::stop();
        ok = !A::converting() && silent();
        pause(2u * wide);
        b.verdict("stop() with the timer running: the edges convert nothing more", ok && !A::ready() && A::flags() == 0u);
        ok = set_walk(3) && A::configure(A::config());
        for (uint8_t i = 0; i < 7u; ++i) {
            ok = ok && next_is(rank_level(i % 3u));
        }
        b.verdict("configure(config()): armed again, from the first rank", ok);
        Desk::pace_off();
        A::stop();

        // A software start of a converter armed for an edge.
        Config one{};
        one.trigger = Desk::trigger;
        one.trigger_edge = AdcEdge::rising;
        ok = A::configure(one) && A::select_channel(level_[1].channel);
        A::start();
        b.verdict("a software start of a converter that waits for an edge", ok && next_is(level_[1]) && !A::converting());
        A::stop();

        c = {};
        c.scan = true;
        c.discontinuous = true;
        c.discontinuous_count = 2;
        c.trigger = Desk::trigger;
        c.trigger_edge = AdcEdge::rising;
        ok = set_scan(c) && set_walk(5) && A::configure(c);
        const uint32_t two = period_for(2);
        Desk::pace(two, two / 2u);
        for (uint8_t i = 0; i < 12u; ++i) {
            ok = ok && next_is(rank_level(i % 5u));
        }
        Desk::pace_off();
        b.verdict("discontinuous, two of five an edge: the sequence in order, twice over", ok);
        A::stop();

        c = {};
        c.scan = true;
        c.injected_trigger = Desk::injected_trigger;
        c.injected_trigger_edge = AdcEdge::falling;
        ok = set_scan(c) && inject(3) && A::configure(c);
        A::clear_flags(AdcFlag::all);
        const uint32_t four = period_for(3);
        Desk::pace(four, four / 2u);
        for (uint8_t i = 0; i < 4u; ++i) {
            ok = ok && wait_injected() && injected_right(3);
            A::clear_flags(AdcFlag::injected_converted | AdcFlag::injected_started);
        }
        Desk::pace_off();
        b.verdict("the injected group at each falling edge of its own trigger, and no regular one", ok && !A::ready() && !A::started());
        done();
    }
    /// The configuration without its triggers: what a sequence is written under.
    static bool set_scan(Config c) {
        c.trigger_edge = AdcEdge::none;
        c.injected_trigger_edge = AdcEdge::none;
        return A::configure(c);
    }

    // =============================================================================
    // l - the interrupt
    // =============================================================================

    static void interrupts() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        using Nvic = typename C::Interrupts;
        Nvic::clear_pending(A::irq());
        Nvic::enable(A::irq());
        bool ok = A::armed() == 0u;
        for (const uint32_t f : {AdcFlag::converted, AdcFlag::overrun, AdcFlag::injected_converted, AdcFlag::watchdog}) {
            A::interrupts(f, true);
            ok = ok && A::armed() == f;
            A::interrupts(f, false);
        }
        A::interrupts(AdcFlag::started | AdcFlag::injected_started, true);
        b.verdict("each enable by its flag; STRT and JSTRT have none", ok && A::armed() == 0u && uint32_t{A::regs().CR1} == 0u);

        const uint8_t in = level_[0].channel;
        ok = A::select_channel(in) && A::injected_sequence(&in, 1) && A::watchdog(0, 1, true, false, false);
        const auto one = [&](uint32_t mask, auto stage) {
            hits_ = 0;
            entries_ = 0;
            A::clear_flags(AdcFlag::all);
            A::interrupts(mask, true);
            stage();
            const bool came = wait([] { return entries_ != 0u; }, budget);
            pause(2u * conversion);
            A::interrupts(mask, false);
            return came && hits_ == mask && entries_ == 1u;
        };
        ok = one(AdcFlag::converted, [] { A::start(); }) && near(datum_, level_[0]) && !A::ready() && !A::converting() && ok;
        b.verdict("a conversion's end: once, its datum taken by the handler", ok);
        ok = one(AdcFlag::watchdog, [] { A::start(); }) && !A::flag(AdcFlag::watchdog) && A::ready();
        (void)A::result();
        b.verdict("the watchdog: once, the datum left to its reader", ok);
        ok = one(AdcFlag::injected_converted, [] { A::start_injected(); }) &&
             !A::flag(AdcFlag::injected_converted | AdcFlag::injected_started) &&
             near(static_cast<uint32_t>(A::injected_result(1)), level_[0]);
        b.verdict("the injected group: once, JSTRT cleared with it", ok);
        Config c{};
        c.continuous = true;
        ok = A::configure(c) && one(AdcFlag::overrun, [] { A::start(); }) && !A::overrun();
        b.verdict("an overrun: once, however long nothing is read", ok);
        b.verdict("and its group is over: nothing converts, a new sequence is taken", !A::converting() && A::select_channel(in));
        A::stop();
        c = {};
        c.scan = true;
        ok = A::configure(c) && set_walk(5);
        A::start();
        ok = ok && wait([] { return A::overrun(); }, budget);
        A::clear_flags(AdcFlag::overrun);
        b.verdict("the same in a sequence, the flag taken by clear_flags()", ok && !A::overrun() && !A::converting() && set_walk(3));
        A::stop();
        A::start();
        A::clear_flags(AdcFlag::overrun);
        b.verdict("clear_flags(overrun) with none up: the group goes on, and still counts",
                  A::converting() && !A::select_channel(in) && next_is(rank_level(0)) && next_is(rank_level(1)) && A::converting() &&
                      next_is(rank_level(2)) && !A::converting());

        entries_ = 0;
        ok = A::configure({});
        A::start();
        ok = ok && wait_ready() && A::isr() == 0u && A::ready();
        b.verdict("no flag armed: no interrupt, and isr() leaves the flags alone", ok && entries_ == 0u);
        Nvic::disable(A::irq());
        done();
    }

    // =============================================================================
    // m, n - converters together
    // =============================================================================

    /// The slaves up beside the master, every converter with `c`, the master
    /// on pad a and the second on pad b.
    static bool together(const Config& c) {
        bool ok = A::configure(c) && A::select_channel(channel_a) && B::init(Desk::clock, c, slowest) && B::select_channel(channel_b);
        slowly<B>();
        if constexpr (three) {
            ok = ok && T::init(Desk::clock, c, slowest) && T::select_channel(third_channel);
            slowly<T>();
        }
        return ok && A::injected_sequence(&channel_b, 1) && B::injected_sequence(&channel_a, 1);
    }
    /// The third converter's channel: the pad joined to the first source, or
    /// channel 0, whatever is on it.
    static constexpr bool third_known() {
        if constexpr (source && three) {
            return Desk::pad_third.valid();
        } else {
            return false;
        }
    }
    static constexpr uint8_t third_of() {
        if constexpr (third_known()) {
            return C::pad_channel(3, Desk::pad_third.port, Desk::pad_third.pin);
        } else {
            return 0;
        }
    }
    static constexpr uint8_t third_channel = third_of();
    static bool third_right(uint32_t v) { return !third_known() || near(v, at_a); }

    static void apart() {
        A::stop();
        (void)Common::multi_dma(AdcMultiDma::off, false);
        (void)Common::multi(AdcMulti::independent);
        A::stop();
        B::stop();
        if constexpr (three) {
            T::stop();
        }
    }
    static bool ended(uint8_t n, uint32_t flag) {
        return wait([n, flag] { return (Common::status(n) & flag) != 0u; }, budget);
    }

    static void dual() {
        auto& b = Desk::bench;
        if constexpr (!pair) {
            quiet();
            A::bus_clock(true);
            Common::reset();
            b.verdict("one converter: no dual or triple mode, no delay between two",
                      Common::multi_valid(AdcMulti::independent) && !Common::multi(AdcMulti::dual_regular) &&
                          !Common::multi(AdcMulti::triple_interleaved) && !Common::interleave_delay(5) && Common::multi() == AdcMulti::independent);
            done();
        } else if constexpr (!source) {
            b.skip("two converters: this desk has no source of known voltages");
        } else {
            two_together();
        }
    }
    static void two_together() {
        auto& b = Desk::bench;
        if (!prepare()) {
            return;
        }
        bool ok = together({}) && Common::multi(AdcMulti::dual_regular) && Common::multi() == AdcMulti::dual_regular;
        A::start();
        ok = ok && ended(1, AdcFlag::converted) && ended(2, AdcFlag::converted);
        b.verdict("regular simultaneous: one start, a datum of each, each its own channel's",
                  ok && Common::status() != 0u && near(A::result(), at_a) && near(B::result(), at_b));
        ok = Common::multi_dma(AdcMultiDma::mode2, true) && Common::multi_dma() == AdcMultiDma::mode2;
        for (uint8_t i = 0; i < 3u; ++i) {
            A::start();
            ok = ok && ended(1, AdcFlag::started);
            pause(2u * conversion);
            const uint32_t both = Common::data();
            ok = ok && near(both & 0xFFFFu, at_a) && near(both >> 16, at_b) && near(Common::data_low(), at_a) &&
                 near(Common::data_high(), at_b);
        }
        b.verdict("the common data in mode 2: the master's in the low half, the slave's in the high", ok);
        const auto past_the_block = [] { return (uint32_t{Common::regs().CCR} & Ccr::dds) != 0u; };
        ok = past_the_block() && Common::multi_dma(AdcMultiDma::mode2, false) && !past_the_block();
        b.verdict("its requests past the DMA's last transfer, or not, as asked", ok);
        b.verdict("refused in it: a transfer mode it does not use, a conversion mode the transfer does not serve",
                  !Common::multi_dma(AdcMultiDma::mode1, false) && !Common::multi_dma(AdcMultiDma::mode3, false) &&
                      !Common::multi(AdcMulti::dual_injected) && Common::multi() == AdcMulti::dual_regular &&
                      Common::multi_dma() == AdcMultiDma::mode2);
        apart();

        // Two samplings one after the other, by the delay between them.
        const uint32_t loop = turn();
        std::array<uint32_t, 2> took{};
        ok = true;
        for (uint8_t i = 0; i < 2u; ++i) {
            const uint8_t delay = i == 0u ? 5 : 20;
            A::sample_time_all(AdcSampleTime::cycles3);
            B::sample_time_all(AdcSampleTime::cycles3);
            ok = ok && Common::interleave_delay(delay) && Common::interleave_delay() == delay && Common::multi(AdcMulti::dual_interleaved);
            for (uint8_t k = 0; k < 2u; ++k) {   // the first for the caches
                typename C::Guard guard;
                const uint32_t t0 = Desk::cycles();
                A::start();
                ok = ended(2, AdcFlag::converted) && ok;
                took[i] = Desk::cycles() - t0;
                ok = ok && near(A::result(), at_a) && near(B::result(), at_b);
            }
            apart();
        }
        b.verdict("interleaved: the delay between the two, five cycles and twenty",
                  ok && away(took[1], took[0] + slow(15)) <= slow(1) + 2u * loop);
        b.verdict("a delay out of 5 to 20 is refused",
                  !Common::interleave_delay(4) && !Common::interleave_delay(21) && Common::interleave_delay() == 20u);
        slowly<A>();
        slowly<B>();

        const uint32_t end = AdcFlag::injected_converted;
        ok = Common::multi(AdcMulti::dual_injected);
        A::start_injected();
        ok = ok && ended(1, end) && ended(2, end) && near(static_cast<uint32_t>(A::injected_result(1)), at_b) &&
             near(static_cast<uint32_t>(B::injected_result(1)), at_a);
        b.verdict("injected simultaneous: one start, a group of each", ok);
        apart();
        ok = Common::multi(AdcMulti::dual_alternate);
        A::start_injected();
        ok = ok && ended(1, end);
        pause(2u * conversion);
        ok = ok && (Common::status(2) & end) == 0u;
        A::start_injected();
        ok = ok && ended(2, end) && (Common::status(1) & end) == 0u;
        b.verdict("alternate trigger: a start the master's, the next the slave's", ok);
        apart();
        b.verdict("apart again: each by itself",
                  Common::multi() == AdcMulti::independent && near(A::read(), at_a) && Common::status(2) == 0u && near(B::read(), at_b));
        b.verdict("status() of a converter that is not there", Common::status(0) == 0u && Common::status(C::converters + 1u) == 0u);
        done();
    }

    static void triple() {
        auto& b = Desk::bench;
        if constexpr (!three) {
            b.skip("three converters: this chip has fewer");
        } else if constexpr (!source) {
            b.skip("three converters: this desk has no source of known voltages");
        } else {
            if (!prepare()) {
                return;
            }
            if constexpr (third_known()) {
                C::template Pad<Desk::pad_third>::analog();
            } else {
                C::template Pad<typename C::PinSel{'A', 0}>::analog();
            }
            bool ok = together({}) && Common::multi(AdcMulti::triple_regular);
            A::start();
            ok = ok && ended(1, AdcFlag::converted) && ended(2, AdcFlag::converted) && ended(3, AdcFlag::converted);
            const uint16_t v = T::result();
            b.verdict("regular simultaneous: one start, a datum of each", ok && near(A::result(), at_a) && near(B::result(), at_b) && third_right(v));
            ok = Common::multi_dma(AdcMultiDma::mode1, true) && !Common::multi_dma(AdcMultiDma::mode2, true);
            for (uint8_t i = 0; i < 2u; ++i) {
                A::start();
                ok = ok && ended(1, AdcFlag::started);
                pause(2u * conversion);
                const uint16_t first = Common::data_low();
                const uint16_t second = Common::data_low();
                const uint16_t last = Common::data_low();
                say("the common data, one by one: ", first, " ", second, " ", last);
                // Whether a read by the core takes the next as one of the DMA's
                // does, the chapter does not say: letter q judges the order.
                ok = ok && near(first, at_a);
            }
            b.verdict("the common data in mode 1 begin with the master's; mode 2 is refused", ok);
            apart();
            ok = Common::multi(AdcMulti::triple_injected) && T::injected_sequence(&third_channel, 1);
            A::start_injected();
            const uint32_t end = AdcFlag::injected_converted;
            ok = ok && ended(1, end) && ended(2, end) && ended(3, end) && near(static_cast<uint32_t>(A::injected_result(1)), at_b) &&
                 near(static_cast<uint32_t>(B::injected_result(1)), at_a) && third_right(static_cast<uint32_t>(T::injected_result(1)));
            b.verdict("injected simultaneous", ok);
            apart();
            done();
        }
    }

    // =============================================================================
    // o - the stream
    // =============================================================================

    static constexpr uint32_t ring_size = 32;
    alignas(4) static inline uint16_t ring_[ring_size]{};
    static inline const uint16_t* first_ = nullptr;

    /// `n` samples of a walk of `ranks` read from a view of the ring; where the
    /// first of them stood.
    template <typename View>
    static bool follow(uint32_t n, uint8_t ranks) {
        const uint32_t t0 = Desk::cycles();
        uint32_t at = 0;
        while (at < n) {
            const auto run = View::read_span();
            if (at == 0u && !run.empty()) {
                first_ = run.data();
            }
            for (const uint16_t v : run) {
                if (at < n && !near(v, rank_level(at % ranks))) {
                    say("sample ", at, ": ", v, " for ", rank_level(at % ranks).code);
                    return false;
                }
                ++at;
            }
            if (!run.empty() && !View::consume(static_cast<uint32_t>(run.size()))) {
                say("the ring went round the reader at sample ", at);
                return false;
            }
            if (Desk::cycles() - t0 > 8u * n * conversion) {
                say("only ", at, " samples came");
                return false;
            }
            Desk::idle();
        }
        return true;
    }
    static void stream() {
        auto& b = Desk::bench;
        if constexpr (!Ring::present) {
            b.skip("the stream: this desk names no circular DMA engine");
        } else {
            using View = HardwareRing<ring_, Ring>;
            constexpr uint8_t ranks = 5;
            const auto fresh = [] {
                View::clear();
                View::clear_overruns();
            };
            Config c{};
            c.scan = true;
            c.continuous = true;
            if (!prepare(c)) {
                return;
            }
            // By software, continuous.
            bool ok = set_walk(ranks) && A::template claim_stream<Ring>(ring_);
            fresh();
            b.verdict("claim_stream(): the requests on, and past the last transfer; nothing converts yet",
                      ok && (uint32_t{A::regs().CR2} & (Regs::Cr2::dma | Regs::Cr2::dds)) == (Regs::Cr2::dma | Regs::Cr2::dds) &&
                          A::config().dma && !A::converting() && silent() && View::count() == 0u);
            A::start();
            ok = follow<View>(3u * ring_size + 7u, ranks) && A::converting();
            b.verdict("continuous: three laps of the ring and more, every sample the sequence's next",
                      ok && first_ == &ring_[0] && View::overruns() == 0u && !A::overrun());
            Desk::starve_ring();
            ok = wait([] { return A::overrun(); }, budget) && !A::converting();
            ok = A::template restart_stream<Ring>(ring_) && ok && !A::overrun();
            fresh();
            ok = follow<View>(2u * ring_size, ranks) && ok;
            b.verdict("its channel starved: an overrun; restart_stream(): the sequence from its first rank, at the ring's first element",
                      ok && first_ == &ring_[0] && !A::overrun());
            A::stop();

            if constexpr (!Desk::paced) {
                b.skip("the stream under a hardware pace: this desk has no timer");
            } else {
                c.continuous = false;
                ok = set_scan(c) && set_walk(ranks);
                c.trigger = Desk::trigger;
                c.trigger_edge = AdcEdge::rising;
                ok = ok && A::configure(c) && A::template claim_stream<Ring>(ring_);
                fresh();
                const uint32_t period = period_for(ranks);
                ok = ok && silent() && View::count() == 0u;
                Desk::pace(period, period / 2u);
                ok = follow<View>(2u * ring_size + 5u, ranks) && ok;
                b.verdict("a sequence at each edge of a timer: two laps and more", ok && first_ == &ring_[0] && !A::overrun());
                // Starved, and restarted with the edges still coming, as in a
                // program that does not own its timer's stop.
                Desk::starve_ring();
                ok = wait([] { return A::overrun(); }, budget);
                ok = A::template restart_stream<Ring>(ring_) && ok;
                fresh();
                ok = follow<View>(ring_size + 9u, ranks) && ok;
                b.verdict("starved and restarted with the timer running: whole sequences from the first rank",
                          ok && first_ == &ring_[0] && !A::overrun() && View::overruns() == 0u);
                Desk::pace_off();
                A::stop();
            }
            Ring::stop();
            done();
        }
    }

    // =============================================================================
    // p, q - blocks
    // =============================================================================

    static constexpr uint32_t block_size = 20;
    static constexpr uint32_t canary = 0xA5A5'A5A5u;
    static inline std::array<uint32_t, block_size + 1u> words_{};
    static uint16_t* halves() { return reinterpret_cast<uint16_t*>(words_.data()); }

    template <typename Engine>
    static bool give(volatile void* data, uint32_t beats) {
        words_.fill(canary);
        block_flags_ = 0;
        wide_ = std::is_same_v<Engine, Wide>;
        C::template arm_engine<Engine>(data, C::dma_request(1), C::dma_level_loses, C::dma_irq_end);
        if constexpr (std::is_same_v<Engine, Wide>) {
            return Engine::start(std::span<uint32_t>(words_.data(), beats));
        } else {
            return Engine::start(std::span<uint16_t>(halves(), beats));
        }
    }
    static bool filled() {
        return wait([] { return (block_flags_ & Block::flag_complete) != 0u; }, budget) && (block_flags_ & Block::flag_error) == 0u;
    }

    static void blocks() {
        auto& b = Desk::bench;
        if constexpr (!Block::present) {
            b.skip("the blocks: this desk names no receive engine");
        } else {
            Config c{};
            c.scan = true;
            c.dma = true;
            constexpr uint8_t ranks = 10;
            if (!prepare()) {
                return;
            }
            b.verdict("request_block() without AdcConfig::dma: refused, nothing done", !A::request_block() && A::powered());
            bool ok = A::configure(c) && set_walk(ranks);
            const auto right = [](uint8_t n) {
                for (uint8_t i = 0; i < n; ++i) {
                    if (!near(halves()[i], rank_level(i))) {
                        say("datum ", i, ": ", halves()[i], " for ", rank_level(i).code);
                        return false;
                    }
                }
                return halves()[n] == static_cast<uint16_t>(canary);
            };
            for (uint8_t i = 0; i < 3u; ++i) {
                ok = ok && give<Block>(A::data_address(), ranks) && A::request_block() && !A::converting();
                A::start();
                ok = ok && filled() && right(ranks) && !A::overrun();
                if (i == 0u) {
                    b.verdict("one start, a block of ten in the sequence's order", ok);
                }
            }
            b.verdict("two more, each by request_block() and start()", ok);
            A::clear_flags(AdcFlag::started);
            b.verdict("clear_flags(started): the group known over, a new sequence taken", !A::converting() && set_walk(3));

            // 13.8.1: without the DMA bit written 0 and then 1 there are no more
            // requests.
            ok = give<Block>(A::data_address(), 3);
            A::start();
            pause(6u * conversion);
            b.verdict("a block given with no request_block(): it gets nothing", ok && halves()[0] == static_cast<uint16_t>(canary) && block_flags_ == 0u);
            ok = A::request_block();
            A::start();
            b.verdict("and with it, the block still waiting is filled", ok && filled() && right(3));

            // A block given up in its middle: its engine stopped, a datum left
            // with its request standing, the converter overrun.
            A::clear_flags(AdcFlag::started);
            ok = set_walk(ranks) && give<Block>(A::data_address(), ranks) && A::request_block();
            A::start();
            pause(3u * conversion);
            Block::stop();
            ok = ok && wait([] { return A::overrun(); }, budget);
            A::stop();
            ok = ok && give<Block>(A::data_address(), ranks) && A::request_block();
            A::start();
            b.verdict("a block given up in its middle, then stop(): the next one whole, from the first rank",
                      ok && filled() && right(ranks) && !A::overrun());

            // More conversions than the block: what follows it is not asked for.
            if constexpr (Desk::paced) {
                A::stop();
                ok = set_scan(c) && set_walk(2);
                c.trigger = Desk::trigger;
                c.trigger_edge = AdcEdge::rising;
                c.eoc_per_conversion = false;
                const uint32_t period = period_for(2);
                Desk::pace(period, period / 2u);
                ok = ok && give<Block>(A::data_address(), 6) && A::configure(c) && A::request_block() && filled();
                pause(4u * period);
                bool order = halves()[6] == static_cast<uint16_t>(canary);
                for (uint8_t i = 0; i < 6u; ++i) {
                    order = order && near(halves()[i], rank_level(i % 2u));
                }
                b.verdict("under a running timer: whole sequences, and nothing past the block", ok && order);
                ok = give<Block>(A::data_address(), 6) && A::request_block() && filled();
                b.verdict("and the next block begins at the first rank",
                          ok && near(halves()[0], rank_level(0)) && near(halves()[1], rank_level(1)) && near(halves()[5], rank_level(1)));
                Desk::pace_off();
            }
            A::stop();
            Block::stop();
            done();
        }
    }

    static void common_blocks() {
        auto& b = Desk::bench;
        if constexpr (!Block::present || !pair || !source) {
            b.skip("the common data: one converter, no engine, or no source of known voltages");
        } else {
            if (!prepare()) {
                return;
            }
            if constexpr (three) {
                if constexpr (third_known()) {
                    C::template Pad<Desk::pad_third>::analog();
                } else {
                    C::template Pad<typename C::PinSel{'A', 0}>::analog();
                }
            }
            // Mode 2: a word a pair. Twice: the multi-converter sequencer is put
            // back between the two (13.9.3's note).
            bool ok = true;
            for (uint8_t i = 0; i < 2u; ++i) {
                ok = ok && together({}) && Common::multi(AdcMulti::dual_regular) && give<Wide>(Common::data_address(), 4) &&
                     Common::multi_dma(AdcMultiDma::mode2, false);
                for (uint8_t k = 0; k < 4u; ++k) {
                    A::start();
                    pause(3u * conversion);
                }
                ok = ok && filled() && words_[4] == canary;
                for (uint8_t k = 0; k < 4u; ++k) {
                    ok = ok && near(words_[k] & 0xFFFFu, at_a) && near(words_[k] >> 16, at_b);
                }
                apart();
            }
            b.verdict("dual simultaneous, mode 2: a word a pair, the slave's datum in the high half, a block and another", ok);

            Config eight{};
            eight.resolution = AdcRes::bits8;
            ok = together(eight) && Common::multi(AdcMulti::dual_interleaved) && give<Block>(Common::data_address(), 3) &&
                 Common::multi_dma(AdcMultiDma::mode3, true);
            for (uint8_t k = 0; k < 3u; ++k) {
                A::start();
                pause(4u * conversion);
            }
            ok = ok && filled();
            const auto byte = [](uint32_t v, const Level& l) { return away(v, l.code >> 4) <= (l.error >> 4) + 1u; };
            for (uint8_t k = 0; k < 3u; ++k) {
                ok = ok && byte(halves()[k] & 0xFFu, at_a) && byte(halves()[k] >> 8, at_b);
            }
            b.verdict("dual interleaved, mode 3: two bytes a half-word", ok);
            apart();

            if constexpr (three) {
                ok = together({}) && Common::multi(AdcMulti::triple_regular) && give<Block>(Common::data_address(), 6) &&
                     Common::multi_dma(AdcMultiDma::mode1, true);
                for (uint8_t k = 0; k < 2u; ++k) {
                    A::start();
                    pause(3u * conversion);
                }
                ok = ok && filled();
                for (uint8_t k = 0; k < 6u; k = static_cast<uint8_t>(k + 3u)) {
                    ok = ok && near(halves()[k], at_a) && near(halves()[k + 1u], at_b) && third_right(halves()[k + 2u]);
                }
                b.verdict("triple simultaneous, mode 1: the three one after another", ok);
                apart();
            }
            Block::stop();
            done();
        }
    }

    // ---- the handlers' record -------------------------------------------------------

    static inline volatile uint32_t hits_ = 0;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint16_t datum_ = 0;
    static inline volatile uint8_t block_flags_ = 0;
    static inline volatile bool wide_ = false;
};

} // namespace brio
